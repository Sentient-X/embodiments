//! Commissioned and simulated demonstrations use the same body, limits and command path.
//! The station provides the clock, cancellation and durable setup journal. Only a measured
//! hold admitted by the station may start normal control. Preparation is a separate,
//! explicit operation and never hands an enabled controller to a new session.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use serde::Deserialize;
use serde_json::Value;
use sx_embodiment_drivers::{
    ActuatorChain, AxisLimits, BodyBindings, Clock, InstanceDrive, fresh_positions,
};
use sx_feetech_serial::so101;
pub use sx_piper_can::{DispatchPhase, SetupKind};
use sx_piper_can::{GuardedPiper, PiperChain, PiperError, PiperLimits, PiperRecovery};
use thiserror::Error;

use crate::{
    Body, Commissioning, OnBus, OpenError, OpenOptions, Part, Port, PortSource, ServoCalibrations,
    open_plan, plan,
};

/// A complete, disabled follower. Feed `chain` and `limits` into the station's governor.
/// The optional type parameter carries a test probe only on simulated links.
#[non_exhaustive]
pub struct Follower<C = Body, Probe = ()> {
    pub chain: C,
    pub ever_enabled: Probe,
    pub embodiment_id: String,
    pub joints: Vec<String>,
    pub period: Duration,
    pub maximum_age: Duration,
    pub maximum_step: Vec<f64>,
    pub limits: Vec<AxisLimits>,
    pub calibration: Value,
    pub initial: Vec<f64>,
}

/// An internal controller setup target in native state order. Its receipt proves
/// dispatch only. Keep both events separate from training actions.
#[derive(Debug, Clone)]
pub struct Setup {
    pub at: Instant,
    pub kind: SetupKind,
    pub phase: DispatchPhase,
    pub target: Vec<f64>,
}

/// The caller supplies a durable setup sink and a stop flag before the bridge opens.
pub struct Session<F> {
    pub cancelled: Arc<AtomicBool>,
    pub record: F,
}

#[derive(Debug, Error)]
pub enum BenchError {
    #[error(transparent)]
    Open(#[from] OpenError),
    #[error("no registered bench follower for {0}")]
    Unknown(String),
    #[error("the drive, commissioning or ordered joints do not match the complete bench follower")]
    Layout,
    #[error("bench opening was cancelled")]
    Cancelled,
    #[error("the follower did not report a fresh initial position")]
    Observation,
    #[error(transparent)]
    Document(#[from] serde_json::Error),
    #[error(transparent)]
    Bindings(#[from] sx_embodiment_drivers::BodyError),
    #[error(transparent)]
    Controller(#[from] PiperError),
    #[error(
        "bench preparation failed to establish a stop: {stop} (preparation error: {preparation:?})"
    )]
    Stop {
        stop: PiperError,
        preparation: Option<PiperError>,
    },
}

pub(crate) fn require_identity(serial: &str) -> Result<(), OpenError> {
    if serial.is_empty() || serial.chars().any(char::is_whitespace) {
        return Err(OpenError::Document(
            "expected a commissioned bridge identity".into(),
        ));
    }
    Ok(())
}

#[derive(Deserialize)]
pub(crate) struct Layout {
    pub id: String,
    coordinates: Vec<Coordinate>,
}

#[derive(Deserialize)]
struct Coordinate {
    component: String,
    joint: String,
    gripper: bool,
}

pub(crate) fn layouts() -> Result<BTreeMap<String, Layout>, BenchError> {
    Ok(serde_json::from_str(include_str!(
        "../bindings/bench.json"
    ))?)
}

enum Controller {
    Serial(ServoCalibrations),
    Integrated(Box<PiperLimits>),
}

/// A validated binding of a specific unit to its controller. Parsing never opens a link.
pub struct Profile<'a> {
    drive: &'a InstanceDrive,
    commissioning: &'a Commissioning,
    serial: &'a str,
    layout: Layout,
    controller: Controller,
    calibration: Value,
    period: Duration,
    maximum_age: Duration,
}

fn duration(seconds: f64) -> Result<Duration, BenchError> {
    Duration::try_from_secs_f64(seconds)
        .ok()
        .filter(|d| !d.is_zero())
        .ok_or(BenchError::Layout)
}

impl<'a> Profile<'a> {
    /// Resolve a registered instance and its one commissioned controller, using the unit's
    /// calibration document (`LeRobot` motor table or integrated controller limits).
    ///
    /// # Errors
    /// Reject a partial, unknown or mismatched unit, invalid calibration or unavailable axes.
    pub fn parse(
        drive: &'a InstanceDrive,
        commissioning: &'a Commissioning,
        calibration: &str,
    ) -> Result<Self, BenchError> {
        if drive.instance != commissioning.instance
            || !commissioning.out_of_service.is_empty()
            || !commissioning.unidentified.is_empty()
            || commissioning.ports.len() != 1
        {
            return Err(BenchError::Layout);
        }
        require_identity(&drive.instance)?;
        let (name, layout) = layouts()?
            .into_iter()
            .find(|(_, l)| l.id == drive.embodiment)
            .ok_or_else(|| BenchError::Unknown(drive.embodiment.clone()))?;
        let (port, controller, period, maximum_age) = match name.as_str() {
            "so101" => {
                let port = so101::SO101.port;
                let bindings = BodyBindings::parse(so101::BINDINGS)?.calibrated(drive)?;
                let motors = ServoCalibrations::new().with_lerobot(port, calibration)?;
                if motors.0[port].len() != bindings.axes.len()
                    || bindings
                        .axes
                        .iter()
                        .any(|a| motors.of(port, a.binding.bus_id).is_none())
                {
                    return Err(BenchError::Layout);
                }
                (
                    port,
                    Controller::Serial(motors),
                    duration(1.0 / 30.0)?,
                    Duration::from_millis(250),
                )
            }
            "piper" => {
                // The integrated controller has no individually addressable motors.
                if !drive.joints.is_empty() || !commissioning.rails.volts().is_empty() {
                    return Err(BenchError::Layout);
                }
                let limits = serde_json::from_str::<PiperLimits>(calibration)?.checked()?;
                let period = duration(limits.period_s())?;
                let age = duration(limits.maximum_age_s)?;
                ("can", Controller::Integrated(Box::new(limits)), period, age)
            }
            _ => return Err(BenchError::Unknown(name)),
        };
        let serial = commissioning.ports.get(port).ok_or(BenchError::Layout)?;
        require_identity(serial)?;
        Ok(Self {
            drive,
            commissioning,
            serial,
            layout,
            controller,
            calibration: serde_json::from_str(calibration)?,
            period,
            maximum_age,
        })
    }

    /// Open with the commissioned bridges, leaving the body disabled. There is no automatic
    /// recovery or teaching transition. The same operation opens the replay links.
    ///
    /// # Errors
    /// Refuses a bad setup, failed read, missing bridge or an already enabled follower.
    pub fn open<C, F>(
        &self,
        ports: &mut dyn PortSource,
        clock: C,
        session: Session<F>,
    ) -> Result<Follower, BenchError>
    where
        C: Clock + Send + 'static,
        F: FnMut(&Setup) -> Result<(), String> + Send + 'static,
    {
        self.open_with_probe(ports, clock, session, ())
    }

    pub(crate) fn open_with_probe<C, F, P>(
        &self,
        ports: &mut dyn PortSource,
        clock: C,
        session: Session<F>,
        ever_enabled: P,
    ) -> Result<Follower<Body, P>, BenchError>
    where
        C: Clock + Send + 'static,
        F: FnMut(&Setup) -> Result<(), String> + Send + 'static,
    {
        if session.cancelled.load(Ordering::Acquire) {
            return Err(BenchError::Cancelled);
        }
        let (mut chain, maximum_step) = match &self.controller {
            Controller::Serial(motors) => {
                let mut plan = plan(
                    self.drive,
                    self.commissioning,
                    motors,
                    OpenOptions::default(),
                )?;
                let [(_, Part::Feetech { attended, .. }, _)] = plan.parts.as_mut_slice() else {
                    return Err(BenchError::Layout);
                };
                *attended = Some(session.cancelled);
                let body = open_plan(plan, self.commissioning, ports)?;
                let steps = body
                    .axes()
                    .iter()
                    .zip(body.commandable())
                    .map(|(axis, range)| {
                        if axis.gripper {
                            0.02 * (range.upper - range.lower)
                        } else {
                            5_f64.to_radians()
                        }
                    })
                    .collect();
                (body, steps)
            }
            Controller::Integrated(limits) => {
                let names: Vec<_> = self
                    .layout
                    .coordinates
                    .iter()
                    .map(|c| c.joint.clone())
                    .collect();
                let names = names.try_into().map_err(|_| BenchError::Layout)?;
                let arm = integrated(ports, self.serial, clock, limits, session)?;
                let chain = PiperChain::new(arm, self.serial, &names)?;
                let steps = chain.maximum_step().to_vec();
                (
                    Body::new(vec![OnBus::boxed(chain, &self.commissioning.rails)]),
                    steps,
                )
            }
        };
        let axes = chain.axes();
        if axes.len() != self.layout.coordinates.len()
            || axes.len() != maximum_step.len()
            || axes
                .iter()
                .zip(&self.layout.coordinates)
                .any(|(a, c)| a.joint != c.joint || a.gripper != c.gripper)
        {
            return Err(BenchError::Layout);
        }
        let limits = maximum_step
            .iter()
            .map(|&step| AxisLimits {
                max_speed: step / self.period.as_secs_f64(),
                max_tracking_error: step,
                max_acceleration: None,
                acceleration_rise_s: None,
            })
            .collect();
        let initial = fresh_positions(&chain.read_positions()).ok_or(BenchError::Observation)?;
        Ok(Follower {
            chain,
            initial,
            limits,
            ever_enabled,
            embodiment_id: self.layout.id.clone(),
            joints: self
                .layout
                .coordinates
                .iter()
                .map(|c| format!("{}/{}", c.component, c.joint))
                .collect(),
            period: self.period,
            maximum_age: self.maximum_age,
            maximum_step,
            calibration: self.calibration.clone(),
        })
    }

    /// A separate, attended preparation. A correction requires explicit checked limits.
    /// Always release an acquired controller before returning, even on a failed evidence write.
    ///
    /// # Errors
    /// Unsupported, unconfirmed or failed preparation, including an unproven final disable.
    pub fn prepare<C, F>(
        &self,
        ports: &mut dyn PortSource,
        clock: C,
        session: Session<F>,
        preparation: Preparation<'_>,
    ) -> Result<(), BenchError>
    where
        C: Clock,
        F: FnMut(&Setup) -> Result<(), String> + Send + 'static,
    {
        let Controller::Integrated(limits) = &self.controller else {
            return Err(BenchError::Layout);
        };
        let recovery = match preparation {
            Preparation::Standby {
                teaching_zero_confirmed: true,
            } => None,
            Preparation::Standby {
                teaching_zero_confirmed: false,
            } => return Err(BenchError::Layout),
            Preparation::Recovery {
                allowance,
                teaching_zero_confirmed,
            } => {
                let settings = serde_json::from_str::<PiperRecovery>(allowance)?.checked()?;
                settings.require_limits(limits)?;
                Some((settings, teaching_zero_confirmed))
            }
        };
        let mut arm = integrated(ports, self.serial, clock, limits, session)?;
        arm.wait(sx_piper_can::guarded::POLL)?;
        let result = match recovery {
            Some((settings, confirmed)) => arm.recover(&settings, confirmed),
            None => arm.prepare_standby(),
        };
        if arm.enable_attempted()
            && let Err(stop) = arm.disable()
        {
            return Err(BenchError::Stop {
                stop,
                preparation: result.err(),
            });
        }
        Ok(result?)
    }
}

/// Never inferred from a failed open. The operator supplies the relevant acknowledgement.
#[derive(Clone, Copy, Debug)]
pub enum Preparation<'a> {
    Standby {
        teaching_zero_confirmed: bool,
    },
    Recovery {
        allowance: &'a str,
        teaching_zero_confirmed: bool,
    },
}

fn integrated<C: Clock, F>(
    ports: &mut dyn PortSource,
    serial: &str,
    clock: C,
    limits: &PiperLimits,
    session: Session<F>,
) -> Result<GuardedPiper<Port, C>, BenchError>
where
    F: FnMut(&Setup) -> Result<(), String> + Send + 'static,
{
    if session.cancelled.load(Ordering::Acquire) {
        return Err(BenchError::Cancelled);
    }
    let mut arm = GuardedPiper::new(ports.open(serial)?, clock, limits.clone())?;
    let mut record = session.record;
    arm.set_cancellation(session.cancelled);
    arm.try_observe_setup(move |event| {
        record(&Setup {
            at: event.at,
            kind: event.kind,
            phase: event.phase,
            target: event.target.iter().copied().map(f64::from).collect(),
        })
    });
    Ok(arm)
}
