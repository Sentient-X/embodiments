//! Replay opens the drivers on simulated links only. The station still supplies every
//! command, including the first hold. No device address, path or physical port is accepted.

use std::collections::BTreeMap;
use std::time::Duration;

use serde::Deserialize;
use serde_json::{Value, json};
use sx_embodiment_drivers::{
    ActuatorChain, AxisLimits, BodyBindings, fresh_positions, rail::Rails,
};
use sx_feetech_serial::{
    FeetechChain, MotorCalibration,
    sim::{RealTime, SimBus},
    so101,
};
use thiserror::Error;

use super::{Body, BusChain, OnBus};

use sx_piper_can::replay::PiperChain;
pub use sx_piper_can::replay::PiperChainError;

/// One simulated body and the setup that must accompany an episode.
#[non_exhaustive]
pub struct Replay<C> {
    pub chain: C,
    /// Whether the simulator has seen an enable, even if a stop followed it.
    pub ever_enabled: Box<dyn Fn() -> bool + Send + Sync>,
    pub embodiment_id: String,
    pub joints: Vec<String>,
    pub period: Duration,
    pub maximum_age: Duration,
    pub maximum_step: Vec<f64>,
    pub limits: Vec<AxisLimits>,
    pub calibration: Value,
    pub initial: Vec<f64>,
}

/// A replay setup that cannot be opened.
#[derive(Debug, Error)]
pub enum ReplayError {
    #[error("no simulated controller for {0}")]
    Unknown(String),
    #[error("the replay coordinates differ from the simulated driver's")]
    Layout,
    #[error("the simulated body did not report a fresh initial position")]
    Observation,
    #[error(transparent)]
    Document(#[from] serde_json::Error),
    #[error(transparent)]
    Bindings(#[from] sx_embodiment_drivers::BodyError),
    #[error(transparent)]
    Servo(#[from] sx_feetech_serial::FeetechChainError),
    #[error(transparent)]
    Controller(#[from] sx_piper_can::PiperError),
}

#[derive(Deserialize)]
struct Layout {
    id: String,
    coordinates: Vec<Coordinate>,
}

#[derive(Deserialize)]
struct Coordinate {
    component: String,
    joint: String,
    gripper: bool,
}

struct Device {
    bus: BusChain,
    ever_enabled: Box<dyn Fn() -> bool + Send + Sync>,
    period: Duration,
    maximum_age: Duration,
    maximum_step: Vec<f64>,
    calibration: Value,
}

/// Open a simulated body by registry name, disabled. Only the caller's first admitted
/// command can enable the body.
///
/// # Errors
/// Unknown body, inconsistent registry or calibration, or missing initial observation.
pub fn open(
    name: &str,
) -> Result<Replay<impl ActuatorChain<Feedback: Send> + Send + 'static>, ReplayError> {
    let mut layouts: BTreeMap<String, Layout> =
        serde_json::from_str(include_str!("../bindings/replay.json"))?;
    let layout = layouts
        .remove(name)
        .ok_or_else(|| ReplayError::Unknown(name.to_owned()))?;
    let device = match name {
        "piper" => piper(&layout)?,
        "so101" => so101(&layout)?,
        _ => return Err(ReplayError::Unknown(name.to_owned())),
    };
    let mut chain = Body::new(vec![device.bus]);
    let axes = chain.axes();
    if axes.len() != layout.coordinates.len()
        || axes.len() != device.maximum_step.len()
        || axes
            .iter()
            .zip(&layout.coordinates)
            .any(|(axis, coordinate)| {
                axis.joint != coordinate.joint || axis.gripper != coordinate.gripper
            })
    {
        return Err(ReplayError::Layout);
    }
    let limits = device
        .maximum_step
        .iter()
        .map(|&step| AxisLimits {
            max_speed: step / device.period.as_secs_f64(),
            max_tracking_error: step,
            max_acceleration: None,
            acceleration_rise_s: None,
        })
        .collect();
    let initial = fresh_positions(&chain.read_positions()).ok_or(ReplayError::Observation)?;
    Ok(Replay {
        chain,
        initial,
        limits,
        ever_enabled: device.ever_enabled,
        embodiment_id: layout.id,
        joints: layout
            .coordinates
            .into_iter()
            .map(|c| format!("{}/{}", c.component, c.joint))
            .collect(),
        period: device.period,
        maximum_age: device.maximum_age,
        maximum_step: device.maximum_step,
        calibration: device.calibration,
    })
}

fn so101(layout: &Layout) -> Result<Device, ReplayError> {
    if BodyBindings::parse(so101::BINDINGS)?.id != layout.id {
        return Err(ReplayError::Layout);
    }
    let calibration = MotorCalibration {
        drive_mode: false,
        homing_offset: -12,
        range_min: 800,
        range_max: 3200,
    };
    let servos = so101::so101([calibration; 6])?;
    let devices: Vec<_> = servos
        .iter()
        .map(|servo| {
            let address =
                u8::try_from(servo.axis.binding.bus_id).map_err(|_| ReplayError::Layout)?;
            Ok((address, calibration))
        })
        .collect::<Result<_, ReplayError>>()?;
    let bus = SimBus::sts3215(&devices);
    let chain = FeetechChain::open(RealTime::new(bus.clone()), servos)?;
    let maximum_step = chain
        .axes()
        .iter()
        .zip(chain.commandable())
        .map(|(axis, range)| {
            if axis.gripper {
                0.02 * (range.upper - range.lower)
            } else {
                5_f64.to_radians()
            }
        })
        .collect();
    Ok(Device {
        bus: OnBus::boxed(chain, &Rails::default()),
        ever_enabled: Box::new(move || bus.state().ever_enabled),
        period: Duration::from_secs_f64(1.0 / 30.0),
        maximum_age: Duration::from_millis(250),
        maximum_step,
        calibration: json!({
            "drive_mode": calibration.drive_mode,
            "homing_offset": calibration.homing_offset,
            "range_min": calibration.range_min,
            "range_max": calibration.range_max,
        }),
    })
}

fn piper(layout: &Layout) -> Result<Device, ReplayError> {
    let names = layout
        .coordinates
        .iter()
        .map(|c| c.joint.clone())
        .collect::<Vec<_>>();
    let chain = PiperChain::open(&names.try_into().map_err(|_| ReplayError::Layout)?)?;
    Ok(Device {
        ever_enabled: Box::new(chain.enable_probe()),
        period: Duration::from_secs_f64(chain.limits().period_s()),
        maximum_age: Duration::from_secs_f64(chain.limits().maximum_age_s),
        calibration: serde_json::to_value(chain.limits())?,
        maximum_step: chain.maximum_step().to_vec(),
        bus: OnBus::boxed(chain, &Rails::default()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use sx_embodiment_drivers::Governor;

    #[test]
    fn a_physical_port_is_never_a_simulated_body() {
        assert!(matches!(open("can0"), Err(ReplayError::Unknown(_))));
    }

    #[test]
    fn both_registrations_open_disabled_and_accept_a_governed_hold() {
        for name in ["piper", "so101"] {
            let body = open(name).unwrap();
            assert_eq!(body.joints.len(), body.initial.len());
            assert!(
                body.chain
                    .commandable()
                    .iter()
                    .zip(&body.initial)
                    .all(|(range, q)| range.admits(*q))
            );
            let mut governed = Governor::new(body.chain, body.limits).unwrap();
            assert!(governed.stop().is_proven());
            let rest = fresh_positions(&governed.read_positions()).unwrap();
            assert!(!(body.ever_enabled)());
            let receipt = governed.command(&rest).unwrap();
            assert_eq!(receipt.observed.len(), body.initial.len());
            assert!(governed.stop().is_proven());
            assert!((body.ever_enabled)());
        }
    }
}
