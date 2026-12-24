//! A simulated bridge, clock and example commissioning for the same bench opener.
//! No physical port source or device address is accepted here.

use std::sync::{Arc, atomic::AtomicBool};

use serde_json::json;
use sx_embodiment_drivers::{BodyBindings, InstanceDrive, JointDrive, MonotonicClock};
use sx_feetech_serial::{
    MotorCalibration,
    sim::{RealTime, SimBus},
    so101,
};
use sx_piper_can::{limits::example, sim::paced_controller};

pub use crate::bench::BenchError as ReplayError;
use crate::bench::{Follower, Profile, Session, Setup, layouts};
use crate::{Body, COMMISSIONING_SCHEMA, Commissioning, OpenError, Port, PortSource, SerialLink};

type Probe = Box<dyn Fn() -> bool + Send + Sync>;
pub type Replay<C> = Follower<C, Probe>;

enum Link {
    Integrated(Port),
    Serial(SerialLink),
}

struct Bridge(Option<Link>);

impl PortSource for Bridge {
    fn open(&mut self, serial: &str) -> Result<Port, OpenError> {
        match self.0.take() {
            Some(Link::Integrated(link)) if serial == "simulated" => Ok(link),
            _ => Err(OpenError::Document(
                "unexpected simulated controller".into(),
            )),
        }
    }
    fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
        match self.0.take() {
            Some(Link::Serial(link)) if serial == "simulated" && baud == so101::LEROBOT_BAUD => {
                Ok(link)
            }
            _ => Err(OpenError::Document(
                "unexpected simulated serial bridge".into(),
            )),
        }
    }
}

fn commissioning(port: &str) -> Result<Commissioning, OpenError> {
    Commissioning::parse(
        &json!({
            "schema": COMMISSIONING_SCHEMA, "instance": "simulation",
            "pod_id": "simulation", "pod_revision": 1, "ports": { (port): "simulated" }
        })
        .to_string(),
        "simulation",
    )
}

/// Open a disabled body by registry name, using simulated ports only.
///
/// # Errors
/// Unknown body, inconsistent registry or calibration, or missing initial observation.
pub fn open(name: &str) -> Result<Replay<Body>, ReplayError> {
    let layout = layouts()?
        .remove(name)
        .ok_or_else(|| ReplayError::Unknown(name.to_owned()))?;
    let mut drive = InstanceDrive {
        instance: "simulation".into(),
        embodiment: layout.id,
        joints: Vec::new(),
    };
    let session = Session {
        cancelled: Arc::new(AtomicBool::new(false)),
        record: |_: &Setup| Ok(()),
    };
    match name {
        "piper" => {
            let limits = example();
            let (port, clock) =
                paced_controller(std::time::Duration::from_secs_f64(limits.period_s()));
            let mut bridge = Bridge(Some(Link::Integrated(Box::new(port.clone()))));
            let commissioning = commissioning("can")?;
            Profile::parse(&drive, &commissioning, &serde_json::to_string(&limits)?)?
                .open_with_probe(
                    &mut bridge,
                    clock,
                    session,
                    Box::new(move || port.ever_enabled()) as Probe,
                )
        }
        "so101" => {
            let calibration = MotorCalibration {
                drive_mode: false,
                homing_offset: -12,
                range_min: 800,
                range_max: 3200,
            };
            let mut devices = Vec::new();
            let mut table = serde_json::Map::new();
            for axis in BodyBindings::parse(so101::BINDINGS)?.axes {
                let id = u8::try_from(axis.binding.bus_id).map_err(|_| ReplayError::Layout)?;
                devices.push((id, calibration));
                table.insert(axis.joint.clone(), json!({
                    "id": id, "drive_mode": u8::from(calibration.drive_mode),
                    "homing_offset": calibration.homing_offset, "range_min": calibration.range_min,
                    "range_max": calibration.range_max,
                }));
                drive.joints.push(JointDrive {
                    joint: axis.joint,
                    zero: axis.zero,
                    direction: axis.direction,
                    calibration: None,
                });
            }
            let bus = SimBus::sts3215(&devices);
            let mut bridge = Bridge(Some(Link::Serial(Box::new(RealTime::new(bus.clone())))));
            let commissioning = commissioning(so101::SO101.port)?;
            Profile::parse(&drive, &commissioning, &serde_json::to_string(&table)?)?
                .open_with_probe(
                    &mut bridge,
                    MonotonicClock,
                    session,
                    Box::new(move || bus.state().ever_enabled) as Probe,
                )
        }
        _ => Err(ReplayError::Unknown(name.to_owned())),
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use sx_embodiment_drivers::{ActuatorChain, Governor, fresh_positions};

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
