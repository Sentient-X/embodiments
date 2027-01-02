//! Any registered body's actuator chain, opened from its robot instance and the station's
//! commissioned ports.
//!
//! A station is one robot instance. The registry renders that instance's drive
//! (`sx.instance-drive/v1`, [`InstanceDrive`]), and commissioning records which physical bridge
//! carries each of the body's buses ([`Commissioning`], `sx.station-commissioning/v1`): a port
//! name the body's opener declares ([`ports`]) mapped to the bridge's identity: its USB serial
//! number, or for a CAN controller on the board itself its interface name.
//!
//! [`open`] picks the opener by the body the drive was resolved for. The B601-DM keeps its own
//! (its gripper is a second chain with its own transmission). Every other body is opened from
//! its rendered bindings alone, across any number of buses: each axis names the port its bus is
//! commissioned under, [`BodyBindings::buses`] splits the native state order into one bus per
//! port, and each bus is opened by its vendor's crate from that crate's data for the body: a
//! [`DamiaoBody`] for its Damiao CAN bus (the humanoid and static upper bodies), a
//! [`FeetechBody`] for each Feetech serial bus (the SO-101 follower, the static upper body's
//! neck and grippers),
//! a [`DynamixelBody`] for a Dynamixel bus (none registered yet). The chains compose in state
//! order into one [`Chains`]: every target checked before any bus is written, a stop reaching
//! every chain and reporting each, its budget the sum of theirs. A serial servo's `LeRobot`
//! calibration is per unit and is supplied as [`ServoCalibrations`] to [`open_calibrated`];
//! [`open`] supplies none, so it refuses a body with serial servos it would open.
//!
//! Commissioning also records each power rail's measured voltage ([`Commissioning::rails`],
//! `sx_embodiment_drivers::Rails`). An axis whose rail is over its model's supported supply is
//! opened derated (`ActuatorChain::derated`, which a `Governor` applies: lower speed, an
//! acceleration cap, a feed-forward torque cap); one more than `REFUSE_ABOVE` over is refused
//! ([`OpenError::OverRail`]) unless commissioning puts it out of service. Both lift once
//! commissioning records a rail in range.
//!
//! A port the registry marks provisional (bindings not yet verified on the robot: the static
//! upper body's neck and grippers) is left closed: its bridge is not opened and its axes are
//! not in the body, so a station drives the verified rest. A supervised bring-up opens one
//! through [`open_with`] and [`OpenOptions::allow_provisional`], which names each port it
//! takes responsibility for. A port whose every axis commissioning puts out of service, also a
//! provisional one, opens no bridge either, but its axes stay in the body as unavailable data.
//!
//! Each named bridge is opened once through a [`PortSource`]: two CAN port names on one serial
//! share one bridge, as the B601-DM's arm and gripper can; a serial bus shares its bridge with
//! nothing. `usb_serial` (feature `usb-serial`) opens Damiao USB2CAN bridges and serial-servo
//! adapters, `socketcan` (feature `socketcan`, Linux) `SocketCAN` interfaces, and
//! `system::SystemPorts` (either feature) looks an identity up across every transport compiled
//! in and is what a station opens through. It returns one [`Body`], an [`ActuatorChain`] the
//! station drives without naming a vendor, a joint or a limit.
//!
//! An opened body changes in place bus by bus. [`changed_ports`] compares two [`Setup`]s of one
//! drive (a servo recalibrated, an axis out of or back in service, new rails) and names the
//! buses that open differently; [`reopen_ports`] closes just those bridges and opens them
//! again, keeping every other bus open; [`lend_port`] closes one bus for another process (a
//! calibration tool) and keeps its axes as unavailable data until it is reopened, and
//! [`close_silent`] does the same for a CAN bus whose motors' power was cut while the body ran,
//! which [`probe_unopened`] then asks and [`open_unopened`] opens again. A change of
//! which body it is (another instance, another
//! set of open ports, a port on another bridge) is [`OpenError::NotInPlace`]: it is opened anew.
//!
//! Every mismatch between the drive, the commissioning and the opener is refused before any
//! bridge is opened: commissioning for another instance, a drive for a body no opener
//! composes or whose joints are not the ones it composes, a port the opener does not declare,
//! a declared port commissioning does not name, a serial bus commissioned on a bridge another
//! port also names, a bus no vendor crate composes for the body, and a serial servo whose
//! calibration is not supplied. A bridge that is not attached is refused as it is opened. A motor that does not answer as the body binds it is found only by talking to
//! it; the vendor crate then sends every motor of that chain its disable before refusing, and
//! names any whose disable could not be sent, which may still hold torque.

pub mod leader;
#[cfg(feature = "replay")]
pub mod replay;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::Duration;

use serde::Deserialize;
use sx_damiao_can::b601;
use sx_damiao_can::body::{BIMANUAL_ARM_D405, DamiaoBody, bimanual_arm_d405_axes};
use sx_damiao_can::chain::{
    DAMIAO_CAN, DamiaoAxis, DamiaoChain, DamiaoChainError, MotorFeedback, MotorState,
};
use sx_damiao_can::observe::DamiaoObserver;
use sx_dynamixel_serial::DYNAMIXEL_SERIAL;
use sx_dynamixel_serial::body::{DynamixelBody, ServoSetup as DynamixelSetup};
use sx_dynamixel_serial::chain::{DynamixelChain, DynamixelChainError, DynamixelServo};
use sx_dynamixel_serial::observe::DynamixelObserver;
use sx_embodiment_drivers::can::{CanPort, SharedCanPort};
use sx_embodiment_drivers::lerobot::MotorCalibration;
use sx_embodiment_drivers::rail::{AxisDerate, RailCheck, Rails, derates};
use sx_embodiment_drivers::serial::{SerialPort, SharedSerialPort};
use sx_embodiment_drivers::{
    ActuatorBus, ActuatorChain, ApproachLimit, Axes, AxisReading, BodyBindings, BodyError,
    BoundAxis, ChainError, ChainFailure, Chains, ChainsError, CommandRange, CompliantCommand,
    CompliantError, Feedforward, FeedforwardLimit, InstanceDrive, Masked, Observe, Receipt,
    ServoAnswer, StopReport,
};
use sx_feetech_serial::FEETECH_SERIAL;
use sx_feetech_serial::body::{FeetechBody, ServoSetup as FeetechSetup};
use sx_feetech_serial::chain::{FeetechChain, FeetechChainError, FeetechServo};
use sx_feetech_serial::observe::FeetechObserver;
use thiserror::Error;

pub mod b601_jaw;
pub mod bench;
#[cfg(feature = "socketcan")]
pub mod socketcan;
#[cfg(any(feature = "usb-serial", feature = "socketcan", feature = "zlg"))]
pub mod system;
#[cfg(feature = "usb-serial")]
pub mod usb_serial;

/// The commissioning document's schema. `rails` is optional, so a document without it is
/// read as before: no axis derated.
pub const COMMISSIONING_SCHEMA: &str = "sx.station-commissioning/v1";

/// A boxed bridge to one CAN bus.
pub type Port = Box<dyn CanPort>;

/// A boxed bridge to one serial-servo bus.
pub type SerialLink = Box<dyn SerialPort>;

/// Explicit commissioned targets. Absence never means home, zero, or the observed start.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotExitPoses {
    pub ready: Option<RobotJointPose>,
    pub parked: Option<RobotParkedPose>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotJointPose {
    #[serde(deserialize_with = "unique_pose_joints")]
    pub joints: BTreeMap<String, f64>,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotParkedPose {
    pub pose: RobotJointPose,
    pub configuration_sha256: String,
    /// The authorized person's physical support verification; parsing cannot prove it true.
    pub verification_reference: String,
    /// Each out-of-service joint's measured reading when the pose was attested (its motor
    /// read-only): what the pose's value for that joint is checked against, since nothing
    /// commands the joint there. Empty for a robot with every joint in service.
    #[serde(default)]
    pub held_readings: BTreeMap<String, f64>,
}

fn unique_pose_joints<'de, D>(deserializer: D) -> Result<BTreeMap<String, f64>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    struct Joints;
    impl<'de> serde::de::Visitor<'de> for Joints {
        type Value = BTreeMap<String, f64>;
        fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            formatter.write_str("unique finite joint targets")
        }
        fn visit_map<A: serde::de::MapAccess<'de>>(
            self,
            mut map: A,
        ) -> Result<Self::Value, A::Error> {
            let mut joints = BTreeMap::new();
            while let Some((joint, value)) = map.next_entry::<String, f64>()? {
                if joint.is_empty() || !value.is_finite() || joints.insert(joint, value).is_some() {
                    return Err(serde::de::Error::custom(
                        "pose joints must be unique, named and finite",
                    ));
                }
            }
            Ok(joints)
        }
    }
    deserializer.deserialize_map(Joints)
}

/// What commissioning recorded for one station's robot: the instance it is, the Fleet pod
/// revision it was committed as, and which bridge carries each of the body's ports.
#[derive(Clone, Debug, PartialEq)]
pub struct Commissioning {
    /// The robot instance's content id.
    pub instance: String,
    pub pod_id: String,
    pub pod_revision: u32,
    /// Port name, as the body's opener declares it, to the bridge's USB serial number (or a
    /// board CAN interface's name, which has none).
    pub ports: BTreeMap<String, String>,
    /// Joints whose actuator this robot does not run (a motor known faulty, removed or not yet
    /// fitted). The actuator is never commanded, so the rest opens, and the axis keeps its
    /// place in the body's vector as data ([`Masked`]), named by `ActuatorChain::unavailable`.
    /// It is still a sensor: on a bus that opens, it is read through its vendor's observer
    /// on the same link ([`Masked::reading`]), by requests that only ask (a Damiao status
    /// refresh and register reads, a Feetech or Dynamixel `PING` and `READ`), never enabled,
    /// configured or sent a goal; a Damiao motor is sent a disable once at open and whenever
    /// it answers enabled, the one write it gets. It reads fresh when it answers plausibly,
    /// unavailable when its reading is not plausible, and out of service when it does not
    /// answer, never refusing the body. A port whose every axis is out of service, provisional
    /// or not, keeps them all in the body too, but its bridge is not opened: nothing is read
    /// from it or sent to it, not even a disable, and every stop reports its actuators
    /// [`StopReport::unreached`]. A body whose every port is so opens, every axis unavailable.
    pub out_of_service: BTreeSet<String>,
    /// Joints in service whose dynamics are not yet identified on this robot (the load a
    /// joint carries is not modelled, so its feed-forward cannot hold it through a motion): a
    /// station's follower holds each where it stands, under torque, and never solves it, as the
    /// bench holds it (`--hold`). Taken off once the joint is identified (`sx-identify`). The
    /// static upper body's torso, which carries both arms, was the first (2026-10-26).
    pub unidentified: BTreeSet<String>,
    /// Each power rail's measured voltage, by selector (`*`, a port, a model, or
    /// `<port>/<model>`): what derates or refuses an axis over its model's supported supply;
    /// with the derate declared for this robot (`derate`: `max_speed` and `decided`, who
    /// decided it and why), else the rail module's automatic one.
    pub rails: Rails,
    pub exit_poses: RobotExitPoses,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CommissioningDocument {
    schema: String,
    instance: String,
    pod_id: String,
    pod_revision: u32,
    ports: BTreeMap<String, String>,
    #[serde(default)]
    out_of_service: BTreeSet<String>,
    #[serde(default)]
    unidentified: BTreeSet<String>,
    #[serde(default)]
    rails: BTreeMap<String, f64>,
    #[serde(default)]
    derate: Option<DeclaredDerate>,
    #[serde(default)]
    exit_poses: RobotExitPoses,
}

/// A derate commissioning declares for this robot's over-rail axes.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct DeclaredDerate {
    max_speed: f64,
    /// Who decided it, and why.
    decided: String,
}

impl Commissioning {
    /// Parse a station's commissioning for `expected`, the instance the station is deployed as.
    ///
    /// # Errors
    ///
    /// Refuses anything but this schema, commissioning recorded for another instance, an empty
    /// pod, a port or serial that is empty or carries whitespace, and a rail whose selector or
    /// voltage is not one.
    pub fn parse(document: &str, expected: &str) -> Result<Self, OpenError> {
        let parsed: CommissioningDocument = serde_json::from_str(document)
            .map_err(|error| OpenError::Document(error.to_string()))?;
        if parsed.schema != COMMISSIONING_SCHEMA {
            return Err(OpenError::Document(format!(
                "schema {} is not {COMMISSIONING_SCHEMA}",
                parsed.schema
            )));
        }
        if parsed.instance != expected {
            return Err(OpenError::Instance {
                expected: expected.to_owned(),
                found: parsed.instance,
            });
        }
        let invalid = |value: &str| value.is_empty() || value.chars().any(char::is_whitespace);
        if invalid(&parsed.pod_id)
            || parsed.pod_revision == 0
            || parsed
                .ports
                .iter()
                .any(|(name, serial)| invalid(name) || invalid(serial))
            || parsed
                .out_of_service
                .iter()
                .chain(&parsed.unidentified)
                .any(|joint| invalid(joint))
        {
            return Err(OpenError::Document(
                "a pod, its revision and every port, serial and joint are non-empty identities"
                    .to_owned(),
            ));
        }
        let rails = Rails::new(parsed.rails)
            .and_then(|rails| match parsed.derate {
                Some(derate) => rails.with_derate(derate.max_speed, &derate.decided),
                None => Ok(rails),
            })
            .map_err(|error| OpenError::Document(error.to_string()))?;
        Ok(Self {
            instance: parsed.instance,
            pod_id: parsed.pod_id,
            pod_revision: parsed.pod_revision,
            ports: parsed.ports,
            out_of_service: parsed.out_of_service,
            unidentified: parsed.unidentified,
            rails,
            exit_poses: parsed.exit_poses,
        })
    }
}

/// Opens the bridge with a USB serial number.
pub trait PortSource {
    /// Open the CAN bridge whose USB serial number is `serial` (for `SocketCAN`, a board
    /// interface without one is named by its interface name).
    ///
    /// # Errors
    ///
    /// Returns [`OpenError::NotAttached`] when no such bridge is attached, or
    /// [`OpenError::Port`] when it cannot be opened.
    fn open(&mut self, serial: &str) -> Result<Port, OpenError>;

    /// Open the serial-servo bridge whose USB serial number is `serial`, at `baud`. A source
    /// that carries no serial buses refuses every one.
    ///
    /// # Errors
    ///
    /// Returns [`OpenError::NotAttached`] when no such bridge is attached, or
    /// [`OpenError::Port`] when it cannot be opened.
    fn open_serial(&mut self, serial: &str, baud: u32) -> Result<SerialLink, OpenError> {
        Err(OpenError::Port {
            serial: serial.to_owned(),
            reason: format!("this port source opens no serial bus (asked at {baud} baud)"),
        })
    }
}

/// Each serial servo's `LeRobot` calibration, by the port its bus is commissioned under and its
/// address on that bus. A unit's calibration is measured on the robot, so a station supplies
/// it beside the drive.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ServoCalibrations(BTreeMap<String, BTreeMap<u16, MotorCalibration>>);

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LeRobotMotor {
    id: u16,
    drive_mode: u8,
    homing_offset: i16,
    range_min: u16,
    range_max: u16,
}

impl ServoCalibrations {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// These calibrations and `calibration` for the servo at `bus_id` on `port`.
    #[must_use]
    pub fn with(mut self, port: &str, bus_id: u16, calibration: MotorCalibration) -> Self {
        self.0
            .entry(port.to_owned())
            .or_default()
            .insert(bus_id, calibration);
        self
    }

    /// These calibrations and one bus's `LeRobot` calibration file, the JSON `LeRobot` writes
    /// per robot (`{motor: {id, drive_mode, homing_offset, range_min, range_max}}`, its
    /// `MotorCalibration`), for the servos on `port`.
    ///
    /// # Errors
    ///
    /// Refuses a document that does not parse, a drive mode other than 0 or 1, a value outside
    /// its register, and two motors at one id.
    pub fn with_lerobot(mut self, port: &str, document: &str) -> Result<Self, OpenError> {
        let motors: BTreeMap<String, LeRobotMotor> = serde_json::from_str(document)
            .map_err(|error| OpenError::Document(format!("LeRobot calibration: {error}")))?;
        let bus = self.0.entry(port.to_owned()).or_default();
        let mut seen = Vec::new();
        for (name, motor) in motors {
            if motor.drive_mode > 1 || seen.contains(&motor.id) {
                return Err(OpenError::Document(format!(
                    "LeRobot calibration: motor {name} has drive mode {} at id {}, which is \
                     not one calibration",
                    motor.drive_mode, motor.id
                )));
            }
            seen.push(motor.id);
            bus.insert(
                motor.id,
                MotorCalibration {
                    drive_mode: motor.drive_mode == 1,
                    homing_offset: motor.homing_offset,
                    range_min: motor.range_min,
                    range_max: motor.range_max,
                },
            );
        }
        Ok(self)
    }

    /// The calibration supplied for the servo at `bus_id` on `port`.
    #[must_use]
    pub fn of(&self, port: &str, bus_id: u16) -> Option<MotorCalibration> {
        self.0.get(port).and_then(|bus| bus.get(&bus_id)).copied()
    }

    /// These calibrations and, for every port `commissioning` names that these do not cover,
    /// the robot directory's own calibration of it, [`calibration_file`] in `directory`, where
    /// there is one: the robot instance's commissioned unit calibrations, which
    /// `sx-commission calibrate apply --robot` writes once the servos hold them. Returns the
    /// ports read from the directory with them.
    ///
    /// # Errors
    ///
    /// A calibration file that exists but cannot be read or parsed.
    pub fn with_robot_directory(
        mut self,
        directory: &std::path::Path,
        commissioning: &Commissioning,
    ) -> Result<(Self, Vec<String>), OpenError> {
        let mut read = Vec::new();
        for port in commissioning.ports.keys() {
            if self.0.contains_key(port) {
                continue;
            }
            let path = directory.join(calibration_file(port));
            let document = match std::fs::read_to_string(&path) {
                Ok(document) => document,
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => continue,
                Err(error) => {
                    return Err(OpenError::Document(format!("{}: {error}", path.display())));
                }
            };
            self = self
                .with_lerobot(port, &document)
                .map_err(|error| OpenError::Document(format!("{}: {error}", path.display())))?;
            read.push(port.clone());
        }
        Ok((self, read))
    }
}

/// The file a robot directory keeps a serial port's unit calibration in, beside its
/// `commissioning.json`: `<port>.calibration.json`, a `LeRobot` calibration keyed by joint.
#[must_use]
pub fn calibration_file(port: &str) -> String {
    format!("{port}.calibration.json")
}

/// Every driven body's rendered bindings (`tools/render_driver_bindings.py`): a body no driver
/// crate composes is opened from here, each bus as the twin it repeats (`of`).
const REGISTRY: &str = include_str!("../bindings/registry.json");

/// [`REGISTRY`]'s documents, each as its own text, parsed once.
fn registry() -> Result<&'static [String], OpenError> {
    static DOCUMENTS: std::sync::OnceLock<Result<Vec<String>, String>> = std::sync::OnceLock::new();
    DOCUMENTS
        .get_or_init(|| {
            serde_json::from_str::<Vec<serde_json::Value>>(REGISTRY)
                .map(|documents| documents.iter().map(ToString::to_string).collect())
                .map_err(|error| error.to_string())
        })
        .as_deref()
        .map_err(|error| OpenError::from(BodyError::Document(error.clone())))
}

/// One bus of a body as the body whose controller configuration drives it
/// (`BodyBindings::configured_by`): the twin it repeats, or the body itself.
struct ConfiguredBus {
    /// The registry name of the body whose configuration drives it, and that body's port.
    body: String,
    port: String,
    /// The bus's axes, calibrated for the drive, named as that body's.
    bindings: BodyBindings,
    /// Each axis's joint and port in the opened body, in order, which the axes take back.
    names: Vec<(String, String)>,
    /// The registry's servo approach limit for the bus's port in the opened body.
    approach: Option<ApproachLimit>,
}

impl ConfiguredBus {
    /// `axes`, configured as `body`'s, named again as the opened body's.
    ///
    /// # Errors
    ///
    /// Refuses axes that are not one for each of the bus's joints.
    fn renamed<'a>(
        &self,
        axes: impl ExactSizeIterator<Item = &'a mut BoundAxis>,
    ) -> Result<(), OpenError> {
        if axes.len() != self.names.len() {
            return Err(OpenError::from(BodyError::Twins {
                embodiment: self.bindings.embodiment.clone(),
                port: self.port.clone(),
            }));
        }
        for (axis, (joint, port)) in axes.zip(&self.names) {
            axis.joint.clone_from(joint);
            axis.port.clone_from(port);
        }
        Ok(())
    }
}

/// A body this crate composes, by the content id its bindings carry.
#[derive(Clone, Copy, Debug)]
enum Opener {
    /// The reBot B601-DM, by its registry bindings: its arm and its gripper, each a Damiao
    /// chain on its own port, which its opener (not the registry) places.
    B601(&'static str),
    /// Any other registered body, opened bus by bus from its rendered bindings.
    Buses(&'static str),
}

/// How a port's bridge is opened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Wire {
    Can,
    Serial {
        baud: u32,
    },
    /// No bridge at all ([`Part::OutOfService`]).
    None,
}

/// One bus of a body, its axes resolved for one robot instance, as its vendor's crate opens
/// or observes it.
#[derive(Clone)]
enum Part {
    Damiao(Vec<DamiaoAxis>),
    Feetech {
        attended: Option<std::sync::Arc<std::sync::atomic::AtomicBool>>,
        baud: u32,
        axes: Vec<BoundAxis>,
        setups: Vec<FeetechSetup>,
        calibrations: Vec<Option<MotorCalibration>>,
    },
    Dynamixel {
        baud: u32,
        axes: Vec<BoundAxis>,
        setups: Vec<DynamixelSetup>,
        calibrations: Vec<Option<MotorCalibration>>,
    },
    /// A bus whose every axis is out of service, by its actuators' bus ids: it drives none, so
    /// its bridge is not opened and nothing is sent to it. Its [`Mask`] places its axes.
    OutOfService(Vec<u16>),
}

impl Part {
    const fn wire(&self) -> Wire {
        match self {
            Self::OutOfService(_) => Wire::None,
            Self::Damiao(_) => Wire::Can,
            Self::Feetech { baud, .. } | Self::Dynamixel { baud, .. } => {
                Wire::Serial { baud: *baud }
            }
        }
    }

    /// The axes this bus drives, in order.
    fn axes(&self) -> Vec<&BoundAxis> {
        match self {
            Self::Damiao(motors) => motors.iter().map(|motor| &motor.axis).collect(),
            Self::Feetech { axes, .. } | Self::Dynamixel { axes, .. } => axes.iter().collect(),
            Self::OutOfService(_) => Vec::new(),
        }
    }

    /// The first axis whose rail is too far over its model's supported supply to enable.
    fn over_rail(&self, port: &str, rails: &Rails) -> Option<OpenError> {
        self.axes()
            .into_iter()
            .find_map(|axis| match rails.check(axis) {
                RailCheck::Refused(over) => Some(OpenError::OverRail {
                    port: port.to_owned(),
                    joint: axis.joint.clone(),
                    model: axis.binding.model.wire(),
                    rail_volts: over.rail_volts,
                    max_volts: over.max_volts,
                }),
                _ => None,
            })
    }

    /// The first servo with no calibration supplied, as the refusal naming it.
    fn uncalibrated(&self, port: &str) -> Option<OpenError> {
        let (axes, calibrations) = match self {
            Self::Damiao(_) | Self::OutOfService(_) => return None,
            Self::Feetech {
                axes, calibrations, ..
            }
            | Self::Dynamixel {
                axes, calibrations, ..
            } => (axes, calibrations),
        };
        axes.iter()
            .zip(calibrations)
            .find(|(_, calibration)| calibration.is_none())
            .map(|(axis, _)| OpenError::Uncalibrated {
                port: port.to_owned(),
                bus_id: axis.binding.bus_id,
            })
    }

    /// Open this bus's chain on `link`, each axis derated as `rails` put it; every serial
    /// servo's calibration was required first.
    fn open(self, port: &str, link: Link, rails: &Rails) -> Result<BusChain, OpenError> {
        if let Some(refused) = self.uncalibrated(port) {
            return Err(refused);
        }
        Ok(match (self, link) {
            (Self::Damiao(axes), Link::Can(link)) => {
                OnBus::boxed(DamiaoChain::open(link, axes)?, rails)
            }
            (
                Self::Feetech {
                    attended,
                    axes,
                    setups,
                    calibrations,
                    ..
                },
                Link::Serial(link),
            ) => {
                let servos = axes
                    .into_iter()
                    .zip(setups)
                    .zip(calibrations.into_iter().flatten())
                    .map(|((axis, setup), calibration)| FeetechServo {
                        axis,
                        norm_mode: setup.norm_mode,
                        calibration,
                        configuration: setup.configuration,
                    })
                    .collect();
                let chain = match attended {
                    Some(cancelled) => FeetechChain::open_attended(link, servos, cancelled)?,
                    None => FeetechChain::open(link, servos)?,
                };
                OnBus::boxed(chain, rails)
            }
            (
                Self::Dynamixel {
                    axes,
                    setups,
                    calibrations,
                    ..
                },
                Link::Serial(link),
            ) => {
                let servos = axes
                    .into_iter()
                    .zip(setups)
                    .zip(calibrations.into_iter().flatten())
                    .map(|((axis, setup), calibration)| DynamixelServo {
                        axis,
                        norm_mode: setup.norm_mode,
                        calibration,
                        operating_mode: setup.operating_mode,
                        approach: setup.approach,
                        goal_current: setup.goal_current,
                        multi_turn: setup.multi_turn,
                    })
                    .collect();
                OnBus::boxed(DynamixelChain::open(link, servos)?, rails)
            }
            (Self::OutOfService(ids), Link::None) => Box::new(Unopened { ids, held: None }),
            _ => return Err(OpenError::MissingPort(port.to_owned())),
        })
    }

    /// Observe this bus on `link`, a serial servo without a supplied calibration read with its
    /// registers' own.
    fn observe(self, port: &str, link: Link) -> Result<BusObserver, OpenError> {
        Ok(match (self, link) {
            (Self::Damiao(axes), Link::Can(link)) => Box::new(DamiaoObserver::open(link, axes)?),
            (
                Self::Feetech {
                    axes,
                    setups,
                    calibrations,
                    ..
                },
                Link::Serial(link),
            ) => Box::new(FeetechObserver::open(link, axes, &setups, &calibrations)?),
            (
                Self::Dynamixel {
                    axes,
                    setups,
                    calibrations,
                    ..
                },
                Link::Serial(link),
            ) => Box::new(DynamixelObserver::open(link, axes, &setups, &calibrations)?),
            (Self::OutOfService(ids), Link::None) => Box::new(Unopened { ids, held: None }),
            _ => return Err(OpenError::MissingPort(port.to_owned())),
        })
    }
}

/// A bus's out-of-service axes, resolved as its vendor's crate reads them: the only thing
/// this type does is observe them ([`ReadOnlyPart::observe`]), so no command path, which takes
/// a [`Part`], can be handed one.
#[derive(Clone)]
struct ReadOnlyPart(Part);

impl ReadOnlyPart {
    /// Its vendor's observer of these axes on `link`, which refuses every request but a read.
    /// `beside_chain`, a Damiao motor's observer also disables it, once now and whenever it
    /// answers enabled ([`DamiaoObserver::out_of_service`]): nothing commands it, so nothing
    /// may leave it holding torque. Observing a body writes nothing.
    fn observe(self, port: &str, link: Link, beside_chain: bool) -> Result<BusObserver, OpenError> {
        match (self.0, link) {
            (Part::Damiao(axes), Link::Can(link)) if beside_chain => {
                Ok(Box::new(DamiaoObserver::out_of_service(link, axes)?))
            }
            (bus, link) => bus.observe(port, link),
        }
    }
}

/// Where a bus's out-of-service axes sit in its whole vector, and how they are read.
#[derive(Clone)]
struct Mask {
    whole: Vec<BoundAxis>,
    out: Vec<usize>,
    /// The out-of-service axes, read and never commanded; `None` when there are none.
    read_only: Option<ReadOnlyPart>,
}

impl Mask {
    fn of(
        whole: Vec<BoundAxis>,
        out_of_service: &BTreeSet<String>,
        read_only: Option<ReadOnlyPart>,
    ) -> Self {
        let out = whole
            .iter()
            .enumerate()
            .filter(|(_, axis)| out_of_service.contains(&axis.joint))
            .map(|(index, _)| index)
            .collect();
        Self {
            whole,
            out,
            read_only,
        }
    }

    /// `link`, and a second handle on it for the read-only axes' observer when this bus has
    /// any: the chain and the observer take turns on one bridge.
    fn split(&self, link: Link) -> (Link, Option<Link>) {
        if self.read_only.is_none() {
            return (link, None);
        }
        match link {
            Link::Can(port) => {
                let shared = SharedCanPort::new(port);
                (
                    Link::Can(Box::new(shared.clone())),
                    Some(Link::Can(Box::new(shared))),
                )
            }
            Link::Serial(port) => {
                let shared = SharedSerialPort::new(port);
                (
                    Link::Serial(Box::new(shared.clone())),
                    Some(Link::Serial(Box::new(shared))),
                )
            }
            Link::None => (Link::None, None),
        }
    }

    /// The read-only axes' observer on `link`; `None` when there is none to read or it does
    /// not open (its link failed): its axes then read out of service, as they did unread, and
    /// the bus opens all the same.
    fn read_only_observer(
        &mut self,
        name: &str,
        link: Option<Link>,
        beside_chain: bool,
    ) -> Option<BusObserver> {
        let read_only = self.read_only.take()?;
        read_only.observe(name, link?, beside_chain).ok()
    }

    /// A bus that did not open, as its whole vector: every axis reads
    /// [`MissingReason::Unavailable`](sx_embodiment_drivers::MissingReason::Unavailable), is
    /// observed `NaN`, and is never commanded, as an out-of-service axis is. `held` is its
    /// bridge, kept open so no other process takes the bus; it is sent a disable now and at
    /// every stop, and its actuators are reported unreached.
    fn unopened(self, held: Option<Held>) -> Result<BusChain, OpenError> {
        let every: Vec<usize> = (0..self.whole.len()).collect();
        // An out-of-service actuator is disabled with the rest: nothing commands it, so
        // nothing may leave it holding torque.
        let mut unopened = Unopened {
            ids: self.whole.iter().map(|axis| axis.binding.bus_id).collect(),
            held,
        };
        unopened.disable();
        Ok(Box::new(
            Masked::new(unopened, self.whole, &every)
                .map_err(DamiaoChainError::from)?
                .answering(|axis| MotorFeedback::unavailable(axis.binding.bus_id))
                .missing_as(sx_embodiment_drivers::MissingReason::Unavailable),
        ))
    }

    /// `chain`, which drives the bus's axes in service, as the bus's whole vector, its
    /// out-of-service axes read through `read_only` ([`Mask::split`]'s second handle).
    fn chain(
        mut self,
        port: &str,
        chain: BusChain,
        read_only: Option<Link>,
    ) -> Result<BusChain, OpenError> {
        if self.out.is_empty() {
            return Ok(chain);
        }
        let observer = self.read_only_observer(port, read_only, true);
        // A jaw's disabled feedback can select an adjacent encoder turn at open.
        // Keep that resolved zero in the full vector when the torso is read-only.
        for jaw in chain.axes().iter().filter(|axis| axis.is_b601_jaw()) {
            if let Some(axis) = self.whole.iter_mut().find(|axis| axis.joint == jaw.joint) {
                axis.zero = jaw.zero;
            }
        }
        let masked = Masked::new(chain, self.whole, &self.out)
            .map_err(DamiaoChainError::from)?
            .answering(|axis| MotorFeedback::unavailable(axis.binding.bus_id));
        Ok(Box::new(match observer {
            Some(observer) => masked.reading(observer).map_err(DamiaoChainError::from)?,
            None => masked,
        }))
    }

    /// `observer`, which reads the bus's axes in service, as the bus's whole vector, its
    /// out-of-service axes read through `read_only`.
    fn observer(
        mut self,
        port: &str,
        observer: BusObserver,
        read_only: Option<Link>,
    ) -> Result<BusObserver, OpenError> {
        if self.out.is_empty() {
            return Ok(observer);
        }
        let read = self.read_only_observer(port, read_only, false);
        let masked =
            Masked::observing(observer, self.whole, &self.out).map_err(DamiaoChainError::from)?;
        Ok(Box::new(match read {
            Some(read) => masked.reading(read).map_err(DamiaoChainError::from)?,
            None => masked,
        }))
    }

    /// Open `part`'s chain on `link`, as the bus's whole vector, its out-of-service axes read
    /// on the same link.
    fn open(self, name: &str, bus: Part, link: Link, rails: &Rails) -> Result<BusChain, OpenError> {
        let (link, read_only) = self.split(link);
        let chain = bus.open(name, link, rails)?;
        self.chain(name, chain, read_only)
    }
}

/// The axes (and what is listed beside each) whose joint is in service, then those out of
/// service.
#[allow(clippy::type_complexity)] // two halves of one bus, each its axes and their setups
fn in_service<T>(
    items: impl IntoIterator<Item = (BoundAxis, T)>,
    out_of_service: &BTreeSet<String>,
) -> ((Vec<BoundAxis>, Vec<T>), (Vec<BoundAxis>, Vec<T>)) {
    let (out, kept): (Vec<_>, Vec<_>) = items
        .into_iter()
        .partition(|(axis, _)| out_of_service.contains(&axis.joint));
    (kept.into_iter().unzip(), out.into_iter().unzip())
}

/// The registry's bindings document and body a drive assigned `embodiment` opens as.
fn registered(embodiment: &str) -> Result<(&'static str, BodyBindings), OpenError> {
    for document in registry()? {
        let body = BodyBindings::parse(document)?;
        if body.is(embodiment) {
            return Ok((document.as_str(), body));
        }
    }
    Err(OpenError::Body(embodiment.to_owned()))
}

/// The registered body a drive assigned `embodiment` opens as: the body whose id it is, or one
/// of whose earlier ids (`supersedes`, which drive exactly as it) it is. `id` on the answer is
/// the body's current id, what the opened body is read as. A consumer bound to what one
/// revision describes reads that revision through the assigned id: the tool-point check
/// compares [`BodyBindings::tool_chain`] of the id the robot is assigned, so a robot still
/// assigned an earlier revision keeps its check only when that revision's chain to the tool
/// points is the one checked.
///
/// # Errors
///
/// [`OpenError::Body`] when no registered body is `embodiment`.
pub fn registered_body(embodiment: &str) -> Result<BodyBindings, OpenError> {
    registered(embodiment).map(|(_, body)| body)
}

/// A robot still assigned an earlier id of a body opens as that body, read as its current id;
/// an id no body is or supersedes resolves to nothing.
#[cfg(test)]
mod resolution {
    use super::*;

    #[test]
    fn an_earlier_id_resolves_to_the_body_it_opens_as() {
        let current =
            registered_body("51db79c80289f76c9f20f2043c114836dfcb80baca88e8f5094762c925a37402")
                .expect("the static upper body");
        assert_eq!(current.embodiment, "sentient-static-upper-body");
        assert!(!current.supersedes.is_empty(), "it supersedes earlier ids");
        for earlier in &current.supersedes {
            let resolved = registered_body(earlier).expect("an earlier id opens");
            assert_eq!(resolved.id, current.id, "{earlier}");
        }
        assert!(matches!(
            registered_body(&"0".repeat(64)),
            Err(OpenError::Body(_))
        ));
    }

    /// Every id the static upper body may be assigned names the chain to its checked tool
    /// points; they are one chain while no revision moved a tool point or a joint above one.
    #[test]
    fn every_id_of_a_checked_body_names_its_tool_chain() {
        let body =
            registered_body("51db79c80289f76c9f20f2043c114836dfcb80baca88e8f5094762c925a37402")
                .expect("the static upper body");
        let current = body.tool_chain(&body.id).expect("its chain");
        for earlier in &body.supersedes {
            assert_eq!(body.tool_chain(earlier), Some(current), "{earlier}");
        }
        assert_eq!(body.tool_chain(&"0".repeat(64)), None);
    }
}

impl Opener {
    /// The body `drive` names, from the registry's bindings (every driven body's): the one
    /// source a body opens from. The B601-DM's arm and gripper bridges are its own opener's,
    /// which the registry does not carry yet.
    fn of(drive: &InstanceDrive) -> Result<Self, OpenError> {
        let (document, body) = registered(&drive.embodiment)?;
        Ok(if body.embodiment == b601::EMBODIMENT {
            Self::B601(document)
        } else {
            Self::Buses(document)
        })
    }

    /// The bus on `port`, calibrated for `drive`, as the body whose configuration drives it.
    fn configured(self, drive: &InstanceDrive, port: &str) -> Result<ConfiguredBus, OpenError> {
        let Self::Buses(bindings) = self else {
            return Err(OpenError::Body(drive.embodiment.clone()));
        };
        let body = BodyBindings::parse(bindings)?.calibrated(drive)?;
        let approach = body.approach.get(port).copied();
        let names = body
            .axes
            .iter()
            .filter(|axis| axis.port == port)
            .map(|axis| (axis.joint.clone(), axis.port.clone()))
            .collect();
        let (by, by_port, bindings) = body.configured_by(port)?;
        Ok(ConfiguredBus {
            body: by,
            port: by_port,
            bindings,
            names,
            approach,
        })
    }

    /// Each port in the order its chain is composed, with the bus its bindings put on it and
    /// whether the registry marks it provisional.
    fn buses(self, drive: &InstanceDrive) -> Result<Vec<(String, ActuatorBus, bool)>, OpenError> {
        match self {
            // Seeed's controller puts the arm and the gripper behind their own bridge; one
            // bridge carrying both is commissioned as the same serial under both names.
            Self::B601(_) => Ok(["arm", "gripper"]
                .into_iter()
                .map(|port| (port.to_owned(), DAMIAO_CAN, false))
                .collect()),
            Self::Buses(bindings) => Ok(BodyBindings::parse(bindings)?
                .calibrated(drive)?
                .buses()?
                .into_iter()
                .map(|bus| (bus.port, bus.kind, bus.provisional))
                .collect()),
        }
    }

    /// Every joint of the body, with the port its bindings put it on.
    fn joints(self, drive: &InstanceDrive) -> Result<Vec<(String, String)>, OpenError> {
        let (Self::B601(bindings) | Self::Buses(bindings)) = self;
        Ok(BodyBindings::parse(bindings)?
            .calibrated(drive)?
            .axes
            .into_iter()
            .map(|axis| (axis.port, axis.joint))
            .collect())
    }

    /// The provisional ports `options` leaves closed, refusing an opt-in for a port that is
    /// not one of this body's provisional ports.
    fn closed(self, drive: &InstanceDrive, options: OpenOptions) -> Result<Vec<String>, OpenError> {
        let buses = self.buses(drive)?;
        if let Some(port) = options.allow_provisional.iter().find(|port| {
            !buses
                .iter()
                .any(|(name, _, provisional)| *provisional && name == *port)
        }) {
            return Err(OpenError::NotProvisional((*port).to_owned()));
        }
        Ok(buses
            .into_iter()
            .filter(|(port, _, provisional)| {
                *provisional && !options.allow_provisional.contains(&port.as_str())
            })
            .map(|(port, _, _)| port)
            .collect())
    }

    /// The Damiao motors on `port`, as `drive`'s robot drives them.
    fn damiao(self, drive: &InstanceDrive, port: &str) -> Result<Vec<DamiaoAxis>, OpenError> {
        Ok(match self {
            Self::B601(_) if port == "arm" => b601::b601_arm(drive)?,
            Self::B601(_) => vec![b601::b601_gripper(drive)?],
            Self::Buses(_) => {
                let bus = self.configured(drive, port)?;
                if bus.body == BIMANUAL_ARM_D405 {
                    return Ok(bimanual_arm_d405_axes(bus.bindings)?);
                }
                let mut motors = DamiaoBody::named(&bus.body)
                    .ok_or_else(|| unopened(port, DAMIAO_CAN))?
                    .axes_of(bus.bindings.clone())?;
                bus.renamed(motors.iter_mut().map(|motor| &mut motor.axis))?;
                motors
            }
        })
    }

    /// Resolve every open bus's axes for `drive` without a bridge, leaving out the joints out
    /// of service: a port left with none is [`Part::OutOfService`], `closed` or not, since it
    /// drives nothing and its axes are data like any other out of service. Refuses a drive
    /// whose joints are not the ones the vendors' data compose, a bus no vendor composes, and a
    /// joint out of service that the body does not have.
    fn parts(
        self,
        drive: &InstanceDrive,
        calibrations: &ServoCalibrations,
        closed: &[String],
        out_of_service: &BTreeSet<String>,
    ) -> Result<Vec<(String, Part, Mask)>, OpenError> {
        let joints = self.joints(drive)?;
        if let Some(unknown) = out_of_service
            .iter()
            .find(|out| !joints.iter().any(|(_, joint)| joint == *out))
        {
            return Err(OpenError::OutOfService(unknown.clone()));
        }
        let serves = |port: &str| {
            joints
                .iter()
                .any(|(on, joint)| on == port && !out_of_service.contains(joint))
        };
        let mut parts = Vec::new();
        for (port, kind, _) in self.buses(drive)? {
            if closed.contains(&port) && serves(&port) {
                continue;
            }
            let supplied = |axes: &[BoundAxis]| -> Vec<Option<MotorCalibration>> {
                axes.iter()
                    .map(|axis| calibrations.of(&port, axis.binding.bus_id))
                    .collect()
            };
            let whole: Vec<BoundAxis>;
            let read_only: Option<Part>;
            let part = if kind == DAMIAO_CAN {
                let all = self.damiao(drive, &port)?;
                whole = all.iter().map(|motor| motor.axis.clone()).collect();
                let (out, motors): (Vec<DamiaoAxis>, Vec<DamiaoAxis>) = all
                    .into_iter()
                    .partition(|motor| out_of_service.contains(&motor.axis.joint));
                read_only = (!out.is_empty()).then_some(Part::Damiao(out));
                (!motors.is_empty()).then_some(Part::Damiao(motors))
            } else if kind == FEETECH_SERIAL {
                let bus = self.configured(drive, &port)?;
                let body = FeetechBody::named(&bus.body, &bus.port)
                    .ok_or_else(|| unopened(&port, kind))?;
                let mut calibrated = body.axes(bus.bindings.clone())?;
                bus.renamed(calibrated.iter_mut())?;
                let setups = body.setups_with(bus.approach, &drive.embodiment, &port)?;
                whole = calibrated.clone();
                let ((axes, setups), (out, out_setups)) =
                    in_service(calibrated.into_iter().zip(setups), out_of_service);
                read_only = (!out.is_empty()).then(|| Part::Feetech {
                    attended: None,
                    baud: body.baud,
                    calibrations: supplied(&out),
                    axes: out,
                    setups: out_setups,
                });
                (!axes.is_empty()).then(|| Part::Feetech {
                    attended: None,
                    baud: body.baud,
                    calibrations: supplied(&axes),
                    axes,
                    setups,
                })
            } else if kind == DYNAMIXEL_SERIAL {
                let bus = self.configured(drive, &port)?;
                let body = DynamixelBody::named(&bus.body).ok_or_else(|| unopened(&port, kind))?;
                let mut calibrated = body.axes(bus.bindings.clone())?;
                bus.renamed(calibrated.iter_mut())?;
                whole = calibrated.clone();
                let ((axes, setups), (out, out_setups)) = in_service(
                    calibrated.into_iter().zip(body.servos.iter().copied()),
                    out_of_service,
                );
                read_only = (!out.is_empty()).then(|| Part::Dynamixel {
                    baud: body.baud,
                    calibrations: supplied(&out),
                    axes: out,
                    setups: out_setups,
                });
                (!axes.is_empty()).then(|| Part::Dynamixel {
                    baud: body.baud,
                    calibrations: supplied(&axes),
                    axes,
                    setups,
                })
            } else {
                return Err(unopened(&port, kind));
            };
            let (part, read_only) = if let Some(part) = part {
                (part, read_only.map(ReadOnlyPart))
            } else {
                let ids = whole.iter().map(|axis| axis.binding.bus_id).collect();
                (Part::OutOfService(ids), None)
            };
            parts.push((port, part, Mask::of(whole, out_of_service, read_only)));
        }
        if parts.is_empty() {
            return Err(OpenError::Provisional(closed.to_vec()));
        }
        Ok(parts)
    }
}

/// The refusal of a bus no vendor composes for this body.
fn unopened(port: &str, kind: ActuatorBus) -> OpenError {
    OpenError::Bus {
        port: port.to_owned(),
        bus: kind.wire(),
    }
}

/// The ports the opener for `drive`'s body declares, in the order it opens them.
///
/// # Errors
///
/// Returns [`OpenError::Body`] when no opener composes the drive's body, and why its bindings
/// cannot be split into buses.
pub fn ports(drive: &InstanceDrive) -> Result<Vec<String>, OpenError> {
    Ok(Opener::of(drive)?
        .buses(drive)?
        .into_iter()
        .map(|(port, _, _)| port)
        .collect())
}

/// Each port the opener for `drive`'s body declares, in the order it opens them, with the
/// kind of bus on it and whether the registry marks it provisional: what a station, or a
/// simulation of one, attaches to each port.
///
/// # Errors
///
/// What [`ports`] refuses.
pub fn port_buses(drive: &InstanceDrive) -> Result<Vec<(String, ActuatorBus, bool)>, OpenError> {
    Opener::of(drive)?.buses(drive)
}

/// The Damiao motors on `port` of `drive`'s body, each as the opener drives it: what a bridge
/// on that port, or a simulation of one, must answer for.
///
/// # Errors
///
/// What [`ports`] refuses, and a port no Damiao driver composes for this body.
pub fn damiao_motors(drive: &InstanceDrive, port: &str) -> Result<Vec<DamiaoAxis>, OpenError> {
    Opener::of(drive)?.damiao(drive, port)
}

/// How much of its planned velocity a body's Damiao motors are sent: each Damiao axis's coast
/// bound (`sx_damiao_can::chain::DamiaoAxis::coast`), how far a joint may settle past its last
/// command when the host stops commanding, which caps the planned velocity its MIT frame
/// carries. The speed ceilings and the tracking bound are the same at either, and a blocked
/// joint pushes at Brisk at most as hard as at Standard (the bound gives way to its error). A
/// host that stalls mid-move lets a DM4340 joint run on up to 82 mm at the tool at Brisk, about
/// 24 mm at Standard (`sx_damiao_can::chain::BRISK_COAST`). Serial servos move at their own
/// registers either way. A robot's setting,
/// never a tool's flag: the station reads it from the robot directory.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Motion {
    /// The coast bound `MAX_COAST`, 0.1 rad: the driver as it always was.
    #[default]
    Standard,
    /// The coast bound `BRISK_COAST`, 0.2 rad: the elbows and arm yaws carry their whole planned
    /// velocity up to their top speed, so they keep up on fast moves, while a blocked one pushes
    /// no harder than at Standard; a stalled host lets them run on up to about 0.15 rad (82 mm
    /// at the tool) before they hold (robot-bench `speed_limits.py`, `mit_dynamics` `brisk_*`).
    Brisk,
}

impl Motion {
    /// Each Damiao axis's coast bound at this motion, rad at the joint.
    #[must_use]
    pub const fn coast(self) -> f64 {
        match self {
            Self::Standard => sx_damiao_can::chain::MAX_COAST,
            Self::Brisk => sx_damiao_can::chain::BRISK_COAST,
        }
    }
}

/// How a body is opened beyond its drive, commissioning and calibrations.
#[derive(Clone, Copy, Debug, Default)]
pub struct OpenOptions<'a> {
    /// Provisional ports to open anyway, for a supervised bring-up only: a port whose
    /// bindings the registry has not verified on the robot (its ids, side, sign or zero).
    /// Every provisional port not named here is left closed, its axes outside the body unless
    /// every one of them is out of service ([`Commissioning::out_of_service`]).
    pub allow_provisional: &'a [&'a str],
    /// How close to its gains the body moves; Standard unless the robot says otherwise.
    pub motion: Motion,
}

/// The provisional ports opening `drive`'s body with `options` leaves closed, in state order.
///
/// # Errors
///
/// Returns [`OpenError::Body`] when no opener composes the drive's body, and
/// [`OpenError::NotProvisional`] for an opt-in naming a port that is not provisional.
pub fn closed_ports(drive: &InstanceDrive, options: OpenOptions) -> Result<Vec<String>, OpenError> {
    Opener::of(drive)?.closed(drive, options)
}

/// A chain of one bus, behind the one error and feedback type every bus shares.
pub type BusChain = Box<dyn ActuatorChain<Error = BusError, Feedback = MotorFeedback> + Send>;

/// One opened body: one chain per bus, in native state order. Every target is checked
/// before any bus is written, and a stop reaches every chain.
pub type Body = Chains<BusChain>;

/// What a body's command or stop refused or failed.
pub type BodyChainError = ChainsError<BusError>;

/// What resolving a body for `drive` on `commissioning` settled before any bridge is opened.
struct Plan {
    closed: Vec<String>,
    parts: Vec<(String, Part, Mask)>,
}

/// Refuse a mismatch between the drive and commissioning, then resolve every open bus.
fn plan(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    options: OpenOptions,
) -> Result<Plan, OpenError> {
    if commissioning.instance != drive.instance {
        return Err(OpenError::Instance {
            expected: drive.instance.clone(),
            found: commissioning.instance.clone(),
        });
    }
    let opener = Opener::of(drive)?;
    let declared = ports(drive)?;
    if let Some(selector) = commissioning.rails.volts().keys().find(|selector| {
        let port = selector
            .split_once('/')
            .map_or(selector.as_str(), |(port, _)| port);
        let is_model = sx_embodiment_drivers::ActuatorModel::parse(selector).is_some();
        *selector != "*" && !is_model && !declared.iter().any(|name| name == port)
    }) {
        return Err(OpenError::RailPort(selector.clone()));
    }
    let closed = opener.closed(drive, options)?;
    let mut parts = opener.parts(drive, calibrations, &closed, &commissioning.out_of_service)?;
    for (_, part, _) in &mut parts {
        if let Part::Damiao(motors) = part {
            for motor in motors {
                motor.coast = options.motion.coast();
            }
        }
    }
    Ok(Plan { closed, parts })
}

/// One port's part and mask, with its bridge or the bridge's absence.
type PortLink = (String, Part, Mask, Result<Link, OpenError>);

/// Resolve the assigned drive and commissioned bridge names without opening a device.
///
/// # Errors
/// Refuses an invalid motor assignment, port selection or bridge mapping.
pub fn validate_setup(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    options: OpenOptions,
) -> Result<(), OpenError> {
    plan(drive, commissioning, calibrations, options)?.bridge_assignments(commissioning)?;
    Ok(())
}

impl Plan {
    fn bridge_assignments(
        &self,
        commissioning: &Commissioning,
    ) -> Result<Vec<(String, Wire)>, OpenError> {
        let declared: Vec<(String, Wire)> = self
            .parts
            .iter()
            .map(|(port, part, _)| (port.clone(), part.wire()))
            .collect();
        bridge_assignments(&declared, &self.closed, commissioning)
    }

    /// Open each part's bridge, after `before` has had its say on the plan. A bridge that does
    /// not open refuses them all, asking for none after it; with `each`, a bridge that is not
    /// attached is that port's answer alone, and any other refusal still refuses them all.
    fn links(
        self,
        commissioning: &Commissioning,
        source: &mut dyn PortSource,
        each: bool,
    ) -> Result<Vec<PortLink>, OpenError> {
        let links = open_links(&self.bridge_assignments(commissioning)?, source, each)?;
        Ok(self
            .parts
            .into_iter()
            .zip(links)
            .map(|((port, part, mask), link)| (port, part, mask, link))
            .collect())
    }
}

/// Open `drive`'s body on the bridges `commissioning` names, through `source`, with no serial
/// servo calibrated: a body with serial servos is refused.
///
/// # Errors
///
/// What [`open_calibrated`] refuses.
pub fn open(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    source: &mut dyn PortSource,
) -> Result<Body, OpenError> {
    open_calibrated(drive, commissioning, &ServoCalibrations::new(), source)
}

/// Open `drive`'s body on the bridges `commissioning` names, through `source`, each serial
/// servo calibrated by `calibrations`.
///
/// # Errors
///
/// Refuses, before any bridge is opened, commissioning for another instance than the drive's,
/// a body no opener composes, a bus no vendor composes for it, a joint out of service the body
/// does not have, a serial servo with no calibration, a commissioned port the opener does not
/// declare, a declared port commissioning does not name, and a serial bus on a bridge another
/// port names; then a bridge that is not attached, and any chain its vendor crate refuses to
/// open.
pub fn open_calibrated(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    source: &mut dyn PortSource,
) -> Result<Body, OpenError> {
    open_with(
        drive,
        commissioning,
        calibrations,
        OpenOptions::default(),
        source,
    )
}

/// [`open_calibrated`], opening also the provisional ports `options` opts in to. Every other
/// provisional port is left closed: its bridge is not opened, it needs no calibration, and its
/// axes are not in the body, so the body's axes are its verified ones in native state order
/// (and those of a port wholly out of service, as data: [`Commissioning::out_of_service`]).
///
/// # Errors
///
/// What [`open_calibrated`] refuses; [`OpenError::NotProvisional`] for an opt-in naming a port
/// that is not provisional, and [`OpenError::Provisional`] when every port is left closed.
pub fn open_with(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    options: OpenOptions,
    source: &mut dyn PortSource,
) -> Result<Body, OpenError> {
    let plan = plan(drive, commissioning, calibrations, options)?;
    open_plan(plan, commissioning, source)
}

/// Open with the same left and right jaw turns observed at startup.
///
/// # Errors
/// In addition to [`open_with`] errors, refuses a missing jaw or a changed encoder turn.
pub fn open_with_b601_jaw_turn_guard(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    options: OpenOptions,
    source: &mut dyn PortSource,
    turns: [i8; 2],
) -> Result<Body, OpenError> {
    // DamiaoChain::open resolves and guards the turn from disabled feedback.
    // Compare against preflight without translating either jaw a second time.
    let body = open_with(drive, commissioning, calibrations, options, source)?;
    for (name, turn) in b601_jaw::JAW_NAMES.into_iter().zip(turns) {
        let (axis, joint) = body
            .axes()
            .iter()
            .zip(&drive.joints)
            .find(|(axis, joint)| axis.joint == name && joint.joint == name && axis.is_b601_jaw())
            .ok_or_else(|| OpenError::NotInPlace(format!("missing jaw {name}")))?;
        let expected =
            joint.zero - f64::from(turn) * std::f64::consts::TAU / axis.binding.reduction;
        if commissioning.out_of_service.contains(name)
            || !matches!(turn, -1 | 0)
            || (axis.zero - expected).abs() > f64::EPSILON
        {
            return Err(DamiaoChainError::JawEncoderTurn(axis.binding.bus_id).into());
        }
    }
    Ok(body)
}

fn open_plan(
    plan: Plan,
    commissioning: &Commissioning,
    source: &mut dyn PortSource,
) -> Result<Body, OpenError> {
    if let Some(refused) = plan.parts.iter().find_map(|(port, part, _)| {
        part.uncalibrated(port)
            .or_else(|| part.over_rail(port, &commissioning.rails))
    }) {
        return Err(refused);
    }
    let mut chains: Vec<BusChain> = Vec::with_capacity(plan.parts.len());
    for (port, part, mask, link) in plan.links(commissioning, source, false)? {
        chains.push(mask.open(&port, part, link?, &commissioning.rails)?);
    }
    Ok(Chains::new(chains))
}

/// A body opened with every bus that answers, and why each other bus did not open.
pub struct Opened {
    /// The whole body: a bus that did not open keeps its axes, each read
    /// [`MissingReason::Unavailable`](sx_embodiment_drivers::MissingReason::Unavailable) and
    /// never commanded ([`ActuatorChain::unavailable`] names them); its stop reports its
    /// actuators [`StopReport::unreached`].
    pub body: Body,
    /// Each bus that did not open, by port, with what refused it.
    pub unopened: Vec<(String, OpenError)>,
}

/// [`open_with`], keeping the robot when a bus is silent: a bridge that is not attached, a
/// serial bus whose servos do not answer the open or whose link cannot carry the exchange
/// ([`ChainFailure::Timeout`], [`ChainFailure::Unavailable`]), and a CAN bus on which nothing
/// acknowledges a frame and no motor answered anything ([`OpenError::is_nothing_answering`]:
/// its motors are powered off) leave that bus's axes in the body as unavailable data. A silent
/// serial bus's bridge is opened again and held, so no other process takes it, and it is sent
/// a disable at once and at every stop; a silent CAN bus's bridge is closed, since no powered
/// motor is on it. A body every bus of which is silent opens, every axis unavailable: its
/// cameras and sensors are still a robot's, and [`open_unopened`] opens its buses into it once
/// they answer ([`probe_unopened`]).
///
/// Refused as [`open_with`] refuses them, before any chain opens: every bridge that is
/// attached but does not open (another process holds it, it is not the bus it is named, the
/// host refuses it). Refused whenever met: any chain error that is not silence (an actuator
/// that answers wrongly or faulted, a configuration that does not match the body), and any
/// CAN chain error but nothing answering.
///
/// # Errors
///
/// What [`open_with`] refuses but silence.
pub fn open_available(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    options: OpenOptions,
    source: &mut dyn PortSource,
) -> Result<Opened, OpenError> {
    let plan = plan(drive, commissioning, calibrations, options)?;
    if let Some(refused) = plan.parts.iter().find_map(|(port, part, _)| {
        part.uncalibrated(port)
            .or_else(|| part.over_rail(port, &commissioning.rails))
    }) {
        return Err(refused);
    }
    // Every bridge is opened (or found absent) before any chain is: a refusal leaves every
    // bus untouched.
    let links = plan.links(commissioning, source, true)?;
    let mut chains: Vec<BusChain> = Vec::with_capacity(links.len());
    let mut unopened = Vec::new();
    for (port, part, mask, link) in links {
        match open_or_silent(&port, part, mask, link, commissioning, source)? {
            (chain, None) => chains.push(chain),
            (chain, Some(silence)) => {
                chains.push(chain);
                unopened.push((port, silence));
            }
        }
    }
    Ok(Opened {
        body: Chains::new(chains),
        unopened,
    })
}

/// One bus opened on `link`, as its whole vector, or, when it is silent, its axes as
/// unavailable data with why ([`open_available`]): an absent bridge, a silent serial bus (its
/// bridge opened again and held) or a CAN bus on which nothing answers.
///
/// # Errors
///
/// Any chain error that is not silence, and a held bridge that does not open again but for
/// being unplugged.
fn open_or_silent(
    port: &str,
    bus: Part,
    mask: Mask,
    link: Result<Link, OpenError>,
    commissioning: &Commissioning,
    source: &mut dyn PortSource,
) -> Result<(BusChain, Option<OpenError>), OpenError> {
    let link = match link {
        Ok(link) => link,
        Err(absent) => return Ok((mask.unopened(None)?, Some(absent))),
    };
    let wire = bus.wire();
    let held = bus.held_kind();
    let (link, read_only) = mask.split(link);
    match bus.open(port, link, &commissioning.rails) {
        Ok(chain) => Ok((mask.chain(port, chain, read_only)?, None)),
        Err(error) if error.is_chain_silence() => {
            // The bridge closes with its last handle, before it is opened again.
            drop(read_only);
            let held = match (wire, held) {
                // The chain dropped its bridge with it: open it again and keep it.
                (Wire::Serial { baud }, Some(kind)) => {
                    let serial = commissioning
                        .ports
                        .get(port)
                        .ok_or_else(|| OpenError::MissingPort(port.to_owned()))?;
                    match source.open_serial(serial, baud) {
                        Ok(link) => Some(Held::of(kind, link)),
                        Err(OpenError::NotAttached(_)) => None,
                        Err(refused) => return Err(refused),
                    }
                }
                // No powered motor is on a CAN bus nothing acknowledges: nothing to hold.
                (Wire::Can, None) if error.is_nothing_answering() => None,
                _ => return Err(error),
            };
            Ok((mask.unopened(held)?, Some(error)))
        }
        Err(error) => Err(error),
    }
}

/// What [`open_unopened`] came to, port by port, in the body's order.
#[derive(Debug, Default)]
pub struct Answered {
    /// The buses opened into the body: their axes are available from now on.
    pub opened: Vec<String>,
    /// The buses whose open was refused for anything but silence: each stays unopened and
    /// unheld, its axes unavailable and never commanded, as [`open_available`] would have
    /// refused the body for it.
    pub refused: Vec<(String, OpenError)>,
}

/// `body`, opened from `drive` with `setup`, with the buses of `ports` that did not open
/// ([`Opened::unopened`]) opened into it where they now answer: each is opened as at boot,
/// disabled, and takes its place in the body, its axes available from then on; every other
/// bus stays as it is, open. A held bridge is closed before its bus is opened again; one
/// still silent is held again and stays unavailable data, as [`open_available`] leaves it.
/// Call it only while nothing commands the body (a stop proven).
///
/// # Errors
///
/// Before any bus is touched: [`OpenError::NotInPlace`] when `body` is not `setup`'s body
/// (another number of buses), when a port is not one of its buses, or when a port's CAN bridge
/// also carries a bus not in `ports` (that bus is open, so this one is not silent); what
/// [`open_with`] refuses for `setup` before a bridge is opened; and a bridge that is attached
/// and does not open (another process holds it), every held bridge then unheld.
pub fn open_unopened(
    body: &mut Body,
    drive: &InstanceDrive,
    setup: Setup,
    ports: &[String],
    source: &mut dyn PortSource,
) -> Result<Answered, OpenError> {
    let reopening = unopened_parts(body.len(), drive, setup, ports)?;
    let mut answered = Answered::default();
    if reopening.is_empty() {
        return Ok(answered);
    }
    // Each held bridge is closed before it is opened again: one process owns a bus throughout.
    for (index, _, _, mask) in &reopening {
        drop(body.replace(*index, mask.clone().unopened(None)?));
    }
    let serials = bridge_serials(setup.commissioning, &reopening)?;
    let links = open_links(&serials, source, true)?;
    for ((index, port, part, mask), link) in reopening.into_iter().zip(links) {
        match open_or_silent(&port, part, mask, link, setup.commissioning, source) {
            Ok((chain, silence)) => {
                drop(body.replace(index, chain));
                if silence.is_none() {
                    answered.opened.push(port);
                }
            }
            // Its placeholder stays: unopened, unheld, never commanded.
            Err(refused) => answered.refused.push((port, refused)),
        }
    }
    Ok(answered)
}

/// Of `ports`, buses of `drive`'s body opened with `setup` that did not open, the CAN buses
/// that open cleanly now ([`Answered::opened`]): each is opened as at boot, which leaves its
/// motors disabled with their disabled answers in hand, and closed again at once. A bus still
/// silent is in neither list; one whose open is refused for anything else (a motor answering
/// wrongly, a link failing without the adapter judging the bus empty) is
/// [`Answered::refused`], for the caller to say, and is asked again next time. A serial bus is
/// not asked: its silent bridge is held by the body, and is opened again with the rest by
/// [`open_unopened`]. Moves nothing and touches no bus of the opened body.
///
/// # Errors
///
/// [`OpenError::NotInPlace`] for a port that is not one of the body's buses or whose CAN
/// bridge also carries a bus not in `ports`; what [`open_with`] refuses for `setup` before a
/// bridge is opened; and a bridge that is attached and does not open (another process holds
/// it).
pub fn probe_unopened(
    drive: &InstanceDrive,
    setup: Setup,
    ports: &[String],
    source: &mut dyn PortSource,
) -> Result<Answered, OpenError> {
    let buses = plan(
        drive,
        setup.commissioning,
        setup.calibrations,
        setup.options,
    )?
    .parts
    .len();
    let asked: Vec<_> = unopened_parts(buses, drive, setup, ports)?
        .into_iter()
        .filter(|(_, _, part, _)| part.wire() == Wire::Can)
        .collect();
    let serials = bridge_serials(setup.commissioning, &asked)?;
    let links = open_links(&serials, source, true)?;
    let mut probed = Answered::default();
    for ((_, port, part, _), link) in asked.into_iter().zip(links) {
        let Ok(link) = link else { continue };
        match part.open(&port, link, &setup.commissioning.rails) {
            // Opened disabled; dropping it closes its bridge.
            Ok(chain) => {
                drop(chain);
                probed.opened.push(port);
            }
            Err(error) if error.is_chain_silence() => {}
            Err(error) => probed.refused.push((port, error)),
        }
    }
    Ok(probed)
}

/// The buses of `ports`, by their index in a body of `buses` buses opened from `drive` with
/// `setup`, each with its part and mask, in the body's order.
fn unopened_parts(
    buses: usize,
    drive: &InstanceDrive,
    setup: Setup,
    ports: &[String],
) -> Result<Vec<(usize, String, Part, Mask)>, OpenError> {
    let plan = plan(
        drive,
        setup.commissioning,
        setup.calibrations,
        setup.options,
    )?;
    if let Some(refused) = plan.parts.iter().find_map(|(port, part, _)| {
        part.uncalibrated(port)
            .or_else(|| part.over_rail(port, &setup.commissioning.rails))
    }) {
        return Err(refused);
    }
    if buses != plan.parts.len() {
        return Err(OpenError::NotInPlace(format!(
            "the opened body has {buses} buses and this setup opens {}",
            plan.parts.len()
        )));
    }
    if let Some(port) = ports
        .iter()
        .find(|port| !plan.parts.iter().any(|(name, _, _)| name == *port))
    {
        return Err(OpenError::NotInPlace(format!(
            "{port} is not a bus of this body"
        )));
    }
    let bridge = |port: &str| setup.commissioning.ports.get(port);
    if let Some((port, _, _)) = plan.parts.iter().find(|(port, part, _)| {
        ports.contains(port)
            && part.wire() == Wire::Can
            && plan.parts.iter().any(|(other, beside, _)| {
                !ports.contains(other)
                    && beside.wire() != Wire::None
                    && bridge(other).is_some()
                    && bridge(other) == bridge(port)
            })
    }) {
        return Err(OpenError::NotInPlace(format!(
            "port {port}'s bridge also carries an open bus"
        )));
    }
    Ok(plan
        .parts
        .into_iter()
        .enumerate()
        .filter(|(_, (port, _, _))| ports.contains(port))
        .map(|(index, (port, part, mask))| (index, port, part, mask))
        .collect())
}

/// Each bus's bridge and wire, for [`open_links`].
fn bridge_serials(
    commissioning: &Commissioning,
    buses: &[(usize, String, Part, Mask)],
) -> Result<Vec<(String, Wire)>, OpenError> {
    buses
        .iter()
        .map(|(_, port, part, _)| bridge_of(commissioning, port, part.wire()))
        .collect()
}

/// The bridge commissioning names for `port`, with its wire. A port with no bridge to open
/// ([`Wire::None`]) needs none named.
fn bridge_of(
    commissioning: &Commissioning,
    port: &str,
    wire: Wire,
) -> Result<(String, Wire), OpenError> {
    match commissioning.ports.get(port) {
        _ if wire == Wire::None => Ok((String::new(), wire)),
        Some(serial) => Ok((serial.clone(), wire)),
        None => Err(OpenError::MissingPort(port.to_owned())),
    }
}

/// Which serial protocol a silent bus's held bridge speaks, for its disable.
#[derive(Clone, Copy)]
enum HeldKind {
    Feetech,
    Dynamixel,
}

/// A silent serial bus's bridge, held open, speaking its servos' protocol.
enum Held {
    Feetech(sx_feetech_serial::scservo_sdk::ProtocolPacketHandler<SerialLink>),
    Dynamixel(sx_dynamixel_serial::dynamixel_sdk::Protocol2PacketHandler<SerialLink>),
}

impl Held {
    fn of(kind: HeldKind, link: SerialLink) -> Self {
        match kind {
            // Protocol end 0: STS and SMS servos.
            HeldKind::Feetech => Self::Feetech(
                sx_feetech_serial::scservo_sdk::ProtocolPacketHandler::new(link, 0),
            ),
            HeldKind::Dynamixel => Self::Dynamixel(
                sx_dynamixel_serial::dynamixel_sdk::Protocol2PacketHandler::new(link),
            ),
        }
    }
}

impl Part {
    /// The protocol a silent bus of this part is held in; `None` for a CAN bus, which is
    /// never held silent, and for a bus with no bridge.
    const fn held_kind(&self) -> Option<HeldKind> {
        match self {
            Self::Damiao(_) | Self::OutOfService(_) => None,
            Self::Feetech { .. } => Some(HeldKind::Feetech),
            Self::Dynamixel { .. } => Some(HeldKind::Dynamixel),
        }
    }
}

/// A bus that is not open, silent or with every axis out of service: no actuator it drives, so
/// nothing to command or read. Its actuators' state is unknown: each stop sends them a disable
/// where the bridge is held (one broadcast SYNC WRITE of `Torque_Enable` 0, no answer awaited)
/// and reports them [`StopReport::unreached`]. Its [`Mask`] places the bus's axes around it.
struct Unopened {
    ids: Vec<u16>,
    held: Option<Held>,
}

impl Unopened {
    /// Best effort, no answer awaited: torque off every servo the bus binds.
    fn disable(&mut self) {
        let param: Vec<u8> = self
            .ids
            .iter()
            .filter_map(|id| u8::try_from(*id).ok())
            .flat_map(|id| [id, 0])
            .collect();
        match &mut self.held {
            Some(Held::Feetech(handler)) => {
                let _ = handler.sync_write_tx_only(
                    sx_feetech_serial::scservo_sdk::SMS_STS_TORQUE_ENABLE,
                    1,
                    &param,
                );
            }
            Some(Held::Dynamixel(handler)) => {
                let _ = handler.sync_write_tx_only(
                    sx_dynamixel_serial::chain::TORQUE_ENABLE,
                    1,
                    &param,
                );
            }
            None => {}
        }
    }
}

impl Observe for Unopened {
    fn axes(&self) -> &[BoundAxis] {
        &[]
    }

    fn read_positions(&mut self) -> Axes<AxisReading> {
        Axes::new()
    }
}

impl ActuatorChain for Unopened {
    type Error = BusError;
    type Feedback = MotorFeedback;

    fn axes(&self) -> &[BoundAxis] {
        &[]
    }

    fn commandable(&self) -> &[CommandRange] {
        &[]
    }

    fn command(&mut self, _joints: &[f64]) -> Result<Receipt<MotorFeedback>, BusError> {
        Ok(Receipt {
            evidence: sx_embodiment_drivers::Evidence::BusObservedComplete,
            observed: Axes::new(),
            feedback: Axes::new(),
        })
    }

    fn read_positions(&mut self) -> Axes<AxisReading> {
        Axes::new()
    }

    /// It enables nothing.
    fn heed_stop(&mut self, _stop: Arc<AtomicBool>) {}

    /// A disable sent where the bridge is held; nothing proves these actuators stopped.
    fn stop(&mut self) -> StopReport {
        self.disable();
        StopReport {
            unreached: self.ids.clone(),
            ..StopReport::default()
        }
    }

    /// One broadcast write, unanswered.
    fn stop_budget(&self) -> Duration {
        Duration::from_millis(10)
    }

    /// Empty, never `None`, so the rest of the body still reports where it rests.
    fn last_observed(&self) -> Option<Axes<f64>> {
        Some(Axes::new())
    }

    /// Empty, never `None`, so the rest of the body's readings still stand.
    fn command_readings(&self) -> Option<Axes<AxisReading>> {
        Some(Axes::new())
    }
}

/// One way of opening a body's drive: the commissioning that places it, its serial servos'
/// calibrations and the provisional ports it opts in to. Two of them are compared, bus by bus,
/// to change an opened body in place ([`changed_ports`], [`reopen_ports`]).
#[derive(Clone, Copy, Debug)]
pub struct Setup<'a> {
    pub commissioning: &'a Commissioning,
    pub calibrations: &'a ServoCalibrations,
    pub options: OpenOptions<'a>,
}

/// What one open bus is, beyond its port: the joints it drives in service, each serial
/// servo's calibration, where its out-of-service axes sit in its whole vector, and each Damiao
/// axis's coast bound (its bits; [`Motion`]).
type BusShape = (
    Vec<String>,
    Vec<Option<MotorCalibration>>,
    Vec<usize>,
    Vec<u64>,
);

impl Part {
    fn calibrations(&self) -> Vec<Option<MotorCalibration>> {
        match self {
            Self::Damiao(_) | Self::OutOfService(_) => Vec::new(),
            Self::Feetech { calibrations, .. } | Self::Dynamixel { calibrations, .. } => {
                calibrations.clone()
            }
        }
    }
}

fn shape(part: &Part, mask: &Mask) -> BusShape {
    (
        part.axes()
            .into_iter()
            .map(|axis| axis.joint.clone())
            .collect(),
        part.calibrations(),
        mask.out.clone(),
        match part {
            Part::Damiao(motors) => motors.iter().map(|motor| motor.coast.to_bits()).collect(),
            Part::Feetech { .. } | Part::Dynamixel { .. } | Part::OutOfService(_) => Vec::new(),
        },
    )
}

/// The ports of `drive`'s opened body whose bus opens differently with `after` than it did
/// with `before`, in the body's order: a servo's calibration changed, an axis taken out of or
/// put back into service, the body's [`Motion`] changed (its Damiao buses), or the rails
/// changed (which may derate any bus, so every port).
/// Ports that share a CAN bridge change together, since their bridge is opened once.
///
/// Everything [`open_with`] refuses before a bridge is opened is refused here for `after`, so
/// nothing is closed for a change that would not open. A change of which body this is is
/// [`OpenError::NotInPlace`]: another instance, another set of ports in the body (a
/// provisional port opted in), or a port moved to another bridge. A port whose last axis in
/// service is taken out, or whose first is put back, changes in place like any other.
///
/// # Errors
///
/// [`OpenError::NotInPlace`] for a change that is another body; what [`open_with`] refuses
/// for `after` before a bridge is opened.
pub fn changed_ports(
    drive: &InstanceDrive,
    before: Setup,
    after: Setup,
) -> Result<Vec<String>, OpenError> {
    let was = plan(
        drive,
        before.commissioning,
        before.calibrations,
        before.options,
    )?;
    let will = plan(
        drive,
        after.commissioning,
        after.calibrations,
        after.options,
    )?;
    if let Some(refused) = will.parts.iter().find_map(|(port, part, _)| {
        part.uncalibrated(port)
            .or_else(|| part.over_rail(port, &after.commissioning.rails))
    }) {
        return Err(refused);
    }
    if before.commissioning.instance != after.commissioning.instance {
        return Err(OpenError::NotInPlace(format!(
            "the robot instance changed from {} to {}",
            before.commissioning.instance, after.commissioning.instance
        )));
    }
    let ports = |plan: &Plan| -> Vec<String> {
        plan.parts.iter().map(|(port, _, _)| port.clone()).collect()
    };
    if ports(&was) != ports(&will) {
        return Err(OpenError::NotInPlace(format!(
            "the open ports change from {:?} to {:?}",
            ports(&was),
            ports(&will)
        )));
    }
    let bridge = |setup: &Setup, port: &str| setup.commissioning.ports.get(port).cloned();
    if let Some((port, _, _)) = will
        .parts
        .iter()
        .find(|(port, _, _)| bridge(&before, port) != bridge(&after, port))
    {
        return Err(OpenError::NotInPlace(format!(
            "port {port} moves to another bridge"
        )));
    }
    let rails = before.commissioning.rails != after.commissioning.rails;
    let mut changed: Vec<String> = was
        .parts
        .iter()
        .zip(&will.parts)
        .filter(|((_, a, a_mask), (_, b, b_mask))| rails || shape(a, a_mask) != shape(b, b_mask))
        .map(|((port, _, _), _)| port.clone())
        .collect();
    // A CAN bridge carrying several ports is one handle: reopen every port on it.
    for (port, _, _) in &will.parts {
        let shares = changed.iter().any(|other| {
            other != port
                && bridge(&after, other).is_some()
                && bridge(&after, other) == bridge(&after, port)
        });
        if shares && !changed.contains(port) {
            changed.push(port.clone());
        }
    }
    let order = ports(&will);
    changed.sort_by_key(|port| order.iter().position(|p| p == port));
    Ok(changed)
}

/// `body`, opened from `drive` with some earlier [`Setup`], with the buses of `ports`
/// ([`changed_ports`]) opened again with `after`; every other bus is kept as it is, open. Each
/// bus being replaced is dropped first, closing its bridge, and only then is its bridge opened
/// again, so one process owns a bus throughout. A stop should have proven every actuator
/// disabled before this is called; each reopened chain opens disabled, as at boot.
///
/// # Errors
///
/// What [`open_with`] refuses for `after`, and [`OpenError::NotInPlace`] when `body` is not
/// `after`'s body (another number of buses). A bridge that does not open again leaves the body
/// dropped: the caller opens it anew.
pub fn reopen_ports(
    body: Body,
    drive: &InstanceDrive,
    after: Setup,
    ports: &[String],
    source: &mut dyn PortSource,
) -> Result<Body, OpenError> {
    let plan = plan(
        drive,
        after.commissioning,
        after.calibrations,
        after.options,
    )?;
    if let Some(refused) = plan.parts.iter().find_map(|(port, part, _)| {
        part.uncalibrated(port)
            .or_else(|| part.over_rail(port, &after.commissioning.rails))
    }) {
        return Err(refused);
    }
    let mut chains: Vec<Option<BusChain>> = body.into_chains().into_iter().map(Some).collect();
    if chains.len() != plan.parts.len() {
        return Err(OpenError::NotInPlace(format!(
            "the opened body has {} buses and this setup opens {}",
            chains.len(),
            plan.parts.len()
        )));
    }
    let mut reopened = Vec::new();
    for (index, (port, part, mask)) in plan.parts.into_iter().enumerate() {
        if ports.contains(&port) {
            // Closing its bridge before it is opened again.
            chains[index] = None;
            reopened.push((index, port, part, mask));
        }
    }
    let serials: Vec<(String, Wire)> = reopened
        .iter()
        .map(|(_, port, part, _)| bridge_of(after.commissioning, port, part.wire()))
        .collect::<Result<_, _>>()?;
    let links = open_links(&serials, source, false)?;
    for ((index, port, part, mask), link) in reopened.into_iter().zip(links) {
        chains[index] = Some(mask.open(&port, part, link?, &after.commissioning.rails)?);
    }
    Ok(Chains::new(chains.into_iter().flatten().collect()))
}

/// `body`, opened from `drive` with `setup`, with `port`'s bus lent to another process on this
/// host (a calibration tool): its chain is dropped, closing its bridge, and its axes keep their
/// place in the vector as unavailable data, never commanded, reported unreached by every stop,
/// as a bus that did not open is. [`reopen_ports`] takes it back. Stop the body, proven, before
/// lending: nothing here sends the bus a frame.
///
/// # Errors
///
/// [`OpenError::NotInPlace`] when `port` is not one of `body`'s open buses, and what planning
/// `setup` refuses; `body` is given back untouched with either.
pub fn lend_port(
    body: &mut Body,
    drive: &InstanceDrive,
    setup: Setup,
    port: &str,
) -> Result<(), OpenError> {
    let (index, _, mask) = open_part(body, drive, setup, port)?;
    // Dropping the chain given back closes its bridge.
    drop(body.replace(index, mask.unopened(None)?));
    Ok(())
}

/// `body`, opened from `drive` with `setup`, with `port`'s CAN bus, every motor of which stopped
/// answering while the body ran (the motors' power was cut), closed into it as a bus that did
/// not open ([`open_available`]): its chain is dropped, closing its bridge (no powered motor is
/// on it), and its axes keep their place in the vector as unavailable data, never commanded,
/// reported unreached by every stop. [`probe_unopened`] asks it from then on, and
/// [`open_unopened`] opens it into the body again, disabled, once it answers. Only a bus the
/// probe asks is closed: a serial bus that went silent stays open and is read again as its
/// servos answer. Nothing here sends the bus a frame; the caller decides the silence.
///
/// # Errors
///
/// [`OpenError::NotInPlace`] when `port` is not one of `body`'s open buses or is not a CAN bus,
/// and what planning `setup` refuses; `body` is given back untouched with any.
pub fn close_silent(
    body: &mut Body,
    drive: &InstanceDrive,
    setup: Setup,
    port: &str,
) -> Result<(), OpenError> {
    let (index, bus, mask) = open_part(body, drive, setup, port)?;
    match bus.wire() {
        Wire::Can => {}
        Wire::Serial { .. } => {
            return Err(OpenError::NotInPlace(format!(
                "{port} is a serial bus: it stays open and is read again as its servos answer"
            )));
        }
        Wire::None => {
            return Err(OpenError::NotInPlace(format!(
                "every axis on {port} is out of service: it has no bridge open to close"
            )));
        }
    }
    drop(body.replace(index, mask.unopened(None)?));
    Ok(())
}

/// The index, part and mask of `port`'s bus in `body`, opened from `drive` with `setup`.
fn open_part(
    body: &Body,
    drive: &InstanceDrive,
    setup: Setup,
    port: &str,
) -> Result<(usize, Part, Mask), OpenError> {
    let plan = plan(
        drive,
        setup.commissioning,
        setup.calibrations,
        setup.options,
    )?;
    if body.len() != plan.parts.len() {
        return Err(OpenError::NotInPlace(format!(
            "the opened body has {} buses and this setup opens {}",
            body.len(),
            plan.parts.len()
        )));
    }
    plan.parts
        .into_iter()
        .enumerate()
        .find(|(_, (name, _, _))| name == port)
        .map(|(index, (_, part, mask))| (index, part, mask))
        .ok_or_else(|| OpenError::NotInPlace(format!("{port} is not an open bus of this body")))
}

/// One bus read only, behind the one observing surface every bus shares.
pub type BusObserver = Box<dyn Observe + Send>;

/// A body read and never commanded, from the same inputs as [`open_with`]: its axes are the
/// ones [`open_with`] opens, in the same order, and each reading is in joint coordinates
/// through the same drive map and unit calibration. It does not implement
/// [`ActuatorChain`], and each vendor's observer speaks through a port that refuses any
/// request but a read, so it cannot enable, configure or move an actuator.
pub struct Observer {
    buses: Vec<BusObserver>,
    axes: Vec<BoundAxis>,
}

impl Observer {
    /// Each bus's observer, in native state order, so each can be read on its own thread: the
    /// buses are separate links, and none waits on another.
    #[must_use]
    pub fn into_buses(self) -> Vec<BusObserver> {
        self.buses
    }
}

impl Observe for Observer {
    fn axes(&self) -> &[BoundAxis] {
        &self.axes
    }

    /// Every bus's readings, in native state order; a bus's missing axes stand in their place.
    fn read_positions(&mut self) -> sx_embodiment_drivers::Axes<AxisReading> {
        self.buses
            .iter_mut()
            .flat_map(Observe::read_positions)
            .collect()
    }
}

/// Observe `drive`'s body on the bridges `commissioning` names, through `source`, reading and
/// never writing: Damiao motors by register reads and status refreshes only, Feetech and
/// Dynamixel servos by `PING` and `READ` only. The ports, layout and joint coordinates are
/// [`open_with`]'s for the same inputs. A serial servo with no calibration in `calibrations`
/// is read with the calibration its own registers hold, where [`open_with`] would refuse it.
/// Observing a provisional port `options` opts in to writes nothing, so it needs no
/// supervision.
///
/// # Errors
///
/// What [`open_with`] refuses before a bridge, but a missing calibration; a bridge that is not
/// attached; a servo answering as another model or holding another calibration than the one
/// supplied. A motor or servo that does not answer is not refused: it reads missing.
pub fn observe(
    drive: &InstanceDrive,
    commissioning: &Commissioning,
    calibrations: &ServoCalibrations,
    options: OpenOptions,
    source: &mut dyn PortSource,
) -> Result<Observer, OpenError> {
    let plan = plan(drive, commissioning, calibrations, options)?;
    let mut buses: Vec<BusObserver> = Vec::with_capacity(plan.parts.len());
    for (port, part, mask, link) in plan.links(commissioning, source, false)? {
        let (link, read_only) = mask.split(link?);
        let observer = part.observe(&port, link)?;
        buses.push(mask.observer(&port, observer, read_only)?);
    }
    let axes = buses
        .iter()
        .flat_map(|bus| bus.axes().iter().cloned())
        .collect();
    Ok(Observer { buses, axes })
}

/// One opened bridge, or none for a bus that needs none ([`Wire::None`]).
enum Link {
    Can(Port),
    Serial(SerialLink),
    None,
}

/// Resolve every declared port before opening any bridge.
fn bridge_assignments(
    declared: &[(String, Wire)],
    closed: &[String],
    commissioning: &Commissioning,
) -> Result<Vec<(String, Wire)>, OpenError> {
    if let Some(extra) = commissioning
        .ports
        .keys()
        .find(|name| !declared.iter().any(|(port, _)| port == *name) && !closed.contains(name))
    {
        return Err(OpenError::UndeclaredPort(extra.clone()));
    }
    let serials: Vec<(String, Wire)> = declared
        .iter()
        .map(|(name, wire)| bridge_of(commissioning, name, *wire))
        .collect::<Result<_, _>>()?;
    let shared = |serial: &str| serials.iter().filter(|(s, _)| s == serial).count() > 1;
    if let Some((serial, _)) = serials
        .iter()
        .find(|(serial, wire)| matches!(wire, Wire::Serial { .. }) && shared(serial))
    {
        return Err(OpenError::SharedBridge(serial.clone()));
    }
    Ok(serials)
}

/// Open each bridge, in order; a CAN bridge named more than once is opened once and shared.
/// The first bridge that does not open refuses them all, asking for none after it; with
/// `each`, a bridge that is not attached is that port's answer alone (every port on a shared
/// bridge), and any other refusal still refuses them all.
fn open_links(
    serials: &[(String, Wire)],
    source: &mut dyn PortSource,
    each: bool,
) -> Result<Vec<Result<Link, OpenError>>, OpenError> {
    let shared = |serial: &str| serials.iter().filter(|(s, _)| s == serial).count() > 1;
    let mut can_bridges: BTreeMap<&str, Option<SharedCanPort<Port>>> = BTreeMap::new();
    let mut links = Vec::with_capacity(serials.len());
    for (serial, wire) in serials {
        let serial = serial.as_str();
        let link = match wire {
            Wire::None => Ok(Link::None),
            Wire::Serial { baud } => source.open_serial(serial, *baud).map(Link::Serial),
            Wire::Can if shared(serial) => match can_bridges.get(serial) {
                Some(Some(port)) => Ok(Link::Can(Box::new(port.clone()))),
                Some(None) => Err(OpenError::NotAttached(serial.to_owned())),
                None => match source.open(serial) {
                    Ok(port) => {
                        let port = SharedCanPort::new(port);
                        can_bridges.insert(serial, Some(port.clone()));
                        Ok(Link::Can(Box::new(port)))
                    }
                    Err(error) => {
                        if matches!(error, OpenError::NotAttached(_)) {
                            can_bridges.insert(serial, None);
                        }
                        Err(error)
                    }
                },
            },
            Wire::Can => source.open(serial).map(Link::Can),
        };
        match link {
            Err(error) if !each || !matches!(error, OpenError::NotAttached(_)) => {
                return Err(error);
            }
            link => links.push(link),
        }
    }
    Ok(links)
}

/// A body that could not be opened.
#[derive(Debug, Error)]
pub enum OpenError {
    #[error("the commissioning document does not parse: {0}")]
    Document(String),
    #[error("commissioning of robot instance {found} cannot open instance {expected}")]
    Instance { expected: String, found: String },
    #[error("no opener composes body {0}")]
    Body(String),
    #[error("no driver here composes the {bus} bus on port {port} for this body")]
    Bus { port: String, bus: &'static str },
    #[error("the servo at bus_id {bus_id} on port {port} has no calibration supplied")]
    Uncalibrated { port: String, bus_id: u16 },
    #[error("port {0} is not one of this body's provisional ports, so there is nothing to opt in")]
    NotProvisional(String),
    #[error("every port of this body is provisional and left closed: {0:?}")]
    Provisional(Vec<String>),
    #[error("commissioning puts joint {0} out of service, which this body does not have")]
    OutOfService(String),
    #[error(
        "joint {joint} ({model}) on port {port} is on a {rail_volts} V rail, more than {} times its {max_volts} V supported maximum; it is not enabled (put it out of service to open the rest)",
        sx_embodiment_drivers::REFUSE_ABOVE
    )]
    OverRail {
        port: String,
        joint: String,
        model: &'static str,
        rail_volts: f64,
        max_volts: f64,
    },
    #[error("commissioning records rail {0}, which names no port of this body")]
    RailPort(String),
    #[error("commissioning names port {0}, which this body's opener does not declare")]
    UndeclaredPort(String),
    #[error("this body's opener needs port {0}, which commissioning does not name")]
    MissingPort(String),
    #[error("bridge {0} carries a serial bus and is commissioned under more than one port")]
    SharedBridge(String),
    /// A change that is another body, so it is opened anew rather than bus by bus.
    #[error("the body cannot change in place: {0}")]
    NotInPlace(String),
    #[error("no bridge with USB serial {0} is attached")]
    NotAttached(String),
    #[error("more than one bridge carries identity {identity}: {}", bridges.join(", "))]
    Ambiguous {
        identity: String,
        bridges: Vec<String>,
    },
    #[error("the bridge with USB serial {serial} cannot be opened: {reason}")]
    Port { serial: String, reason: String },
    /// Another process already has the bridge open, and the operating system refused a second
    /// opener. One process owns a bus: stop the holder first.
    #[error(
        "bus {serial} ({device}) is in use, {holder}; one process owns a bus, so stop that process first"
    )]
    Busy {
        serial: String,
        device: String,
        holder: sx_embodiment_drivers::Holder,
    },
    #[error(transparent)]
    Bindings(#[from] BodyError),
    #[error(transparent)]
    Chain(#[from] BusError),
}

impl OpenError {
    /// Whether a chain's open failed because its actuators did not answer, or its link could
    /// not carry the exchange: silence, not a wrong answer or a wrong configuration.
    #[must_use]
    pub fn is_chain_silence(&self) -> bool {
        matches!(self, Self::Chain(error)
            if matches!(error.failure(), ChainFailure::Timeout | ChainFailure::Unavailable))
    }

    /// Whether a CAN chain's open found nothing on its bus acknowledging a frame and no motor
    /// answering anything: no powered motor is on the bus.
    #[must_use]
    pub const fn is_nothing_answering(&self) -> bool {
        matches!(
            self,
            Self::Chain(BusError::Damiao(DamiaoChainError::NothingAnswering { .. }))
        )
    }
}

impl From<DamiaoChainError> for OpenError {
    fn from(error: DamiaoChainError) -> Self {
        Self::Chain(error.into())
    }
}

impl From<FeetechChainError> for OpenError {
    fn from(error: FeetechChainError) -> Self {
        Self::Chain(error.into())
    }
}

impl From<DynamixelChainError> for OpenError {
    fn from(error: DynamixelChainError) -> Self {
        Self::Chain(error.into())
    }
}

/// What one bus's chain refused or failed, by its vendor's crate.
#[derive(Debug, Error)]
pub enum BusError {
    #[error(transparent)]
    Piper(#[from] sx_piper_can::PiperChainError),
    #[error(transparent)]
    Damiao(#[from] DamiaoChainError),
    #[error(transparent)]
    Feetech(#[from] FeetechChainError),
    #[error(transparent)]
    Dynamixel(#[from] DynamixelChainError),
}

impl ChainError for BusError {
    fn failure(&self) -> ChainFailure {
        match self {
            Self::Piper(error) => error.failure(),
            Self::Damiao(error) => error.failure(),
            Self::Feetech(error) => error.failure(),
            Self::Dynamixel(error) => error.failure(),
        }
    }

    fn motor_faults(&self) -> Vec<(u16, u8)> {
        match self {
            Self::Piper(error) => error.motor_faults(),
            Self::Damiao(error) => error.motor_faults(),
            Self::Feetech(error) => error.motor_faults(),
            Self::Dynamixel(error) => error.motor_faults(),
        }
    }
}

/// A feedback type a bus's chain answers in, as the body's one feedback type: a Damiao motor's
/// own answer, or, from a bus whose command has no answer, one `Unavailable` answer per axis, so
/// a body mixing buses keeps one answer per axis (`Chains` drops a body's feedback when any bus
/// is short of its width) and a Damiao motor's temperatures still reach the station.
trait Answer: Copy + Default {
    fn into_feedback(answers: Axes<Self>, axes: &[BoundAxis]) -> Axes<MotorFeedback>;
}

impl Answer for MotorFeedback {
    fn into_feedback(answers: Axes<Self>, _axes: &[BoundAxis]) -> Axes<MotorFeedback> {
        answers
    }
}

impl Answer for () {
    fn into_feedback(_answers: Axes<Self>, axes: &[BoundAxis]) -> Axes<MotorFeedback> {
        axes.iter()
            .map(|axis| MotorFeedback::unavailable(axis.binding.bus_id))
            .collect()
    }
}

/// A serial servo's hold read in the body's one answer type: an answered servo as enabled when
/// its last stop left it held (else disabled), its velocity, its drive share and its one
/// temperature for both of a motor's. Its torque and position stay `NaN` (the axis reading
/// carries the position), so the body's answer reports no motion for it: a drive share is not
/// a torque, and nothing weighs or releases a held servo on it ([`ServoAnswer`]). A servo that
/// did not answer, or a command (whose SYNC WRITE has no answer, so its feedback is empty), is
/// `Unavailable`, reporting nothing.
impl Answer for ServoAnswer {
    fn into_feedback(answers: Axes<Self>, axes: &[BoundAxis]) -> Axes<MotorFeedback> {
        if answers.len() != axes.len() {
            return <() as Answer>::into_feedback(Axes::new(), axes);
        }
        answers
            .iter()
            .map(|answer| match answer.reading {
                None => MotorFeedback::unavailable(answer.bus_id),
                // The body's answer carries f32, as a Damiao frame measures it.
                #[allow(clippy::cast_possible_truncation)]
                Some(reading) => MotorFeedback {
                    bus_id: answer.bus_id,
                    state: if answer.held {
                        MotorState::Enabled
                    } else {
                        MotorState::Disabled
                    },
                    position: f32::NAN,
                    velocity: reading.velocity as f32,
                    torque: f32::NAN,
                    mos_celsius: reading.celsius,
                    rotor_celsius: reading.celsius,
                    drive_share: Some(reading.drive_share as f32),
                },
            })
            .collect()
    }
}

#[cfg(test)]
mod servo_answers {
    use super::*;
    use sx_embodiment_drivers::{Reports, ServoReading};

    fn axes() -> Vec<BoundAxis> {
        BodyBindings::parse(sx_feetech_serial::static_upper_body::BINDINGS)
            .expect("bindings")
            .axes
            .into_iter()
            .take(2)
            .collect()
    }

    #[test]
    fn a_servos_hold_read_reaches_the_body_as_its_drive_share_and_a_silent_one_as_unavailable() {
        let answers: Axes<ServoAnswer> = [
            ServoAnswer {
                bus_id: 1,
                held: true,
                reading: Some(ServoReading {
                    velocity: -0.5,
                    drive_share: -0.25,
                    celsius: 41,
                }),
            },
            ServoAnswer {
                bus_id: 2,
                held: true,
                reading: None,
            },
        ]
        .into_iter()
        .collect();
        let released: Axes<ServoAnswer> = answers
            .iter()
            .map(|answer| ServoAnswer {
                held: false,
                ..*answer
            })
            .collect();
        let released = <ServoAnswer as Answer>::into_feedback(released, &axes());
        assert_eq!(released[0].state, MotorState::Disabled, "a released servo");
        assert_eq!(released[1].state, MotorState::Unavailable, "a silent one");
        let body = <ServoAnswer as Answer>::into_feedback(answers, &axes());
        assert_eq!(body[0].drive_share(), Some(-0.25));
        assert_eq!(body[0].state, MotorState::Enabled);
        assert_eq!(
            body[0].temperature().map(|(id, t)| (id, t.hottest())),
            Some((1, 41))
        );
        assert_eq!(
            (
                body[1].motion(),
                body[1].temperature(),
                body[1].drive_share()
            ),
            (None, None, None)
        );
        assert_eq!(body[1].bus_id, 2);
        // A command's empty feedback is one unavailable answer per axis.
        let command = <ServoAnswer as Answer>::into_feedback(Axes::new(), &axes());
        assert_eq!(command.len(), 2);
        assert!(command.iter().all(|answer| answer.motion().is_none()));
    }

    /// A held servo is weighed and released on its answer's torque (`Reports::motion`), and a
    /// servo's answer has none: a full-scale drive (one saturated reading) cannot read as peak
    /// torque, and a low one (gravity less gear friction) cannot read as resting, so the joint
    /// stays held and unweighed until a bench measurement maps its drive to torque.
    #[test]
    fn no_servo_drive_share_reaches_the_torque_a_hold_is_weighed_or_released_on() {
        for share in [-1.0, -0.5, 0.0, 0.015_625, 1.0] {
            let answers: Axes<ServoAnswer> = axes()
                .iter()
                .map(|axis| ServoAnswer {
                    bus_id: axis.binding.bus_id,
                    held: true,
                    reading: Some(ServoReading {
                        velocity: 0.0,
                        drive_share: share,
                        celsius: 60,
                    }),
                })
                .collect();
            assert!(answers.iter().all(|answer| answer.motion().is_none()));
            let body = <ServoAnswer as Answer>::into_feedback(answers, &axes());
            for (answer, axis) in body.iter().zip(axes()) {
                assert_eq!(answer.motion(), None, "share {share}");
                assert_eq!(answer.drive_share(), Some(share));
                let (_, celsius) = answer.temperature().expect("temperature");
                assert_eq!(
                    sx_embodiment_drivers::heat(
                        &axis.binding.model.rating(),
                        f64::from(celsius.hottest())
                    ),
                    sx_embodiment_drivers::Heat::Within,
                    "no thermal limit is recorded for a serial servo, so heat releases nothing"
                );
            }
        }
    }
}

/// One vendor's chain behind the body's shared error and feedback types, with the axes its
/// rails derate.
struct OnBus<C>(C, Vec<AxisDerate>);

impl<C> OnBus<C>
where
    C: ActuatorChain + Send + 'static,
    C::Error: Into<BusError>,
    C::Feedback: Answer,
{
    /// `chain` as a bus of the body, its axes derated as `rails` put them.
    fn boxed(chain: C, rails: &Rails) -> BusChain {
        let derated = derates(chain.axes(), rails);
        Box::new(Self(chain, derated))
    }
}

impl<C> ActuatorChain for OnBus<C>
where
    C: ActuatorChain,
    C::Error: Into<BusError>,
    C::Feedback: Answer,
{
    type Error = BusError;
    type Feedback = MotorFeedback;

    fn axes(&self) -> &[BoundAxis] {
        self.0.axes()
    }

    fn commandable(&self) -> &[CommandRange] {
        self.0.commandable()
    }

    fn command(&mut self, joints: &[f64]) -> Result<Receipt<MotorFeedback>, BusError> {
        let receipt = self.0.command(joints).map_err(Into::into)?;
        Ok(Receipt {
            evidence: receipt.evidence,
            observed: receipt.observed,
            feedback: Answer::into_feedback(receipt.feedback, self.0.axes()),
        })
    }

    fn command_with(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
    ) -> Result<Receipt<MotorFeedback>, BusError> {
        let receipt = self
            .0
            .command_with(joints, feedforward)
            .map_err(Into::into)?;
        Ok(Receipt {
            evidence: receipt.evidence,
            observed: receipt.observed,
            feedback: Answer::into_feedback(receipt.feedback, self.0.axes()),
        })
    }

    fn validate_compliant(
        &self,
        joints: &[f64],
        feedforward: &[Feedforward],
        compliant: &[Option<CompliantCommand>],
    ) -> Result<(), CompliantError<BusError>> {
        self.0
            .validate_compliant(joints, feedforward, compliant)
            .map_err(|error| error.map_driver(Into::into))
    }

    fn command_compliant(
        &mut self,
        joints: &[f64],
        feedforward: &[Feedforward],
        compliant: &[Option<CompliantCommand>],
    ) -> Result<Receipt<MotorFeedback>, CompliantError<BusError>> {
        let receipt = self
            .0
            .command_compliant(joints, feedforward, compliant)
            .map_err(|error| error.map_driver(Into::into))?;
        Ok(Receipt {
            evidence: receipt.evidence,
            observed: receipt.observed,
            feedback: Answer::into_feedback(receipt.feedback, self.0.axes()),
        })
    }

    fn set_feedforward_limits(&mut self, limits: &[FeedforwardLimit]) -> Result<(), BusError> {
        self.0.set_feedforward_limits(limits).map_err(Into::into)
    }

    fn heed_stop(&mut self, stop: Arc<AtomicBool>) {
        self.0.heed_stop(stop);
    }

    fn stop(&mut self) -> StopReport {
        self.0.stop()
    }

    fn stop_holding(&mut self, rests: &[sx_embodiment_drivers::Rest]) -> StopReport {
        self.0.stop_holding(rests)
    }

    fn keep_holding(&mut self) -> Result<Receipt<MotorFeedback>, BusError> {
        let receipt = self.0.keep_holding().map_err(Into::into)?;
        Ok(Receipt {
            evidence: receipt.evidence,
            observed: receipt.observed,
            feedback: Answer::into_feedback(receipt.feedback, self.0.axes()),
        })
    }

    fn stop_budget(&self) -> Duration {
        self.0.stop_budget()
    }

    fn read_positions(&mut self) -> sx_embodiment_drivers::Axes<AxisReading> {
        self.0.read_positions()
    }

    fn last_observed(&self) -> Option<sx_embodiment_drivers::Axes<f64>> {
        self.0.last_observed()
    }

    fn command_readings(&self) -> Option<sx_embodiment_drivers::Axes<AxisReading>> {
        self.0.command_readings()
    }

    fn derated(&self) -> Vec<AxisDerate> {
        self.1.clone()
    }

    fn tracking_ceilings(&self) -> Vec<(usize, sx_embodiment_drivers::TrackingCeiling)> {
        self.0.tracking_ceilings()
    }

    fn clear_faults(&mut self) {
        self.0.clear_faults();
    }

    fn bus_timing(&self) -> Vec<sx_embodiment_drivers::BusTiming> {
        self.0.bus_timing()
    }

    fn retried(&self) -> u64 {
        self.0.retried()
    }
}

/// What the host must provide to open a USB serial bridge (a Feetech or Dynamixel servo adapter,
/// a Damiao USB2CAN) as it was measured (`sx_embodiment_drivers::host_needs`): its tty for the
/// station's group, USB autosuspend off, and `SCHED_FIFO` for the control loop driving it.
#[must_use]
pub fn serial_bridge_host_needs(
    vendor_id: u16,
    product_id: u16,
    serial: Option<&str>,
) -> Vec<sx_embodiment_drivers::HostNeed> {
    use sx_embodiment_drivers::HostNeed;
    vec![
        HostNeed::SerialTty {
            vendor_id,
            product_id,
            serial: serial.map(str::to_owned),
        },
        HostNeed::UsbAutosuspendOff {
            vendor_id,
            product_id,
        },
        HostNeed::RealtimePriority {
            priority: u8::try_from(sx_realtime::CONTROL_LOOP_PRIORITY).unwrap_or(u8::MAX),
        },
    ]
}

#[cfg(test)]
mod registry_is_the_one_source {
    //! The vendor crates' per-body constants are not a way to open a body; they are the golden
    //! the registry path must equal: the same bindings, and for every bus the same axes, servo
    //! setups and motor configuration as the constant's own path gives.

    use super::*;

    fn nominal(bindings: &str) -> InstanceDrive {
        let body = BodyBindings::parse(bindings).expect("bindings");
        let document = serde_json::json!({
            "schema": "sx.instance-drive/v1",
            "embodiment": body.id,
            "instance": "unit",
            "joints": body.axes.iter().enumerate().map(|(index, axis)| serde_json::json!({
                // Distinct zeros and directions, so an axis that lands on another joint shows.
                "joint": axis.joint, "zero": 0.001 * f64::from(u32::try_from(index).unwrap()),
                "direction": if index % 2 == 0 { 1 } else { -1 }, "calibration": null,
            })).collect::<Vec<_>>(),
        });
        InstanceDrive::parse(&document.to_string(), "unit").expect("drive")
    }

    fn registered(name: &str) -> serde_json::Value {
        serde_json::from_str::<Vec<serde_json::Value>>(REGISTRY)
            .expect("registry")
            .into_iter()
            .find(|document| document["embodiment"] == name)
            .unwrap_or_else(|| panic!("{name} is in the registry"))
    }

    #[test]
    fn every_constants_bindings_are_its_registry_document() {
        let feetech = sx_feetech_serial::body::BODIES.map(|body| (body.embodiment, body.bindings));
        let damiao = sx_damiao_can::body::BODIES.map(|body| (body.embodiment, body.bindings));
        let b601 = [(b601::EMBODIMENT, b601::BINDINGS)];
        for (name, bindings) in feetech.into_iter().chain(damiao).chain(b601) {
            let constant: serde_json::Value = serde_json::from_str(bindings).expect("bindings");
            assert_eq!(constant, registered(name), "{name}");
        }
    }

    #[test]
    fn every_feetech_bus_opens_as_its_constant_configures_it() {
        for body in sx_feetech_serial::body::BODIES {
            let drive = nominal(body.bindings);
            let opener = Opener::of(&drive).expect("opener");
            let bus = opener.configured(&drive, body.port).expect("configured");
            let configured = FeetechBody::named(&bus.body, &bus.port).expect("configuration");
            assert_eq!(
                (configured.embodiment, configured.port),
                (body.embodiment, body.port)
            );
            let mut axes = configured.axes(bus.bindings.clone()).expect("axes");
            bus.renamed(axes.iter_mut()).expect("renamed");
            assert_eq!(axes, body.calibrated(&drive).expect("constant's axes"));
            let setups = configured
                .setups_with(bus.approach, &drive.embodiment, body.port)
                .expect("setups");
            assert_eq!(setups, body.setups().expect("constant's setups"));
        }
    }

    #[test]
    fn archived_jaws_are_bound_once_with_the_torso_out_of_service() {
        use std::time::Instant;
        use sx_damiao_can::sim::Sim;

        struct Bridge(Sim);
        impl PortSource for Bridge {
            fn open(&mut self, serial: &str) -> Result<Port, OpenError> {
                assert_eq!(serial, "SIM");
                Ok(Box::new(self.0.clone()))
            }
        }

        let mut drive = nominal(&registered(BIMANUAL_ARM_D405).to_string());
        let current = registered_body(&drive.embodiment).unwrap();
        let archived = "fb2c31c03f44983e2a8913f36f76076fd99ac430b3bcbf2fcb7e279c53a5bf9e";
        assert_eq!(current.supersedes, [archived]);
        assert_eq!(registered_body(archived).unwrap(), current);
        assert!(registered_body(b601_jaw::REVIEW_BODY).is_err());
        drive.embodiment = archived.into();
        let mut commissioning = Commissioning::parse(
            r#"{"schema":"sx.station-commissioning/v1","instance":"unit",
                "pod_id":"simulation","pod_revision":1,"ports":{"can":"SIM"},
                "out_of_service":["torso_joint"]}"#,
            &drive.instance,
        )
        .unwrap();
        let calibrations = ServoCalibrations::new();
        validate_setup(
            &drive,
            &commissioning,
            &calibrations,
            OpenOptions::default(),
        )
        .unwrap();
        let motors = damiao_motors(&drive, "can").unwrap();
        let bus = Sim::for_axes(&motors);
        let left = &motors[15].axis;
        let period = std::f64::consts::TAU / left.binding.reduction;
        bus.state().motors.get_mut(&7).unwrap().q = left.actuator_from_joint(0.025 - period);
        let mut bridge = Bridge(bus);
        let turns = {
            let mut observer = observe(
                &drive,
                &commissioning,
                &calibrations,
                OpenOptions::default(),
                &mut bridge,
            )
            .unwrap();
            let readings = observer.read_positions();
            b601_jaw::resolve_startup_turns(
                observer.axes(),
                &readings,
                Instant::now(),
                b601_jaw::alternate_turn(archived),
            )
            .unwrap()
        };
        assert_eq!(turns, [-1, 0]);
        let mut guarded = |turns| {
            open_with_b601_jaw_turn_guard(
                &drive,
                &commissioning,
                &calibrations,
                OpenOptions::default(),
                &mut bridge,
                turns,
            )
        };
        assert!(guarded([0, 0]).is_err());
        let mut body = guarded(turns).unwrap();
        assert!((body.axes()[15].zero - left.zero - period).abs() < 1e-12);
        assert!((body.axes()[16].zero - motors[16].axis.zero).abs() < 1e-12);
        assert!(body.stop().is_proven());
        commissioning.ports.clear();
        assert!(matches!(
            validate_setup(
                &drive,
                &commissioning,
                &calibrations,
                OpenOptions::default()
            ),
            Err(OpenError::MissingPort(_))
        ));
    }

    #[test]
    fn bimanual_arm_uses_the_registered_bus_and_resolves_both_disabled_jaws() {
        use sx_damiao_can::sim::Sim;
        let drive = nominal(&registered(BIMANUAL_ARM_D405).to_string());
        let opener = Opener::of(&drive).unwrap();
        let mut motors = opener.damiao(&drive, "can").unwrap();
        assert_eq!(motors.len(), 17);
        assert_eq!(motors.remove(0).axis.joint, "torso_joint");
        let jaws = &motors[14..];
        assert_eq!([jaws[0].master_id, jaws[1].master_id], [0x17, 0x28]);
        let bus = Sim::for_axes(&motors);
        for (motor, opening) in jaws.iter().zip([0.025, 0.030]) {
            let axis = &motor.axis;
            let mut state = bus.state();
            let sim = state.motors.get_mut(&axis.binding.bus_id).unwrap();
            sim.stops = None;
            let period = std::f64::consts::TAU / axis.binding.reduction;
            let offset = if axis.binding.bus_id == 7 {
                period
            } else {
                0.0
            };
            sim.q = axis.actuator_from_joint(opening - offset);
        }
        let mut chain = DamiaoChain::open(bus.clone(), motors).unwrap();
        let readings = chain.read_positions();
        for (reading, opening) in readings[14..].iter().zip([0.025, 0.030]) {
            assert!(
                matches!(reading, AxisReading::Fresh { position, .. } if (position-opening).abs() < 0.00001)
            );
        }
        let targets = chain.last_observed().unwrap().to_vec();
        chain.command(&targets).unwrap();
        bus.state().motors.get_mut(&7).unwrap().q = chain.axes()[14].actuator_from_joint(0.090);
        chain.read_positions();
        assert!(chain.command(&targets).is_err());
    }

    #[test]
    fn every_damiao_bus_opens_as_its_constant_configures_it() {
        for body in sx_damiao_can::body::BODIES {
            let drive = nominal(body.bindings);
            let opener = Opener::of(&drive).expect("opener");
            let motors = opener.damiao(&drive, "can").expect("motors");
            assert_eq!(motors, body.axes(&drive).expect("constant's motors"));
        }
        let drive = nominal(b601::BINDINGS);
        let opener = Opener::of(&drive).expect("opener");
        assert!(matches!(opener, Opener::B601(_)));
        assert_eq!(
            opener.damiao(&drive, "arm").expect("arm"),
            b601::b601_arm(&drive).expect("constant's arm")
        );
    }
}
