//! A simulated PiPER controller on a simulated CAN bus, answering the frames [`crate::wire`]
//! sends as the SDK documents the firmware answering them, on virtual time.
//!
//! It broadcasts the status, joint, gripper and driver frames every [`BROADCAST`]; enables or
//! disables all seven drivers [`Firmware::enable_delay`] after a `0x471` request; takes control
//! and move modes from `0x151`; and, enabled in CAN mode, slews each joint toward its last
//! `0x155..0x157` target and the gripper toward its `0x159` travel at a bounded rate. Time moves
//! only through [`SimPort`]'s `sleep`, so a suite is deterministic. Faults, silence and stray
//! motion are set on the [`Firmware`] directly.

use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use sx_embodiment_drivers::Clock;
use sx_embodiment_drivers::can::{CanFrame, CanPort};

use crate::wire::{
    self, GRIPPER_CTRL, GRIPPER_FEEDBACK, JOINT_CTRL, JOINT_FEEDBACK, MOTION_CTRL_2, MOTOR_ENABLE,
    MOTOR_FEEDBACK, STATUS, Status,
};

/// How often the controller broadcasts its feedback.
pub const BROADCAST: Duration = Duration::from_millis(5);
const TICK: Duration = Duration::from_millis(1);

type Event = Box<dyn FnOnce(&mut Firmware) + Send>;

/// The controller's state, open to a suite.
pub struct Firmware {
    pub time: Duration,
    pub status: Status,
    /// Six joint drivers, then the gripper.
    pub enabled: [bool; 7],
    pub enable_delay: Duration,
    pending_enable: Option<(Duration, bool)>,
    pub joints_millideg: [i32; 6],
    pub gripper_um: i32,
    target: Option<([i32; 6], i32)>,
    /// Joint slew in 0.001 degree per millisecond; gripper in 0.001 mm per millisecond.
    pub joint_rate: i32,
    pub gripper_rate: i32,
    /// Status bits set in each joint driver's and the gripper's status byte.
    pub motor_faults: [u8; 6],
    pub gripper_faults: u8,
    /// Frames the controller stops broadcasting.
    pub silent: Vec<u32>,
    /// Every frame the host sent, in order.
    pub sent: Vec<CanFrame>,
    /// When set, every send fails.
    pub refuse_sends: bool,
    /// When set, a disable request is ignored.
    pub ignore_disable: bool,
    /// When set, `0x151` changes nothing.
    pub ignore_mode: bool,
    events: Vec<(Duration, Event)>,
    next_broadcast: Duration,
    dispatch_period: Duration,
    queue: VecDeque<CanFrame>,
}

impl Firmware {
    fn new() -> Self {
        Self {
            time: Duration::ZERO,
            status: Status::default(),
            enabled: [false; 7],
            enable_delay: Duration::from_millis(20),
            pending_enable: None,
            joints_millideg: [0, 30_000, -30_000, 0, 20_000, 0],
            gripper_um: 10_000,
            target: None,
            joint_rate: 60,
            gripper_rate: 50,
            motor_faults: [0; 6],
            gripper_faults: 0,
            silent: Vec::new(),
            sent: Vec::new(),
            refuse_sends: false,
            ignore_disable: false,
            ignore_mode: false,
            events: Vec::new(),
            next_broadcast: Duration::ZERO,
            dispatch_period: Duration::ZERO,
            queue: VecDeque::new(),
        }
    }

    fn receive(&mut self, frame: &CanFrame) {
        self.sent.push(*frame);
        match frame.id {
            MOTOR_ENABLE if frame.data[0] == 7 => {
                let want = match frame.data[1] {
                    0x02 => Some(true),
                    0x01 if !self.ignore_disable => Some(false),
                    _ => None,
                };
                // A repeated request does not restart one already under way.
                if let Some(want) =
                    want.filter(|w| self.pending_enable.is_none_or(|(_, p)| p != *w))
                {
                    self.pending_enable = Some((self.time + self.enable_delay, want));
                }
            }
            MOTION_CTRL_2 if !self.ignore_mode => {
                self.status.ctrl_mode = frame.data[0];
                self.status.mode_feed = frame.data[1];
            }
            id if JOINT_CTRL.contains(&id) => {
                let (a, b) = wire::joint_pair(&frame.data);
                let pair = JOINT_CTRL.iter().position(|j| *j == id).unwrap_or(0);
                let (mut joints, gripper) = self
                    .target
                    .unwrap_or((self.joints_millideg, self.gripper_um));
                joints[pair * 2] = a;
                joints[pair * 2 + 1] = b;
                self.target = Some((joints, gripper));
            }
            GRIPPER_CTRL => {
                let travel = wire::gripper_travel_um(&frame.data);
                let (joints, _) = self
                    .target
                    .unwrap_or((self.joints_millideg, self.gripper_um));
                self.target = Some((joints, travel));
                if frame.data[6] == 0 {
                    self.enabled[6] = false;
                }
            }
            _ => {}
        }
    }

    fn step(&mut self) {
        self.time += TICK;
        let now = self.time;
        let (due, later): (Vec<_>, Vec<_>) = std::mem::take(&mut self.events)
            .into_iter()
            .partition(|(at, _)| *at <= now);
        self.events = later;
        for (_, event) in due {
            event(self);
        }
        if let Some((_, enable)) = self.pending_enable.filter(|(at, _)| self.time >= *at) {
            {
                self.enabled = [enable; 7];
                if !enable {
                    self.status.ctrl_mode = 0;
                    self.target = None;
                }
                self.pending_enable = None;
            }
        }
        if let Some((joints, gripper)) = self
            .target
            .filter(|_| self.status.ctrl_mode == 1 && self.enabled.iter().all(|e| *e))
        {
            {
                for (joint, goal) in self.joints_millideg.iter_mut().zip(joints) {
                    *joint += (goal - *joint).clamp(-self.joint_rate, self.joint_rate);
                }
                self.gripper_um +=
                    (gripper - self.gripper_um).clamp(-self.gripper_rate, self.gripper_rate);
            }
        }
        if self.time >= self.next_broadcast {
            self.broadcast();
            self.next_broadcast = self.time + BROADCAST;
        }
    }

    fn broadcast(&mut self) {
        let mut frames = vec![CanFrame {
            id: STATUS,
            data: self.status.encode(),
        }];
        for (pair, id) in JOINT_FEEDBACK.iter().enumerate() {
            let mut data = [0u8; 8];
            data[..4].copy_from_slice(&self.joints_millideg[pair * 2].to_be_bytes());
            data[4..].copy_from_slice(&self.joints_millideg[pair * 2 + 1].to_be_bytes());
            frames.push(CanFrame { id: *id, data });
        }
        let mut gripper = [0u8; 8];
        gripper[..4].copy_from_slice(&self.gripper_um.to_be_bytes());
        gripper[6] = (u8::from(self.enabled[6]) * wire::DRIVER_ENABLED) | self.gripper_faults;
        frames.push(CanFrame {
            id: GRIPPER_FEEDBACK,
            data: gripper,
        });
        for (index, id) in MOTOR_FEEDBACK.iter().enumerate() {
            let mut data = [0u8; 8];
            data[5] =
                (u8::from(self.enabled[index]) * wire::DRIVER_ENABLED) | self.motor_faults[index];
            frames.push(CanFrame { id: *id, data });
        }
        self.queue
            .extend(frames.into_iter().filter(|f| !self.silent.contains(&f.id)));
    }
}

impl std::fmt::Debug for Firmware {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Firmware")
            .field("time", &self.time)
            .field("status", &self.status)
            .field("enabled", &self.enabled)
            .field("joints_millideg", &self.joints_millideg)
            .field("gripper_um", &self.gripper_um)
            .finish_non_exhaustive()
    }
}

/// The bus the host speaks through.
#[derive(Clone, Debug)]
pub struct SimPort(Arc<Mutex<Firmware>>);

/// The virtual clock the same controller's time is read from.
#[derive(Clone, Debug)]
pub struct SimClock {
    firmware: Arc<Mutex<Firmware>>,
    base: Instant,
}

/// A controller in standby, disabled and healthy, already broadcasting; its port and clock.
#[must_use]
pub fn controller() -> (SimPort, SimClock) {
    let firmware = Arc::new(Mutex::new(Firmware::new()));
    let port = SimPort(Arc::clone(&firmware));
    let clock = SimClock {
        firmware,
        base: Instant::now(),
    };
    (port, clock)
}

/// A replay advances its virtual controller between complete targets without
/// sleeping the host. The last frame of each target is the gripper setpoint.
/// Use [`controller`] to test the real cadence guard with a manually driven clock.
#[cfg(any(test, feature = "replay"))]
#[must_use]
pub fn paced_controller(period: Duration) -> (SimPort, SimClock) {
    let (port, clock) = controller();
    port.firmware().dispatch_period = period;
    (port, clock)
}

fn lock(firmware: &Mutex<Firmware>) -> MutexGuard<'_, Firmware> {
    firmware
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

impl SimPort {
    /// The controller, to inspect or to change.
    pub fn firmware(&self) -> MutexGuard<'_, Firmware> {
        lock(&self.0)
    }

    /// Whether this link ever received an enable request, even if a stop followed.
    #[must_use]
    pub fn ever_enabled(&self) -> bool {
        self.firmware().sent.contains(&wire::enable_all())
    }

    /// Change the controller `after` from now, whatever the host is doing then.
    pub fn at(&self, after: Duration, event: impl FnOnce(&mut Firmware) + Send + 'static) {
        let mut firmware = lock(&self.0);
        let at = firmware.time + after;
        firmware.events.push((at, Box::new(event)));
    }

    /// Run the controller for `duration` with nothing sent.
    pub fn run(&self, duration: Duration) {
        let mut firmware = lock(&self.0);
        let until = firmware.time + duration;
        while firmware.time < until {
            firmware.step();
        }
    }
}

impl CanPort for SimPort {
    fn send(&mut self, frame: &CanFrame) -> io::Result<()> {
        let mut firmware = lock(&self.0);
        if firmware.refuse_sends {
            return Err(io::Error::other("simulated send failure"));
        }
        firmware.receive(frame);
        if frame.id == GRIPPER_CTRL && frame.data[6] != 0 {
            let period = firmware.dispatch_period;
            drop(firmware);
            self.run(period);
        }
        Ok(())
    }

    fn receive(&mut self) -> io::Result<Option<CanFrame>> {
        Ok(lock(&self.0).queue.pop_front())
    }

    fn sleep(&mut self, duration: Duration) {
        self.run(duration.max(TICK));
    }
}

impl Clock for SimClock {
    fn now(&self) -> Instant {
        self.base + lock(&self.firmware).time
    }
}
