//! A simulated StarArm102-LD on a simulated serial link: seven FashionStar servos answering the
//! synchronous monitor query with their angles, on virtual time. A suite sets each servo's angle,
//! silences one, makes one report no reading, leaves a stale answer in the input buffer, or
//! delays every answer.

use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use sx_embodiment_drivers::Clock;
use sx_embodiment_drivers::serial::SerialPort;

use crate::leader::{JOINTS, LOWER, LeaderError, StarArmCalibration, UPPER};
use crate::protocol::{Monitor, NO_READING, SYNC_COMMAND};

/// Virtual time one `read_port` call takes.
const READ: Duration = Duration::from_micros(100);

#[derive(Debug)]
struct Servos {
    time: Duration,
    degrees: [f64; 7],
    silent: [bool; 7],
    no_reading: [bool; 7],
    delay: Duration,
    read_cost: Duration,
    /// Bytes on the wire and when each becomes readable.
    input: VecDeque<(Duration, u8)>,
    written: Vec<Vec<u8>>,
}

/// The link the host reads through.
#[derive(Clone, Debug)]
pub struct SimLeader(Arc<Mutex<Servos>>);

/// The same leader's virtual clock.
#[derive(Clone, Debug)]
pub struct SimClock {
    servos: Arc<Mutex<Servos>>,
    base: Instant,
}

/// A leader whose servos read `degrees`, its link and its clock.
#[must_use]
pub fn leader(degrees: [f64; 7]) -> (SimLeader, SimClock) {
    let servos = Arc::new(Mutex::new(Servos {
        time: Duration::ZERO,
        degrees,
        silent: [false; 7],
        no_reading: [false; 7],
        delay: Duration::from_millis(2),
        read_cost: READ,
        input: VecDeque::new(),
        written: Vec::new(),
    }));
    let clock = SimClock {
        servos: Arc::clone(&servos),
        base: Instant::now(),
    };
    (SimLeader(servos), clock)
}

fn lock(servos: &Mutex<Servos>) -> MutexGuard<'_, Servos> {
    servos
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn answer(id: u8, degrees: f64, no_reading: bool) -> Vec<u8> {
    // Whole decidegrees: the cast is the servo's own resolution.
    #[allow(clippy::cast_possible_truncation)]
    let decideg = (degrees * 10.0).round() as i32;
    let (angle, turn) = if no_reading { NO_READING } else { (decideg, 0) };
    Monitor {
        id,
        voltage: 12_000,
        current: 0,
        power: 0,
        temperature_raw: 2048,
        status: 0,
        angle_decideg: angle,
        turn,
    }
    .encode()
}

impl SimLeader {
    /// Place the simulated servos at a calibrated pose in radians. Commit the whole
    /// pose at once so a concurrent monitor query never sees a mixed sample.
    ///
    /// # Errors
    /// Refuses incomplete, out-of-range or unrepresentable poses before changing
    /// any encoder. Saturating casts must never turn bad input into a valid angle.
    pub fn set_pose(
        &self,
        calibration: &StarArmCalibration,
        pose: &[f64],
    ) -> Result<(), LeaderError> {
        if pose.len() != JOINTS.len() {
            return Err(LeaderError::Pose);
        }
        let mut degrees = [0.0; JOINTS.len()];
        for (i, angle) in pose.iter().enumerate() {
            // A whole turn outside the model is not a valid startup pose, even if
            // startup turn selection would wrap that encoder back into range.
            if !(LOWER[i]..=UPPER[i]).contains(angle) {
                return Err(LeaderError::Pose);
            }
            degrees[i] = calibration.zero_deg[i] + angle.to_degrees() / calibration.scale[i];
            let ticks = (degrees[i] * 10.0).round();
            // Exact integer comparison after rounding to servo ticks.
            #[allow(clippy::float_cmp)]
            let sentinel = ticks == f64::from(NO_READING.0);
            if !(f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&ticks) || sentinel {
                return Err(LeaderError::Pose);
            }
        }
        lock(&self.0).degrees = degrees;
        Ok(())
    }

    pub fn set_degrees(&self, servo: usize, degrees: f64) {
        lock(&self.0).degrees[servo] = degrees;
    }

    pub fn silence(&self, servo: usize) {
        lock(&self.0).silent[servo] = true;
    }

    pub fn no_reading(&self, servo: usize) {
        lock(&self.0).no_reading[servo] = true;
    }

    /// Every answer arrives `delay` after the query.
    pub fn answer_after(&self, delay: Duration) {
        lock(&self.0).delay = delay;
    }

    /// Each `read_port` takes `cost` of virtual time.
    pub fn read_cost(&self, cost: Duration) {
        lock(&self.0).read_cost = cost;
    }

    /// An answer from an earlier exchange already waiting in the input buffer.
    pub fn stale_answer(&self, servo: u8, degrees: f64) {
        let mut servos = lock(&self.0);
        let now = servos.time;
        servos
            .input
            .extend(answer(servo, degrees, false).into_iter().map(|b| (now, b)));
    }

    /// Every packet the host wrote.
    #[must_use]
    pub fn written(&self) -> Vec<Vec<u8>> {
        lock(&self.0).written.clone()
    }
}

impl SerialPort for SimLeader {
    fn clear_port(&mut self) -> io::Result<()> {
        lock(&self.0).input.clear();
        Ok(())
    }

    fn write_port(&mut self, packet: &[u8]) -> io::Result<usize> {
        let mut servos = lock(&self.0);
        servos.written.push(packet.to_vec());
        if packet.get(2) == Some(&SYNC_COMMAND) {
            let at = servos.time + servos.delay;
            for id in 0..7u8 {
                let index = usize::from(id);
                if servos.silent[index] {
                    continue;
                }
                let bytes = answer(id, servos.degrees[index], servos.no_reading[index]);
                servos.input.extend(bytes.into_iter().map(|b| (at, b)));
            }
        }
        Ok(packet.len())
    }

    fn read_port(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let mut servos = lock(&self.0);
        let cost = servos.read_cost;
        servos.time += cost;
        let now = servos.time;
        let mut count = 0;
        while count < buffer.len() && servos.input.front().is_some_and(|(at, _)| *at <= now) {
            if let Some((_, byte)) = servos.input.pop_front() {
                buffer[count] = byte;
                count += 1;
            }
        }
        Ok(count)
    }

    fn timeout(&self) -> Duration {
        Duration::from_millis(20)
    }

    fn set_packet_timeout(&mut self, _packet_length: usize) {}

    fn is_packet_timeout(&mut self) -> bool {
        lock(&self.0).input.is_empty()
    }
}

impl Clock for SimClock {
    fn now(&self) -> Instant {
        self.base + lock(&self.servos).time
    }
}
