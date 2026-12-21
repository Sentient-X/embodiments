//! The controller's broadcast feedback, held frame by frame with a conservative receipt time.
//!
//! The PiPER broadcasts its status and feedback frames continuously. The recorder's
//! `PiperFeedback` (`guarded.py:355-405`) stamped each with the kernel's wall time and the host's
//! receipt time from a receive thread. A `CanPort` carries no kernel stamp, and this control has no
//! receive thread: it drains the port when it needs a snapshot. A frame read in one drain arrived
//! after the previous drain emptied the queue, so it is stamped with the previous drain's time, the
//! oldest it can be. Age and skew are measured on those stamps, which can only overstate them, so
//! a snapshot this cache admits the recorder would have admitted too. The recorder's
//! "non-increasing kernel timestamp" refusal has no counterpart: one monotonic clock stamps every
//! frame here.

use std::time::Instant;

use sx_embodiment_drivers::can::CanPort;

use crate::error::PiperError;
use crate::limits::PiperLimits;
use crate::wire::{GRIPPER_FEEDBACK, JOINT_FEEDBACK, REQUIRED, STATUS, Status};

#[derive(Clone, Copy, Debug)]
struct Held {
    data: [u8; 8],
    stamp: Instant,
}

/// The latest of each required frame.
#[derive(Debug)]
pub struct Feedback {
    frames: [Option<Held>; REQUIRED.len()],
    last_drain: Instant,
}

/// Every required frame, fresh and within skew, at one moment.
#[derive(Clone, Copy, Debug)]
pub struct Snapshot {
    data: [[u8; 8]; REQUIRED.len()],
    stamps: [Instant; REQUIRED.len()],
}

fn slot(id: u32) -> Option<usize> {
    REQUIRED.iter().position(|required| *required == id)
}

impl Feedback {
    /// An empty cache; frames the port receives from `opened` on are stamped from it.
    #[must_use]
    pub fn new(opened: Instant) -> Self {
        Self {
            frames: [None; REQUIRED.len()],
            last_drain: opened,
        }
    }

    /// Take every pending frame, stamping each with the previous drain's time.
    ///
    /// # Errors
    ///
    /// The link's error.
    pub fn drain(&mut self, port: &mut dyn CanPort, now: Instant) -> Result<(), PiperError> {
        let stamp = self.last_drain;
        while let Some(frame) = port.receive()? {
            if let Some(index) = slot(frame.id) {
                self.frames[index] = Some(Held {
                    data: frame.data,
                    stamp,
                });
            }
        }
        self.last_drain = now;
        Ok(())
    }

    /// The time of the latest drain: frames read in any later drain arrived after it.
    #[must_use]
    pub const fn mark(&self) -> Instant {
        self.last_drain
    }

    /// Every required frame, refused when one is missing, older than `maximum_age_s`, or the
    /// joint and gripper frames span more than `maximum_skew_s` (`guarded.py:385-405`).
    ///
    /// # Errors
    ///
    /// [`PiperError::MissingFeedback`], [`PiperError::StaleFeedback`], [`PiperError::FeedbackSkew`].
    pub fn snapshot(&self, limits: &PiperLimits, now: Instant) -> Result<Snapshot, PiperError> {
        let mut data = [[0u8; 8]; REQUIRED.len()];
        let mut stamps = [now; REQUIRED.len()];
        for (index, id) in REQUIRED.iter().enumerate() {
            let held = self.frames[index].ok_or(PiperError::MissingFeedback(*id))?;
            let age = now.checked_duration_since(held.stamp);
            if !age.is_some_and(|age| age.as_secs_f64() <= limits.maximum_age_s) {
                return Err(PiperError::StaleFeedback(*id));
            }
            data[index] = held.data;
            stamps[index] = held.stamp;
        }
        let state: Vec<Instant> = JOINT_FEEDBACK
            .iter()
            .chain(&[GRIPPER_FEEDBACK])
            .filter_map(|id| slot(*id).map(|index| stamps[index]))
            .collect();
        let (oldest, newest) = (
            state.iter().min().copied().unwrap_or(now),
            state.iter().max().copied().unwrap_or(now),
        );
        if newest.duration_since(oldest).as_secs_f64() > limits.maximum_skew_s {
            return Err(PiperError::FeedbackSkew);
        }
        Ok(Snapshot { data, stamps })
    }
}

impl Snapshot {
    fn frame(&self, id: u32) -> &[u8; 8] {
        // Every id asked for is one of `REQUIRED`.
        &self.data[slot(id).unwrap_or(0)]
    }

    #[must_use]
    pub fn status(&self) -> Status {
        Status::decode(self.frame(STATUS))
    }

    #[must_use]
    pub fn joints(&self) -> &[u8; 8] {
        self.frame(JOINT_FEEDBACK[0])
    }

    /// The frame `id` (one of [`REQUIRED`]).
    #[must_use]
    pub fn data(&self, id: u32) -> &[u8; 8] {
        self.frame(id)
    }

    /// Whether every required frame arrived after `mark` (the recorder's
    /// `frames[i].timestamp > started_wall` for all of `_REQUIRED`).
    #[must_use]
    pub fn all_after(&self, mark: Instant) -> bool {
        self.stamps.iter().all(|stamp| *stamp >= mark)
    }

    /// Whether frame `id` arrived after `mark`.
    #[must_use]
    pub fn after(&self, id: u32, mark: Instant) -> bool {
        slot(id).is_some_and(|index| self.stamps[index] >= mark)
    }

    /// The oldest and newest stamp of the joint and gripper frames.
    #[must_use]
    pub fn state_span(&self) -> (Instant, Instant) {
        let state = JOINT_FEEDBACK
            .iter()
            .chain(&[GRIPPER_FEEDBACK])
            .filter_map(|id| slot(*id).map(|index| self.stamps[index]));
        let mut oldest = self.stamps[0];
        let mut newest = self.stamps[0];
        for (n, stamp) in state.enumerate() {
            if n == 0 {
                oldest = stamp;
                newest = stamp;
            }
            oldest = oldest.min(stamp);
            newest = newest.max(stamp);
        }
        (oldest, newest)
    }
}
