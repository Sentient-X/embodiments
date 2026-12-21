# sx-piper-can

The AgileX PiPER arm over CAN, translated from AgileX's `piper_sdk` 0.6.1 (MIT, see
`LICENSE-THIRD-PARTY`; wheel sha256 `743557e1…d65c`, the hash the sx `uv.lock` pins), and the
bench's guarded joint control of it, ported rule for rule from the bench recorder's
`GuardedPiperArm` (`fleet/human-demonstrations/station_demonstrations/drivers/piper/guarded.py`
in sx, retired by the station's leader-follower session).

Consumer: the sx station's leader-follower bench session. Not yet qualified on hardware: the
person-run StarArm→Piper start, align, stop and capture bring-up in sx's `robot-bench` skill is
what qualifies it.

## Surface

| Item | Path |
|---|---|
| Frames | `wire`: `enable_all`, `disable_all`, `motion_ctrl_2`, `joint_ctrl`, `gripper_ctrl`; `Status::decode`, `joint_pair`, `gripper_travel_um`, `motor_status`. Only MOVE-J joint and gripper targets: no Cartesian, MIT, teaching, parameter-write, zero-set or reset frame exists here. Each layout cites the SDK line it was read from |
| Limits | `PiperLimits::checked` (the bench envelope, step, freshness, skew, timeout, rate, speed, effort, aperture offset) and `PiperRecovery::checked` (a bounded endpoint correction, not homing) |
| Control | `GuardedPiper::new(port, clock, limits)` over any `CanPort` and `Clock`; `enable` (measured hold), `prepare_standby`, `recover`, `held_state`, `state`, `measured_state`, `command`, `wait`, `disable`; `observe_setup` reports each hold or recovery target before and after it is written |
| Simulation | `sim::controller()` (feature `sim`): a controller on virtual time, with faults, silence, stray motion and timed events for suites |

## What it guarantees, and what it does not

Every state read and every target is checked against one fresh snapshot of all eleven required
frames: no frame older than `maximum_age_s`, joint and gripper frames within `maximum_skew_s`,
a healthy controller, motors and gripper. Startup enables only a disabled, healthy controller in
standby or CAN mode, and its first target is the measured pose. A command must be inside the
envelope and within one step of the measured pose both as proposed and as quantised for the wire,
and at most one per period unless it repeats the measured pose. Disable sends both requests
whatever fails and returns only on fresh disabled feedback from all seven drivers.

It is not a watchdog. Nothing watches the arm between calls; the caller's loop owns cadence, the
deadman and the independent stop. A dispatch proves frames were written, never arrival.

Freshness is stamped at drain time: a frame read in one drain arrived somewhere between the
previous drain and this one. Age is measured from the interval's start and skew across the widest
span the joint and gripper frames' intervals allow, so both are overstated, never understated.
`GuardedPiper::new` drains once and discards everything already queued (of unknown age). A caller
must drain (any call, or `wait`) at least every `maximum_skew_s` or the next snapshot refuses.

## Departures from the recorder

- Endpoint jitter snaps to the nearest `f32` inside the bound. The recorder stored the bound in a
  `float32` array, and for seven of the example limits' fourteen bounds that value lay outside the
  `f64` bound, refusing the jitter it meant to admit.
- A gripper drive outside the envelope is refused; the recorder clamped it into the travel first.
- No kernel timestamps (a `CanPort` carries none): one monotonic clock stamps every frame, so the
  recorder's "non-increasing kernel timestamp" refusal has no counterpart.
- A `CanPort` frame carries no length and no extended or remote flag (`sx_embodiment_drivers::
  can::CanFrame`; `sx-socketcan` zero-fills a short frame and folds a 29-bit id into `id`). The
  recorder dropped extended, remote and error frames and latched a fault on a frame shorter than
  eight bytes; here a short 0x2A1 would read as healthy zeros. The PiPER sends only eight-byte
  standard frames, so this needs a second device on the bus to matter, and it is a layer gap to
  close in `CanFrame` (a length and an extended flag), not in this crate.
- Two recorder refusals are unreachable there and here, kept for parity: "startup target exceeds
  fresh-position step limits" (the ordinary hold target is the current position) and "recovery
  requires confirmed MOVE-J mode" (the corridor's MOVE-J check fires first). Disable's "frames
  after the request" rule is kept but no suite can kill its removal: while active, every frame
  before the request reports enabled.

## Checks

```bash
CARGO_TARGET_DIR=<per-slice dir> cargo test -p sx-piper-can
CARGO_TARGET_DIR=<per-slice dir> cargo clippy -p sx-piper-can --all-targets
```
