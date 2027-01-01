# sx-embodiment-ik

The solver that turns tool and look-at targets into the next joint positions, once per
tick. It solves one constrained QP over a body's render pack (`robot.urdf` plus
`collision.json`). The station runs it as the authority, and the headset links the same
crate to draw its ghost.

```rust
// Any committed render pack; its hands (one per tool, by side) and the head's look are derived
// from the pack, not listed by hand (`BodyFiles::limbs`).
let body = sx_embodiment_ik::registered("sentient-static-upper-body").unwrap().body()?; // left, right, head
let caps = Caps::declared(&body, 0.25)?.at_most(governor_speed);
let mut ik = Ik::new(body, caps, Settings::default(), Vec::new())?; // + the body's declared table
ik.reset(); // on engage
let step = ik.step(&q_measured, &available, &[left, right, look], dt)?;
// step.q, step.qdot: every axis; step.limbs[i]: residual, reach, binding constraints
```

- **Costs:** tool position, then orientation (0.15 m per rad), a damping term on each
  tick's joint step (damped least squares: the smallest joint motion that closes the error),
  then posture toward the anchor, the measured posture at engage (`Ik::reset`), never a fixed
  rest. Each pose error is closed no faster than the limb can still stop on it along its
  damped least-squares direction, so a step command never overshoots against the
  acceleration caps and wanders the free direction: a 3 cm hand move costs at most about
  1.5x its least-norm joint motion, and holding still moves nothing
  (`a_small_hand_move_is_a_small_joint_move`).
- **Smoothness in the null space** (`Settings::smoothness`): the change of the step from the
  last, only in the motion that moves no driven tool, weighted by how far each joint swings
  the tools. A redundant elbow carries on instead of shivering; the tools' own motion is never
  smoothed, so tracking and speed are untouched (a 10 cm jump, 0.5 m/s sweeps and 1-2 Hz sines
  keep their time to the tick; null-space jerk 8-83 % lower on every redundant registry body).
- **Hard constraints:** joint limits with braking, speed and acceleration caps, a 0.01 rad
  per-tick step, and self and table collision. The table is the body's own: its base mount
  declares it in `collision.json` (`support`, the mount frame's z = 0 plane, solid below
  everywhere within reach), and every `Ik` adds it to the scene it is given. Collision is checked on capsule proxies,
  with each pair's approach planned to stop before a 1 cm margin.
- **The camera:** a look-at limb points at its target (teleop follows the operator's gaze when
  they look through the robot, and otherwise aims halfway between the hands *as the camera
  sees them*, so both sit the same angle from the
  picture's centre), and turns on its own neck only, never on the torso that carries the
  arms. `LimbReport::hidden_by` names the link standing between the camera and a tool.
  Its pointing error is closed no faster than the neck can still stop on it, as a pose
  error is: without that, every big swing rang (the first look down bounced three times).
  Two more looking rows were tried and removed (October 2026): keeping the picture level and
  stepping the camera around an arm. On recorded operators (`examples/film.rs`) they cut the
  roll from about 20 to 2 degrees and added a few points of clear sight, but this SO-101 neck
  cannot level the ZED inside its tilt range: the tilt sat at its stop up to 74% of the time
  and the parallel pitch joints swung against each other (neck travel 4x main). Today the
  neck moves as main's does (`the_neck_holds_steady_while_both_hands_circle`). A level
  picture is better had by rotating the image from the known camera pose.
- **Unreachable targets:** the solver degrades smoothly and reports
  `Reach::Unreachable` with the residual.
- **Unavailable axes:** `available[axis] = false` holds an axis at its measured position.
  Vectors never shrink.

Real-time shape:

- The QP (`src/qp.rs`, Mehrotra interior point, dense Cholesky) and every buffer are
  sized in `Ik::new`.
- A steady-state tick allocates nothing (`tests/allocation.rs`) and logs nothing.
- A tick runs at most `max_iterations` (40) and stops at `Settings::deadline` (4 ms) with
  `Solve::Held`.

## A whole motion at once

`Ik` answers one tick for a robot that is moving. Two modules answer for a recorded motion,
from any body's URDF, with no render pack and no robot running:

- **`whole`** (`Kinematics`): every link's pose at given joint states, and the joint states
  that best meet a set of asks over a whole motion.
- **`follow`** (`Kinematics::stand`, `Kinematics::follow`): where the body has to stand for its
  tools to follow a motion, and the joints that follow it from there. A `Motion` names the
  tools, the poses each is asked at each moment, the joints that may move and how fast each
  one may turn. The answer is one path: a moment counts as reached only when the joints can
  arrive there in time from the moments already counted, and of the paths that reach as much
  the one that moves the joints least is kept. A joint whose speed is `None` is held to none, and
  `Followed::unlimited` names it. The placements a caller gives are candidates, so the answer is
  never worse than from them; `height` is how high the body's root may be, when something says.

Tools that share no moving joint are followed apart, each by its own arm, from one stand.
Two robots in one cell are one composed description, so they stand together the same way.

`follow` plans; it does not check collisions and it drives nothing. A path for a real robot
still goes through `Ik`.

How fluid and how quick it is, before and after a change (`tests/fluid.rs`): every registry
body with a tool frame (`tests/fixtures/registry.json`, rendered by
`tools/render_ik_registry.py`) follows a scripted tremor, and `table_station`,
`table_tick_time` print the station's jump, sweep, sine and tremor numbers and each body's tick
time. `examples/trace.rs` writes one scripted operator trace through the station's solve for a
side-by-side film (sx `.agents/skills/motion-solver`).

`examples/replay.rs` replays recorded YUBI operator trajectories into the static upper
body.
