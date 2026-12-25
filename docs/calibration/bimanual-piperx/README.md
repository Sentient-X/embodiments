# One `bimanual-piperx` cell, measured 2026-12-23

**Not validated.** Good enough for viewing and aiming; not accepted for precise grasping.

`bimanual-piperx` is the nominal body. These documents are one built cell's difference from it:

| File | Holds |
| --- | --- |
| `calibration.json` | Both bases, both wrist camera mounts, the overhead camera's pose, and joint 2 to 5 angle corrections |
| `lenses.json` | Intrinsics of the three colour cameras; also the body's default optics |
| `configuration.json` | The `sx.robot-instance/v1` that selects all of the above |

Every entry is a `sx.calibration/v1` document. Units have placeholder names, not serial numbers.
Evidence digests name capture files kept with the cell, not in this repository.

## How it was measured

One A4 ChArUco board (5 x 7, 35 mm squares) lay on the table. Each wrist camera took 40 views of
it. Camera mounts and joint corrections were then solved for both arms together, with both bases
assumed level. The right base yaw was measured again after its mounting moved, and the overhead
camera after it was knocked and retightened.

| Check | Left | Right |
| --- | --- | --- |
| Error on views left out of the fit | 4.68 px | 5.24 px |

On a moved board, before the overhead camera was measured again, the arms placed the same board
6.5 mm apart, and the overhead camera was 3.3 mm from the left arm and 4.0 mm from the right.

## Limits

- A joint correction is written as a `description` correction from a joint's parent link to its
  child link: a turn about the joint axis, so it holds at every angle. PiPER X joints have no
  actuator binding, so a `joint_unit` calibration has no slot to fill. Nothing here sends the
  corrections to an arm.
- The overhead lens reports 14 coefficients, two of them for sensor tilt, which
  `rational_polynomial` cannot hold. The eight here are a refit: 0.3 px RMS over the table, 0.9 px
  over the picture, and up to 4.2 px at its corners. The camera's pose was solved with all 14.
- The folded rest pose is outside the calibrated joint range; expect 6 mm (left) and 12 mm (right)
  more error there.
