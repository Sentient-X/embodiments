# One `bimanual-piperx` cell, measured 2026-12-30

**Not accepted for precise grasping.** The arms' measured joint placements are not in these
documents (see Limits), so a tool point computed from them is about 10 mm from the cell's own fit.

`bimanual-piperx` is the nominal body. These documents are one built cell's difference from it:

| File | Holds |
| --- | --- |
| `calibration.json` | Where both bases stand in the cell, both wrist camera mounts, and the overhead camera's pose |
| `lenses.json` | Intrinsics of the three colour cameras at 1280 x 720; the left wrist's and the overhead's are also the body's default optics |
| `configuration.json` | The `sx.robot-instance/v1` that places the three cameras by serial number and selects all of the above |

Every entry is a `sx.calibration/v1` document. `resolve` uses all eight on this body and sets
none aside; `tests/test_bimanual_piperx.py` holds that, and holds the result to the cell's own
calibrated URDF.

## Units

| Place | Part | Unit: the serial number the RealSense SDK reports, then the stream |
| --- | --- | --- |
| `left_wrist_camera_color` | D405 | `352122273326/color` |
| `right_wrist_camera_color` | D405 | `352122273137/color` |
| `overhead_camera_color` | D415 | `349222064651/color` |

The arms and grippers are not placed: no serial number of theirs was recorded.

## How it was measured

One ChArUco board (5 x 7, 38 mm squares, 28 mm markers, `DICT_5X5_100`) lay flat on the table.
The left wrist camera took 40 views of it and the right 53. Each arm then touched the board with
its fingertips three times, and the two arms touched fingertips together. One fit over all of it
gave, for both arms at once: each base in the cell, each camera on its flange, each joint's
placement, and the fingertip length. The overhead camera saw the same board once. The cell's
origin is on the table midway between the bases, x forward, y left, z up, which is the body's
`cell_origin`.

| Fact | Value |
| --- | --- |
| Source | The cell's `cell-calibration.json`, sha256 `07a8f8bc9256c2e35605847eac84d5735a6981e8340174f0b6c1d8dc4e01918a`, kept with the cell |
| Time | `2026-12-30T15:31:12Z`, the last touch the fit used |
| Method | `charuco` for the frames; `vendor_factory` for the lenses |
| Remaining error | Not recorded in the source, so `null` here. The cell's notes say about 1.5 mm, 5 mm at worst, with the joint placements applied |
| Performed by | Not recorded. Whoever assigns these to a station names the person |

The lenses are each camera's factory values as the SDK reported them during the fit (the cell's
`state.json`, sha256 `53fc6d00b4b9d7a52ba6d31bce1b189e31821a0e024cec4e1a3dc319e54e590e`). The
camera mounts were solved with exactly these, so they belong together. The wrist cameras also
have ChArUco lens fits from 2026-12-23 (0.10 px); they are not selected here because the mounts
were not solved with them.

## Limits

- **Joint placements are left out.** The fit also moved each joint's origin: joint 2 to 5 zero
  errors of up to 2.0 degrees, tilts up to 0.8 degree and shifts up to 1.5 mm. A rigid
  calibration across a moving joint is set aside, and PiPER X joints have no actuator or encoder
  place for a `joint_unit` zero. At the 93 recorded views, the robot these documents make differs
  from the cell's own fit by:

  | | Left | Right |
  | --- | --- | --- |
  | Wrist camera position, mean (worst) | 10.0 mm (12.4 mm) | 8.4 mm (10.6 mm) |
  | Wrist camera direction, mean (worst) | 1.2 deg (1.3 deg) | 2.9 deg (3.0 deg) |
  | Fingertip position, mean (worst) | 10.2 mm (12.8 mm) | 9.5 mm (11.2 mm) |

  The joint zeros alone would bring the flange to 1.7 mm (left) and 2.1 mm (right) mean. They
  are, in degrees for joints 2 to 5: left -0.657, +2.014, -0.502, -0.024; right +0.904, -0.187,
  +1.669, -0.719.
- The bases, camera mounts and overhead pose match the cell's own URDF to its printed digits.
- The measured fingertip lengths (143.31 mm left, 142.63 mm right, from the flange) have no
  frame on this body; the description's fingertips are at 142.5 mm.
- Nothing is recorded since the measurement. The cell's notes report the right arm about 4.6 mm
  and the overhead camera about 12 mm away from these values on a later check.
- No gravity or friction model is here. The left arm's was fitted to another description and
  must be fitted again to this one; the right arm has none of its own.
