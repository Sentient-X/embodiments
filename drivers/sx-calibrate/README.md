# sx-calibrate

Calibrate a robot's joint zeros and camera mounts from views of a ChArUco board. It names no
robot: the description says which joints lie between each camera and the board, and that
decides what is estimated. Pure Rust, so the robot computer needs no Python or OpenCV.

```text
sx-calibrate detect --board <board> <capture>
sx-calibrate fit --board <board> [--board-on <link>] [--trust <camera>]...
                 (--robot <robot directory> | --urdf <body.urdf> --camera <name>=<optical frame>...)
                 <capture>...
```

- `<board>` is `<across>x<down>:<square m>:<marker m>`, as `5x7:0.025:0.018`. Markers are
  `DICT_4X4_50`, the dictionary the layer's detector (`sx-jaw`) reads.
- `--robot` is a robot directory as the station holds it: `media-plan.json` names the cameras
  and their frames, `drive.json` the instance, `body.urdf` the description (or `--urdf`).
- `--board-on` is the link the board is fixed to: the root (default) when it lies on the
  table and the cameras ride the arms; a hand when the arm carries it past a fixed or head
  camera.
- `--camera <name>=<frame>` states a camera's optical frame (z out of the lens), and stands
  in for the plan's frame, which is the link the camera is mounted on and need not be optical.
- `--trust` holds a camera's described mount instead of estimating it; it needs the frame
  stated with `--camera`.

A view that lacks a joint between its camera and the board is refused by name. Each view is
predicted through the lens of the capture it came from.

`fit` prints JSON: each joint's zero correction (add it to the reported angle) with its
standard deviation, each camera's `carrier_from_optical`, where the board sits, and how the
held-out quarter of the views agrees (pixels, millimetres, degrees).

## What it will not guess

Each is held at the description's value and named in the answer:

- a joint above both the camera and the board;
- the joint that turns the camera's own link when that camera's mount is estimated (a wrist
  roll under a wrist camera), and the joint that turns the board's own link;
- a joint that did not move 0.1 rad across the views, and a sliding joint (only turning
  joints are fitted);
- `undetermined`: a combination of zeros that moving the board or a mount explains equally
  well. Two arms sighting one table board leave one: left against right shoulder pitch.
  Another kind of sighting has to settle it.

A camera with no joint between it and the board (an overhead camera, a table board) says
nothing about joints; its mount is read off the fitted board.

## Not yet here

A capture is read from disk (`cameras.json` with each lens and an optional
`distortion_model`, `plumb_bob` when absent; `NNN.json` with `position`; `NNN.<camera>.png`);
taking one, moving the robot, writing `sx.calibration/v1` documents and the window are the
next changes. The undetermined threshold (`fit::ABSORBED`) was set from one real body and one
made-up arm.
