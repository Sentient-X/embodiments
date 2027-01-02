# sx-embodiments

The canonical Sentient-X hardware registry. The normal API is ordinary Python:

```python
from sx_embodiments import embodiments

robot = embodiments["franka"]

robot.id            # content identity for compact boundaries
robot.components    # the physical component graph
robot.state         # derived ordered, named native coordinates
robot.cameras       # derived nominal camera bindings
robot.capabilities  # derived component capabilities
robot.urdf          # authoritative content-addressed description
```

`Embodiment` is one complete immutable hardware revision. Registry lookup, validated
assembly, and composition return the same object. Storage boundaries carry `robot.id`;
code that needs physical facts receives the complete body.

Compose any number of existing bodies by placing named instances. A pair is an ordinary
composition; parts keep their identity, local coordinates, optics and drive facts.

```python
from sx_embodiments import PlacedEmbodiment, compose_embodiments, embodiments

robot = compose_embodiments(
    "workcell",
    {
        "left": PlacedEmbodiment(embodiments["so101"], xyz=(-0.3, 0.0, 0.0)),
        "right": PlacedEmbodiment(embodiments["so101"], xyz=(0.3, 0.0, 0.0)),
    },
    label="Workcell",
)
```

`PlacedEmbodiment` is where any body stands: in a composition, in a simulated scene, or before a
motion it follows. A body whose base drives (`body.has_mobile_base`) may also carry the path it
takes from there, `drives=(Waypoint(at_s, x, y, heading), ...)`, which starts at zero; any other
body with a path is refused, and so is a tilted one. For a planner that moves a base and its arms
together, `driving.Scene.of(body, within_m=...)` is the body's tree with the base's two shifts and
its heading as three joints above it. In a composed cell only what stands on that base goes with
it. `Scene.placed` turns the planner's answer into `PlacedEmbodiment`s and `Scene.stood` turns
them back; `Scene.heights` is how high the body may stand, which its `BaseMount` decides.

Put another tool on any arm with `refit`: this body, with that tool on that hand.

```python
from sx_embodiments import adapter_plate, development_embodiments, embodiments, hand_tools, refit

robot = refit(
    embodiments["aloha"],
    hand_tools(development_embodiments["yubi"]),  # {"left": ..., "right": ...}
    name="aloha-yubi",
    label="ALOHA with YUBI hands",
    adapter=adapter_plate,
)
```

Hands are named as `anatomy(body)` names them, and a tool is any module with a plug. It goes on
the arm's flange in place of the vendor's gripper or an earlier refit's, and takes that gripper's
place in the state order; everything else keeps its name and pose. Its components are named after
the arm (`left_arm_tool_jaw`). A plug that is not the flange's interface is an
`InterfaceMismatchError` naming both, unless `adapter=` makes the part between: `adapter_plate`
makes a nominal plate, and a function returning your own drawn bracket replaces it. The result is
another body with its own id and name, so no calibration, recorded stream or tool-point check of
the original applies to it. A body read back from its document, or a composed cell, carries no
build to refit: refit the member, then compose.

`hand_tools(rig)` is a rig's own hands as such tools, by hand name, so a program puts the hand a
motion was recorded with on a robot without knowing the rig. The rig's definition declares them
(`EmbodimentDefinition.hand_tools`); a body that declares none, or was read back from its document,
has none.

The three YUBI rigs declare theirs (`YUBI_LEFT_HAND`, `YUBI_RIGHT_HAND` in `known/yubi.py`;
`YUBI_PARALLEL_…` and `YUBI_PARALLEL_V2_…` in `known/yubi_parallel.py`), so a motion recorded with
a YUBI maps onto a robot that carries the same jaw. Each is the rig's own hand without its Quest
controller, on the interface `yubi-palm`. Its jaw is passive: an encoder reads it and nothing
drives it.

A member is a body or a single module, so a camera joins a cell without first becoming a
body: `PlacedEmbodiment(realsense_module("d405", {"color": optics}), xyz=..., parent="left/gripper_link")`.
A member's name is its namespace: frames are `left/gripper_link`, component instances and
cameras `left.arm` and `top.color`, and a camera's media track `top-color`
(`media.track_name`). A name holds neither `/` nor `.`.

The composed body carries its recipe as `robot.composition` (`sx.composition/v1`: each member's
embodiment id or module id, its pose and parent, and the cell's front). The recipe is not part
of the body's identity or document. `compose_document(recipe, bodies, modules)` renders the same
body, byte for byte, on a host that holds the members. A cell faces the way its root-standing
bodies agree on, or the way the composer says (`front=`); `known.facing(robot)` answers for a
registered body and a cell alike, and a cell whose members disagree has no front until told one.
A cell read back from its own document alone has no recipe and so no front: its hands are then
named by component (`left.jaw`), not by side. Keep the recipe with the body.

Component instances and URDF frames are namespaced. `robot.joint_names` resolves the
unique description joints in native state order. Composition writes its generated URDF
to the asset cache under its digest. Sharing it with another host requires distributing
the generated URDF and its dependency assets; a local JSON round-trip does not prove
Catalog publication or remote asset availability. The assembly grammar also accepts camera
and force/torque parts; camera optics remain required facts on each sensor part.

A coordinate's unit is a value, not a list entry: `CoordinateUnit(id, dimension, scale)` states
the base quantities it measures with their integer exponents and how many of the coherent unit
one of it is, an exact `Fraction`. `CoordinateUnit.RADIAN`, `METER`, `RADIANS_PER_SECOND`,
`METERS_PER_SECOND`, `NEWTON_METER` and `UNITLESS` are the units a body document names by id
alone, and every existing document is written exactly as before. Any other unit is written whole,
`{"id": "mm", "dimension": {"length": 1}, "scale": "1/1000"}`, and read back as the same value.
Two units are equal when id, dimension and scale are; `measures_as` compares what they measure
whatever they are called. The MuJoCo export refuses an axis that does not measure radians, and
the render pack writes an aperture curve only for a gripper whose one axis does.

A member may mount on any link of a member placed before it, not only on the root:
`PlacedEmbodiment(embodiments["so101"], parent="body/head_link")` carries an arm on another
body's head. Composition and the registry share one renderer, `sx_embodiments.assembly.Assembly`:
members mounted on links at nominal poses, plus named frames for cameras and leader sites.
Assembly poses are nominal; a measured mount is calibration and never edits the assembly.

Every registered body is a `Build` of **modules** (`sx_embodiments.mechanical`). A module is
one mechanical unit (an arm, a gripper, a camera, a pan-tilt neck, an adapter plate, a fingertip
pad): its description, the **mechanical interface** its root link joins by (its plug; an ISO
9409-1 flange, a vendor's wrist flange, the 1/4-20 camera thread), the **sockets** it offers
(an interface at a pose on one of its links, and the component that moves that link), and the
components it carries in its own names. A build places modules at installation poses and mates
modules plug to socket; two sites join only when their interface ids are equal, and a wrong
pairing, a taken socket or an unknown one is a typed refusal (`InterfaceMismatchError`,
`SocketError`). Interfaces are an open registry, `MECHANICAL_INTERFACES`, like the camera models.
A passive element is a module with no components (`rigid_module`, a solid with its mass and
inertia), and `known/realsense.py` makes Intel's D405 and D435 descriptions camera modules.
`known/zed.py` declares the Stereolabs ZED 2i's two eyes, which the static upper body's neck
carries as its `head` stereo track, calibrated per serial from Stereolabs' factory record
(`factory_intrinsics.zed_factory_calibration`).
A module authored outside the registry (a plate drawn from photos and measurements) is admitted
by `admit_module`: its plug and sockets name registered interfaces, each socket sits on a link of
its description, and one carrying no part moves nothing and has a positive mass on every link
that declares one (`tests/test_authored_module.py`). `module_to_dict` is its document, the one an
authoring keeps beside the module's files. An interface records its `BoltPattern` (holes, thread,
pitch circle, centring pilot) when the standard or drawing defining it is captured; ISO 9409-1-50
and the 1/4-20 camera thread are, and the SO-101's wrist camera seat (`so101-wrist`, two M3 8.1 mm
apart, measured on TheRobotStudio's wrist-roll STEP), offered as the arm's `wrist` socket. An authored
mobile base is admitted from its specs by `admit_base`: its description is their rendering, and its
wheels keep the undocumented drive that marks them not qualified for hardware; a chain is never an
authored module.

Every arm offers its tool flange as a socket, never a default gripper as part of the arm. A
vendor that ships an arm with its gripper in one file has its flange **fitted**: the socket
carries the gripper module, cut from that file by `Subtree` below the joint it hangs from, or
`AtLink` where the gripper's housing is itself the link the wrist moves (SO-101, StarArm102, the
RWH's palms). `MechanicalInterface.face` says where the two parts touch and which way is out,
because a vendor's frame is often elsewhere; `adapter_plate` refuses an interface whose face is
not captured. `tests/test_refit.py` puts a YUBI hand on every registered arm and lists the bodies
that have none. A build that keeps every fitted module renders the vendor's bytes, so no identity
moves; mating something else on a fitted socket cuts the fitted module out, which is a gripper
swap, and what is mated takes its place in the state order.
`tests/test_mechanical.py` holds that every fitted module is detachable (cut out and mated back,
every link sits where the vendor put it and the components are the same), that every socket
names the component that moves it, and that swaps compose: a Franka Hand on a UR5e's ISO flange,
a B601 gripper on a Piper through an adapter, a D435 on a wrist through a bracket, an SO-101 in
the humanoid's head's place. `composition.compose_build` makes any build a normal `Embodiment`
at runtime. A registered rooted build's committed description is its rendering by
`tools/compose_registered_urdfs.py`; `tests/test_assembly.py` fails when the two differ.

A drivable base is designed from its specs (`mobile_base.MobileBase`: footprint, deck height,
mass, payload rating, typed deck sockets, and a `Drive` that is differential or mecanum with its
wheel radius, track, wheelbase and limits). `MobileBase.module` is an ordinary module whose
description has a continuous joint per driven wheel and an inertia on every link, so arms mate
onto its deck plug to socket: `tests/test_mobile_base.py` composes four B601 arms on one, the
arm's plug being its base plate (`seeed-b601-base`). `Drive.wheel_velocities` and `Drive.twist`
are what a base driver consumes, twist in and wheel speeds out, inverse of each other. No base
motor is qualified, so the wheel axes declare `UndocumentedDrive` and no driver binds them.
`checks.check_build` then checks a build physically: collision between members at rest (a
refusal) and over sampled joint configurations (a warning), shared workspace between arms and
reach of a work surface (warnings), payload against a base's rating (a refusal), and the centre
of mass over the support polygon at rest (a refusal) and with the arms reaching together (a
warning). `tests/test_checks.py` holds it to an interactive budget.

`Subtree` keeps the cut joint under a `<joint>_mount` root, so a revolute hip still moves,
and `namespaced=False` keeps the source's names. The legacy Sentient humanoid upper-body
variants remain cut from their original vendor URDF, with five-joint arms and a D435 head.

The canonical `sentient-humanoid` is a **development candidate requiring human engineering
review**: the original pelvis, three-joint torso, waist, chest, legs, and humanoid head
with its D435, plus the corrected static body's seven-joint arm/gripper modules. The
original shoulder seats remain 272.381 mm apart; the corrected static body's span is
279.750 mm. The head uses its exact original CAD neck socket. No SO-101 neck or ZED
module is imported into this full-body candidate. Reusing the arm modules and restoring
the earlier head does not establish that the remaining assembly is correct.

The reusable shoulder seat includes the fixed pitch motor, mechanical stop and two holder
meshes that the corrected CAD owns on its chest, outside the moving arm subtree. The
static generator now separates those four visuals per side into fixed shoulder modules;
both the static assembly and full humanoid fit those same modules. The original shoulder
joint frames, axes and all retained link poses stay unchanged. The static chest keeps five
visuals, each mount four: all thirteen source chest visuals occur exactly once.

This split regenerates the entire separated chest and both mount inertials/collisions with
the existing convex-hull estimator at 600 kg/m³. The old single-hull estimate was 4.79762 kg;
the new chest is 3.77676 kg and the mounts 1.03173/1.03393 kg, total 5.84242 kg. The change
is an explicit change to a nominal simulation estimate, **not a measured mass correction**.
A convex hull of the union is not the sum of the component hulls. The full body retains
its original core inertials and gains the two mount estimates (2.06566 kg), without copying
the static table or chest. Earlier documents, URDFs and the old chest collision mesh remain
available under their original content identities.

For reproducible visual review, from this package with its numerical development dependencies:

```bash
PYTHONPATH=. python tools/review_humanoid_connections.py --output /absolute/new-review \
  --previous-urdf /absolute/previous-candidate/robot.urdf
```

The command refuses an existing output directory. It copies and verifies the portable asset
closure; writes the exact body/URDF identity, a relative-mesh viewer URDF, topology report,
1800-pixel front/side/three-quarter plate, source/before/after shoulder plate, and original
versus current ankle views. It uses owner FK and explicit visual-origin quaternions, never
collision proxies or a physics export. Display coordinates are zero, not calibrated Ready.
The November 8 review found all 59 links reachable through 58 joints. The inherited ankle
pair's sampled-vertex distances (17.2513/17.1120 mm) are identical to the original source;
they compare parallel linkage bodies, not the whole foot attachment. The visible rods and
foot seats remain present. Neither these samples nor a connected URDF tree prove mechanical
fit, clearance through motion, balance or physical qualification. Training remains on hold
until the owner reviews this candidate.


The 33-coordinate candidate has a new identity. Its original neck-yaw and head-pitch
URDF joints remain description-only, with no invented actuator bindings. Earlier
25-coordinate recordings retain their exact historical body and public URDF; the stale
28-joint MJCF is not the active simulation model. The composite URDF lives in the entitled
`sentient_humanoid/` directory, retaining BSD and proprietary source provenance. Inherited
arm ready references are not an accepted standing pose or full-body Ready. The static
clamp, table height, mass margin, unit calibration and torso tuning are not transferred.
Waist and leg drives are now documented from `humanoid_pkg`'s assignment table and
`sentient_can`'s motor list: hip pitch, hip roll and knee on the DM-J10010-2EC (`damiao_dm10010`),
hip yaw and torso yaw on the DM-J8009, and each ankle's and the waist's two joints on two DM4340
through a linkage (`LinkageDrive`: the motors are recorded, the map is not, so no driver opens
them). Every leg binding is provisional: its direction and zero are unmeasured. The full body's
torso, waist and leg `<limit effort velocity>` are rendered from those ratings
(`tools/compose_humanoid_rated_urdf.py`, `layout.joint_rating`) in place of the CAD's
`effort="10" velocity="1.0"`. What is datasheet and what is not: peak and rated torque, rated
speed at 24 and 48 V and gear ratio are Damiao's published figures, and each motor runs at its
rail's speeds: the owner's word (2026-11-16) puts the whole leg and the big motors (torso yaw)
on 48 V and the small ones (waist pair) on 24 V, recorded as `ActuatorBinding.supply_volts`; a linkage's joint effort (both
motors at a unit lever ratio) is an upper bound, not a measurement; the DM10010's rotor inertia
is unpublished and unmeasured, so a simulation profile states the armature it assumes
(`nominal_mujoco.rated_joint`), and the exporter refuses a nominal joint stronger than its drive.
Three ranges that look wrong to a human-motion retargeter are the robot's, checked 2026-11-16
by forward kinematics: both hip rolls abduct at a positive angle (the right roll's R_x(pi) origin
sits under the right pitch's R_y(pi)), so one range serves both legs; the arm modules' elbow
zero is its forward stop (forearm level, 90 deg bent, the static upper body's Ready comment),
and its range swings the forearm through straight to about 80 deg behind; the left upper-arm
yaw's -293.53..46.24 deg against the right's -138.72..158.12 is the joint-limit donor's, as
`source/static_upper_body_integration.md` lists, with hardware zeros still unproven. The arm limits
are the table robot's commandable ranges, so they change only with bench evidence.
Training promotion is held pending human engineering review; full-body dynamics, bus compatibility and physical operation remain
unqualified. The separate table-mounted upper body retains its own SO-101/ZED head.

`sentient-static-upper-body` is a different robot: a yaw torso with two seven-joint
arms, parallel grippers and an SO-101 neck carrying a ZED camera, clamped to a table edge
(`MountKind.CLAMP_EDGE`): it faces out from the table, so the table ends at its clamp plate's
front (`SupportEdge(POS_X, 0.0549)`) and lies behind it. Its description is `tools/compose_static_upper_body_urdf.py`'s
rendering of `source/static_upper_body.urdf`, the description its operator selected, kept under `source/`
with `humanoid_pkg`'s hardware profile. That profile (models, CAN ids and signs for the arms)
is the body's actuator bindings, and `tests/test_static_upper_body.py` holds the two equal; the
rendering keeps the source's limits (both wrists' in their motors' coordinates), estimates mass
and collision from the meshes' convex hulls, and adds the ZED's frames, which
`tests/test_static_upper_body.py` re-renders byte for byte. Its masses are
estimates, so it is a development body.

`sentient-bimanual-arm-d405` (Sentient Bimanual Arm) is the development
configuration with two seven-joint arms, two B601-DM jaws, D405 wrist cameras and
a fixed overhead D435. The torso occupies the first state slot and remains
uncommissioned. The description preserves the mirrored left elbow travel and
the wrist transforms. The [offline commissioning procedure](drivers/sx-embodiment-commission/README.md)
keeps unit calibration and guidance with the assignment. This body has its own
identity and inherits no tool-point qualification from the static upper body.

Observation and controller semantics are owned by `sx-actions`, which depends on this
package and derives spaces from the complete object:

```python
from sx_actions import embodiment_spaces, joint_position, observation_space

observation = observation_space(robot)
observation.state_shape       # (12,)
observation.image_shapes      # each named camera's native raster
observation.cameras           # optics, modality, frame and rate
commands = joint_position(robot, control_hz=30)
commands.channels             # exact component, coordinate, unit and bounds

inventory = embodiment_spaces(control_hz=30)
# Every known definition, including development records, with kind,
# collection_method (UMI/Ego/Teleop when declared), spaces and blockers.
```

A declared space does not establish a simulator, and a qualified direct drive names its
driver only through its bus (see [Drivers](#drivers)); whether a body runs on a given station
is checked by the execution owner against the exact body and requested interface.

Schema v16 stores one topologically ordered component graph plus nominal rates,
content-addressed assets, and independent per-axis observation and actuation facts. Every
articulated chain (arm, torso, head, leg, lift) is one `ChainSpec`; the `Limb` it serves is
a fact of its mount, from which its channel kind and capabilities derive, so one design can be
an arm on one body and a head on another. Every component names its mount frame, and that
frame is a link of the description with the chain's joints below it: `tests/test_model_laws.py`
composes every registered body to prove it. A joint axis may be observed through actuator
feedback, a vendor interface, or an encoder and may be driven directly, through an integrated
controller, passively, through a linkage of several tested motors (`LinkageDrive`, whose map
no driver has), or remain explicitly undocumented. A qualified direct drive binds an
`ActuatorModel` on an `ActuatorBus` with its chain address and its design drive map (`sign`,
`reduction`); a motor's zero is measured per unit and is joint calibration, never a design
fact. Cameras name their product by id in the open registry `sx_embodiments.cameras`, so a new
camera is a record, not a schema change. State order, camera bindings, capabilities, arm and
gripper convenience views, and the ID are derived from those facts.

Physical sites are declared on their carrying module as `BodySite(name, component_id, link,
pose=Pose())`. Their names are open and a body may have any number. `robot.sites` retains the
sites; `robot.site("left_wrist")` refuses a missing declaration. The pose is the rigid
`link_from_site` transform in metres and radians. `site.transform(Kinematics.of(robot.urdf_bytes),
frame, positions)` uses the authoritative joint tree to compute `frame_from_site`. Module builds
and complete-body composition preserve site names, component ownership and link namespaces.

A site is a physical frame, not evidence of an observed trajectory. Quest ego declares a head;
UMI declares its actual hand attachment sites; neither fabricates elbows or a chest from camera
presence. Robot wrist/elbow sites are the explicitly named vendor link origins, not calibrated
tool centres. G1 has pelvis and ankle sites; a ground footprint is a runtime projection, not a
rigid offset from its moving pelvis. The body states which of its frames fills each role of a
motion (below); `sx-actions` owns the motion itself: reference frames, missing observations and
controller correspondence. Historical documents migrate with no sites;
reading them does not authorize execution against the newer body's sites.

`sx_embodiments.anatomy.anatomy(robot)` is the one derived view a program is written over, the
same for a registered body and a cell composed a moment ago (`sx.anatomy/v1`):

- `hands`: each tool with its side, its arm, every movable joint from the root to it, its tool
  point, its gripper's joints with `travel_m`, `aperture(positions)` and
  `drive_at(aperture_m)`, the cameras riding it (`views`), and whether a person carries it
  (`held`, and `tracked`, the frame their tracked device holds).
- `gazes`: the cameras on no hand that are turned together, with the joints that turn them
  (`active` when a joint or the person wearing them turns them) and
  `ray(kinematics, positions)`, where they look from and along in the root frame. A camera
  nothing turns is a fixed view, a gaze of its own; `gaze` is the one a program aims, and is
  `None` when a body has several and none of them turns.
- `groups`: each component's description joints in state order, and `ready`, a position for
  every joint that has one: the work-ready position its chain declares, else the position
  nearest zero inside its limits. Ready is total, so every frame can be placed at it.
- A jawed hand's `grasp`: the frame, in the hand's own frame, at the point it grasps with `x`
  the way it approaches and `y` the line its jaws close on. For jaws that turn on a hinge, `x`
  lies in the plane they swing in, wherever the mount is. Two hands with different tool frames
  correspond by it (law L10 in `docs/ABSTRACTION-LAWS.md`); a hand with no jaws has none.

Nothing is read from a link's name. A program asks for `anatomy(robot).hand("left")` and gets
the same answers on an SO-101, a humanoid and a mixed cell. `Kinematics` carries each joint's
`limit` (lower, upper, effort, velocity), so no consumer parses the description for limits.

`sx_embodiments.urr.roles(robot)` is the body's own answer to "which of your frames is which
part of a motion?" (`sx.urr-roles/v1`). A task-space motion describes a body by a few poses: each
hand, its wrist and elbow, the chest, where the body stands and where it looks. A person, a
handheld rig and a robot can all produce those poses, so one motion is recorded from any of them
and asked of any other. Each `Role` names its `part`, the `link` it rides on, its pose in that
link, the hand it belongs to and its `source`:

| Role | Declared by | Else derived as |
|---|---|---|
| `<hand>` (`left`, `right`, else the component) | | the hand's tool point |
| `<hand>_wrist` | a `wrist` site on the hand's own chain | the link the tool is mounted on |
| `<hand>_elbow` | an `elbow` site on the hand's own chain | the arm joint farthest from both shoulder and wrist |
| `chest`, and any other site by its own name | a body site | nothing: a body without one has none |
| `footprint` | | a mobile base's link, else the root of a body fixed to the world |
| `look` | | the body's gaze |

A body fills the roles it has and no others: a tabletop arm has no chest, a headset no hand, a
handheld gripper no elbow, and a body that walks or is carried no footprint, because where it
stands is observed. `roles(robot).role("left_elbow")` refuses by name with the roles the body
does fill. [`docs/ABSTRACTION-LAWS.md`](docs/ABSTRACTION-LAWS.md) states what this interface
promises and proves it; `tests/test_abstraction_laws.py` holds every registered body to it.

Controller semantics stay in `sx-actions`; one embodiment can expose several action interfaces
without changing hardware identity. Runtime status belongs to episodes or sessions, not the
nominal embodiment.

## Calibration and robot instances

What was measured about one physical unit is kept apart from the design
(`sx_embodiments.calibration`), each calibration identified by the digest of its
`sx.calibration/v1` document and carrying its method, time, residual and evidence. Five kinds
are read here; any other is carried whole as an `OtherCalibration`, on
`resolve(...).others`, and applied by nothing:

- `CameraUnitCalibration`: one camera unit's intrinsics at one raster.
- `RigidCalibration`: one transform between two links of a body, absolute or a correction of
  one exact description's own transform (mount corrections, hand-eye, stereo pairs, depth to
  colour).
- `JointUnitCalibration`: one actuator or encoder unit's zero, direction and measured range.
  Every driver applies `actuator = sign * direction * (joint - zero_offset) * reduction`, the
  unit's zero and direction entering at the one Rust seam `BoundAxis::calibrated`; unmeasured
  they are `UNCALIBRATED_ZERO` and 1.
- `ActuatorUnitCalibration`: one motor's own friction, rotor inertia and torque constant,
  measured on a bench at its output shaft. It names the motor, so it holds on whichever joint
  that motor is installed.
- `DynamicsCalibration`: one robot's identified link inertials, and each identified joint's
  rotor inertia and friction, valid for the description it was fitted to and any that differs
  from it in nothing the fit depends on (`redescription.still_describes`). A robot
  carries several on disjoint links and joints, one per arm. Each joint may name the `actuator`
  that drove it when it was measured.

**Friction is any model.** A joint's friction is a `kind` and that kind's own parameters
(`sx_embodiments.friction.FrictionModel`). `register_friction(kind, reader)` teaches a process a
kind from any package. A model of a kind nobody registered is still read, written and
identified like any other. Evaluated, it has no answer (`UnknownFrictionError`) and is never zero
friction, so a robot sets a calibration of that kind aside. `bam` is the kind shipped here,
Rhoban's BAM models M1 to M6 (`BamFriction`), and the only one a station's driver evaluates, with
a Stribeck exponent of at least 1. `driver_refusal(fit)` says why that driver
(`sx_embodiment_drivers::DynamicsCalibration::parse`) cannot read a fit that holds.

**A fit has one stored form**, so the same numbers have one id. BAM's terms are written flat beside each joint,
which every station reads, when that says all of every joint. A fit with a quadratic term, a Stribeck exponent
below 1, another kind or a joint's `actuator` names every joint's friction by `kind` and `parameters`. Of these a
station's driver reads only the quadratic terms, and only one that has said it reads friction kinds. Both forms are
read; one document never mixes them.

A BAM parameter file is read with `sx_embodiments.bam.BamParameters.read(document)` and written with
`to_dict()`. Keys this package does not model are kept as given, so the round trip is whole, and a
BAM model it does not know is a friction kind of its own (`bam.m7`). `bam_identified()` is every file
upstream ships, at one commit, and both evaluators are tested against upstream's own numbers for all
of them. To follow a newer commit, run [`tools/mint_bam_parity.py`](tools/mint_bam_parity.py), which
rewrites the files and the numbers.

**Gravity and friction compensation** ask one object, for a design or for one robot
(`sx_embodiments.dynamics`, with the `calibrate` extra):

```python
dynamics = BodyDynamics.of(body, resolve(body, configuration, calibrations))
held = dynamics.gravity(positions)             # each joint's torque to hold this pose
dynamics.friction({"left_elbow_pitch_joint": FrictionState(velocity=0.3, motor=4.0, external=-3.8)})
dynamics.inverse(positions, velocities, accelerations)  # everything a motion needs
held["left_elbow_pitch_joint"].inertials       # {Source.ROBOT_FIT}: this robot's fit
```

Without an instance it answers from the description's estimated inertials and says so
(`Source.DESCRIPTION`). A joint whose friction nobody stated has none in its torque, and its
`friction` source is `None`. A description that gives nothing a joint carries any mass has no
answer (`NoInertialsError`).

**A joint and its actuator** (`sx_embodiments.relationships`). A robot may be known only as a
whole, only by its motors, or both. A joint's friction, and its rotor inertia, are each the first
of these that states one:

1. the fit made in place on this robot, unless the robot set it aside or another actuator has
   driven the joint since. A zero in it (every friction term, or the rotor
   inertia) states nothing: its recordings did not show the number;
2. the installed motor's own `ActuatorUnitCalibration`;
3. what is known of its product, `ActuatorFacts`;
4. nothing: unknown, never zero.

```python
relations = resolve(body, configuration, calibrations).relationships(body)
joint = relations.joint("left_elbow_pitch_joint")
joint.actuator.unit             # the motor in it, or None
joint.friction.in_force         # the source used: its value, calibration, unit and identity
joint.friction.considered       # every source, each with a `Standing`: why it is used or not
joint.friction.actionable       # the one in force, if it was measured on the installed motor
```

`relations` also holds each camera with its unit, lens and measured mounts, each component with
its unit, joints and measured edges, and whose inertials each link has.

- *Through the drive map.* The second and third are stated at the actuator's output shaft. With
  `ratio = sign * direction * reduction`, the shaft turns at `ratio * velocity`, its torque reaches
  the joint times `ratio`, and its inertia times `ratio²`. The law is evaluated at the shaft, so
  this holds for a friction of any kind. A joint with no documented drive map takes neither.
- *Speed* is a fact of the design: `joint_speeds.joint_speeds(body)` gives each joint's, from its
  motors' rating first, then the description's `<limit velocity>`, else unknown. URDF requires a
  velocity, so some descriptions write one nobody knows. `joint_speeds.STAND_INS` names those
  numbers, and none is taken for a limit.
- *A replaced actuator* sets aside the joint's fitted friction and rotor inertia
  (`Standing.ACTUATOR_REPLACED`). The fit's link inertials stay: a replacement of the same product
  weighs what it replaced, and another product is another design.
- *What may be acted on.* What is in force serves simulation and display. A controller uses only
  `actionable`, a number measured on the very motor installed. A fit that names no motor, one
  matched only by bus address (`<bus serial>/motor/<id>`, where a replacement answers too) and a
  product's facts are in force and never actionable.
- *A product* is an open name. `register_actuator(ActuatorFacts(...))` states one from any package.
  `ActuatorModel` stays the closed list of motors a driver may move. A tested model's rotor inertia
  comes from its `ACTUATOR_RATINGS`. The 13 motors BAM identified ship with friction, rotor inertia
  and torque constant (`actuators.BAM_PRODUCTS`), as BAM's M6: it is the whole law, the least BAM
  asks a contributed motor to have, and BAM publishes no error per model that would rank a smaller one
  first (`bam.DEFAULT_VARIANT`). An STS3215 comes in a 7.4 V and a 12 V version with different
  friction. `feetech_sts3215`, which the SO-101 and the static upper body name, does not say which,
  so it has none until the installed motor's record names `feetech_sts3215_7_4v` or
  `feetech_sts3215_12v`.
- *A fit the robot set aside* stays in the list as `Standing.SET_ASIDE`, and its reason is on
  `resolve(...).set_aside`.
- *A product registered with a friction nothing computes* keeps its rank, and is refused when
  evaluated: register the kind it names.

A station does not rank sources: it feeds forward the fits it is given, whichever motor is
installed, and its parser has no `actuator` field. It loads no fit made against another
description. `redescription.still_describes` is that rule: the fit names the body's description, or
a kept earlier one (`_by_digest/`) that differs in nothing the fit depends on. `resolve` and
`with_dynamics` set a fit aside by the same rule.

**No calibration refuses a robot.** `resolve(body, configuration, calibrations)` uses, for each
quantity, the newest calibration that holds, and the design's value where none does. Every other
one is a `SetAside` on `set_aside`, with its reason in plain words:

- *Alone first.* One that measured a part not on this robot, another description, a camera raster
  the body does not record, a travel outside the joint's own, an edge across a moving joint or a
  friction nothing here computes is set aside by itself. So is one dated in the future, and one the
  record names and nobody supplied (`calibration` is `None`). A fit that names no bus it was made
  on may be another robot's: it is set aside on an `identified` one, which the caller says.
- *Then together.* Of two that cannot both hold (one slot, one edge, one joint's friction, rigid
  edges that fit no single tree) the one measured last is used, and a dated one before an undated
  one. Of two with one date, or none, neither is used.
- *A fit is one unit*, and so is a reference model fit with the trimmed fit it was certified beside.

`in_use` is the configuration with only the calibrations in use, which is what a driver runs. What
`resolve` does refuse is a record of parts for another body, or for a place this body lacks. A
document that cannot be read is refused by its parser (`calibration_from_dict`), so a caller
sets that one aside alone. `dynamics_refusal` and `frame_refusal` answer for one calibration, and
`dynamics_set_aside` for one robot's fits.

`resolve(...).body(body)` is the built robot as one body, for whatever reads a body
(`anatomy`, `Kinematics`): its added cameras are on it, measured edges stand in its description,
and each joint's limit is the design's narrowed to the travel measured on it. It is a view: units
and calibrations stay bound to `body`.

**A camera added to one robot** is part of its configuration, not a new embodiment:

```python
cell = AddedCamera("cell", module, "gripper_link", Pose((0.03, 0.0, 0.05)))
configuration = RobotConfiguration.of(body.id, {Slot(SlotKind.CAMERA, "cell.color"): serial},
                                      calibrations, (cell,))
anatomy(resolve(body, configuration, calibrations).body(body)).hands[0].views  # ("cell.color",)
```

Any camera module stands on any link of the body's description. Its cameras are named
`cell.<camera>`, its links `cell/<link>`; a name the body has, a link it lacks and a module that
is not only sensors are refused. The configuration writes the module's id, and
`RobotConfiguration.from_dict(document, modules)` looks it up, in the registry by default. Where
the lens stands once measured is an `ABSOLUTE` rigid calibration onto the camera's frame, since no
description places it to be corrected; its lens is an ordinary camera unit calibration. Every
document of the robot names the registered body, dynamics stay bound to its description (so an
added camera's mass is in the gravity torque only once the arm is identified carrying it), and a
configuration that adds no camera has no `cameras` field.

`resolve(body, configuration, calibrations).kinematics(body)` is the built robot's tree: the
description with every rigid edge in use in place (an absolute measurement replaces the
design transform, a description correction is composed on it), placed from the root outwards.
An edge set aside stands as designed. Tool points, hand-eye and camera mounts of one unit are
read from it like any design pose.

A cell takes its members' instances: `compose_instances(cell, {"left": MemberInstance(
configuration, calibrations)}, units=..., calibrations=..., cameras=...)` returns the cell's
configuration and calibrations; a camera added to the member `left` as `over` is on the cell as
`left_over`. Unit slots are filled under the member's name, a unit's own calibration is
the same document, and a member's rigid or dynamics calibration is carried onto the cell's
description with the member document's id as sealed evidence. One the member set aside keeps the
description it names, so the cell sets it aside too. `units` and `calibrations` add
what belongs to the cell itself: a member module's serial, and where a member was measured to
stand. An instance of another body, a module, or a slot filled twice is refused.

A driver opens a built robot from its instance: `drive_document(body, resolve(...))` renders
`sx.instance-drive/v1`, each driven joint's zero and direction in state order, and
`sx_embodiment_drivers::InstanceDrive::parse(document, instance)` reads it only for the robot
instance the caller is configured as, so another unit's zeros are refused;
`BodyBindings::calibrated` then refuses a drive of another body. Every Damiao opener takes one.

What a built robot streams comes from the same resolution: `sx_embodiments.media.media_document`
renders `sx.media-plan/v3`, one track per declared or added camera with its resolved optics and mount
(the description's joints from root to mount link, and its pose in the root when they are all
fixed, or the independent joints it rides on), a `MediaRig`'s declared
stereo pair as one track left then right, its fitted microphones, and every declared inertial
sensor (an `InertialSpec` part: the product, what it measures, its axes at `mount_from_sensor` in
the link it is mounted on, placed like a view, and the unit the instance put in its slot).
`sx_embodiment_drivers::MediaPlan::parse(document, instance)` reads it for one robot instance,
and a camera, microphone or IMU adapter implements `FrameSource`, `AudioSource` or
`InertialSource` for one planned track or sensor. `sx_embodiment_drivers::kinematics::Chain::pose` evaluates a view's rendered chain at
joint positions exactly as `Kinematics.pose` does, so a station places a camera on moving joints
without reading the description. `tools/render_driver_bindings.py` renders the crate's
`media-plans.json` fixture and `media-poses.json`, seeded mount poses from the description that
the chain evaluation is held equal to.

What a viewer draws comes from the same description. `sx_embodiments.render_pack.build(robot)`
(the `render` extra, NumPy) renders a **render pack** (`sx.render-pack/v1`): `robot.urdf`, the
description's exact bytes; `pack.glb`, one glTF scene whose root `urdf_root` turns URDF Z-up into
glTF Y-up over one identity node per link, named exactly the link, holding that link's visuals in
its own frame (box, cylinder, sphere and capsule tessellated; STL, OBJ and COLLADA meshes read,
COLLADA with its node transforms, unit, up axis and material colours; decimated to a triangle
budget; URDF colours win); a description with no visual at all is drawn from its collision
geometry, so every body the registry describes draws (`tests/test_render_pack_every_body.py`); and
`pack.json`, both digests, per-link triangle counts, the tool points by side and every link's
axes and roles. A viewer sets each link node to its pose in the root frame. `sx_embodiment_drivers::kinematics::Tree`
parses the URDF once, lists the joints that place it with kinds and limits (`Tree::joints`), and answers every link's pose (`Tree::link_poses`), mimics folded onto their
leader, so a headset needs only joint positions. `tools/render_packs.py` renders the committed
packs under `render_packs/` (the static upper body at 150k triangles, the YUBI hands at 60k) and
the crate's `tree-poses.json`, Python's poses at seeded positions that `Tree` is held equal to.

A body with collision geometry also gets `collision.json` (`sx.collision-proxies/v4`,
`sx_embodiments.collision_proxies`): one to three capsules per link, fitted to contain every
vertex of its collision meshes; each link's convex pieces (hulls of its triangles cube by
2 cm cube, to the millimetre), which a solver measures only where capsules touch, so a
capsule bulging past a bracket's corner flags no contact the parts do not make; and the link
pairs a self-collision check skips (at most two
moving joints apart, or overlapping at the zero pose), and the surface it stands on from its
declared base mount (the mount frame's z = 0 plane, solid below up to the support's declared
edge, or everywhere within reach when it declares none). `drivers/sx-embodiment-ik` reads the
pack's URDF and proxies and solves one constrained QP differential IK per tick: tool poses and a
camera look-at, under joint limits, speed and acceleration caps, self and table collision. The
station runs it as the authority and the headset links the same crate for its ghost.

Every tool a body carries says how it grips (`sx_embodiments.tool_frames`, the `render` extra):
each gripper, and each arm carrying none, is a `ToolFrame` in a description frame (the gripper's
mount, the arm's last link) whose grip is `Jaws` (parallel, or a single moving jaw against a
fixed one: the unit closing line, the approach normal to it, the grasp point) or `NoJaws` with
its reason (`multi_finger_hand`, `bare_flange`, `device_undescribed`, `jaws_undescribed`,
`no_jaw_motion`), never a guessed axis. One rule for every body: the jaws are what the
gripper's joints move, read from their collision geometry, or their visual geometry where they
have none; the approach runs from the mount, or from the jaws' hinges where the mount frame is
drawn at the fingertips; the closing line is their relative velocity at the grasp point as they
open (a prismatic jaw's axis, a revolute jaw's motion across its hinge), parallel jaws' signed
largest-component-positive and a single jaw's from the fixed jaw to the moving one.
`tests/test_tool_frames.py` holds every body in both registries to it, and parallel jaws to
the line between their open fingertips within a degree. `pack.json` carries the tools, and
`sx_embodiment_ik::Body::tool(frame)` states one in any frame riding rigidly below its own (a
`*_gripper_tcp`), with `Jaws::closing_normal_to` for a solve's own approach.

Every frame of a body declares its axes and its roles (`sx_embodiments.frames`, the `render`
extra, over the frames kernel `sx_geometry.frames`). A body's registry module declares which way
it faces, its `front` along the root link (`POS_X` for a REP-103 base; the RWH, the Quest head
and the Quest room face `POS_Y`), so the root link's axes are the body's facing (`FLU`, `RFU`).
Every other link is `FLU` on its own facing, and a link the description marks `camera_optical`
is `RDF`, turned from its camera's body by the one computed `assembly.OPTICAL_RPY`. Roles come
from the component graph, never a name: `tool` (each tool's frame, as above), `head` (a head
chain's last link), `view` (a camera's frame) and `sensor` (any other sensor's). `pack.json`
carries every link's axes and roles as `frames`, and `tcp_frames` (each side's tool point: the
link at a jawed tool's grasp point, on the side `frames.sides` places it) instead of a
`*_gripper_tcp` suffix. Derived is not checked: `tcp_frames` (what teleoperation drives) is
filled only for a body whose definition carries `tool_points_checked`
(`sx_embodiments.tool_points`: who checked the tool points on its hardware, when, how, and the
evidence; outside the id like `front`); every body's derived points are `tcp_candidates`, drawn
and never driven (`tests/test_tool_points.py`; the bench procedure is the `robot-bench` skill's).
`tests/test_frames.py` holds every body in both registries to declare a
front its geometry agrees with (two tools part along its left; a camera not on a tool looks
ahead, upright), every camera to be a `view` on an `RDF` frame and every tool a `tool` frame.

A `RobotInstance` is one labelled physical asset. Commission its UUID once and read it back
when its body, gripper, camera, compute host or measurements change. A `RobotConfiguration`
places serials into an immutable body and selects exact calibration documents. Fleet keeps
the binding and the configuration in every named directory. Two robots may share a
configuration. Historical `sx.robot-instance/v1` bytes still identify the driver configuration.
There is no way to infer a physical identity from them.

```python
from sx_embodiments.instance import RobotInstance, RobotConfiguration, resolve

robot = RobotInstance.commission()
configuration = RobotConfiguration.of(body.id, placements, measurements)
resolved = resolve(body, configuration, measurements)
binding = robot.binding(resolved.instance)
assert RobotInstance.from_binding(binding, configuration) == robot
```

The registry owns placement, endpoint binding, camera resolution, rigid frames, dynamics
checks and the hand-root pivot to TCP correction. A TCP point supplies translation alone.
Only the caller with verified unit provenance can associate it with an encoder.
`measurement_sources` compares input observations across serials. `measured_values`
compares model values independently of the serial and time. Neither is a certificate.

Every slot `resolve` leaves unmeasured is the design's, labelled nominal. Neither object moves
the embodiment's id. Calibrations recorded before these kinds keep their sealed bytes, and their
readers parse them into the kinds with the sealed document as evidence;
`tests/test_calibration.py` resolves every registered body through an instance.

The solvers that measure those kinds are `sx_embodiments.calibrate`, behind the `calibrate`
extra (NumPy, SciPy, OpenCV); `sx_embodiments.dynamics` and the ego retargeter share its
rigid-body tree, and the bare registry imports none of it. `solve_intrinsics`
fits a camera unit's lens from checkerboard or ChArUco views, dropping a view only when the
fit names it ill-conditioned or it is the worst and over the limit. `solve_mounts` places
cameras on the links that carry them from views of a target another link holds, with every
view's carrier-from-holder transform known: one model covers eye-in-hand, eye-to-base, a head
camera watching a target in the hand and a tracked rig watching a static board, cameras that
saw the same target are solved together, and a checkerboard's half-turn ambiguity is resolved
per view. `measure_intrinsics` and `measure_mount` bind both to a robot instance: the unit is
the one the instance places in the camera's slot, the raster is the body's, and each view's
transform comes from forward kinematics over the body's own description at the joint
positions recorded with it (`sx_embodiments.kinematics`, the one URDF chain reader). A
measured mount is a correction of the description's transform from the camera's carrier link,
which `resolve` then accepts; `tests/test_calibrate.py` recovers known lenses and mounts,
including the humanoid's head camera through its instance, and holds every declared camera
calibratable.

A stored document of any earlier schema is read with `migrate(document)`, which runs the chain
of pure converters (13 → 14 → 15 → 16) and returns one verified identity edge: the id the bytes
carry and the body they read as today. A converter changes only what its schema changed and
refuses what it cannot carry (a schema-14 design zero other than 0) rather than dropping it.
A schema bump snapshots every published body into `sx_embodiments/historical/` in the same
change, and `tests/test_model_laws.py` reads every one of them.

External-corpus ingest starts from a registered object and replaces only its verified asset
bundle:

```python
from sx_contracts import ProvenancedAsset
from sx_embodiments import Embodiment, embodiments


def bind_external_assets(
    assets: tuple[ProvenancedAsset, ...], urdf_bytes: bytes
) -> Embodiment:
    return embodiments["franka"].with_assets(assets, urdf=urdf_bytes)
```

The caller supplies provenance-bearing, content-addressed assets and exact URDF bytes; the registered component
semantics remain authoritative. A mutable URL is a location, not asset identity, so ingest
boundaries hash bytes before producing an `AssetRef`.

## Drivers

This repository holds actuator drivers as Rust crates under `drivers/`, one per bus, in one
Cargo workspace pinned to the station's toolchain (`rust-toolchain.toml`).
`drivers/sx-embodiment-drivers` is the surface each implements: `ActuatorChain` drives the
actuators an axis's `ActuatorBinding` names, indexed in the body's native state order, each
failure classified as a `ChainFailure`, and a stop becomes a `ProvenStop` only when every
actuator answered stopped. A body spanning two devices or buses is one `Composite` chain, or,
when its buses are read from its bindings, one `Chains` of any number; `can::SharedCanPort` lets
chains take turns on one bridge. `Governor` wraps any chain with a per-axis speed bound (each
command slewed from where the body rests, `last_observed`, inside the chain's range widened to
where each joint is now, so a joint resting outside is held or brought in, never sent further
out) and a tracking-error bound that
stops the chain and latches a fault when the body does not follow; the limits are the
operator's to pass. The station drives every body through this trait and names no vendor.

**A stop holds what would fall.** `ActuatorChain::stop_holding` leaves each axis as its
`Rest` says: `Hold` keeps torque on at where the joint stopped (zero velocity, its gravity
torque as feed-forward), re-sent by the caller every tick through `keep_holding`; `Release`
disables it. Which one is derived, never listed per body (`sx_embodiment_drivers::rest`): a
joint falls when released if its actuator has no holding brake (`ActuatorRating.holding_brake`,
false for every product rated today) and the description's gravity torque at the measured pose
is more than half its identified sliding friction (`RestModel`; breakaway friction at rest does
not count); without a model every brakeless joint under torque is held, and so is a joint with
no reading (released only once its caller sees it silent). A governor fault holds every joint
where it is, and so do the bench tools' ends (`Governor::hold`, `hold_until_released`): only
`AtEnd::Release` or a person's second Ctrl-C disables torque. A bus whose link fails never stops
another bus's holds (`Chains`, `Composite`), and a joint already held keeps its first hold. A held
motor is watched against its rated thermal limit and torque (`rest::heat`, `rest::effort`). A
plain `stop` still releases everything: what a deliberate Park ends with at its rest pose.

**A Stop ends an enable between motors.** The caller gives a chain one flag
(`ActuatorChain::heed_stop`), and every chain reads it before each actuator it enables: a Stop
called while a body is enabling waits for the one motor each bus is on, not for the group. The
command fails and the caller stops the chain. The Piper's controller enables all its channels
with one frame, so there the flag is read before that frame.

A bus crate is a translation of its vendor's own driver — the same structure, names, frames,
clamps and command order — pinned to transcripts recorded by running that driver, with each
departure listed in the ported module's header. A crate that composes a known body embeds the
bindings `tools/render_driver_bindings.py` renders from the registry (`drivers/<crate>/bindings/`)
and parses them with `BodyBindings`, so no joint bound, address, model, sign or reduction is
spelled in Rust; it adds only its vendor's controller configuration, keyed by joint name. A
joint's zero is the unit's calibration, applied at one seam (`BoundAxis::calibrated`) from the
robot instance's `InstanceDrive`; a nominal instance carries `UNCALIBRATED_ZERO`. Only directly
driven joints are rendered: a joint driven any other way (the humanoid's waist linkage) is in no
driver's chain. Every rendered axis names the port its bus is commissioned under
(`ActuatorBinding.port`, or its bus kind's default: `can`, `serial`, `dynamixel`), so a body on
several buses (the static upper body's Damiao CAN bus and Feetech `neck`) is opened port by
port, each bus by its vendor's crate. A serial servo's `LeRobot` calibration is per unit
(`sx_embodiment_drivers::lerobot`), shared by the Feetech and Dynamixel crates.

Every body opens one way, from `drivers/sx-embodiment-bodies/bindings/registry.json`: every
driven body's bindings in one file, the only bindings `sx-embodiment-bodies`' opener (what the
station opens through) reads; only the B601's own opener still places its arm and gripper from
its crate. A crate's own bindings file serves its standalone functions (`so101::open_so101`,
the humanoid's), which nothing opens a station body through, and is a golden the registry's
document must equal
(`registry_is_the_one_source` in `sx-embodiment-bodies`); its constant contributes only its
vendor's controller configuration (servo setups, motor gains), found by the body's registry
name and port. A composition that repeats a part on one bus kind (the bimanual SO-101's two
arms, each servos 1 to 6) is split into a bus per chain, named by the chain's root and the port
it repeats (`left_arm_serial`), and its joints are named as its description names them
(`left_shoulder_pan`): `sx_embodiments.buses.driven_axes`, from the composition alone, so no id
changes and a body that reuses no address renders as before. Each joint of a body no crate
configures names its twin (`of`): the same part's same joint on the same drive (part, joint,
model, bus, port, id, sign, reduction) in a body a crate configures, and its bus is opened with
that configuration and given back its own names (`BodyBindings::configured_by`). That is the
bimanual SO-101 (its arms are SO-101s) and also any body built on another's module whose drives
match it exactly: the full humanoid and the upper body with grippers open with the humanoid
upper body's gains. A matching registry is not proof that a robot's payload, wiring or
firmware match: no body moves without the same gate every body passes. The station opens a
real robot only from its commissioning (its ports and serial-servo calibrations, written by a
person commissioning that unit), at the bring-up speed cap until a person raises it; a twin
skips none of that. `tests/every_body.rs` opens every body in the file on simulated buses and
holds each axis to its own joint, port and calibration. The B601-DM compositions are refused:
the B601's arm and gripper bridges are its opener's, not the registry's, until the registry
carries them.

| Crate | Bus | Vendor driver it translates | Consumer |
|---|---|---|---|
| `sx-damiao-can` | `damiao_can` | Damiao's `DM_CAN.py` ([kit-miao/motor-sdk](https://gitee.com/kit-miao/motor-sdk) `fb0e9fc5`; by cmjang, MIT) | `sx-embodiment-bodies`, over `b601::open_b601` and `body::DamiaoBody::open` (a body's Damiao axes on one bus: the humanoid and static upper bodies) |
| `sx-piper-can` | AgileX PiPER CAN | AgileX's `piper_sdk` 0.6.1 (MIT) frame layouts | `sx-embodiment-bodies` through `PiperChain` and `GuardedPiper` for commissioned and simulated links |
| `sx-fashionstar-uart` | FashionStar UART, read only | `fashionstar-uart-sdk` 1.3.12 (MIT) packet layout | `sx-embodiment-bodies` through `Leader` and `StarArmLeader` (the StarArm102-LD leader: fresh, complete, calibrated reads; no write is encodable) |
| `sx-embodiment-bodies` | any of these | none: it opens a registered body from its `InstanceDrive`, the station's `sx.station-commissioning/v1` (port name to the bridge's USB serial, or a board CAN interface's name) and, for serial servos, their `ServoCalibrations`. The B601-DM keeps its own opener; every other body is split into one bus per port and each bus opened by its vendor's crate (`DamiaoBody`, `FeetechBody`, `DynamixelBody`), composed as one `Chains`. A port the registry marks provisional (`ActuatorBinding.provisional`: the static upper body's neck and grippers) is left closed unless a supervised bring-up opts in through `open_with` and `OpenOptions::allow_provisional`. A port whose every joint commissioning puts out of service opens no bridge, and its axes stay in the body as unavailable data. Two CAN ports on one serial share a bridge; a serial bus shares none. Feature `usb-serial` finds USB2CAN bridges and serial-servo adapters by serial in sysfs (through [`serialport`](https://github.com/serialport/serialport-rs), MPL-2.0), feature `socketcan` finds `SocketCAN` interfaces by their adapter's serial, feature `zlg` opens ZLG USBCANFD channels named `<USB serial>:<channel>` in userspace; `system::SystemPorts` looks a commissioned identity up across every transport compiled in, opens the one bridge carrying it and refuses two (`OpenError::Ambiguous`), so the station names no transport. One process owns a bus, enforced here, not by whoever runs a tool: every transport opens its device exclusively (a tty by `TIOCEXCL` plus an exclusive `flock` through `usb_serial::open_exclusive`, the one serial opener the bench tools share; a ZLG adapter by its USB interface claim; a `SocketCAN` interface by `sx-socketcan`'s lock), and a device another process holds is refused as `OpenError::Busy`, naming the holder (`sx_embodiment_drivers::holder`: on Linux the pids with the device node open, from `/proc/<pid>/fd`; on macOS a ZLG interface's `UsbExclusiveOwner`; otherwise "held by another process") | the `sx` station's `StationRobot::open_actuator`, over `SystemPorts::system()` |
| `sx-embodiment-commission` | any of the above, read-only | none: it enumerates every USB device (through [`nusb`](https://github.com/kevinmehall/nusb), Apache-2.0 or MIT; ttys through `serialport`, `SocketCAN` through sysfs), scans each bus with its vendor crate's read-only `scan`, and matches each port a body's bindings declare to the one bridge its units answer on | a person or agent commissioning a station, through the `sx-commission` binary |
| `sx-socketcan` | any CAN bus | none: Linux `SocketCAN` (`CAN_RAW`) as a `can::CanPort`, through `libc`: reads CAN FD and the controller's error frames (bus-off, no-ack, error-passive as typed `LinkError`s and counts), drains the socket with one `recvmmsg` into buffers allocated at open, sleeps in `ppoll`, records kernel/hardware receive stamps; holds a per-interface `flock` so a second of our processes cannot open the bus (`SocketCanError::Busy`, naming the holder on Linux; `SocketCAN` itself is shared by design, so a foreign driver or `candump` is not excluded); `unsafe` only in its socket and lock modules. For any kernel-driven adapter (`gs_usb`, `peak_usb`) or board controller (`mttcan` on Jetson/Thor, `rockchip_canfd`, `m_can`) | `sx-embodiment-bodies`'s `socketcan::SocketCanPorts` and `system::SystemPorts` |
| `sx-realtime` | the threads every bus answer passes through | none: the host's real-time policy by role (macOS Mach time constraint; Linux `SCHED_FIFO`, answer path 80 above control loops 70) and the CPU wake-latency hold (`/dev/cpu_dma_latency`) every open CAN bus keeps; `unsafe` only in its two platform modules | `sx-zlg-usbcanfd`, `sx-socketcan`, `sx-identify`, `sx-can-bench` |
| `sx-zlg-usbcanfd` | any CAN bus | none: written clean-room from a protocol specification (`docs/PROTOCOL.md`) of ZLG's USBCANFD-200U/400U; userspace over USB through [`nusb`](https://github.com/kevinmehall/nusb), each channel a `can::CanPort`, plus `sx-can-bench`, a read-only round-trip benchmark over any `CanPort` | `sx-embodiment-bodies`'s `system::SystemPorts` (feature `zlg`, identity `<USB serial>:<channel>`) |
| `sx-feetech-serial` | `feetech_serial` | Feetech's `scservo_sdk` ([ftservo/FTServo_Python](https://github.com/ftservo/FTServo_Python) `cbcfa646`; by ftservo, MIT) | `sx-embodiment-bodies`, over `body::FeetechBody::open` (the SO-101 follower, and the static upper body's neck and grippers, provisional until their calibration is supplied); `so101::open_so101` |
| `sx-dynamixel-serial` | `dynamixel_serial` | ROBOTIS's DynamixelSDK, Protocol 2.0 ([ROBOTIS-GIT/DynamixelSDK](https://github.com/ROBOTIS-GIT/DynamixelSDK) `a8d35d51`; Apache-2.0). **Untested on the bench**; no registered body binds one | `sx-embodiment-bodies`, over `body::DynamixelBody::open` |

A robot is commissioned with `sx-commission`, never by an ad-hoc probe script. It only reads:
every scan speaks through its crate's read-only port (`sx_feetech_serial::scan::ReadOnlyPort`
passes only PING and READ; `sx_damiao_can::scan::ReadOnlyCanPort` only register reads), which
refuses any other packet or frame before the link sees a byte, so it cannot write a register or
enable torque.

```bash
cargo run -p sx-embodiment-commission -- probe            # every bridge and what answers on it
cargo run -p sx-embodiment-commission -- commission \
  --bindings drivers/sx-damiao-can/bindings/sentient-static-upper-body.json \
  --instance "$INSTANCE" --pod "$POD" --revision "$REVISION"  # dry run: the document and calibrations
#  ... --write "$DIR"   writes commissioning.json and one PORT.calibration.json per port
```

`commission` refuses a port with no answering bridge, with several, or with a unit of another
model, naming every candidate; `--json` prints the same for a machine.

Cameras and inertial sensors follow the same rule through `sx_embodiment_drivers::FrameSource`
and `InertialSource`: a robot's `MediaPlan` names each track's views and each inertial sensor, and
the unit placed in each, and a vendor crate captures exactly that. Samples are on the sensor's own
axes in REP-103 units; `Stillness` and `Tilt` turn a still reading into a gyro bias and the mount
link's roll and pitch, with no product named.

| Crate | Devices | Vendor SDK it drives | Consumer |
|---|---|---|---|
| `sx-realsense` | Intel RealSense D405, D435, D435i (colour, and the infrared pair as one stereo track) | librealsense2 2.x through [`realsense-rust`](https://gitlab.com/tangram-vision/oss/realsense-rust) 1.3.0 (Apache-2.0), behind the `sdk` feature | the `sx` station's media publisher, over `sdk::open`, once the station opens sources from its media plan |
| `sx-uvc-stereo` | Stereolabs ZED 2i (both eyes of one side-by-side UVC frame as one stereo track; the static upper body's head) | none: USB Video Class through [`nokhwa`](https://github.com/l1npengtul/nokhwa) 0.10.11 (Apache-2.0; V4L2 on Linux, AVFoundation on macOS), behind the `capture` feature; the ZED SDK (depth) is not used | the `sx` station's media publisher, over `capture::open`, once the station opens sources from its media plan |
| `sx-stereolabs-sensors` | Stereolabs ZED 2i sensor module (`2b03:f881`: accelerometer and gyroscope at 400 Hz, magnetometer, barometer, temperature; the static upper body's `head_imu`) | none: its HID reports ported from Stereolabs' [`zed-open-capture`](https://github.com/stereolabs/zed-open-capture) (MIT), read through [`hidapi`](https://github.com/ruabmbua/hidapi-rs) 2.6.7 (MIT; IOHIDManager on macOS, hidraw on Linux without libudev), behind the `hid` feature | `sx-imu-still` (gravity and gyro bias of a still sensor: camera roll and pitch); the station once it reads inertial sensors from its media plan |

```bash
cargo test && cargo clippy --all-targets -- -D warnings && cargo fmt --check
# with librealsense2 installed (Homebrew's pkg-config file names a Linux libdir: add
# RUSTFLAGS="-L /opt/homebrew/lib" on a Mac)
cargo test -p sx-realsense --features sdk
# on an attached ZED (macOS: the app running this needs camera access)
cargo test -p sx-uvc-stereo --features capture --test hardware -- --ignored
# on an attached ZED 2i's sensor module (read-only)
cargo test -p sx-stereolabs-sensors --features hid --test hardware -- --ignored
```

Nothing in this repository runs those checks: it has no workflow. The `sx` superproject's
`just check-rust` runs them on the pinned commit, and that is the only enforcement.

### Demonstration bodies

A station supplies the commissioned devices and a durable journal. The body owns the choice
of driver. `sx_embodiment_bodies::leader::Leader::open` opens the commissioned read-only
bridge. Its `read()` returns a complete calibrated joint sample and elapsed read time.
`Leader::simulated` supplies the same reader and a separate encoder input. Only the simulated
input accepts a pose.

For a follower, `bench::Profile::parse` takes the resolved `InstanceDrive`, its
`Commissioning` and the unit's calibration document. It checks the unit and registry before
opening a bridge. The SO-101 takes its `serial` bridge and per-motor LeRobot calibration through
`open_calibrated`. PiPER takes its `can` bridge and reviewed controller limits. Its drive has
no individually bound joints. The seven position channels expose no motor torque authority.
A missing calibration, incomplete body or unknown controller is a refusal.

`Profile::open` takes a port source, clock and `bench::Session` with cancellation and a
fallible setup journal. `replay::open` supplies simulated links and example documents to the
same opener. Both return a `bench::Follower` with the registry's ordered coordinates, measured
initial state, timing and per-axis limits. Give its `chain` and `limits` to the existing
station actuator. Journal intent before the first measured hold and every later dispatch.
A setup receipt proves a dispatch only. The station must still prove its final stop.

Before acquisition the integrated controller's stop only observes. An already-enabled or
unconfirmed arm confers no authority to send a disable. After an enable attempt, failed
setup triggers a disable and reports any failure to confirm it. `Profile::prepare` is a
separate attended operation for explicitly authorized standby or bounded recovery. It never
runs as a fallback from a refused open. Require an independent stop and measured unit limits
before any powered qualification.

Run `cargo test --locked -p sx-embodiment-bodies --features replay` and
`cargo test --locked -p sx-piper-can --features replay` for the simulated links, including the
commissioned opener. These tests do not qualify physical devices or a live station recorder.

## Shared pod hardware

The Quest/PICO app and Linux laptop pod consume the hardware sources here directly:

- [`drivers/sx-yubi`](drivers/sx-yubi): Rust factory identity, encoder parsing and camera settings.
- [`drivers/sx-capture-usb`](drivers/sx-capture-usb): usbfs/UVC and CDC transport, with caller-supplied clocks and exposure bounds.
- [`drivers/sx-capture-linux`](drivers/sx-capture-linux): discovery, verified device opening, V4L2 and serial I/O.
- [`android/capture`](android/capture): Camera2, camera permissions and USB bridge sources, compiled into the app's existing AAR.
- [`xr/quest`](xr/quest) and [`xr/pico`](xr/pico): Unity SDK readers, consumed as local packages by the one app's platform builds.

Recording policy, files, MCAP sealing, identity/authentication, delivery, activity and recovery
stay in the superproject's `packages/sx-pod-{core,runtime,uplink}` and their app consumers.
These hardware packages do not depend on pod services. Rust and Python YUBI parsers retain
their existing, different framing and tolerance contracts; this extraction does not unify
those contracts or qualify a physical device. Source attribution is recorded beside each
adapter and in [`xr/source-moves.json`](xr/source-moves.json).

## Quest capture device I/O

`sx_embodiments.quest_capture.QuestLink` owns the existing OpenQuestCapture USB/adb
and HTTP protocol: recovery, APK-byte identity, recording control, pulls and raw clock
replies. `sx_embodiments.quest` owns build-bound hardware/pose facts and historical APK
conventions. The sx Factory recorder consumes the driver; capture and conversion consume
these same facts. Factory owns clock-fit acceptance, episode orchestration and recording.
The driver uses only the standard library; adb remains a host prerequisite.

Loopback HTTP tests verify the request/response boundary and refuse malformed device
clock fields. They do not qualify a headset, a Pico runtime or remote robot control.
The superproject records these source bytes in its recorder build fingerprint, so moving
or changing the driver requires a new accepted capture build before production use.

## Standard YUBI encoder interpretation

`sx_embodiments.yubi.YubiEncoder` parses the existing standard YUBI AS5601 stream,
normalizes its signed zero-relative angle and refuses range or firmware-identity changes
within a connection. Capture preflight and recording use this same parser. The module also
owns the existing encoder envelope and the canonical four-bar jaw conversion used by the
recording converter. `encoder_serial.open_encoder_lines` owns UART access and host receipt timestamps;
install `sx-embodiments[capture]` for its pyserial dependency. Factory retains spooling
and freshness. The shared
`encoder_serial.EncoderLineDecoder` admits a frame only at its newline, retains timeout
fragments, and bounds a line to 4096 bytes. Capture preflight and recording use it for
both existing encoder profiles; invalid UTF-8 and oversized lines refuse capture.

These are the existing standard-YUBI facts. They neither define Parallel YUBI's geometry
nor replace measured per-unit calibration. The nominal CAD aperture curve retains its
existing clamping behavior; this migration adds no physical qualification.

## YUBI jaw angle from the wrist camera's tags

The jaw solver is one Rust crate, `drivers/sx-jaw`, run by the headset while it records and by
the Library afterwards, from the same code (2026-11-27; it replaced the Python
`sx_embodiments.jaw_tags` and `jaw_fusion`, matching them to 1e-11 rad on the same marker poses):

- `detect`: the two ArUco markers (DICT_4X4_50, 15 mm, right IDs 0/1, left 2/3) on an 8-bit luma
  plane, OpenCV's `ArucoDetector` with sub-pixel corners (adaptive windows 13 and 23: the 3-pixel
  window found no marker the others missed on the two-hand recordings and cost a quarter of the
  time), in a region or a crop of the frame;
- `track`: the headset's budget: every frame, but only a window around each marker it last saw,
  a wider one for 15 frames after it is lost, the whole picture at most once in four frames
  while one is missing, nothing after a tagless first 300 frames, and no whole-picture search
  at all while the headset runs warm;
- `sightings`: `gripper_{side}.jaw_tags.csv`, each analysed frame's marker corners at its
  exposure, the record between detection and solve;
- `lens`, `tags`: each marker's pose (IPPE-square through the rig's own fisheye) and its turn
  about its hinge as the joint angle; the reference fitted from encoder-alive frames
  (`fit_reference`) or the closed stop (`closed_stop_reference`); the IPPE ambiguity chosen as
  one temporally continuous family; the two markers mirroring within 6 degrees;
- `fusion`: one robust smoother per take and side (Kalman filter, RTS pass, Cauchy-reweighted
  coarse to fine) over the angle, its rate and the encoder's stepping bias, the encoder's folds
  undone and the camera's lag measured first; every sample carries its deviation and the sensors
  that saw it;
- `solve`, `unit`: one side of one take, its reference, a unit calibration applied, its QC
  numbers and the rows of `gripper_{side}.jaw_from_tags.csv`
  (`t_monotonic_ns,angle_rad,angle_std_rad,sensors`), the spool the seal reads.

`tests/rendered.rs` renders the jaw through a lens and solves it end to end: an encoder dropout,
a spike train no finger could make, a zero offset, hidden tags, a relative encoder's folds and a
30 ms camera lag each stay within 1 degree at p95. Python reaches the solver through `sx_seal`.

`sx_embodiments.jaw_unit` is one gripper unit's jaw, measured once against a caliper
(`sx.jaw-unit-calibration/v1`, keyed by its encoder and wrist camera): the finger markers'
reference fixed on the unit, the tags' map to the finger angle, the encoder's map in free motion
(it reads the trigger, not the fingers), and the pads' compression per radian of squeeze. A
protocol take (each calipered width held lightly then firmly, opening fully between) is
segmented from the encoder's still stretches (`segment_protocol`), fitted (`fit_unit`) and judged
three ways from the same data, tags alone, the encoder alone and fused (`evaluate`, with the
solver's fusion passed in). On a
simulated unit with the recorded faults (`tests/test_jaw_unit.py`) fused stays within 1 mm of the
caliper, light and firm; tags alone read a firm hold short by the pads' compression; the encoder
alone reads it short by the squeeze, which no model of the encoder alone can recover.

Measured on yubi-0006's right hand (2026-11-25, intrinsics borrowed from the same camera
model), grasps of a 34.7 mm calipered object: fused against the encoder p95 1.44 mm (Savitzky-Golay
tags alone were 2.31 mm). With the closed-stop reference the fused holds read 37.4, 34.3, 33.1
and 33.0 mm and the closed jaw 0.1 mm, where the encoder read 31.3, 28.9, 28.2, 28.4 and 5.3 mm:
that encoder is 0.04 rad low on a grasp and 0.04 rad high shut, an error the fused bias absorbs.

## Assets

Canonical robot and capture-hardware descriptions live under `assets/`; provenance and licensing
are recorded in `THIRD_PARTY_NOTICES.md`. Standard wheels and sdists include the tree under
`sx_embodiments/_assets`; an editable install reads it from `assets/` in the checkout
(`hatch_build.py`). `sx_embodiments.assets.asset_root()` resolves the environment override,
installed tree, or editable-checkout tree and otherwise raises `AssetsUnavailableError`.

`sx_embodiments/asset-manifest.json` names every file of the tree with its sha256, size and
`license_id`. It is generated from the tree and the declarations (`python
tools/render_asset_manifest.py`), and `tests/test_asset_manifest.py` fails when it disagrees
with either. A declared asset keeps its own licence; an undeclared mesh takes the licences
declared in its nearest ancestor directory, so its audience is its directory's.

`materialize(embodiment)` returns a directory holding that body's verified closure (its
declared assets and every file its descriptions name) under the tree's own relpaths, so
`package://sx-embodiments/<relpath>` names and relative mesh references read unchanged:

```python
from sx_embodiments import embodiments, materialize, materialized

root = materialize(embodiments["so101"])
urdf = root / "so101/so101.urdf"
urdf = materialized(embodiments["so101"])   # the same file, named by the body's description
```

Every consumer that follows a description's references (MuJoCo, a URDF loader, a mesh
preview) reads it from the closure, never from `asset_root()`, whose tree a host may not
carry. A description that names meshes through its upstream ROS package
(`package://DAS_Gripper_urdf/meshes/...`) resolves them in the one ancestor directory of the
description that holds them, and every registered body's closure is checked to consist of
manifest rows (`tests/test_asset_integrity.py`).

On a host that carries the tree and whose tree holds every closure file with its declared
bytes, `materialize` returns the tree itself and writes nothing, so a container with a
read-only root reads its image's tree as before. Otherwise each file is hardlinked from a
digest-keyed cache (`~/.cache/sx-embodiments/sha256/`, or
`SX_EMBODIMENTS_ASSET_CACHE`), filled once from the local tree or from the asset store and
verified against the declared sha256 and size before it is cached. The store is
`SX_EMBODIMENTS_ASSET_STORE` (`https://` or `file://`, objects at `sha256/<xx>/<digest>`),
read with the bearer `SX_EMBODIMENTS_ASSET_STORE_TOKEN` in an unredirected header; the token
never appears in a URL, a message or a traceback, and 401, 403 and 404 all raise
`AssetsUnavailableError`. Tampered bytes raise `AssetDigestMismatchError` and never enter the
cache.

The hosted store is the SentientX catalog door:

```bash
export SX_EMBODIMENTS_ASSET_STORE=https://catalog.sentientx.io/api/embodiment-assets
export SX_EMBODIMENTS_ASSET_STORE_TOKEN=sxk_...   # a SentientX API key
```

It redirects each digest to a short-lived signed read of the object, after checking the key
holds a `(catalog, asset_reader)` grant whose scope reaches the file's audience: `public`
reaches files under public licences, `entitled` also reaches `LicenseRef-*` files. A digest
the manifest does not name is never served. `python tools/check_asset_store.py` reads one
byte of every manifest digest through the configured store and names each one it refuses
or lacks.

Recordings are immutable and name their embodiment by content, so a document this registry
published under an earlier schema (`sx_embodiments/historical/`, read by `read_recorded`) must
keep resolving. When a canonical file changes, keep its published revision at
`<package>/_by_digest/<sha256>/<filename>` (`assets.superseded_relpath`); `resolve_asset` serves
it locally, or fetches the revision from the store by its digest, when the file at the
declared path no longer matches. `tests/test_recorded.py` fails when a historical document's
asset stops resolving.

The registry covers Piper, ALOHA, RBY1, Unitree G1, UR10e, UR5e, YOR, the Sentient humanoid
(upper body and full),
Franka/Panda variants, SO-101 variants, DAS/YUBI capture rigs, and supported teleop stations.
Declaration order is the native physical coordinate order and is pinned against each URDF.

## Development and validation

This repository is mounted at `packages/sx-embodiments` in the private `sx` superproject.
`sx-contracts` is an internal workspace package: it is deliberately declared with
`workspace = true`, is not published as a separate distribution, and must not be replaced by a
Git, path, or package-index fallback here.

Consequently, an embodiment commit becomes admissible only through an `sx` submodule pin
advance. The trusted `sx` workflow checks that the pinned commit is on this repository's `main`
branch, resolves the one workspace lock, runs strict typing, and executes this package's full
test suite against the exact pinned bytes. The useful local equivalent is run from the `sx`
checkout:

```bash
uv sync --locked
uv run pyright -p packages/sx-embodiments/pyproject.toml
uv run --package sx-embodiments pytest packages/sx-embodiments/tests -q
```

This repository intentionally has no standalone Python behavior workflow. Such a workflow cannot
resolve the private workspace dependency from this public repository, and a substitute contract
copy would create a second source of truth. Repository-local review protects this source history;
the exact `sx` pin-advance workflow is the executable integration gate.

Display previews are separate from hardware identity. `preview_asset(body)` returns a
content-pinned, transparent WebP for that exact body, or `None` if no preview was published.
Consumers serve its verified bytes through their own asset endpoint and use the digest for
caching; they do not infer source-tree paths. Worlds generates these small publications with
`worlds/sim-envs/scripts/render_embodiment_previews.py` using the arm-practice initial pose.
The image retains the source assets' publication audience.

### Preserved static hardware-check boundary

The explicit fixed-shoulder split retains the static upper body's original tool-point
hardware receipt on its historical chain. Its new structural-chain digest differs,
so the generated candidate pack exposes `tcp_candidates` but `tcp_frames={}`.
No tool-point hardware acceptance is transferred by a nominal humanoid simulation
approval. The historical 51db79c… document still resolves the exact checked chain;
source-preserving FK tests do not silently rewrite that receipt.

## Offline retargeting of egocentric observations

Install the `retarget` extra for the numerical solver. `sx_embodiments.ego_retarget.solve`
fits a fixed-base URDF to native-clock hand landmarks and the full optical camera pose. Supply
a proper 4×4 `robot_from_world` registration, nanosecond timestamps, world-from-optical
camera poses, and 21 world-space points per observed hand in wrist/thumb/index/middle/
ring/little order. Missing hands are all NaN. An unmeasured recording can use
`estimate_registration` to choose a *virtual* rigid workspace placement by scoring sampled
IK fits. That call assumes a common gravity-up z convention and a declared robot optical
link. An actual workcell needs its measured registration.

Every source camera uses the same rigid registration as the hands, including in excerpts:
`robot_from_camera = robot_from_world @ world_from_camera`. The saved camera position error
compares the achieved URDF optical center to that registered center. The trajectory solver
uses the achieved camera orientation and center to compare observed palm locations, and the
vector connecting the two palms where both have support.

For stereo reconstructions pass per-hand `joint_inliers` (one 21-bit integer per exposure)
and optionally `sparse_hand_sites_world_m` (N × 21 × 3 world-space metres per hand).
Each finite sparse site replaces that landmark's Cartesian target even if a complete hand
fit is unavailable. An unsupported sparse landmark has three NaNs. Connected four-site
observations can supply digit curvature, while a single fingertip supplies only its
position. The shape model remains available between sparse observations. The returned
`observed` mask records complete source hand fits; use the per-site evidence for labels.

Use `MappingProfile.sentient_wuji()` for the Sentient static upper body and the Wuji fork.
`sx_embodiments.ego_wuji.assemble(wuji_urdf_dir, output_urdf)` packages the nominal wrist seats
and the meshes from the two local vendor descriptions. Keep the asset licenses with any
redistribution. The nominal mounts align the distal wrist and rear palm CAD housing envelopes. A measured
physical adapter can be expressed in a supplied URDF.

For another fixed-base body, `MappingProfile.read(path)` accepts a JSON object with
`hands` mapping `left` or `right` to 21 URDF link names, and optional `camera_optical_link`.
The first entry maps the wrist, then four entries per digit in proximal-to-distal order.
Use JSON null for unavailable digit landmarks, including unrepresented fingers on a gripper.
The optical link looks along its own +z axis with +y down. Revolute, continuous, prismatic,
fixed and affine mimic joints are supported. The returned trajectory names only independent coordinates. The solve enforces URDF position and velocity limits on source time;
the first posture is an initial condition.

A final, two-sided temporal fit uses the exposure timestamps, a 75 ms acceleration
regularization scale and each observed hand's kinematic ancestors. It retains rapid
task-space motion through a damped FK Jacobian correction. Every updated pose stays
inside both neighbours' URDF velocity bounds and its position bounds. The final FK
and self-collision measurements come from the emitted positions. The smoothing scale
describes tracking bandwidth. URDF acceleration and jerk limits require separate evidence.

When a profile maps the three distal landmarks of a digit, a second pass fits its
observed fingertip position and flexion angle. Two segment lengths convert radians
to metres in the fitting objective. The wrist, camera and their kinematic ancestors
retain the first pass solution, including drivers shared by a mimic joint. Adjacent
fingers can yield together along a contact normal, with the emitted endpoint checked
against the same collision geometry. To inspect a contact reversal, compare the absolute
fingertip location against the source images across successive native frames.
A smoother angle alone can move the fingertip away from the observed contact.

The solver compares this articulated candidate against the whole-body temporal fit.
It selects complete postures with an eight-state dynamic program on four successive
native exposures. Each selected transition obeys the source-clock velocity bound.
Within each uninterrupted span, the largest jerk across all coordinates divided by
their respective URDF velocities must be at most that of the original fit on the
same four exposures. The selection minimizes squared normalized jerk and measured
finger tracking error, using physical phalanx lengths to scale fingertip displacement.
Missing exposures and changes in hand evidence start separate spans, with the
original endpoints anchoring the break. The bound covers the largest normalized
value. Individual joint derivatives and source flexion errors still require inspection.

To refine both interior bends of each complete four-landmark finger, pass a physical
fingertip budget in metres to `solve` or `refine_trajectory`, for example
`digit_shape_limit_m=0.04`. For a previously verified trajectory that already completed
the temporal pass, use `refine_trajectory(..., digit_shape_limit_m=0.04, temporal_seed=True)`.
The calling pipeline verifies the original reconstruction, robot, clock and seed data.

The shape fit changes only controls exclusive to each complete digit. A driver with a mimic follower outside that digit’s kinematic chain stays fixed. Missing finger observations retain the exact seed coordinates. Contiguous observations of another finger can still improve its fit during that gap. It computes two
unsigned angles from the link origins and fits them together with the absolute tip.
Both joints of each angle contribute through their actual kinematic Jacobians. It checks
sampled URDF contacts, native position and velocity limits, and preserves the fingertip
budget on frames that previously met it. The original pose remains a fallback. The search
uses time derivatives to regularize the path. An increase in the worst single jerk remains
possible. Logged source angles are estimates of human pose. Sources hidden by gloves or
objects can retain substantial error.

On two disjoint 525-frame windows of take 0005, the previous fit had zero accepted
transitions meeting a 35-degree absolute angle error for all ten fingers at both ends
and a 15-degree error in the bend change. The opt-in fit met those angle checks on
238 of the same 268 pairs in the standing excerpt and 358 of 380 pairs in the later
window. Median absolute fingertip error rose from 6.4 to 13.7 mm and 5.6 to 10.9 mm,
respectively. The original source and all upper-body coordinates were fixed.

For whole-body motion, call `optimize_trajectory` with the verified fit's named `q`,
registration and source timestamps, landmarks and camera transforms. The optional
`arm_posture_world_m` maps each side to an N × 3 × 3 array of human shoulder, elbow
and wrist positions in world metres. A body profile may declare the corresponding
three URDF link names per side under `arm_links`. This fits the directions of the human
upper arm and forearm across different limb lengths. Each wrist and observed fingertip contributes a robust position residual. The camera
contributes optical-axis orientation and native turn-rate residuals. The optimizer preserves the fitted
digit coordinates, source exposure clock, URDF position and velocity limits, and
sampled collision-depth budgets.

All wrist and head ancestors in a continuous span participate in the same nonlinear
least-squares problem. The objective integrates tracking, normalized speed,
acceleration, jerk and unloaded rigid-body effort. The solver assembles coupled,
banded Gauss-Newton systems, evaluates candidate steps through FK and collision
geometry, and accepts objective decreases. The report records each segment's
objective history, linear solve residual and termination reason. This establishes
a local continuous solution.

When the original trajectory exceeds a declared operating speed, a second start
projects the most over-governed coordinate onto its speed bound and re-fits the
remaining wrist, arm and optical controls. Every native exposure offers five complete
poses blending the two trajectories. The selector rejects sampled poses outside
the original hand, camera and CAD envelopes, and transitions outside URDF rates.
Dynamic programming remembers three successive poses, including their true clock
intervals, so a fourth determines the jerk and each third determines the unloaded
inverse dynamics. The chosen path minimizes the same objective over this finite
set. Its directly recomputed full-sequence cost and per-blend availability are
recorded alongside the two continuous histories. The finite certificate applies
to these candidates. Nonlinear continuous IK has broader possibilities.

An `on_checkpoint` callback receives a `MotionCheckpoint` per accepted iterate and
at termination. Bind the checkpoint to the same source, clock, seed, robot, mounts,
operating limits and solver version. Supply validated checkpoints keyed by
`(first_index, stop_index, phase)` to continue in the original objective. The two
phases are `whole` and `governed_start`. The optimizer checks the fixed coordinates,
bounds, sampled geometry and objective against those original inputs on restore.

The returned `MotionReport.torque_before` and `torque` arrays use the fit's joint
order. Revolute efforts are in Nm and prismatic efforts in N. Exact source time and
interior three-pose stencils determine the derivatives. Endpoints and breaks remain
NaN. `effort_limits` and `training_effort_ok` permit a caller to exclude exposures
with missing or exceeded bounds. The separate `speed_limits`, `speed_edge_ok`
and `training_speed_ok` arrays record the strictest declared speed ceiling, each
resolved interval’s result and whether its adjoining native intervals support an
exposure. A governor exceedance excludes both affected endpoints. The fit penalizes
exceedances while retaining reach, camera orientation and collision evidence.
Pass a hash-bound `effort_limits` companion file to
use actuator effort limits, available operating speed governors and reflected inertias. Robot-root gravity follows
the supplied world-to-robot rotation. Contact forces, payload, friction and actuator
thermal duty are outside this unloaded estimate. Source-body agreement measures
agreement with the reconstruction.

Pass `fps` from the reconstruction to `solve` so skipped camera exposures split the
smoothing window. Without a declared cadence, intervals longer than 1.5 times the
fastest observed period or 150 ms split the window. The same refinement can reuse
a previously fitted native trajectory with `refine_trajectory(urdf, profile, time_ns=...,
hands_world_m=..., world_from_camera=..., robot_from_world=..., joint_names=..., q=...,
fps=...)`. Bind the original source, geometry, registration and joint ordering.
A saved seed that already blended observations across a missing interval retains that
history. Use a fresh solve at the declared cadence to regenerate those boundary poses.

`Fit.save(path)` writes a numeric NPZ with named joint positions, the transform,
timestamps, observed-hand masks, achieved FK landmarks, per-landmark/wrist/fingertip errors,
optical-axis/full-orientation errors, and camera translation relative to its neutral location.
Error is against the supplied reconstruction.
Missing evidence and unsupported landmarks have NaN residuals. Each fitted pose also records contact checks against the URDF collision shapes using
MuJoCo's convex meshes. Links separated by a moving joint are checked, including direct
parent/child links. Shapes in a single welded rigid group cannot move relative to each other. Raw, neutral-relative,
and unallowed penetrating depths are reported separately. Exactly named
`allowed_collision_pairs` in the profile identify exempt mechanical pairs. The generic
default is empty. The built-in Sentient–Wuji profile has no unlimited pair exemptions.
Its packaged `sentient_wuji_bearings.csv` names 61 individual rotary bearing pairs
and eight compound MCP pairs that overlap across the entire sampled joint sweep.
The table records neutral, minimum and maximum measured convex penetration at 65
positions per single joint and on a 13×13 grid per compound joint. For depths varying by
at most 1 mm on that sweep the cap is the sampled maximum, rounded up to 0.1 mm.
For more angle-dependent bearings it is the neutral depth, rounded up to 0.1 mm.
These tolerances accommodate convex-hull faceting in this nominal model. Only geometry pairs
already nested at neutral can use a cap, and each gets at most the audited increase
over its own neutral depth. A new mesh contact or deeper penetration remains unallowed, retaining its
full absolute depth. These are geometric accommodations, not hardware qualifications.
The nominal model also binds its `sentient_wuji_cad_sweeps.csv` certificate to the exact URDF,
collision meshes and materialized visual CAD. Eleven single-axis intervals use triangle-surface
separation outside measured rotor interfaces. Eight two-axis Wuji knuckles use the complete palm
and finger CAD, including a neutral solid-containment check. A continuous distance bound covers
the angles between samples. The shoulder intervals retain the CAD's mechanical stop. Reproduce
the checks with `python tools/verify_ego_bearing_cad.py assembled.urdf` after installing
`trimesh`, `shapely` and `python-fcl`. The archive lists the applied certificate and angular
bounds. A changed assembly needs its own geometric evidence.

Custom profiles may specify `bearing_depth_limits_m` rows with two links and a depth. The archive lists neutral collisions, the worst unallowed
pair per sample, missing rigid-body geometry, and a digest of the URDF, collision meshes and
materialized visual meshes. The IK penalizes unallowed contacts near the boundary. A blocked target can retain
a larger tracking residual. Empty or incomplete collision geometry leaves the check
unqualified. These endpoint checks do not measure swept volume, contact with the scene,
force, balance or physical safety.

### Fisheye calibration and tracking

Install the calibrate extra for target detection and solving. The equidistant solver fits
zero through four radial terms to the same detected views, with unused coefficients zero.
It rejects folds before the farthest pixel and requires front-facing board observations.
Among valid models the Bayesian information criterion penalizes extra radial terms.
`sx_embodiments.fisheye.incidence_angle` returns no angle outside the connected branch.
Full raster inversion does not imply every ray is front-facing or measured. Keep independent
views out of the fit and validate the usable field on the installed unit.

Install the render extra for `sx_embodiments.yubi_tracking`. Its surfaces and marker locations
are design geometry. Use the sealed description of the recorded unit and retain provenance
for the lens and controller correction. The package root does not load optional tracking code.
