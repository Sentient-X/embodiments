# The laws of the body interface

A program that moves, reads or calibrates a robot should be written once and run on every body.
This page says exactly what that means, states it as laws, proves each law from how a body is
built, and names the test that holds every registered body to it
(`tests/test_abstraction_laws.py`; law names match). It ends with what is not proven.

## The model

A **body** is `B = (T, C, S, f)`:

- `T` is a tree of links. Each joint `j` joins a parent link to a child link with a fixed origin
  `X_j ∈ SE(3)` and a motion `M_j(q_j) ∈ SE(3)`, where `M_j` is the identity for a fixed joint.
  A **joint state** `q` gives a position to every independent joint.
- `C` is the body's components. Each has a typed part (an arm chain, a gripper, a camera, a
  mobile base, a tracked device), a mount frame, and the joints it owns.
- `S` is the declared sites: a name, a link, and a pose in that link.
- `f` is the body's facing: which way is forward and which side is left.

**Forward kinematics** is the product along the one path from the root `r` to a link `l`:

```
FK_B(l, q) = ∏ X_j · M_j(q_j)      over the joints j on the path r → l, root first
```

The **interface** is what a program may ask of a body:

```
I(B) = ( anatomy(B), roles(B), FK_B, limits_B )
```

`anatomy(B)` is the hands, gazes, joint groups and work-ready pose. `roles(B)` maps role names
(`left`, `left_wrist`, `left_elbow`, `chest`, `footprint`, `look`, and declared sites) to a link
and a pose in it. A role's pose at `q` is `ρ_B(name, q) = FK_B(link, q) · link_from_role`.

A **program over the interface** is any function `P` whose only access to a body is `I(B)`.

Two operations build new bodies from old ones:

- **Renaming.** `σ·B` replaces every link and joint name by its image under a one-to-one map `σ`.
- **Composition.** `⊕{(m_i, B_i, g_i)}` stands each member `B_i` at a placement `g_i ∈ SE(3)`
  under a new root, joined to it by a fixed joint with origin `g_i`, and renames the member's
  links and joints with the prefix `m_i/`. Placing one body alone is `g·B = ⊕{(m, B, g)}`.

## Definitions

**Leakless.** The interface is leakless when two things hold.

1. *Nothing else gets out.* `I` depends on a body only through its structure, never through what
   its parts are called: `I(σ·B) = σ·I(B)` for every renaming `σ`. Then a program over the
   interface cannot tell two bodies apart by a name, and has no reason to hold one.
2. *Nothing else is needed.* What a task-space program must know to command a role is in the
   interface: the joints that move it, their limits, and its pose at any joint state.

A program **leaks** when it does something the interface could have told it: it matches a link
name, holds a table keyed by body, or parses the description itself.

**Great.** A universal control interface is great when it is all of:

| | Property | Meaning |
|---|---|---|
| G1 | Total | every body answers every question, and a part it lacks is absent, by name |
| G2 | Leakless | the two conditions above |
| G3 | Faithful | moving the body in space moves every answer the same way and changes nothing else |
| G4 | Compositional | the interface of a cell is the interfaces of its members side by side |
| G5 | Stable under declaration | what the author declares and what the structure implies agree |
| G6 | Lossless | a motion read from a body and asked of the same body returns where it was; changing how a motion is written loses nothing |

"Universal" is G1 with G4: it holds for every registered body, and for every body composed from
them, without a line written for the new one.

## The laws

### L1. Totality

*For every body `B`: `anatomy(B)` and `roles(B)` exist; every hand is a role; `look` is a role
exactly when the body has a gaze; every role's link is a link of `T`; every joint of `B` is in
exactly one group.*

Proof. `anatomy` and `roles` are defined by cases on component types, and the cases cover every
part type. A missing part yields no role, never a failure: the derivation only adds a role when
its case applies. Each component's joints form one group, and components partition the joints. ∎

Test: `test_totality_every_body_answers`, on all bodies.

### L2. Naming invariance

*For every one-to-one renaming `σ` of links and joints: `roles(σ·B) = σ·roles(B)`, and
`ρ_{σ·B}(name, σ·q) = ρ_B(name, q)`.*

Proof. The derivation is built from five primitives: the path between two links, the product of
transforms along a path, whether two links are rigidly joined, a component's part type, and a
component's mount frame. Each commutes with `σ`: a renaming is an isomorphism of the labelled
tree, and none of the five reads a label except to follow it. The only strings the derivation
interprets are *site names* and *sides*, which the body's author declares as vocabulary; neither
is a link or joint name. Since every step commutes with `σ`, so does the whole. The poses are
equal because `X_j` and `M_j` are untouched by renaming. ∎

Test: `test_naming_invariance_a_renamed_body_answers_the_same` renames every link and joint of
every body (composition as a single member) and compares each role's part, source, link and pose.

### L3. Equivariance

*For every placement `g ∈ SE(3)`: `ρ_{g·B}(name, q) = g · ρ_B(name, q)`.*

Proof. In `g·B` the path from the new root to a link is the fixed joint with origin `g` followed
by the old path. So `FK_{g·B}(l, q) = g · FK_B(l, q)`. A role's pose multiplies on the right by
`link_from_role`, and left and right multiplication in a group commute:
`(g · FK) · R = g · (FK · R)`. By L2 the role is the same role. ∎

So relative geometry between roles is untouched by where a body stands:
`ρ(a)⁻¹ · ρ(b)` is the same in `B` and `g·B`. This is the property that lets a motion be
recorded in one frame and asked in another.

Test: `test_equivariance_placing_a_body_places_every_answer`.

### L4. Composition is a homomorphism

*For members `(m_i, B_i, g_i)`: the hands, groups and roles of `⊕{…}` are the disjoint union of
those of the `B_i`, each renamed by `m_i/` and placed by `g_i`.*

Proof. The composed tree is the members' trees hung from one new root by fixed joints. A hand's
derivation walks from the root to a tool; below the member's root that walk is the member's own,
and above it there is one fixed joint, which owns no movable joint. So each member's hands,
wrists, elbows and sites are derived exactly as before (L2 for the prefix, L3 for the placement).
Components are copied with their member's prefix, so groups are the union. No role is derived
from two members together, so nothing new appears. ∎

One role is not a union: **`footprint`**. A cell stands in one place. It stands on a member's
driving base if one drives; else on its own root when every member is fixed; else it states no
footprint, because a member that walks or is carried stands where it is observed to.

Test: `test_composition_is_the_union_of_its_members`, on random cells of two or three robots.

### L5. Declaration agrees with derivation

*Remove a body's declared sites. Its derived wrist and elbow stand within 8 cm of the declared
ones at the work-ready pose.*

This is an empirical law, not a theorem: an author may place an elbow site anywhere. It holds on
every registered body that declares one, and it is what makes the derived roles of a body that
declares nothing trustworthy.

The derived elbow is `argmax_j min( d(shoulder, j), d(j, wrist) )` over the arm's joints: the
joint with the most arm on both sides of it. Shoulder joints sit at the shoulder and wrist joints
at the wrist, so the joint between the upper arm and the forearm is the one left.

Test: `test_a_declared_elbow_and_wrist_are_where_the_structure_puts_them`.

### L6. Sufficiency

*For a hand `h` with frame `l_h`: if joint `j ∉ h.joints`, then `FK_B(l_h, q)` does not depend
on `q_j`.*

Proof. `FK_B(l_h, q)` is a product over the joints on the path `r → l_h`. `h.joints` is every
independent joint on that path. A joint off the path does not appear in the product. ∎

So `h.joints`, their limits and `FK` are everything a task-space controller needs to place a
hand: no other joint of the body can disturb it, and none is hidden.

Test: `test_sufficiency_every_joint_that_moves_a_role_is_named_by_the_interface` perturbs every
joint of every body and checks that only a hand's own joints move it.

### L7 and L8. Lossless motion

These are laws of the motion a binding carries, and live with it in `sx-actions`.

- **L7. Round trip.** `targets(observe(q))` returns, for each role, `ρ_B(role, q)` and the
  gripper's opening at `q`. Proof: `observe` evaluates `ρ_B` and `targets` returns the same
  poses in the binding's frame; neither resamples or fills in.
  Test: `test_every_body_reads_itself_and_is_asked_what_it_read`, on all bodies.
- **L8. Equivalent encodings.** A motion and its relative form carry the same information:
  `absolute(relative(M)) = M`. Proof: the relative form keeps the first sample and the reference
  frame, and each delta is `p_{k-1}⁻¹ · p_k`; the product telescopes. A change of frame by one
  rigid transform is invertible for the same reason as L3.
  Tests: `test_relative_round_trip_retains_initial_pose_frame_and_grasp`,
  `test_reframe_round_trip_and_contact_geometry`.

### L9. A body follows its own motion

*A motion a body recorded of itself is followed at every sample, by every hand.*

Proof. Following stands the body where the motion's frame is; for its own motion that is where
it stood. A hand is its own correspondence, so by L7 each target is `ρ_B(hand, q_k)` for the
joint state `q_k` that was recorded, and `q_k` solves it. ∎

This is the law that makes the measured numbers below meaningful: a tracker that cannot find a
body's own recorded poses would report nothing about the body.

Test: `test_a_body_follows_its_own_motion_exactly` in `sx-actions`, on all bodies.

### L10. A grasp means the same on every hand

*A jawed hand states its grasp frame `G_h` in its own frame: origin where it grasps, `x` the way
it approaches, `y` the line its jaws close on. If hand `a` on one body is at pose `P` and hand
`b` on another is at `P · G_a · G_b⁻¹`, the two grasp the same place, from the same side, closing
on the same line.*

Proof. `P · G_a` is the grasp frame of `a` in the world. Hand `b` at `P · G_a · G_b⁻¹` has grasp
frame `P · G_a · G_b⁻¹ · G_b = P · G_a`. ∎

Parallel jaws are unchanged by half a turn about the approach, so `G` and `G · R_x(π)` are the
same grasp and a follower may take either. A hand that states no jaws has no grasp frame, and no
correspondence follows from the interface: a caller who follows with one is guessing, and
`track` says so (`by_grasp`).

This is what removes hand-made alignment between a recording device and a robot: neither tool
frame is known to the other, and neither needs to be.

Test: `test_a_jawed_hand_states_where_it_grasps`, on all bodies.

## Measured on real recordings

A law says the interface is consistent. It does not say a given robot can do a given human task.
That is measured. `sx_actions.tracking.track(motion, body, source=recorder)` makes any body follow
any recorded motion, and `python -m sx_pipeline.tracking_check DIR --rig yubi` (in `sx`,
`core/data/pipeline`) reads real handheld recordings through the rig's own roles, has every
registered body follow them, and commits the numbers per body: the roles it fills, how often each
hand is where the recorded hand was (in position and angle, and in position alone), and how often
the person opened a jaw wider than the body's can. No body has a line written for it in that
program, which is the theorem above, run.

Three things decide a number, and only the first is the interface's:

- **Correspondence** (L10). Exact for two jawed hands.
- **Placement.** A recording does not say where a fixed robot stands, so it is searched: one shift
  and one turn about the vertical, which by L3 changes nothing between the hands.
- **The arm.** An arm with fewer than six joints cannot hold an arbitrary pose, and a wrist with
  narrow limits cannot turn as a person's does. Position alone is reported beside the full pose
  so the two are told apart.

## The theorem

**If a program `P` is written over the interface, then for every registered body and every body
composed from them:**

1. `P` runs, or refuses by naming the role the body does not fill (L1).
2. `P` gives the same result on any renaming of the body (L2), so it holds no name.
3. Standing the body elsewhere changes `P`'s task-space results by that placement only (L3).
4. On a cell, `P` sees each member's hands as it would see them alone (L4).
5. The joints `P` commands for a hand are the only ones that move it (L6).
6. A motion `P` reads from the body and asks of it returns the body to where it was (L7), in any
   equivalent encoding (L8), and the body follows it (L9).
7. A grasp `P` reads from one jawed hand is the same grasp asked of any other (L10).

Proof. Each clause is the law cited, and each law holds for a composed body because L4 reduces a
cell to its members and L2 and L3 carry each member's laws across the renaming and placement. ∎

By the definitions above the interface is leakless (L2 and L6) and great (G1 by L1, G2 by L2 and
L6, G3 by L3, G4 by L4, G5 by L5, G6 by L7 to L10).

## What is not proven

- **The proofs are over the model, checked by tests, not by a proof assistant.** The tests run
  every law on every registered body at sampled joint states. Nothing here is mechanised in Lean.
- **Only programs over the interface are covered.** A consumer that parses the description,
  matches a link name or keeps a per-body table is outside the theorem, and several exist. The
  render pack that Rust and TypeScript read does not yet carry anatomy or roles, so those
  consumers still derive their own.
- **L5 is measured, not derived**, and its bound is 8 cm at one pose.
- **L6 is one direction.** It proves no hidden joint moves a hand. It does not claim that the
  hand's joints can reach a given pose: reach, singularities and collisions belong to the solver.
- **Kinematics only.** Nothing here speaks about dynamics, timing, contact or what a controller
  does with a target. A correct target can still be executed badly.
- **A motion from another body is a request.** L7 is exact on the same body and L10 makes the
  request exact across jawed hands. Whether the follower's joints can reach it is the arm's, and
  is measured, not proven; a wider grip than the hand has is held at the hand's travel.
- **L10 covers jaws.** A hand with fingers, suction or no gripper states no grasp frame yet.
