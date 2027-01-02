# Architecture

**Authoritative for:** the module inventory and responsibilities, dependencies, data flow and state ownership, architectural boundaries,
and design decisions with their rationale.
**Belongs elsewhere:** what is implemented/verified and known limitations → `PROJECT_STATE.md`; milestone status → `PHASE_PLAN.md`;
equations and sign conventions → `PHYSICS_CONVENTIONS.md`; test methodology → `TESTING.md`.
**Update when:** a module is added/removed/re-scoped, a dependency or ownership rule changes, or a design decision is made or reversed.
Describes only modules that exist; planned systems are not listed here until they are built.

## Principle
One authoritative simulation (`SimWorld`) owns all physical state. Motorcycle parts are independent rigid bodies coupled through generic constraints and explicitly modeled forces. Rider segments will follow the same multibody approach. Godot nodes only visualize published state. The core is generic: no vehicle or rider special cases.

## Modules
| Module | Responsibility |
|---|---|
| `Simulation/Core/sim_config.gd` | All numerical parameters (`Resource`) + `validate()` / `is_valid()` — the single home of parameter rules |
| `Simulation/Core/sim_mass_properties.gd` | Mass, inverse mass, full 3×3 local inertia + inverse, world transforms, box/sphere helpers; `validate_inertia()`, `valid`/`error_message` |
| `Simulation/Core/sim_body_state.gd` | Kinematic snapshot + interpolation (render contract) |
| `Simulation/Core/sim_rigid_body.gd` | Body state (COM pose, physical velocities, solver-scratch split velocities, accumulators), force/torque/impulse API; `set_mass_properties` rejects invalid input (returns bool) |
| `Simulation/Core/sim_integrator.gd` | Semi-implicit Euler, implicit-midpoint gyroscopic update (`solve_free_rotation`, Newton in float64; returns false when it fails), quaternion exponential update; positions advance with physical + split velocity |
| `Simulation/Core/sim_force_provider.gd` | Generic base class of a per-step force provider (`involved_bodies()`, `validate()`, `apply_forces(dt, config)`, `enabled`); see D21 |
| `Simulation/Core/sim_world.gd` | Body, constraint and force-provider registry (`add_force_provider()`/`remove_force_provider()`; `remove_body()` also drops providers that involve the body),  accumulator-driven fixed stepping, step pipeline (zeroes the split velocities around the solve), non-finite/invalid-state detection with step abort and rollback (`numerical_fault`), diagnostics, `preflight()` |
| `Simulation/Solver/constraint_row.gd` | Scalar row: Jacobian, bias, softness, effective mass, accumulated impulse, [min,max] limits, warm start, PGS update; split channel (split bias, split bounds, split accumulated impulse, `solve_split()`) |
| `Simulation/Solver/velocity_jacobian_row.gd` | Opt-in `ConstraintRow` subclass with a velocity-side angular Jacobian distinct from the impulse (wrench) Jacobian: velocity, effective mass and split channel use the velocity side, warm start and physical impulses the full wrench. Used only by the tyre patch |
| `Simulation/Solver/sim_constraint.gd` | Base constraint between two bodies owning rows; `_update_rows` hook; `solve_iteration()` and `solve_split_iteration()` hooks (default: every row in order); `reset_warm_start()` (invalidates carried impulses after an aborted step; override if state lives outside the rows); `validate()`/`is_valid()` (default valid) |
| `Simulation/Solver/ball_joint_constraint.gd` | Ball joint: 3 rows (physical `Cdot = 0`, split bias for the anchor error), anchor queries |
| `Simulation/Solver/hinge_joint_constraint.gd` | Hinge: 8 rows (3 anchor, 2 axis alignment, motor, lower limit, upper limit), continuous angle, torque→impulse cap; extends `SimConstraint`, uses `ConstraintRow` unchanged, solved by the unchanged `ConstraintSolver` |
| `Simulation/Solver/prismatic_joint_constraint.gd` | Generic prismatic joint: 7 rows (2 lateral, 2 axis alignment, 1 twist, lower limit, upper limit) = free axial translation, 5 constrained DOF, optional finite travel limits, signed translation coordinate; extends `SimConstraint`, uses `ConstraintRow` unchanged, unchanged `ConstraintSolver`; `from_world()` factory like the hinge's |
| `Simulation/Solver/contact_constraint.gd` | Generic one-point contact: unilateral normal row (speculative physical bias; penetration removed through its split channel) + isotropic Coulomb friction (two tangent rows solved as one 2×2 block and projected onto a disk); extends `SimConstraint`, reuses `ConstraintRow`, validates its own data |
| `Simulation/Solver/constraint_solver.gd` | prepare → iterate `solve_iteration()` of each active constraint (physical pass) → zero the split velocities of the bodies involved → iterate `solve_split_iteration()` (split pass) → finish; generic (no body-type or contact logic) |
| `Simulation/Motorcycle/motorcycle_body_spec.gd`, `motorcycle_joint_spec.gd`, `motorcycle_suspension_spec.gd`, `motorcycle_rear_suspension_spec.gd` | Plain data for one body (name, mass, COM inertia tensor, COM pose, box proxy size), one joint (world point, world axis), the front suspension (spring seats, stiffness, damping, rest displacement, travel limits) and the rear suspension (two world attachment points, stiffness, damping, rest length) |
| `Simulation/Motorcycle/rear_suspension.gd` | `RearSuspension` (a `SimForceProvider`): direct linear spring-damper between the chassis and the swingarm along the instantaneous attachment line, equal and opposite forces at the two attachment points; `from_world()`; queries (`length()`, `direction()`, `extension()`, `relative_extension_rate()`, `spring_force()`, `damping_force()`, `axial_force()`, `spring_energy()`, `damping_power()`); `MIN_LENGTH` |
| `Simulation/Motorcycle/motorcycle_tire_spec.gd`, `tire_model.gd`, `tire_ground_contact.gd` | M2.4.2 tyre: `MotorcycleTireSpec` (validated per-wheel parameters, illustrative prototype values), `TireModel` (pure static slip, combined-slip force law and rolling-resistance functions) and `TireGroundContact` (a `WheelGroundContact` subclass: unilateral normal response plus the tyre as the ONLY owner of the tangential response, implicit solve, rolling-resistance moment, diagnostics); motorcycle-level, no change to Core or Solver |
| `Simulation/Motorcycle/tire_geometry.gd` | M2.5.1 finite-width tyre cross-section: `TireGeometry` (validated width and crown radius per tyre, the single home of the geometry rules) with pure static evaluation against a plane (`lowest_point`, `point_at_offset`); data and calculation only, no scene tree, no body mutation, no contact, force or constraint; motorcycle-level, no change to Core or Solver |
| `Simulation/Motorcycle/wheel_ground_contact.gd`, `motorcycle_ground_spec.gd` | M2.4.1 `WheelGroundContact` (a `ContactConstraint` subclass: wheel-plane geometry, per-step re-seating, activation) and the ground plane data; motorcycle-level, no change to Core or Solver |
| `Simulation/Motorcycle/front_suspension.gd` | `FrontSuspension` (a `SimForceProvider`): linear spring-damper along the fork joint's axis, equal and opposite forces at the two spring seats; queries (`displacement()`, `relative_velocity()`, `spring_force()`, `damping_force()`, `axial_force()`, `spring_energy()`, `damping_power()`) |
| `Simulation/Motorcycle/motorcycle_config.gd` | `MotorcycleConfig`: the six body specs, four hinge specs, the fork's prismatic joint spec, the front and rear suspension specs and wheel dimensions; `validate()` (single home of the rules, one message per violated rule); `wheel_inertia()` hollow-cylinder helper |
| `Simulation/Motorcycle/motorcycle_builder.gd` | `MotorcycleBuilder.build(config, world = null)`: validates, creates the six bodies, four `HingeJointConstraint`s and the fork's `PrismaticJointConstraint` (via `from_world`) and registers the `FrontSuspension` and the `RearSuspension` (in that order) as force providers in one `SimWorld`, self-checks the construction contract, rolls back on any failure; `hinge_reference()`, `construction_error()` |
| `Simulation/Motorcycle/motorcycle_assembly.gd` | Result object: the world plus named references to the six bodies, the four hinges, `fork_joint`, `front_suspension` and `rear_suspension`; `bodies()`, `force_providers()` (front, rear), `joints()` (the four hinges), `constraints()` (all five), `total_mass()`, `max_anchor_error()`, `max_axis_error()`, `fork_error()`. Owns no physical state |
| `Simulation/Motorcycle/motorcycle_prototype.gd` | `MotorcyclePrototype.config()`: ILLUSTRATIVE fixture values (not a real motorcycle), derived from a few named dimensions |
| `Simulation/Debug/debug_draw_3d.gd`, `simulation_debug.gd` | Line batcher (ImmediateMesh); world axes, COM markers, local axes, joint anchors, text report |
| `Simulation/Debug/geometry_wireframe.gd` | Toggleable wireframe (one `Node3D`, owned by the motorcycle scene) of the PHYSICAL collision boxes plus the tyre surfaces (geometry only): one item per `assembly.collision_boxes` entry, built from `MotorcycleCollisionBox.edge_vertices()` and placed with the owner's interpolated published pose; each item keeps the box's geometry signature (size, centre, orientation) and is rebuilt only when it changes; skipped items in `diagnostics`. Reads the assembly and published state only; no wheel box, no tyre surface, nothing from `visual_size` |
| `Simulation/Motorcycle/motorcycle_collision_box.gd`, `box_ground_contact.gd` | M2.5.2 physical oriented-box geometry (owner, body-local centre / orientation / size, friction; one authoritative definition) and the corner contact slot built on the generic `ContactConstraint` |
| `Simulation/Motorcycle/motorcycle_controls.gd`, `motorcycle_control_spec.gd`, `steering_gain_schedule.gd`, `Simulation/Core/pid_controller.gd` | M2.5.2 basic direct controls (a `SimForceProvider`) and their limits; steering is a lean PID producing a steering torque (`PidController`: generic, scene-free; `SteeringGainSchedule`: speed -> kp / ki / kd) |
| `Simulation/Motorcycle/front_wheel_calibration.gd` (+ `.cfg`), `Simulation/Presentation/grid_floor.gd`, `Scenes/Ui/` | Presentation / debug tooling of the scene: front-wheel forward offset applied to a fresh configuration before the build (persisted by `ConfigFile`), a shader grid drawn on the ground plane, a draggable panel and a range-bar control. Assets: `Assets/Models/YamahaR1/` (visual meshes in each body's COM frame; `Tools/r1_visual_prep` regenerates them). None of it is read by the simulation |
| `Simulation/Presentation/body_visual_proxy.gd`, `simulation_renderer.gd` | Interpolated primitive-mesh proxies, read-only; a proxy mesh may be offset from the COM frame and a body may have several proxies (wheel cylinder + spoke markers) |
| `Simulation/Presentation/rider_mesh_visual.gd` | Skinned rider model (`Assets/Models/Rider/rider.glb`) posed from interpolated rider bodies and joint anchors, read-only. No IK solver (the physics already satisfies grips, pegs and hinge limits). The skeleton is flattened so each bone can be stretched along its axis to the physical segment length |
| `Scenes/main.tscn`, `Scenes/simulation_test.tscn` (+ `.gd`) | Entry scene; inspection scenario (double pendulum, free spinner), camera, HUD, key controls |
| `Scenes/motorcycle_test.tscn` (+ `.gd`) | Demonstration (built with `MotorcyclePrototype.config_with_collision()`): the prototype under gravity on the flat static ground, per-wheel contact markers and a HUD (F3 shows / hides all debug elements, hidden by default; F4 calibration panel, F5 customization panel with lean-PID telemetry and tuning and live suspension sliders; the R1 meshes and the grid floor are presentation only; tyre results from one per-wheel path, `_wheel_report`: a wheel with a distributed patch uses `TireGeometry.lowest_point`, the aggregate patch contact and `TireModel.slip` at `centre_of_pressure()`, a wheel without a patch uses `WheelGroundContact` and the default slip contact point; the two paths are mutually exclusive per wheel; active box corner contacts, control inputs); translates the keyboard into normalized control inputs once per frame (`inputs_from_keys`, W/Up, S/Down, A/Left, D/Right); renders published state and reads solver results only; simplified rider and powertrain, procedural engine sound (see "Engine audio"); no stabilizer |
| `Tests/` | Headless runner, assertion base class, test files (see `TESTING.md`) |
| `Tools/make_delivery.sh` | Verified ZIP + manifest + SHA-256 (three separate files) from an exact commit; see `AGENTS.md` §7 |

## Dependency rule
`Presentation/Debug → Core/Solver`, never the reverse. `Motorcycle → Core/Solver` only: Core and Solver never reference `Motorcycle`, and `Motorcycle` never references the scene tree, `Presentation` or `Debug`. `Debug` may read a `MotorcycleAssembly` and its collision-box objects (read-only; `geometry_wireframe.gd`), and nothing in `Core`, `Solver` or `Motorcycle` depends on it. Core and Solver are scene-tree free (`RefCounted`; `SimConfig` is a `Resource`).
Scripts reference each other through `preload` constants (no `class_name`), so headless runs need no import step.

## State ownership and data flow
`SimWorld.bodies` owns the list; each `SimRigidBody` owns its pose, velocities and accumulators. `SimWorld.constraints` owns the constraints; each
constraint owns its rows (and their warm-start impulses). `SimWorld.force_providers` owns the force providers; a provider owns only its own parameters and reads body state. Only `SimWorld.step()` and the integrator mutate bodies during a step; the solver changes
bodies only through their velocities. External code may apply forces/impulses between steps. Render code reads `previous_state` / `published_state` only.

### Execution pipeline (`SimWorld._step_unchecked`, after `preflight`)
capture previous state → add gravity force (m·g) → **force providers** (`apply_forces(dt, config)` of every enabled provider, from the start-of-step state) → integrate velocities (F/m, torque, implicit gyroscopic update) → **state check** (dynamic velocities; poses of all bodies, static included) → zero split velocities → constraint prepare → **physical PGS pass** → **state check** (velocities) → **split-impulse PGS pass** →
integrate positions (x += (v + v_s) dt, q = exp((ω + ω_s) dt/2) q) → zero split velocities → **state check** (velocities and poses) → publish state → clear accumulators.
Stabilization is the split pass: positional error is corrected through temporary split velocities that move the pose and are never stored as physical velocity (decisions D13–D15).
The physical pass never reads split state and the split pass never reads or writes physical velocities or impulses (it reads only poses and inertia through the shared Jacobians), so the ordering only fixes determinism. Friction, motor and speculative biases live entirely in the physical pass; `SimWorld` and `ConstraintSolver` contain no joint- or contact-specific stabilization logic.

### Integration method
Semi-implicit Euler (velocities first, positions from the new physical velocities plus the split velocities of the step). Rotation uses the exact exponential map of the new world-frame ω applied as a
pre-multiplied increment, then normalizes. The torque is a first-order kick; the gyroscopic part is an implicit midpoint step of Euler's equations in the body frame,
which conserves `|L|` and the rotational kinetic energy of a torque-free body exactly and therefore bounds `|ω|` for any dt (equations, properties and limits:
`PHYSICS_CONVENTIONS.md`, "Rotational dynamics"; decision D16). The world-frame direction of `L` is only first-order accurate.

## Validation and failure behavior
- Rules live in two places only: `SimConfig.validate()` (parameters) and `SimMassProperties.validate_inertia()` plus the constructor (mass/inertia);
  constraints validate their own data in `SimConstraint.validate()` (empty = valid). Rules: `PHYSICS_CONVENTIONS.md` (inertia), `sim_config.gd` (config ranges). Nothing is clamped or repaired.
- `SimWorld.preflight()` runs at the start of **every** `advance()` and `step()` (`SimConfig` and constraint data are mutable after construction). If the
  config (or a null config), any body's mass properties, any constraint's data, or any constraint's world membership is invalid: `advance()` returns 0, `step()` returns false, **no state is touched**
  (accumulator, bodies, force accumulators, step count, time), `rejected_step_count` increments, `last_error` holds the reason, and `push_error` fires once per
  distinct message (not per call). Fixing the cause resumes simulation.
- `SimWorld.add_body()` returns null for invalid mass properties; `SimWorld.add_constraint()` returns null for a null constraint, a constraint with a null body or a body that is not a registered member of this world, or invalid constraint data.
  `interpolation_alpha()` returns 0 for an invalid timestep. `step()` returns bool; `SimRigidBody.set_mass_properties()` returns bool.
- `SimWorld.add_force_provider()` returns null for a null provider, a provider that involves a null body or a body that is not a registered member (identity), or invalid provider data (`validate()`); `preflight()` re-checks membership and `validate()` of every provider every step, exactly like constraints.
- `BallJointConstraint` inherits the always-valid default. `HingeJointConstraint` and `ContactConstraint` validate their own data in `validate()` (nothing is duplicated in `SimWorld`), so invalid contact data is refused both by `add_constraint()` and by `preflight()` after later mutation.

### Numerical failure containment (D17)
`SimWorld` checks the state at three points of every step: after the velocity integration and before the constraint solve (a failed gyroscopic solve; non-finite linear/angular/split velocity of dynamic bodies;
non-finite position or a non-finite / non-unit orientation beyond 1e-5 of **every** body, static bodies included, plus a non-finite world inertia of dynamic bodies), after the constraint solve
(velocities), and after the position integration (velocities and poses again) — in this order so that a bad value never enters the solver and never reaches `published_state`.
Static bodies are exempt from the velocity and world-inertia checks only: their pose is published and read by constraints like any other. Everything the check rejects is only detected, never repaired. On the first violation the step is **aborted**: every body is restored to the state captured at the start of the step (`previous_state`),
forces and split velocities are discarded, nothing is published, time and `step_count` do not advance, `numerical_fault` / `last_error` record the body id, name, quantity,
stage and step, and `push_error` fires once. The internal step reports success explicitly: `step()` returns true only for a completed step and false both when preflight refuses
it (counted in `rejected_step_count`) and when it was aborted (not a rejection). While `numerical_fault` is set `preflight()` refuses all steps (`step()` returns false, `advance()` returns 0)
until `clear_numerical_fault()`. There is no clamping or repair of velocities or poses; the check only detects.

Rollback restores the state captured at the start of the *aborted step*, not the last published state. If the caller corrupted a pose before `step()` (for example a static body's position set to NaN), that pose is already in the snapshot,
so it is detected before the constraint solve, the step aborts, and the rollback restores the same invalid pose. `clear_numerical_fault()` only clears the flag; it does not repair body state, so the next step detects the invalid pose
again. The caller must restore a valid position/orientation (or remove and recreate the body) and then call `clear_numerical_fault()`. This is deliberate rollback behaviour, not an automatic-recovery guarantee (`PROJECT_STATE.md`, limitations).

`advance()` policy after a fault: the first aborted step ends the call immediately; `advance()` returns only the steps that completed. The aborted step is not counted and its `dt` is not
subtracted, so the accumulator keeps the aborted step's time and all unattempted time (including that call's frame time); the backlog guard does not run, so no time is dropped. Later calls
are refused by `preflight()` (the refused frame time is not accumulated), so a failed step is never retried automatically; after `clear_numerical_fault()` the preserved time is consumed
normally (still subject to `max_steps_per_frame`).

Constraint solver state: the solver rewrites the carried warm-start impulses (row `accumulated_impulse`, `ContactConstraint`'s world-space friction impulse) before a fault can be detected
after the solve, possibly with non-finite values. An abort therefore **invalidates** them: `SimWorld` calls `SimConstraint.reset_warm_start()` on every constraint (rows via
`ConstraintRow.reset_impulses()`), so the first step after `clear_numerical_fault()` starts from a cold, consistent solver state. Snapshot-and-restore was rejected: it would add a copy per row
to every normal step to preserve warm-start values of a world that, after a fault, has to be inspected and repaired by the caller anyway. The hinge angle tracker needs no handling:
the solver only samples the unchanged start-of-step poses, which equal the restored poses.

## Motorcycle assembly (M2.1, front fork extended in M2.2, rear suspension in M2.3)
`Simulation/Motorcycle/` builds the vehicle **on top of** the generic simulator; it adds no motorcycle logic to `Simulation/Core` or `Simulation/Solver`.
Body / joint graph (joint between A and B; the hinges are unmodified `HingeJointConstraint`s, the fork joint a generic `PrismaticJointConstraint`, all registered in one `SimWorld` with their bodies; the two spring-dampers are force providers of the same world):

```
chassis --steering_head (axis: raked steering axis)--> steering (steering stem + upper fork structure)
   |                                                        \--fork_travel (prismatic, along the fork axis = steering axis)--> fork_slider (lower fork + axle carrier)
   |                                                                                                                         \--front_axle (+X)--> front_wheel
   \--swingarm_pivot (+X)--> swingarm --rear_axle (+X)--> rear_wheel
        front suspension: spring-damper force provider between steering and fork_slider, along the fork axis
        rear suspension:  spring-damper force provider between chassis and swingarm, along the line between two attachment points (no joint, no body)
```
All six bodies are dynamic with their own mass and full inertia tensor about their own COM; nothing is merged into the chassis or into each other (the slider is not merged into the wheel or the steering assembly). Each hinge frees exactly one relative rotation and
constrains the other five relative DOF (3 translation, 2 rotation); the prismatic joint frees one relative translation and constrains the other five. The hinges have no limits, motor, spring or damper; the fork has the spring-damper and travel limits; the swingarm hinge is free but the chassis and swingarm are coupled by the rear spring-damper force pair; a ground is optional (M2.4.1) and there is no tire force model or drive. The assembly is a free 6-body tree with 4 internal rotational DOF and 1 internal translational DOF.

Construction contract: the configuration gives geometry **once**, in world coordinates at the reference pose (COM poses, and for each hinge a pivot point and axis). The
builder derives each body's local anchor, axis and reference direction with `HingeJointConstraint.from_world`, using one deterministic world reference direction per hinge
(`hinge_reference`: the world basis vector least aligned with the axis, projected perpendicular to it; the fork joint uses the same helper). The two local axes and reference vectors of a hinge are therefore
generally different vectors (fork frame rotated by the rake, swingarm frame by its tilt), while the world frames coincide: zero anchor error, zero axis error, zero angle.
`construction_error()` re-checks this (anchors 1e-5 m, axes 1e-5 rad) on the finished assembly. Failure policy follows `add_body` / `add_constraint` / `from_world`:
`build()` returns null with `push_error`; an invalid configuration is rejected before anything is registered, and any later failure (mass properties, `add_body`, hinge
creation, prismatic joint creation, `add_constraint`, front and rear suspension creation, `add_force_provider`, construction contract) removes exactly the bodies, constraints and force providers this call added (a passed-in world keeps its earlier content; body ids are not reused).
The prototype fixture is deliberately separate from the schema (`motorcycle_prototype.gd`) and is labelled illustrative.

Sign conventions of the fixture (not of the schema; the axis sign in the config defines the positive angle): steering hinge positive = steering left; swingarm positive = rear end down;
wheel axle +X, so rolling forward is a negative rate about the axle axis.

## Front suspension (M2.2)
Update flow per fixed step: `SimWorld._step_unchecked` → gravity → `FrontSuspension.apply_forces(dt, config)` (reads the fork joint's world axis and the two bodies' current poses and velocities; `apply_force_at_point` on the slider and, reversed, on the steering assembly) → velocity integration → solver (the prismatic rows constrain the five directions and the limits act on the axial one) → position integration. Dependencies: `FrontSuspension → SimForceProvider` (Core), `PrismaticJointConstraint` (read-only queries), `SimRigidBody`; nothing in Core or Solver references the suspension. The spring seats and the axis come from configuration world geometry (builder: `FrontSuspension.from_world`); the prismatic joint's axis points from the steering assembly toward the slider, so a positive coordinate is fork extension. Equations, signs and energy behaviour: `PHYSICS_CONVENTIONS.md` ("Prismatic joint", "Front suspension spring-damper").

## Rear suspension (M2.3)
Update flow per fixed step: `SimWorld._step_unchecked` → gravity → each registered provider in registration order (front, then rear) → velocity integration → solver → position integration. `RearSuspension.apply_forces(dt, config)` reads the two bodies' current poses and velocities, forms `d = p_s - p_c`, `n`, `l`, `l_dot` from the attachment points and applies `+F n` at `p_s` to the swingarm and `-F n` at `p_c` to the chassis (`apply_force_at_point`). Dependencies: `RearSuspension → SimForceProvider` (Core) and `SimRigidBody`; it references neither a joint nor the prismatic/hinge solver code, and nothing in Core or Solver references it. The attachment points come from configuration world geometry (builder: `RearSuspension.from_world`). The provider is held by `MotorcycleAssembly.rear_suspension` and is the second entry of `world.force_providers`. Equations, signs and the degenerate-geometry threshold: `PHYSICS_CONVENTIONS.md` ("Rear suspension spring-damper").

## Ground contact (M2.4.1)
**Ownership.** The ground is a static `SimRigidBody` (`ground`, zero inverse mass, identity orientation at the plane point) registered in the same `SimWorld` as the motorcycle; the wheel contacts are `WheelGroundContact` constraints (`Simulation/Motorcycle/`, a subclass of the generic `ContactConstraint`; body A = ground, body B = wheel) registered in `world.constraints`. `MotorcycleAssembly` holds named references (`ground`, `front_wheel_contact`, `rear_wheel_contact`) and owns nothing physical. Ground and contacts exist only when `MotorcycleConfig.ground` is set (default null = the M2.1-M2.3 assembly). `Simulation/Core` and `Simulation/Solver` contain no ground, wheel or motorcycle logic and were not changed.
**Per-fixed-step update path.** `SimWorld._step_unchecked` → gravity and force providers → velocity integration → `ConstraintSolver.solve` → for every enabled constraint `prepare(dt, config)`. `WheelGroundContact.prepare()` runs there, from the start-of-step poses: it recomputes the wheel's lowest point, the plane point and the normal (`compute_geometry`), re-seats `local_anchor_a/b` and `local_normal_a`, decides activation, and then calls the generic `ContactConstraint.prepare()` (rows, speculative bias, split bias, warm start). Because the solver calls `prepare()` once per executed fixed step, a frame that runs several steps in `SimWorld.advance()` refreshes the geometry at every one of them (tested through `refresh_count` and an independent evaluation of the start-of-step pose) and a frame without a step refreshes nothing. No change of body state happens outside this lifecycle; a refresh uses the unchanged poses. This was possible without any generic extension (no callback framework); the alternative of re-seating the anchors from the scene once per frame was rejected because it is stale for every step but the first and runs at the render rate.
**Lifecycle.** A contact is active when the geometry is valid and `gap <= activation_distance + approach_speed * dt`. An inactive contact (separated, or degenerate geometry) calls `reset_warm_start()` (physical normal impulse and the carried friction vector), clears the row effective masses and the split flag, and its `solve_iteration()`, `solve_split_iteration()` and `finish()` do nothing: it adds no impulse and keeps no ghost state, and re-contact starts cold. Wheels approaching, touching, penetrating and separating are all handled by the generic rows (speculative `g/dt` bias, split-impulse penetration correction, unilateral normal, Coulomb disk); `contact_state()` is a diagnostic only. After an aborted step `SimWorld._abort_step` resets the warm start of every constraint, contacts included. Disabling the contacts (`set_ground_contacts_enabled(false)`) also discards the carried impulses; `remove_ground()` removes both contacts and the ground body, and `SimWorld.remove_body` drops a body's constraints in any case, so no orphaned constraint can remain.
**Validation and rollback.** The configuration (finite point, finite unit normal, finite friction >= 0, finite activation distance >= 0, wheel axles not parallel to the normal at the reference pose) is validated before anything is registered; the ground rules are repeated by `WheelGroundContact.validate()` and re-checked by `preflight()` every step, which also refuses a ground that has become dynamic. The builder registers the ground body and the two contacts after the suspension providers; a failure at any point removes exactly the objects the call added (ground body, contacts, joints, providers, bodies).
**Boundaries and dependencies.** `WheelGroundContact → ContactConstraint (Solver), SimRigidBody`; `MotorcycleBuilder → WheelGroundContact`; presentation reads published state and `WheelGroundContact.compute_geometry` (a pure function) for the markers. Nothing in Core or Solver references the motorcycle package. Geometry, approximation and operating domain: `PHYSICS_CONVENTIONS.md` ("Ground plane and wheel contact").
**Rejected / deferred.** A generic per-step "constraint refresh" hook in Core/Solver (not needed: `prepare()` is already the per-step hook; adding one would be the callback framework the assignment excludes); a general collision-detection layer (out of scope); tyre-width patches and multi-point manifolds (M2.5 or later); a roll-stabilizing stand or damping (never: it would hide the physics); collision of the other bodies with the ground (not needed for the foundation; see `PROJECT_STATE.md`).

## Tyre model (M2.4.2)
**Ownership.** A wheel with a tyre specification (`MotorcycleConfig.front_tire` / `rear_tire`, default null = the M2.4.1 generic contact) gets a `TireGroundContact` instead of a `WheelGroundContact` (`Simulation/Motorcycle/`; a subclass, so the geometry, activation and per-step re-seating of M2.4.1 are reused unchanged). `MotorcycleAssembly.front_tire` / `rear_tire` are named references to those contacts (the tyre IS the contact of its wheel: it references the right wheel and contact by construction) and own nothing. The tyre spec is copied by the builder; later edits of the configuration do not reach the simulation. `Simulation/Core` and `Simulation/Solver` were not changed; the only edit of M2.4.1 code is a one-method hook, `WheelGroundContact._prepare_active()`, whose default is the previous `ContactConstraint.prepare()` call.
**Friction ownership (decision).** M2.4.1 uses isotropic Coulomb friction inside `ContactConstraint`. Adding tyre forces on top would count the ground friction twice. The tyre contact therefore bypasses the generic friction block completely (`_prepare_active()` never warm starts it, `solve_iteration()` never solves it, `_solve_friction()` is empty) and re-aims the two tangent rows at the tyre axes; they carry only the tyre impulse. The unilateral normal row is the generic one and stays active. One owner per wheel: tyre if configured, generic Coulomb otherwise, never both. Tyre disabled = frictionless normal contact. Rejected: a force provider adding explicit tyre forces (explicitly unstable for the wheel's low axle inertia, uses a stale normal load, and cannot give an implicit slip response); clamping a generic Coulomb disk to the tyre limits (cannot represent slip-dependent, anisotropic forces); a generic tyre framework or a generic solver extension (not needed, excluded).
**Per-fixed-step order.** `SimWorld._step_unchecked` → gravity and force providers (external wheel torques of tests act here) → velocity integration → `ConstraintSolver.solve`: for every enabled constraint `prepare(dt, config)`; `TireGroundContact` then (1) refreshes the geometry from the start-of-step pose and decides activation, (2) re-derives the tyre axes, the slip rows, the 2x2 response `G`, the reference speed `D` and the frozen spin, (3) prepares and warm starts the normal row, (4) warm starts the carried tyre impulse (projected, scaled into the current ellipse). Then in each of the `solver_iterations` physical iterations: normal row → tyre tangential impulse from that iteration's normal impulse (the load) → rolling-resistance angular impulse. The split pass touches only the normal row (penetration), never the tyre. `finish()` stores the tyre impulse for the next warm start. Every internal fixed step of `advance()` repeats all of this from the then-current state; nothing is evaluated per rendered frame.
**Speculative contact is not tyre contact.** The generic normal row stays speculative (M2.4.1, unchanged); its positive impulse at a small positive gap is collision prevention. `TireGroundContact` computes `_touching = gap <= TOUCH_TOLERANCE` in `_update_rows()` (the start-of-step gap the normal row uses; the constant is the existing one of `WheelGroundContact`, no new tolerance) and gates every tyre effect on it: `_prepare_active()` clears the carried tyre impulse instead of warm starting it, `_solve_tire()` and `_solve_rolling_resistance()` have a zero target, `normal_load()` and `friction_utilization()` report zero physical load. Rejected: changing the generic speculative policy or the activation distance (it would hide a tyre-specific defect and alter the M2.4.1 contact); gating on the sign of the normal impulse (that is exactly the defect).
**Normal load.** `N = lambda_n / dt` from the accumulated physical normal impulse of the same iteration (units: impulse over the fixed step), only while the wheel is geometrically touching (see above). An inactive contact discards all impulses in `reset_warm_start()` (also overridden to clear the tyre impulse and the rolling-resistance impulse), so there is no load, no tyre force and no rolling moment after separation, and re-contact starts cold. Slip, load and forces of the last step are read by queries; slip can also be evaluated from any state with the pure `TireModel.slip`.
**Why the tangential response is implicit inside the solver.** The slip stiffness of a tyre is large compared with the wheel's axle inertia (`c R^2 dt / I > 2` for the prototype wheel), so an explicit per-step force diverges; the closed-form 2x2 implicit solve per iteration is stable for any stiffness and needs the same-iteration normal load, which only the solver has. The ground is static and takes no impulse; the wheel receives the linear and the angular (`r x P`) response from one impulse at the contact point.
**Boundaries and dependencies.** `TireGroundContact → WheelGroundContact, TireModel, MotorcycleTireSpec`; `TireModel → WheelGroundContact.compute_geometry` (pure); `MotorcycleBuilder → TireGroundContact`; presentation/HUD reads published state and `TireModel.slip`. The builder's rollback is unchanged and covers the tyre contacts (they are the wheel contacts). Equations, signs and units: `PHYSICS_CONVENTIONS.md` ("Tyre behaviour"). Limitations and verification: `PROJECT_STATE.md`, `TESTING.md`.
**Rejected / deferred.** Relaxation length and tyre deformation, a full empirical (Pacejka) model, camber thrust, tyre width/contact patch, load sensitivity, temperature/wear (all excluded by the assignment or later work); engine, clutch, gearbox, final drive, rider and automatic control (M2.5/M2.6 and later, not implemented).

## Finite-width tyre geometry (M2.5.1)
**Ownership.** `TireGeometry` (`Simulation/Motorcycle/tire_geometry.gd`, `RefCounted`) is plain data (`width`, `crown_radius`) plus `validate(wheel_radius)` (the single home of the rules; `MotorcycleConfig` only calls it, prefixed `front`/`rear`) plus pure static functions. `MotorcycleConfig.front_tire_geometry` / `rear_tire_geometry` (default null = no geometry, every earlier configuration is unchanged) are independent objects (the same instance for both is rejected) and independent of `front_wheel_width` / `rear_wheel_width`, which stay visual/inertia dimensions. The builder validates them with the rest of the configuration before registering anything and stores copies in `MotorcycleAssembly.front_tire_geometry` / `rear_tire_geometry`; later configuration edits do not reach the assembly.
**API.** `TireGeometry.lowest_point(position, orientation, geometry, wheel_radius, plane_point, plane_unit_normal)` returns the lowest point of the finite-width surface; `point_at_offset(..., lateral_offset)` returns the lowest point of the single circle at a given offset across the tread (the building block a sampled patch can use). Both return one dictionary (`valid`, `reason`, `axle`, `normal`, `wheel_point`, `ground_point`, `gap`, `lateral_offset`, `lateral_fraction`, `at_shoulder`, `unclamped_offset`, `profile_radius`, `radial_direction`, `local_point`) with finite placeholders when invalid; `profile_radius(wheel_radius, offset)` and `shoulder_drop()` expose the profile. Nothing that can vanish is normalised, and invalid dimensions, non-finite or non-unit input and overflowing results are reported, never passed on. Equations: `PHYSICS_CONVENTIONS.md` ("Finite-width tyre geometry").

**Visualization (M2.5.1.2, reworked in M2.5.2).** `Debug/geometry_wireframe.gd` draws the physical collision boxes (see the next section) and, separately, the tyre surfaces of wheels with a `TireGeometry` (geometry only); the `visual_size` / wheel-dimension boxes were removed so that there is one authoritative source of box geometry. Presentation only: it adds no state, force or constraint to `SimWorld`.
**Dependencies and boundaries.** `TireGeometry` depends on nothing (not on the scene tree, bodies, the solver or `WheelGroundContact`); `MotorcycleConfig`, `MotorcycleBuilder` and `MotorcycleAssembly` depend on it. The wheel-ground contacts and the tyre model do NOT use it yet: contact, normal response and tyre forces are the one-point M2.4.1/M2.4.2 behaviour. M2.5.2 (not started) can sample `point_at_offset` across the tread without replacing the profile model.
**Rejected / deferred.** Putting the geometry into Core/Solver or a generic tyre framework (motorcycle-specific, excluded); making the wheel contact use the finite-width point now (that changes contact behaviour and is M2.5.2 or later); a measured or tabulated profile (not warranted for this simulator at this stage); deriving the width from `front_wheel_width` (those are visual/inertia dimensions and must not be conflated).

## Collision boxes, box-ground contacts and basic controls (M2.5.2)
**Ownership.** `MotorcycleConfig` holds up to four `MotorcycleCollisionBox` specs (`chassis_box`, `steering_box`, `fork_slider_box`, `swingarm_box`; null = no collision geometry) and an optional `MotorcycleControlSpec`. The builder stores an independent copy of each box in `assembly.collision_boxes` (by owner name) — the SAME object that the contacts and the wireframe read — and, when the configuration has a ground, registers eight `BoxGroundContact` slots per box (ground = body A, the owner = body B) in `assembly.box_contacts`. No body, joint or provider is added for the geometry; wheels never own a box and never get a box contact: the `TireGroundContact` stays their only ground contact (registered exactly once per wheel). Construction stays transactional (failure while registering any box contact or the controls removes every body, constraint and provider of the call).
**Contact generation.** A slot is one corner of one box (corner order = bit 0 x, bit 1 y, bit 2 z of the half-extent signs). Each fixed step `prepare()` re-derives the corner from the start-of-step pose, re-seats the anchors and normal, and is active iff the corner is finite and its gap is at most `activation_distance + approach speed * dt` (speculative, like the wheel contact). Selection is therefore a pure function of pose and velocity with fixed slot identity: no tie-breaking, the same corners every step for unchanged geometry; coplanar corners are all kept (a face needs them against tipping). An inactive slot discards its normal and friction impulses, so re-contact starts cold. The generic solver is unchanged; normal response, split-impulse penetration correction and Coulomb friction (the box's `friction`) are the generic contact's. An invalid box makes `validate()` report errors and `SimWorld` refuses to step; removing a body removes its slots (`remove_body`), removing a box does (`MotorcycleAssembly.remove_collision_box`).
**Controls.** `MotorcycleControls` is a `SimForceProvider`: it is evaluated once per fixed step (never per render frame) and uses only the torque API (no hinge motor). Inputs are validated, not clamped (`set_inputs`). Throttle: axle torque on the rear wheel (reaction on the swingarm); brake: torque opposing the relative spin of each wheel against its carrier, capped at half the one-step stopping torque of the reduced inertia; steering: a lean PID whose output is a bounded steering torque applied as an internal pair on the steering assembly and the chassis (`PHYSICS_CONVENTIONS.md`), optional symmetric hinge limit configured by `MotorcycleControlSpec.steering_limit`. `FrontSuspension` / `RearSuspension` accept optional split compression / rebound damping (default: the single `damping`, so behaviour is unchanged unless set; used by the scene's suspension sliders). Input handling lives in the scene; physics code never reads the keyboard. Details and signs: `PHYSICS_CONVENTIONS.md`. **Steering:** the controls apply nothing to the steering hinge; `steering` is a command read by the rider (see "Rider steering by movement"). The lean PID path stays in the code, off by default.
**Rejected / not done:** box contacts for the wheels (would double the normal support of the tyre contact), contact manifolds or face/edge reduction (all corners kept instead), box-to-box collision, a single rigid motorcycle body, a powertrain.

## Tyre surface sampling (M2.5.3 Stage A)
`Simulation/Motorcycle/tire_patch_sampler.gd` is a pure static `RefCounted` function (`TirePatchSampler.sample`): it takes a wheel pose, a `TireGeometry` and a plane, and returns the candidate surface samples on a bounded grid. It uses `TireGeometry` for the profile radius and the crown radius and owns only the parameterisation and the quadrature. It has no state, no solver dependency and no scene dependency, and is not yet registered anywhere in the assembly. Equations: `PHYSICS_CONVENTIONS.md` ("Tyre surface sampling").

## Tyre patch normal support (M2.5.3 Stage B)
`Simulation/Motorcycle/tire_patch_normal_support.gd` (`TirePatchNormalSupport`, a `SimConstraint`; body A the static ground, body B the wheel) is the per-wheel aggregate patch constraint, normal support only. Each fixed step `_update_rows` calls `TirePatchSampler.sample` (the profile is never re-derived), keeps the samples with a negative gap and owns one scalar soft row per such sample, keyed by the sample index (persistent rows give the warm start; rows of samples that left the ground are dropped). The rows are `VelocityJacobianRow` (a `ConstraintRow` subclass) and use the existing `softness`, `bias`, bounds and split impulse: the generic solver, `ContactConstraint`, `ConstraintRow` and `SimWorld` are unchanged. Each row carries two wheel-side angular Jacobians: the impulse side is the full wrench of a normal impulse at its sample (`J_ang = r x n`), the velocity side (compression rate, effective mass, split correction) is that vector minus its axle component, so axle spin never enters the normal solve while the physical moment is applied in full. Decision: a subclass was chosen over new `ConstraintRow` fields so that every existing constraint keeps its code path untouched; no solver change was needed. A compressed sample with a non-finite derived coefficient invalidates the whole patch for that step (rows, impulses and load cleared, `last_reason` set). The velocity-side effective mass is exact only when the wheel axle is a principal axis of the wheel inertia, so `validate()` enforces that precondition (static helper `axle_principal_axis_error`, in the body frame, scale-independent residual `|I u - u (u.I u)| / |I u| <= 1e-4` with `u` the body-local +X axle): a wheel whose tensor couples the axle (body-local +X) to the transverse axes is invalid, registration is refused and `SimWorld.preflight()` refuses to step; the inertia is never modified and the support never skipped. Queries: `normal_load`, `sample_report`, `total_force_world`, `total_moment_world`, `applied_wheel_moment`, `centre_of_pressure`, `contact_area`, `max_penetration`, `carried_impulse_total`. It is **not registered** by the motorcycle builder and does not feed the tyre-force model; the wheels still carry the one-point contact. Equations, units and limits: `PHYSICS_CONVENTIONS.md` ("Tyre patch normal support").

## Tyre patch force integration (M2.5.3 Stage C)
`TirePatchNormalSupport` is also the sole owner of the wheel's tangential and rolling-resistance response when it is built with a tyre (`create_with_tire()`: an owned copy of a `MotorcycleTireSpec` plus the surface friction `mu_s`; `create()` still builds the normal-support-only patch, and a patch with `tire_forces_enabled = false` is bit-identical to it). Ownership: `TireGeometry` and `TirePatchSampler` own the surface and the samples; the Stage B rows own the distributed normal impulses; the Stage C response owns one resultant tangential response per wheel; `TireModel` owns axes, slip, the combined-slip law and the rolling-resistance law, now with the two shared static helpers `into_ellipse()` and `implicit_tangential_impulse()` that `TireGroundContact` also calls (same arithmetic, the M2.4.2 tests pass unchanged); `MotorcycleTireSpec` keeps every parameter. Why inside the same constraint: the response needs the current accumulated normal impulses of these rows in each solver iteration, and the generic solver (unchanged) only offers the per-constraint `solve_iteration()` hook. `solve_iteration()` first solves every normal row (Stage B code, unchanged) and then makes one tyre update from their aggregate; `prepare()` reads the tyre frame before the normal warm start and applies the tangential warm start after it; `finish()`, `reset_warm_start()` and `_clear_state()` clear the tyre state with the rows. No tangential row exists (rows stay pure normal rows), the old one-point `TireGroundContact` is unchanged in behaviour and still the only tyre in the assembly: `MotorcycleBuilder` does not create, register or know the patch (Stage D, not started). Equations, approximations and rejected approaches: `PHYSICS_CONVENTIONS.md` ("Tyre patch force integration (M2.5.3 Stage C)").

## Powertrain (M2.6)

`MotorcycleDrivetrainSpec` (data + curve functions), `MotorcycleDrivetrain` (crank state, explicit engine torque, gears, stall) and `DrivetrainClutchConstraint` (a `SimConstraint` between the chassis and the rear wheel that owns the implicit clutch + gearbox solve through the generic prepare / solve_iteration / finish / reset_warm_start hooks). `MotorcycleControls` creates the drivetrain when `spec.drivetrain != null` and feeds it the throttle and clutch inputs; `MotorcycleBuilder` registers the constraint (transactionally) and `MotorcycleAssembly.remove_controls()` removes it. **Core and Solver are unchanged.** The throttle no longer applies an axle torque (`max_drive_torque` and `last_drive_torque` are gone). Why a constraint: an explicit clutch torque diverges when the engine inertia reflected through the ratio (first gear ~ 110 x) exceeds the wheel's, so the clutch is solved inside the solver iterations, where the engine inertia becomes part of the load.

## Engine audio (presentation only)

`Simulation/Presentation/Audio/`: `combustion_audio_profile.gd` (firing schedule, pulse shape, loudness model; `profiles/r1_cp4_audio_profile.gd`), `combustion_synthesizer.gd` (scene-free DSP) and `motorcycle_engine_audio.gd` (a `Node` owning the `AudioStreamGenerator`, 48 kHz mono to stereo).

**Flow.** `world.advance()` -> `engine_audio.update(drivetrain, paused)` -> render. The node reads `engine_rpm()` (crank relative to chassis, so independent of wheel speed and gear), `throttle`, `stalled`, `spec.idle_rpm` and `spec.rev_limit_factor()`. It writes nothing: it is not a force provider, constraint or part of `SimWorld`.

**Synthesis.** The synthesizer keeps the crank angle on its own sample clock (`rpm * 6 / 48000` deg per sample), stored as degrees to the next event, with sub-sample event timing. Each event adds one precomputed zero-mean pulse into a ring buffer. RPM, intensity and gain are smoothed (15-20 ms). A stall stops new events; pause holds the crank and lets pulses ring out; `R` restarts at phase 0. Adding an engine means adding a profile.

**Loudness.** Not crank torque (it hovers near zero at idle): an idle level, falling to a lower overrun level above idle, raised by throttle and multiplied by the limiter factor.

**Playback.** 80 ms is queued ahead; after an underrun the queue grows in 20 ms steps up to 160 ms. The generator's ring rounds up to a power of two, so filling all free frames would add about 90 ms of latency. Godot's headless dummy driver underran at 80 ms.

## Solver design
- Rows are scalar and solved sequentially (Gauss-Seidel); a ball joint is three rows along world axes, so its 3×3 block is not solved simultaneously.
  `solver_iterations` is configurable. Each iteration calls `SimConstraint.solve_iteration()` on every active constraint: the default solves its rows in order; a constraint whose rows are coupled overrides it.
- Warm starting: each constraint keeps its rows between steps and re-applies the previous accumulated impulse (scaled by `warm_start_factor`, clamped to the row limits).
  Ball-joint rows use fixed world axes so impulses stay meaningful.
- Split channel: each `ConstraintRow` carries `split_enabled`, `split_bias`, `split_min_impulse`, `split_max_impulse` and `split_accumulated_impulse` next to its physical fields. It reuses the row's Jacobian and effective mass and is solved against `SimRigidBody.split_linear_velocity` / `split_angular_velocity`. A row with `split_enabled = false` (the default, so hand-built rows are unaffected) is skipped. The split accumulated impulse is reset in every `prepare` (no warm start). Constraints fill the split fields in `_update_rows`: joint anchor and axis rows are always enabled (`split_bias = (β/dt) C`, bilateral); a hinge limit row and the contact normal row are enabled only while violated/penetrating (bounds `[0, +inf)`). Biases and equations: `PHYSICS_CONVENTIONS.md` ("Stabilization: split impulses").
- Row impulses obey `λ` along `Jᵀ`; ball-joint rows have `Jv_a = −Jv_b`, so linear momentum is conserved exactly and angular momentum up to `λ·(C × e)`, i.e. the (small) constraint error.
- Inactive hinge features (limits/motor off) keep impulse bounds [0,0]: `ConstraintRow.warm_start` clamps any carried impulse to 0 and `solve` applies nothing — no solver or row change was needed.
- Row layout, Jacobians, biases, angle tracking, limit and motor rules: header of `hinge_joint_constraint.gd` and `PHYSICS_CONVENTIONS.md` ("Hinge joint").
- Contact: 3 rows (normal, two tangent). The normal row is an ordinary scalar `ConstraintRow` with bounds `[0, +INF)`. The tangent rows only hold Jacobians and accumulated impulses; their solve is coupled (a disk whose radius is `mu` times the normal row's current impulse), so `ContactConstraint` overrides `solve_iteration()` (normal row first, then the friction block; the friction disk reads the physical normal impulse only) and `prepare()` (friction warm start projected into the current disk). Equations: `PHYSICS_CONVENTIONS.md` ("Contact"). The caller owns contact geometry (creation, anchor refresh as the patch moves, removal); the solver and `SimWorld` contain no contact logic.

## Decisions and rationale
- D1: custom engine only; no Godot physics objects as authority (task requirement).
- D2: COM is the body reference point; mesh offsets are presentation-only.
- D3: inertia stored as a full `Basis` to permit non-diagonal tensors.
- D4: no `class_name`, to avoid dependence on the editor's global class cache in headless mode.
- D5: no `force_accumulator.gd`, `impulse_solver.gd`, `rigid_body_dynamics.gd` (suggested layout): force/impulse logic is ~30 lines and lives on `SimRigidBody`; the "impulse solver" is the constraint solver.
- D6: invalid input is refused, never repaired or clamped (visible failure over hidden correction).
- D7: the only generic extension needed for the hinge was `SimConstraint.validate()`; the hinge extends `SimConstraint` directly and does not extend `BallJointConstraint` (kept isolated; the 3 anchor rows are duplicated on purpose).
- D8: hinge frame is defined by an explicit per-body reference direction (never singular, any orientation); `from_world()` (static factory in `hinge_joint_constraint.gd`) makes the creation pose angle 0.
- D9: hinge both limits enabled by one flag, finite bounds only; the motor target is clamped into the rate interval the limit rows admit so motor and limits never oppose.
- D10: world-membership invariant — every registered constraint's `body_a` and `body_b` are members of the same `SimWorld.bodies` (object identity, never body ids). Enforced generically for every `SimConstraint` subclass at `add_constraint()` and again in `preflight()` (the collections are public, so it is re-checked every step). `remove_body()` also removes every constraint that references the body (chosen over refusing the removal: `remove_body()`/`remove_constraint()` return nothing, and a constraint cannot outlive its body); unrelated bodies and constraints keep their order.

- D11: generic solver extension for coupled rows is one hook, `SimConstraint.solve_iteration()` (default loops the rows exactly as before; `ConstraintSolver` calls it instead of looping rows itself). `ConstraintRow`, `SimWorld` and the joints are unchanged. Chosen over a contact-specific branch in the solver and over a new row type: the friction disk couples two rows with a third, which a per-row `[min, max]` clamp cannot express.
- D12: contact friction is a circular Coulomb limit solved as a 2×2 block with K-metric projection (basis independent, maximum dissipation at convergence), not two clamped scalar rows. Friction is solved after the normal row in every iteration so the limit uses the current normal impulse. The shared world contact point (midpoint of the two anchors) is used for all lever arms so the impulse pair is collinear.

- D13: split impulses use the rows' existing Jacobians and effective masses through extra fields on `ConstraintRow` and one extra hook, `SimConstraint.solve_split_iteration()` (default loops the rows). Chosen over a second row class or a parallel constraint list (duplicated Jacobian construction) and over contact- or joint-specific branches in `ConstraintSolver`/`SimWorld`. `ConstraintSolver` only runs two passes; `SimWorld` only zeroes the split velocities around the solve and integrates them.
- D14: split velocities are scratch fields on `SimRigidBody` (so rows reach them like physical velocity), but are never part of physical state: temporary scratch quantities, zeroed before the solver and after the position integration, never published. *Direct isolation:* they are not included in the physical velocity, in the momentum or energy diagnostics, or in the motor, friction and contact-velocity calculations, which read the physical `v, w` only. They are not warm started (the accumulated split impulse is reset in `prepare`), as required for a correction that must not persist. *Indirect pose effects:* they are integrated into the pose, so a split angular correction can change a body's orientation. For an anisotropic body the new orientation changes the world-space inertia, so diagnostics calculated from the corrected pose and world inertia, such as spin angular momentum and rotational kinetic energy, can change indirectly although the physical angular velocity is unchanged. This is not a use of split velocity by the diagnostics; the physics is in `PHYSICS_CONVENTIONS.md` ("Stabilization: split impulses", orientation-dependent quantities).
- D15: the only stabilization parameter stays `SimConfig.baumgarte_factor` (beta); no new parameter, no hidden damping. Positional error uses `split_bias = (beta/dt) C`, the physical bias of the same row is 0 (joints) or the speculative `C/dt` (non-violated contact gap and hinge limit). The split pass is solved after the whole physical pass because the two do not interact.

- D16: the gyroscopic update is the implicit midpoint rule in the body frame (not the explicit term). Chosen because the explicit term has a one-signed second-order error that raises `T` and `|L|` every step and diverged for the inspection-scene spinner; the midpoint rule conserves exactly the two invariants that bound `|ω|`, adds no damping, needs no tuning parameter, and changes only `integrate_velocities` (torque path, orientation update, solver and split impulses untouched; bodies that do not change `L_b` are bit-identical to before).
- D17: numerical faults abort the step and roll back to the start-of-step state instead of clamping or repairing. Visible failure over hidden correction (D6); rollback keeps the world finite for diagnosis and keeps the renderer from ever receiving a non-finite transform.
- D18: the motorcycle is built from world-space geometry through `HingeJointConstraint.from_world`, not from per-body local offsets typed into the builder. Chosen so that anchors, axes and reference directions cannot disagree and the "bodies do not share local orientations" case (rotated fork and swingarm frames) is handled by the existing hinge convention instead of new code. Rejected: per-body local frames in the configuration (duplicated, unexplained offsets); a motorcycle-specific joint or a new constraint type (out of scope, and the generic hinge suffices).
- D19: the builder is all-or-nothing: validate first, register, then roll back exactly what it added on any failure; the construction check is a public function so it can be tested (honest input cannot trip it: pivots far from the origin stay self-consistent on the float32 grid, measured at 1e6 m).
- D20: M2.1 hinges are free (no limits, no motor): limits and actuators belong to later, explicitly authorized milestones; a hidden limit or stabilizer would be a hidden corrective force (`AGENTS.md` §4).

- D21: a generic per-step force-provider hook (`SimForceProvider`, `SimWorld.force_providers`) was necessary. Forces applied to a body are consumed and cleared by ONE fixed step, but `advance()` may run several fixed steps per frame; a state-dependent spring-damper applied by the caller once per frame would act on the first step only and be evaluated at the render rate, not the simulation rate. The hook is generic (the world knows nothing about suspensions), mirrors the constraint registry rules (membership by identity, validation at registration and in `preflight()`, removal with the body) and keeps all motorcycle logic in `Simulation/Motorcycle/`. Rejected: a suspension-specific branch in `SimWorld`; implementing the spring as a constraint (it is a force, with no impulse bounds or Jacobian rows); callbacks driven by the scene.
- D22: the prismatic joint is a generic constraint with 7 rows (the two limit rows exist always; inactive rows have bounds [0, 0], the hinge pattern). Its translation coordinate is the anchor offset projected on A's axis and the lateral rows move with A's frame, so their A-side angular Jacobian carries the `(r_a + d) × e` lever term (the axial offset swings the axis line sideways); this term was verified against central finite differences. The twist row uses the sine of the relative rotation about the axis, like the hinge's axis rows (valid only well below 90° of relative rotation).
- D23: the suspension force acts on the two spring seats, which must lie on one line parallel to the fork axis (a central, equal and opposite pair): a non-central pair would add angular momentum to an isolated system, and the seats are therefore validated, not repaired. The damping evaluates the seats' relative velocity from the start-of-step state (explicit), so the force pair injects no energy for any state; the stability of the explicit evaluation is a time-step condition on `k` and `c` (`PHYSICS_CONVENTIONS.md`), not a hidden correction.
- D24: the rear shock is a direct force pair between the chassis and the swingarm, modeled as a second `SimForceProvider`; it adds no body, no joint and no constraint row. The attachment points are arbitrary body-fixed points and the direction is recomputed from them at every step (not tied to a body axis, unlike the front suspension, whose axis is the prismatic joint's). Rejected: reusing `FrontSuspension` (it needs a joint and collinear seats); a massless shock body or a prismatic/distance joint for the shock (extra DOF and constraint rows for a force-only element); a rocker or progressive linkage (outside this increment); any direct pose or velocity edit.
- D25: degenerate attachment geometry (`l < MIN_LENGTH = 1 mm`, or a non-finite `l`: finite coordinates can still overflow the float32 length) is refused through the existing provider contract: `validate()` includes the current separation, so `add_force_provider()` and `preflight()` refuse it and the world does not step (visible failure over hidden correction, D6). Rejected: clamping the length, substituting a fallback direction, or silently applying zero force during stepping. The zero force in `apply_forces()` for such a state exists only so a direct call can never produce a non-finite force; the world never reaches it.

### Rejected / deferred options (with reasons)
- Explicit gyroscopic term (previous implementation): unconditionally energy- and momentum-increasing, unstable over long runs (`PHYSICS_CONVENTIONS.md`). Single-step linearized implicit Euler gyroscopic solve: stable but dissipative, would damp intermediate-axis tumbling. Moving the free-rotor step into the position phase (exact `L` direction): larger change to the step structure; deferred.
- Velocity clamping or `|ω|` caps, silencing the Godot error: rejected (hide the failure, no physical basis).
- 3×3 block solve: rejected for now (specification asks for scalar rows); remains an option for the known convergence limits (`PROJECT_STATE.md`).
- Split impulses via a separate position-level (nonlinear Gauss-Seidel) pass, a pose teleport, or a warm-started split impulse: rejected for M1.3. The first changes the row/Jacobian model and risks hidden corrections; a teleport is forbidden (`AGENTS.md` §4); a warm-started split impulse would carry a correction velocity across steps. Interleaving the split row with the physical row (solving both in one iteration) was not needed because the passes do not interact.
- Contact friction as two independently clamped scalar rows (square/pyramid region): rejected, anisotropic (allows `√2·mu·lambda_n` on diagonals) and dependent on the basis; and as radial Euclidean scaling of the block update: rejected, loses maximum dissipation for anisotropic `K`. Contact normal frame in world space only: rejected, a normal stored in body A's frame follows A's orientation (anchors still need caller refresh).
- Hinge: wrapped `atan2` as angle state (jumps at ±π; the continuous accumulated angle is used); an arbitrary perpendicular basis for the axis rows (singular cases); re-ordering rows (anchor rows last: measured identical result); extending `BallJointConstraint`; damping or more iterations as a fix for limit behaviour.

## Visualization contract
`Scenes/simulation_test.gd` is the only runner: `world.advance(frame_delta)` (fixed-step accumulator) then `renderer.render(alpha)` /
`debug_overlay.update_overlay(alpha)`, where alpha = `world.interpolation_alpha()`. Proxies and overlay read `previous_state`/`published_state` and never write bodies.
`Scenes/motorcycle_test.gd` follows the same contract (advance, then render published state); its initial conditions are applied once when the scenario is built, never during the run. Its fork HUD recomputes displacement and axial velocity from `published_state` with the formula of `FrontSuspension` and never calls the live queries. Mesh origin = body COM (a proxy mesh may carry a fixed offset). Scenes build their node trees in code; the `.tscn` files only attach scripts. Controls: Space pause, N step, R reset, L/C/J toggles, mouse orbit/zoom.

## Rider (M3 Stage 1: simplified ragdoll; Stage 2: active joint-space controller, see below)
`Simulation/Rider/` is built ON a `MotorcycleAssembly` by `RiderBuilder.build(assembly, spec)` (`Rider -> Motorcycle/Core/Solver`, never the reverse; Core, Solver and Motorcycle are unchanged). 15 dynamic bodies (pelvis, torso, head, 2 x upper arm / forearm / hand, 2 x thigh / shank / foot), total 70 kg from de Leva mass fractions (`RiderSpec`, sum exactly 100 %, box inertias), 14 joints: `RiderBallJoint` (generic ball joint + a swing-cone row + two twist rows) for lumbar, neck, shoulders, wrists, hips, ankles, and the generic `HingeJointConstraint` with flexion limits for elbows and knees. The pose is built in the chassis frame with two-bone IK (hands on the grips, feet on pegs, pelvis resting on the chassis box) and every joint is created from world points (zero initial error).
**Collision (simplified):** 27 spheres on the segments; one `RiderSphereContact` (a `ContactConstraint` subclass, sphere vs plane / oriented box, speculative, cold re-contact like `BoxGroundContact`) per sphere-collider pair. Colliders: ground plane (all spheres), chassis box (pelvis, torso, head, thighs, shanks), steering box (head, torso, arms, hands), one footpeg box per foot. Not modelled: rider self-collision, wheels, fork slider, swingarm, fingers. A cheap bounding test rejects far pairs before any geometry is evaluated.
**Grip:** `RiderGripConstraint` (ball joint hand <-> steering) caps the TOTAL anchor impulse at `grip_max_force * dt` (default 400 N, illustrative) every solver iteration; after `grip_release_time` (0.04 s) saturated, or when the hand is 0.10 m off the grip point, it lets go (disabled, impulses discarded) and the hand-handlebar contacts, suppressed while gripping, resume. `regrip()` closes it again only near the grip point. Each foot uses the same constraint on its peg (ball of the foot, 1500 N); its ball-of-foot/peg contact is suppressed while attached. `H` in the scene releases both.

### Active rider controller (M3 Stage 2: joint-space virtual actuators)
`Simulation/Rider/` gains four files (Stage 2.1 adds two small ones, `rider_actuator.gd` and `rider_rotation_math.gd`, see below); Core, Solver and Motorcycle are unchanged. `RiderSpec.active_control` (default `true`; `false` = the passive Stage 1 ragdoll, no provider, no torque) makes `RiderBuilder.build` create one `RiderController` after the contact check and register it ONCE with `SimWorld.add_force_provider`; `RiderAssembly.controller` owns it and `RiderAssembly.remove()` releases it first (unregister, drop actuators / pose controller / references). A failed build also releases it.

**What the investigation of the implementation found (the code, not the handoff, is authoritative).** (1) `SimRigidBody` exposes `position` (COM), `orientation` (Quaternion, local to world), `angular_velocity` (world) and the cached `inverse_inertia_world`. (2) `HingeJointConstraint.angle()` / `angle_rate()` are the continuous hinge coordinate and rate; `RiderBallJoint` exposes only `swing_angle()` / `twist_angle()`, so the three-axis relative rotation is computed from the two body orientations (plus the pure `swing_twist_of_relative()` added to the joint for limiting targets). (3) Torque enters through `SimRigidBody.apply_torque` (world frame accumulator, cleared at the end of the step). (4) One `SimWorld` step: clear, gravity, every `SimForceProvider.apply_forces(dt)`, integrate velocities, constraint solve, integrate positions, clear accumulators, so a provider sees the start-of-step state and its torque is integrated before the solve. (5) Rider parts are registered by `RiderBuilder` through `add_body` / `add_constraint` and removed by `RiderAssembly.remove()`; `SimWorld.remove_body` also drops any provider whose `involved_bodies()` contains the body. (6) The hinge motor can be driven at run time, but it is a rigid velocity row (no softness, impulse-bounded), not a finite-gain PD, and `RiderBallJoint` has no motor. (7) For spherical joints nothing existing could be reused for actuation, hence torque through the provider.

| Class | Role |
|---|---|
| `RiderActuator` (Stage 2.1) | The actuator contract: identity, coordinate type, targets, control output, enable, diagnostics, validation. Small base class with safe defaults, not a hierarchy |
| `RiderJointActuator` | Implements the contract: one joint (hinge or ball), torque-limited PD, equal and opposite torques |
| `RiderMuscleActuator`, `RiderMuscle`, `RiderMuscleConfig` (Stage 3A, experimental) | Antagonistic flexor / extensor pair for `elbow_r` only (opt-in, default off), implementing the same contract; forces at attachment points. See "M3 Stage 3A" |
| `RiderPoseController` | Depends only on the contract. Per-joint targets, discrete minimum-jerk transitions (slerp for rotations) and continuous targets, postures as dictionaries |
| `RiderRotationMath` (Stage 2.1) | Shared static rotation helpers (`rotation_vector`, `unit_positive`), contract independent |
| `RiderController` (`SimForceProvider`) | Owns both, the single registration, diagnostics, enable / disable, `target_generator` hook, chassis reference; `_create_actuator()` is the one place that builds concrete actuators |
| `RiderActuatorConfig` | Per-region gains / limits + per-joint overrides; holds the one validation rule set (`value_ok`, `problem`) |

**Actuated joints: 14 of 14.** The existing rider already has every articulation of the assignment table, so none is missing and nothing was added: three-axis (10): lumbar (spine), neck, 2 shoulders, 2 wrists, 2 hips, 2 ankles; hinge (4): 2 elbows, 2 knees.

**Coordinates.** All targets are relative to the neutral seated pose RiderBuilder generated (identity / 0 = no initial error), expressed in the PARENT segment frame (+X person's right = flexion axis, +Y along the segment = axial twist, -Z front); a hinge target is the `angle()` coordinate (positive = more flexion). The neutral relative rotation `R0` is rebuilt from the ball joint's own frame data, so it equals the build-time relative orientation whenever the controller is created. Nothing is expressed in the world, so the posture follows the motorcycle (the pelvis stays on the seat only through the existing contacts).

**Control law** (`RiderJointActuator`). Ball joint: desired child orientation `q_b* = q_a q_t R0`, world error rotation `q_e = q_b* q_b^-1` (negated if `w < 0`: shortest path), error vector `r = axis * 2 atan2(|v|, w)` (no Euler angles), velocity error `w_e = q_a w_t - (w_b - w_a)`. Raw torque `tau0 = kp r + kd w_e`. Hinge: `e = target - angle`, `w_e = target_rate - angle_rate`, `tau0 = kp e + kd w_e`. The torque is explicit, so the gains are limited each step to what the current inertia can integrate: `kd_eff = min(kd, c D / (dt s))`, `kp_eff = min(kp, c S / (dt^2 s))`, with `s = n . (I_a^-1 + I_b^-1) n` along the correction direction `n`, `D = S = 1` (constants), `c` = the `stability_scale` key (default 1). `tau = kp_eff r + kd_eff w_e`, scaled to `|tau| <= max_torque` (direction kept; hinge: clamped); the child gets `+tau`, the parent `-tau` (a hinge: about the parent's world axis). Static stiffness is exactly `kp` wherever the body can take it. A non-finite state or target, or an invalid configuration (Stage 2.1: see the rule set below), gives zero torque (and `fault_count`); disabled gives none. No pose or velocity is written anywhere.
*Measured while designing it (kept so nobody repeats it):* an implicit "stable PD" divided the whole torque by `1 + kd dt s` with the FREE-pair inertia and lost the static stiffness of light limbs in closed chains (elbow error 1.1 rad); using the inertia about the joint pivot instead (less conservative) made the coupled rider oscillate and saturate; margins half as large made the rider collapse (0.5 m drift).

**Targets and transitions** (`RiderPoseController`). A goal starts a minimum-jerk transition `s(u) = 10u^3 - 15u^4 + 6u^5` from the CURRENT target (retargeting mid-way cannot jump), duration `max(interpolation_time, 1.875 delta / max_target_speed)`; hinge targets interpolate linearly in angle, rotations by `slerp` on the shortest path with the target angular velocity `axis angle s'(u)/T` in the parent frame. Hinge / ball goals are kept `limit_margin` inside the joint's range / swing cone / twist range, so the actuator does not push against the limit rows (they stay in force). `snap_posture`, `neutral_posture`, `current_posture`, `enabled` (false freezes the targets). Since Stage 2.1 the transition calls are `transition_to_pose` / `transition_joint` (`set_posture` / `set_joint_target` are their former names) and a separate `set_continuous_target` exists for per-step generators (see "M3 Stage 2.1").

**Configuration** (`RiderActuatorConfig`, defaults are estimates of voluntary strength, below human peaks). Units: `kp` N m/rad, `kd` N m s/rad, `max_torque` N m, `max_target_speed` rad/s, `interpolation_time` s, `limit_margin` rad, `stability_scale` (1).

| Region | kp | kd | max torque | target speed | interp. time |
|---|---|---|---|---|---|
| spine (lumbar) | 600 | 45 | 150 | 1.5 | 0.6 |
| neck | 45 | 3.5 | 25 | 2.5 | 0.4 |
| shoulder | 130 | 10 | 60 | 2.5 | 0.5 |
| elbow | 150 | 8 | 45 | 3.0 | 0.4 |
| wrist | 8 | 0.6 | 8 | 3.0 | 0.4 |
| hip | 320 | 25 | 120 | 2.0 | 0.6 |
| knee | 220 | 16 | 100 | 2.5 | 0.5 |
| ankle | 30 | 2.5 | 40 | 3.0 | 0.4 |

Per-joint overrides: `config.overrides["elbow_r"] = {"max_torque": 30.0}`; pass the config in `RiderSpec.actuator_config`. At run time `controller.actuators["elbow_r"].kp` etc. are plain fields.

**Using it.** Active is the default; `spec.active_control = false` builds the passive rider. `controller.set_enabled(false)` stops all torque (the passive constraints, limits, grips and contacts keep working), `actuator.enabled = false` stops one joint, `K` toggles it in the scene. `controller.pose.set_joint_target("elbow_r", 0.5)`, `set_posture({...}, duration)`. Diagnostics (queries, not for the step): `diagnostics()`, `joint_diagnostic(name)`, `posture_error()`, `status_line()`; the per-step aggregates `saturated_count`, `max_error`, `max_torque_ratio` and each actuator's `target_angle`, `actual_angle`, `error_magnitude`, `velocity_error_magnitude`, `torque`, `saturated`, `gain_limited` are plain fields. `controller.target_generator` (a `Callable(controller, dt)`) is called first in every active step, with `chassis_orientation()` / `chassis_angular_velocity()` available, for future targets from the motorcycle state (lean, speed, steering, acceleration, suspension); no balancing controller and no steering PID exist.

**Measured behaviour** (Godot 4.7, headless, free prototype bike, ~2 s from the build pose; see `Tests/test_rider_active_control.gd`): non-wrist joints within ~0.13-0.19 rad of the neutral target, every segment within ~5 cm of its seated position in the chassis frame (the passive rider drifts far more and is ~1.4 rad from the target), peak torque ~25 % of the limit, no sustained saturation; a 10 N m s torso impulse displaces the posture to 0.17 rad and it returns to ~0.06 rad in 0.5 s (the passive rider does not recover). Cost: `RiderController.apply_forces` ~45-70 us per step (about 3-5 us per actuator; Stage 2.1 numbers below). The Stage 2 statement that "the whole step was not slower than with the passive rider" came from comparing two evolved worlds and is withdrawn: see Fix E below.

**Limitations.** (a) The wrists stay ~0.3-0.45 rad off the neutral target (peak 0.81 rad, on the 0.80 rad cone limit). Stage 2.1 diagnosed this by measurement: it is the geometry of a point grip at the hand's centre of mass, not actuator strength (see "Fix D" below); it is kept as a documented limitation. (b) The inertia clamp ignores reflected constraint inertia (conservative) and cuts the gains of light bodies (`gain_limited`); the forearm / elbow run at about half of their configured kp. (c) The neutral target is the build-time pose; the grips carry the weight of the held forward-leaning posture (about 110 N per hand versus ~37 N for the collapsing passive rider; the limit is 900 N); re-baselining the targets to the sagged posture did not reduce it. (d) The posture is a joint-space copy of the generated pose, not a balance or riding controller. (e) Torque is explicit: a gain raised above the clamp is cut, not unstable, but very high `kd` on a loaded light joint can ripple at the step rate (measured: a 3-4 N alternation in a ~115 N grip force). (f) A free bike still topples after ~3 s, so every test stays under ~2.5 s. (g) The whole scene is above the 8.33 ms budget (about 13-16 ms per step headless) with or without the controller; this stage did not address it.

**Stage 3 (muscles).** Since Stage 2.1 the pose controller talks to its actuators only through the `RiderActuator` contract (`rider_actuator.gd`): a muscle-recruitment actuator implementing it (coordinate type, `set_target_angle` / `set_target_orientation`, `limit_target_*`, `apply(dt)`, `measure()`, `clear_output()`, `output_limit()`, `is_config_valid()` / `validate()`, `diagnostic()`) is created in `RiderController._create_actuator()` and nowhere else, without touching `RiderPoseController` or the targets; the torque-limited joint torque is then the muscle group's net torque, and `output_limit()` becomes a force-length-velocity envelope. Stage 3A (below) implements one such actuator for the right elbow only, as an experimental prototype; nothing else of that exists.

### M3 Stage 2.1: hardening of the active rider controller
A maintenance pass on the Stage 2 implementation; behaviour of the neutral posture, tracking, disturbance recovery, saturation, disable and cleanup is unchanged (`Tests/test_rider_active_control.gd`, 20 of 20, still passes unmodified). No muscle, new joint, rigid body, riding behaviour or steering / drivetrain control was added; no Core, Solver or Motorcycle file changed. Tests: `Tests/test_rider_hardening.gd` (21 tests). Tools: `Tools/rider_profile.gd` (rewritten), `Tools/rider_wrist_diag.gd` (new).

**Fix A: one validation rule set; invalid configurations fail safely.** *Root cause (verified in the code):* `RiderJointActuator.validate()` checked every rule, but `RiderController.validate()` and `RiderJointActuator.apply()` used `is_config_finite()`, which tested finiteness only. A finite negative `kp` / `kd`, a zero or negative `max_torque` or a `stability_scale` below 1 therefore passed the preflight and produced a torque. *Now* the rules exist once, in `RiderActuatorConfig.value_ok(key, v)` (messages from `problem(key, v)`), and every path reads them: the dictionary validation (`RiderActuatorConfig.validate()`), the live actuator (`RiderJointActuator.validate()` for messages and `is_config_valid()` for the per-step check) and therefore `RiderController.validate()`, which asks every actuator and names the joint and the rule.

| Parameter | Rule |
|---|---|
| `kp`, `kd` | finite and >= 0 |
| `max_torque`, `max_target_speed`, `interpolation_time` | finite and > 0 |
| `stability_scale` | finite and >= 1 |
| `limit_margin` | finite and in [0, 0.5) rad |

The actuator fields are public and can be edited at run time. `apply()` calls `is_config_valid()` every step (cached against the five values: five float comparisons; a NaN always differs, so it is re-checked every step). An actuator whose configuration is invalid applies nothing, reports zero torque, counts the step in `fault_count`, and does not touch any other actuator; `SimWorld.preflight()` additionally refuses to step while `RiderController.validate()` reports the joint, as it does for every invalid provider. `is_config_finite()` is kept as an alias of `is_config_valid()`. `RiderPoseController` replaces an invalid `max_target_speed` / `interpolation_time` by the region default (with an error) instead of dividing by it.

**Fix B: discrete transitions are separate from continuous target updates.** *Root cause:* `set_joint_target()` always called `_begin()`, which restarts the minimum-jerk profile (elapsed time 0, zero velocity) from the current target, so a generator that submits a target every fixed step never lets the profile run. Every joint is in one `RiderPoseController.Mode`:

| Mode | Entered by | Behaviour |
|---|---|---|
| `HOLD` | start, `snap_posture`, a finished transition, `release_continuous` | the target stays; velocity 0 |
| `TRANSITION` | `transition_to_pose(posture, duration)`, `transition_joint(joint, value, duration)` | the Stage 2 minimum-jerk move (slerp for rotations) from the CURRENT target; retargeting never jumps; submitting the goal already being approached is a no-op (does not restart) |
| `CONTINUOUS` | `set_continuous_target(joint, value, velocity, take_control)`, `set_continuous_targets(posture, velocities, take_control)` | no profile: the next `advance()` makes the (limited) desired value the target; the velocity is the supplied one (hinge: float, ball: `Vector3` in the parent frame) or the finite difference of the successive targets. A desired value farther than `max_target_speed * dt` slews at that speed (target and velocity continuous, never a jump) |

Interaction rules: a continuous update of a joint that is running a transition is **refused** (returns false, nothing changes) unless `take_control = true`, which cancels that joint's transition at its current target and makes it continuous; other joints are never affected. An explicit `transition_*` on a continuous joint takes control and starts from its current target. `set_posture` / `set_joint_target` are the former names of `transition_to_pose` / `transition_joint`. No posture intelligence was added: a generator hooked into `RiderController.target_generator` may now call `set_continuous_target` every step.

**Fix C: the pose controller depends on a contract, not on `RiderJointActuator`.** `Simulation/Rider/rider_actuator.gd` (`RiderActuator`) is the smallest contract: identity (`joint_name`, `coordinate_type()` / `is_hinge()`), targets (`set_target_angle` / `set_target_orientation`, `limit_target_*`, the public `target_*` fields), control output (`apply(dt)`, `clear_output()`, `enabled`, `output_limit()`), diagnostics (`measure()`, plain fields, `diagnostic()`), validation (`is_config_valid()`, `validate()`). It is a base class with safe defaults (an implementation that overrides nothing applies nothing and reports itself invalid), not a hierarchy; `RiderJointActuator` extends it and keeps its gains, clamp and torque vectors, and its `Kind` / `kind` for compatibility. The rotation helpers moved to `RiderRotationMath` (`RiderJointActuator.rotation_vector` still delegates). `RiderPoseController` no longer references the concrete class (a test checks its source); `RiderController._create_actuator()` is the single construction point.

**Fix D: wrist / grip diagnosis (measured; no physics change was justified).** Reproduce with `godot --headless --path . --script res://Tools/rider_wrist_diag.gd` and `Tests/test_rider_hardening.gd::test_d_*`. *Geometry:* the hand's centre of mass is exactly the grip point (the grip ball joint is anchored there) and the wrist anchor is 5 cm from it, so the grip applies no moment to the hand and the hand can only pivot about the grip point. The wrist angle is therefore slaved to where the forearm's wrist end is: an arm posture error is amplified by about forearm length / lever = 0.26 / 0.05 = 5.2. *Measured* (neutral posture, 2.4 s, free prototype bike):

| Run | wrist error peak | swing / elbow error (t > 1.2 s) | wrist torque peak | saturated steps | grip force peak | elbow / shoulder error peak |
|---|---|---|---|---|---|---|
| default (kp 8, kd 0.6, 8 N m; effective 6.35 / 0.053) | 0.81 rad | 2.1 to 2.95 | 6.2 N m | 0 | 234 N | 0.32 / 0.11 rad |
| wrist actuator off (kp = kd = 0) | 0.90 rad | 4.7 to 6.2 | 0 | 0 | 249 N | 0.35 / 0.13 rad |
| wrist kp, kd, torque x4 | identical to default (the clamp holds the effective gains at 6.4 / 0.053) | | | | | |
| ... and `stability_scale` 8 | 3.02 rad | 0.2 to 34 | 32 N m (limit) | 282 | 782 N | 0.99 / 0.96 rad |

Findings against the candidate causes of the assignment: (1) target orientation, (2) joint frame, (6) torque / velocity coordinates: not the cause (zero error at the first step, equal and opposite torques, covered by the existing tests). (3) the grip is not over-constrained: its rotation is free. (5) insufficient torque: no (peak 6.2 of 8 N m, never saturated; four times the torque limit changes nothing because the inertia clamp, hand inertia ~4e-4 kg m^2, sets the effective gain at ~6.4 N m/rad). (4) *excessive external moment through a short lever: yes.* Without the wrist actuator the swing / elbow-error ratio is 4.7 to 6.2 (the geometric 5.2) and the wrist sits on its 0.80 rad cone limit; with it the error halves, but a wrist torque tau reaches the forearm as a force tau / 0.05 m (the 6.2 N m peak is ~120 N) so a stronger wrist moves the arm, the grip force rises and the rider drifts (last row). *Change made: none.* Raising gains is rejected by the data; moving the grip anchor, adding grip torque or re-targeting the wrist would redesign the hand / attachment, which the assignment excludes. Before and after are therefore identical. The remaining wrist error is an expected consequence of a point grip at the hand's centre of mass; a grip that can carry a moment (a later stage) would remove it. The configured wrist `kd` (0.6) is 11 times above what the clamp allows (0.053): the effective gains are reported by `effective_kp` / `effective_kd`.

**Fix E: controlled performance profiling.** *Root cause of the old figures:* `Tools/rider_profile.gd` compared the step time of a passive and an active rider that each ran from the build pose. The passive rider sags into limit- and contact-heavy states (16 contact constraints active against 8 at the end of the same 2 s, rider bodies up to 0.48 m apart), so the difference measured different physics, not the controller; the Stage 2 sentence "the active rider is not slower" is withdrawn. `Tools/rider_profile.gd` now has four sections (`godot --headless --path . --script res://Tools/rider_profile.gd`):

1. *Controller microbenchmark (kept):* `RiderController.apply_forces` alone, 400 warm-up calls, 30 batches of 100 calls; mean / median / p95 and the per-actuator share; `validate()` per call.
2. *Replica check:* a phase-timed copy of `SimWorld.step()` / `_step_unchecked` / `ConstraintSolver.solve` (`Tools/rider_profile_step.gd`) runs next to `world.step()` on identical worlds. It must give bit-identical bodies after 120 successful steps AND the same outcome on the fault paths that can be exercised on the rider world (a preflight rejection counted in `rejected_step_count`, and a numerical fault with the same message, unchanged step count and time, refusal while faulted, identical resumption); otherwise the tool says its numbers are not valid. All four numerical-fault stages are covered by `Tests/test_profile_replica.gd` (see "Profiling replica fault handling" below).
3. *Controlled comparison:* one world, one active rider. A trajectory of 40 states (steps 60 to 180, every 3rd step) is recorded (every body's pose and velocity, every constraint row's accumulated impulse). From each state the same step is timed 4 times with the controller on and 4 times off (`RiderController.set_enabled(false)`: passive joint constraints only), restoring the state before each; same motorcycle and rider state, joints, collision configuration, dt = 1/120 s, 10 solver iterations; the on / off order alternates; 30 warm-up pairs are discarded. Per-phase median and p95 (preflight, gravity, controller, other providers, velocity integration, state validation, constraint preparation, physical solve, split solve, finish, position integration, publish), paired on - off differences, and per-constraint timers for the contact / joint shares.
4. *Evolved-state totals:* the two evolved riders, printed only for context with their state divergence and contact counts, labelled as not a controlled comparison.

*Measured* (Godot 4.7.2, headless, Linux, one shared CPU, GDScript; one run of the corrected tool, a second run differs by a few percent): controller microbenchmark median 43 us per call (p95 44, 3.1 us per actuator), `validate()` 2.8 us per call. Controlled, 160 completed samples per arm, 0 failed attempts: total fixed step median 5161 us with the controller on (p95 6178) against 5024 us off (p95 6137); the controller phase alone is 83 us median (p95 122), 1.6 % of the step and 1.0 % of the 8333 us budget; the paired on - off difference is +120 us median (+2.4 % of the off median) with p95 +992 us, which is within the sample-to-sample noise of a step whose own p95 is about 6.2 ms. Preflight (which runs `RiderController.validate()` every step) costs the same on and off, 523 us. `state_validation` is 99 us per step since all three validations are timed (see the correction below). Constraint preparation is 21 %, the physical solve 38 % and the split solve 21 % of the step; of the preparation 67 % is contact / tire-patch constraints (91 of 115), of the physical solve 38 % (per-constraint timers, timer overhead included). Evolved totals, for context only: passive 6.26 ms median, active 5.27 ms. Conclusion: the controller costs about 0.08 to 0.12 ms per step; the headless world step of this scene (physics only: no rendering, no telemetry) is about 5.2 ms median, 62 % of the 8.33 ms budget, with or without it.
*Correction of an earlier statement:* the first version of this paragraph said that the whole step is above the 8.33 ms budget with or without the controller. That repeated limitation (g) of Stage 2 ("about 13-16 ms per step headless", a whole-scene figure from the author's setup that was not reproduced here) and is not what was measured here: the world step above is 5.2 ms median and 6.2 ms p95. The two figures are different measurements (whole scene against world step) on different machines; this document does not claim the scene figure.
*Limits of the method:* the restore is exact for body states and row impulses but not for other per-constraint internal state, so one step from a restored state differs from the previous one by about 0.05 mm; this is the same for both arms and does not bias the difference. Timings are of headless GDScript on a shared machine: read the structure and the ratios, not the absolute numbers.

### Profiling replica fault handling (M3 Stage 2.1 follow-up)
*Finding.* `Tools/rider_profile.gd` times a step with a copy of `SimWorld.step()` (the phase-timed step). On the healthy trajectory it was bit-identical to the real step, but its failure behaviour was not: (1) a failed implicit gyroscopic solve returned false without `_abort_step()`; (2) an invalid state after the velocity integration returned false without `_abort_step()`; (3) the check after the constraint solve ignored its result and went on; (4) the check after the position integration ignored its result and published the invalid state and advanced `step_count`; and (5) a preflight rejection did not increment `rejected_step_count`. Also only the first of the three state validations was timed. A healthy 120-step match does not show any of this.

*Correction (profiling tool only; no simulation code changed).* The phase-timed step moved unchanged in structure to `Tools/rider_profile_step.gd` (so a test can run it next to the real world) and now: counts a preflight rejection and returns false without changing any state; calls the world's own `_abort_step()` with the same message and stage context as `SimWorld._step_unchecked()` for every numerical fault (`body %d (%s): implicit gyroscopic solve failed (non-finite input or no convergence, |w| dt = %s)`, `... after velocity integration (before the constraint solve)`, `... after the constraint solve`, `... after position integration`) and returns false at once; keeps the three validations in their real order (the post-solve check before the position integration, the post-position check before publishing) and times all three into `state_validation`; publishes, clears accumulators and advances `step_count` / `simulation_time` only after every check passed. The rollback itself is not reimplemented.

*The profiler's use of it.* A step that returns false is a refused or aborted attempt, not a sample: its partial timings are discarded, its partner in the on / off pair is dropped, the world's fault is cleared before the next recorded state is restored, and the summary reports attempts, completed samples, aborted attempts (numerical fault), refused attempts (preflight) and dropped pairs separately. (Checked with a throwaway copy that poisons one recorded state: 8 aborted attempts, 4 pairs dropped, 156 completed samples per arm, later states unaffected.) Section 2 of the tool checks the success path and the preflight and pre-solve-abort paths on the rider world; sample counts, benchmark design and all rider code are unchanged.

*Tests.* `Tests/test_profile_replica.gd` (8 tests) drives two identically built worlds (a `SimWorld` subclass that records every `_invalid_state_description()` call), one with `world.step()`, one with the phase-timed step. Faults are injected through the real step path: an invalid configuration (preflight), a probe force provider writing a non-finite torque (gyroscopic failure), a non-finite static pose (after the velocity integration), a probe constraint writing a non-finite velocity in `prepare()` (after the solve) and a free body at 3.4028e38 with v = 1e37 that overflows float32 in the position update (after the position integration). For each stage it requires that both return false, that the fault messages are byte-identical, that bodies are restored (positions and velocities exactly, orientation to 1e-6 because the rollback re-normalizes it, in the real world too), nothing is published, `step_count` and time do not advance, accumulators and split velocities are cleared, warm-start impulses are reset (they were non-zero before), the sequence of validations is the real one and stops at the fault, further steps are refused and counted, and both worlds resume identically after `clear_numerical_fault()`. Reverting any single correction makes its test fail (checked). No stage was left untested.

### M3 Stage 3A: antagonistic elbow muscle prototype (experimental)
The first muscle-based rider actuator: a flexor and an extensor spanning the existing right-elbow hinge, **for `elbow_r` only and only when `RiderActuatorConfig.experimental_muscle_elbow_r` is true (default false)**. With the option off, all 14 joints are `RiderJointActuator` exactly as before; with it on, `RiderController._create_actuator()` builds one `RiderMuscleActuator` for `elbow_r` and 13 PD actuators. There is still one `RiderController` force provider, one actuator per joint, and the two muscles are internal components of one actuator. It is a proof of concept: **simplified straight lines of action with illustrative parameters, not calibrated human data and not an anatomical model** (no tendon compliance, no wrapping, no biarticular or multi-joint muscles, no full-body recruitment, no rigid bodies or constraints for muscles or tendons, no generic solver change).

*Files.* `Simulation/Rider/rider_muscle_actuator.gd` (composite actuator, recruitment), `rider_muscle.gd` (one contractile unit), `rider_muscle_config.gd` (parameters and the one rule set). Contract extension (three small, backwards-compatible additions to `RiderActuator`): `output_kind()` (`JOINT_TORQUE` for the PD, `ENDPOINT_FORCES` for the muscle pair), `output_magnitude()` (the controller's aggregate now uses it; identical to `|torque_magnitude|` for the PD) and `world_step` (the world's `step_count`, written by `RiderController` before each `apply()`). For the muscle pair `torque` / `torque_magnitude` stay zero; the applied hinge torque is reported as `generalized_torque` (see "Elbow muscle force application").

*Attachments and conventions.* Built from the build-pose geometry using the hinge's own convention (positive angle = flexion about the world axis `a`, `n = p x d` in `RiderBuilder`) and the `RiderSpec` segment frames (local +Y runs from a segment's low end to its high end: upper arm elbow -> shoulder, forearm wrist -> elbow). "Inside" is the flexion side, the side the forearm turns towards, `-(a x toward_shoulder)` on the upper arm and `a x toward_wrist` on the forearm; the distances are parameters. Defaults (m): flexor origin 0.20 up the upper arm and 0.028 to the flexion side, insertion 0.045 along the forearm and 0.035 to the flexion side; extensor origin 0.18 and -0.028 (the opposite side), insertion -0.025 (beyond the elbow, on the upper-arm side) and -0.035. In this build the resulting local points are flexor origin (-0.0270, 0.0731, -0.0073) on `upper_arm_r`, insertion (-0.0343, 0.0738, -0.0070) on `forearm_r`; extensor origin (0.0270, 0.0531, 0.0073), insertion (0.0343, 0.1438, 0.0070). The flexion side therefore comes out along the upper arm's local -X (the hinge axis defines it; no anatomical naming is claimed). `create()` refuses to build when the build-pose moment arms are not positive for the flexor and negative for the extensor by at least `min_moment_arm`.

*Geometry and moment arm.* Every step `O = origin_body.position + R_o * origin_local`, `I` likewise, `L = |I - O|`, `u = (I - O) / L`, `L_dot = (v_I - v_O) . u` with `SimRigidBody.velocity_at_point()` (segment angular velocity included). Moment arm `r = -dL/d(angle) = -u . (a x (I - J))` with `J` the hinge pivot (analytic: with the origin fixed on the parent, `dI/d(angle) = a x (I - J)`); a tension `F` gives the generalized torque `r F` about the hinge coordinate, so `r > 0` flexes and `r < 0` extends. Verified three ways: signs over the supported range, against a central finite difference of the path length (h = 2e-3 rad, tolerance 1e-4 m; float32 positions), and against the elbow-axis moment of the insertion force computed independently from the applied accumulators. At the build pose (elbow flexion 0.971 rad = 55.6 degrees) `r_flexor = +0.0568 m`, `r_extensor = -0.0394 m`. **Tested range**: hinge angle -0.92 to 0.80 rad (elbow flexion 0.05 to 1.77 rad, about 3 to 101 degrees): flexor arm +0.0355 to +0.0570 m, extensor -0.0430 to -0.0194 m. The straight-line paths cross the joint axis at larger flexion and the arm would reverse: measured on this build, the extensor is switched off beyond 2.06 rad (118 degrees) and the flexor beyond 2.21 rad (126 degrees) of elbow flexion (the hinge's upper limit is 2.50 rad, 143 degrees). Such a muscle is **switched off** for that step (zero capacity and tension, `geometry_fault_count`, `geometry_ok = false` in the diagnostics) instead of pulling the wrong way; with both muscles off the hinge limit holds the arm. A path shorter than 0.1 mm or a non-finite value does the same.

*Tension.* `F = F_max * a * f_L(L / L_opt) * f_V(L_dot / (L_opt * v_max))`, never negative, never pushing. `f_L(l) = exp(-((l - 1) / w)^2)` (in (0, 1]); `f_V(x) = 0` for `x <= -1`, `(1 + x) / (1 - x / 0.25)` for `-1 < x < 0` (Hill hyperbola), `1 + (f_ecc - 1) x / (x + 0.3)` for `x >= 0` (rises to the finite bound `f_ecc`, default 1.5, never above it). Defaults (illustrative): flexor `F_max` 900 N, `L_opt` 0.190 m; extensor 1100 N, 0.200 m; width 0.5, `v_max` 8 `L_opt`/s, `f_ecc` 1.5 for both. Capacity at the build pose: flexor 893 N = +50.7 N m, extensor 1097 N = -43.2 N m (f_L 0.992 / 0.998); over the supported range the flexor can give +23.3 to +51.3 N m and the extensor -45.5 to -20.5 N m, against the 45 N m elbow torque limit. The tensions reach the bodies as one equal and opposite torque pair about the hinge (see "Elbow muscle force application"); no pose or velocity is changed directly.

*Activation.* First order with different time constants (rise 15 ms, fall 50 ms): `a_next = u + (a - u) exp(-dt / tau)`, `tau = tau_activation` if `u > a` else `tau_deactivation`. It is the exact solution for a command held over the step: a convex combination, so it stays in [0, 1], approaches the command monotonically, never jumps to it, and two half steps equal one step (stable for any dt). It starts at 0 (a disabled or released actuator relaxes to 0).

*Recruitment.* Requested torque from the same PD law and the existing elbow gains: `tau_req = kp (target - theta) + kd (target_velocity - omega)`, clamped to the existing elbow limit (45 N m); it is a request, never applied as a torque. Bounded two-muscle recruitment minimises `J = (a_f k_f + a_e k_e - tau_d)^2 + lambda (a_f^2 + a_e^2)` over `[0, 1]^2` with `k_i = r_i F_i` the signed torque capacity from the current length and velocity. `J` is strictly convex (lambda > 0), so `recruit()` evaluates the unconstrained optimum `tau_d (k_f, k_e) / (k_f^2 + k_e^2 + lambda)` when it lies in the box and the four edge optima `a_j = clamp((tau_d - k_i a_i) k_j / (k_j^2 + lambda), 0, 1)` (corners included) and returns the lowest `J`: deterministic, closed form, allocation-free, no optimiser. Since `k_f >= 0 >= k_e` a positive request recruits only the flexor and a negative one only the extensor; the weight lambda also acts as a ridge: an unsaturated request delivers `tau_d k^2 / (k^2 + lambda)` (default lambda 0.25 against k of 30 to 50 N m: under 0.1 %; lambda = k^2 would deliver half). The activation dynamics then move the actual activations towards the commands; the diagnostics report the command, the actual activation, the desired torque, the steady torque of the commands and the generalized torque of the forces actually applied (never the request as if achieved). `saturated` is set when the raw request exceeded the torque limit or when the commands cannot reach the request by more than 2 % + 0.01 N m (an activation bound, or a switched-off muscle).

*Gains and stability (not the PD's clamp).* The PD actuator's inertia clamp is not used. The muscle pair uses the existing elbow `kp` (150 N m/rad, scale 1) and `kd` (8, `kd_scale` 1). The earlier `kd_scale` 0.25 was a workaround for step-rate chatter with endpoint forces and left a released-hand limit cycle. The activation update is unconditionally stable; the explicit torque loop around it is not guaranteed to be.

*Activation commit (numerical-fault rollback).* `SimWorld._abort_step` restores bodies, clears accumulators and resets constraint warm starts but cannot restore provider state. `apply()` therefore only STAGES the new activations with the `world_step` they were computed in; at the next `apply()` they are committed if the world's step count advanced (the step completed) and discarded if not (the attempt aborted), when the activation is recomputed from the committed value. A failed attempt consumes no activation time step, and one world step never advances the activation twice. No post-step callback and no `SimWorld` change. Result (`test_d2`): after a numerical fault injected after the muscle provider ran (a NaN torque from a provider registered after the controller): the step aborts, the muscle forces are cleared with the rest of the accumulators, the committed activation is the value of the last completed step, steps are refused while the fault stands without touching the activation, and after `clear_numerical_fault()` the retry restages from the committed value exactly one `exp` step further (bit-exact bookkeeping); a world that never failed differs by 4e-3 in activation (the abort resets the constraint warm start for one step), against about 3e-2 had a step been consumed.

*Validation.* One rule set per parameter in `RiderMuscleConfig.value_ok()` / `problem()` (`F_max` in (0, 20000] N, `L_opt` in (0, 1] m, width in (0, 2], `v_max` in (0, 50] `L_opt`/s, `f_ecc` in [1, 3], time constants in (0, 1] s, attachment distances in [-0.5, 0.5] m and offsets in [-0.1, 0.1] m, lambda in (0, 1e6], `min_moment_arm` in (0, 0.1) m, gain scales in [0, 10]; the PD rules of Stage 2.1 for kp, kd, `max_torque`, `limit_margin`). `RiderActuatorConfig.validate()` includes the muscle configuration only while the option is on. Live: `is_config_valid()` (allocation-free, cached against the values) is checked every step; an invalid actuator applies no force, counts a fault and `RiderController.validate()` reports it to `SimWorld.preflight()`. `limit_target_angle()` equals the PD's.

*Measured before the force-application change* (historical; Godot 4.7.2, headless, one shared CPU, GDScript; `Tools/rider_muscle_profile.gd`, built on the corrected Stage 2.1 phase-timed step, unchanged; the second of two runs, timings differ by a few percent between runs, tracking numbers are identical):
- `elbow_r.apply(dt)` alone: muscle pair 8.1 us median (p95 8.6), joint PD 2.2 us: **+5.9 us per fixed step** (0.07 % of the 8.33 ms budget).
- Controlled step cost, the same 40 recorded states restored into both worlds, 160 completed samples per arm, 0 aborted, 0 refused, 0 dropped: step median 5410 us (PD) against 5451 us (muscle), p95 6087 against 6116; paired difference +20 us median, p95 +237 us (+0.4 %, within the sample noise); whole controller phase 71 -> 95 us.
- Tracking with identical commands (hold, +0.3 rad at 0.4 s, -0.2 rad at 1.4 s, 2.4 s), no numerical fault in either: PD tracking error rms 0.161 rad, peak 0.286, last 0.200, 63 % of the +0.3 change in 0.45 s, elbow range -0.02 to 0.47 rad; muscle rms 0.086, peak 0.190, last 0.021, 63 % in 0.26 s, range -0.20 to 0.49. Saturated on 0 of 240 steps in both; chatter 0.21 (PD) and 0.23 rad/s per step; hands gripping 2 in both. The load flexes the arm past the +0.3 target in both (PD 0.169, muscle 0.190 rad above it). Muscle: tension peak 982 N (median 281, mean 356), flexor activation peak 0.35 (mean 0.03), extensor peak 0.91 (mean 0.33; the extensor carries the arm load), generalized torque peak 28.1 N m of 45, no geometry fault.
- **Not better everywhere**: the other joints' worst error is 0.282 rad with the muscle elbow against 0.152 with the PD elbow (the stiffer elbow passes load to the shoulder). It stays below the 0.35 rad bound of the test and gives no grip release or fault, but it is a measurable difference. The muscle pair tracks better here mainly because the PD's inertia clamp holds its effective elbow gains below the configured ones; it is not required to reproduce the PD response.

*Limitations and next step.* One joint, simplified straight paths with illustrative parameters; no tendon, wrapping, biarticular muscle or full-body recruitment; the geometry was tested for elbow flexion of 3 to 101 degrees and is valid up to 118 degrees (extensor) and 126 degrees (flexor), a muscle being switched off beyond that (no muscle torque is available between those angles and the 143 degree limit, where the hinge limit holds the arm); the pair is an explicit torque loop with activation lag and no inertia clamp; activation is not part of any world snapshot (the staging mechanism handles aborted steps; resetting a world does not reset it); muscle compression (up to about 1000 N) is not present in the hinge anchor impulse. Recommended next step (Stage 3B, not started): decide whether to add the matching left elbow or a second joint, and whether wrapping / a larger supported range is needed, using these measurements.

### M3 Stage 3A.1: contract, operating range, coupling, reset
This subsection supersedes the Stage 3A figures above for attachments, moment arms, capacities, supported range, tracking and coupling. Those were measured before the seated-rider posture change: the build pose now has the right elbow at 87.9 deg of flexion, and the unchanged tree failed 3 of the 20 muscle tests.

**Three torques (N m about the hinge).**
- `request_limit()` = `max_torque` (45): bounds `desired_torque = clamp(kp e + kd de, -45, 45)`. `request_clamped` reports it.
- `output_limit()` = `capacity_envelope = max(0, k_f, -k_e)` with `k_i = r_i F_max f_L f_V` at the last `apply()`; 0 when disabled, invalid or reset. Commands and activations are in [0, 1] and k_f >= 0 >= k_e, so the achieved torque lies in [k_e, k_f] and never exceeds the envelope, residual activation during reversals included. `capacity_saturated` reports insufficient authority.
- `generalized_torque` = sum r_i T_i of the applied tensions T_i (N); `output_magnitude()` is its magnitude. The controller's `max_torque_ratio` is now the fraction of current capacity for this actuator. PD: both limits are `max_torque`.

**Attachments** (along / offset, m). Flexor: origin 0.185 / 0.0155, insertion 0.060 / 0.030. Extensor: origin 0.185 / -0.038, insertion -0.040 / -0.025. Force parameters are unchanged.

**Supported range.** The contiguous range around the build pose, inside the hinge limits less the 0.05 rad margin, where both muscles keep `min_moment_arm` (0.01 m) and `min_torque_capacity` (15 N m, isometric, full activation): hinge -1.4845 to 0.7847 rad = 2.9 to 132.9 deg of flexion (hinge limit 143.2). Targets are limited to it; `outside_range` reports a disturbance beyond it. `set_target_angle(..., false)` bypasses the limiter, as for every actuator. At exactly the upper hinge limit the flexor's arm is 0.00986 m and it switches off (`unavailable_reason`).

| In range | Moment arm (m) | Force capacity (N) | Torque capacity (N m) |
|---|---|---|---|
| Flexor | 0.028 to 0.067 | 544 to 900 | 15.4 to 59.4 |
| Extensor | 0.018 to 0.047 | 829 to 1100 | 17.4 to 50.9 |

**Coupling** (held-motorcycle fixture `Tests/muscle_rig.gd`; per joint data in `STAGE_3A1_PROFILE.txt`). Limits against the matched PD: p95 +0.05 rad, peak +0.10 rad. Exceeded only by `shoulder_r`: p95 +0.073 (hold) and +0.165 (-0.3 rad), peak +0.154 (-0.3 rad). `elbow_l` peaks at 0.444 rad (+0.3; PD run 0.432), above the 0.35 guard. Wrists reach about 0.8 rad with PD too.

The `shoulder_r` excess of the endpoint-force version is resolved (see "Elbow muscle force application"). `elbow_l` still exceeds its guard.

**Free motorcycle.** With the muscle elbow the bike passes 10 deg of roll at about 1.0 to 1.15 s; with PD it stays within 7 deg in the hold and -0.3 rad runs (roll over 2.4 s). A pure couple also falls, so this is not the gyroscopic effect. Inference, not tested: the one-sided elbow response loads the handlebar asymmetrically.

**Loading** (held): muscle tension about 1.1 kN at peak. It is a reported quantity only; it does not load the hinge anchor.

**Reset.** `RiderController.reset_runtime_state()` calls every actuator's. Muscle: activation, commands, staged state, tensions, capacities and outputs go to zero, `world_step` to -1. Targets, configuration, `fault_count` and `geometry_fault_count` survive. PD: no runtime state. Body snapshots do not include controller state, and no world snapshot of constraint internals exists: a replay with reset differs by 2.9e-3 rad (2.7e-2 without; all-PD rider 1.0e-3). Numerical-fault staging is unchanged.

**Not ready for another muscle joint.** Blockers: the failing coupling test and the free-motorcycle fall (not re-measured since the force-application change).

### M3 Stage 3A.2: muscle dynamics findings (diagnosis; nothing changed in the simulation)
Tool: `Tools/rider_muscle_oscillation_diag.gd`. Headless measurements. Both `experimental_muscle_elbow_r` and `_l` and the scene dictionary are false by default (restored in Stage 3A.4; both elbows can be switched on explicitly).
- **Lightly loaded limit cycle (muscle specific).** Motorcycle static, hands released, `kd_scale` 0.25: flexor and extensor alternated at about 8 Hz (activation lag against low derivative gain). Absent at the current `kd_scale` 1.
- **Gripped, loaded chatter (Stage 3A.3).** The 60 Hz part is produced by the explicit wrist PD torque at its inertia clamp limit: it is present with PD elbows too and disappears when the wrist torque is held constant or only the wrist clamp is halved. The muscle runs add a 3-20 Hz part that also collapses with constant wrist torque; why the muscle elbow excites it more than the PD elbow is not isolated. Muscle force application, muscle update rate, solver iterations (held case) and 10 % attachment changes do not explain it.
- **The inertia clamp depends on dt.** Changing the timestep also changes the effective PD gains, so a timestep comparison must hold them fixed (`Tools/rider_muscle_isolation_pd.gd`). Both the gains and the integration rate matter.
- **Rejected as a ready fix.** Halving the clamp of all joints or of the shoulders is much worse; halving only the wrists trades the 60 Hz chatter for a slow oscillation in the held muscle case.
- **Shoulder coupling.** In a temporary copy of the coupling test (right elbow only) at 240 and 480 Hz the shoulder violations vanish; a right-wrist p95 excess of 0.055 to 0.059 rad (limit 0.05) remains. The threshold is unchanged and the test still fails.
- **Elbow anchor impulse.** Roughly the muscle tension times dt at every timestep: compressive load, not an instability.

#### M3 Stage 3A.4 results
- **Elbow stiffness does not explain the muscle slow oscillation.** PD elbows with the muscle gains (150 / 2, unclamped) have none.
- **The muscle's endpoint forces did.** The same tensions applied as a torque pair removed the 3-20 Hz part, the added shoulder error and the wrist cone contact. This is now the production behaviour.
- **No wrist correction accepted.** Softer or implicit wrist laws put the wrist on its cone limit; stronger damping or coupling-aware inertia raises the other band. The wrist swing is largely set by the grip geometry. Rejected candidates: clamp constant x0.5 (all, kp only, kd only), kd or kp+kd constants x2 / x4, stable-PD, implicit damping, forearm-only inertia.
- **Released-hand cycle.** Deactivation 30 ms and `kd_scale` 0.5 each raised a gripped band with endpoint forces. With the torque pair, `kd_scale` 1 removes the cycle.
- The 120 Hz "60 Hz" component alternates step by step and does not appear as a resolved mode at 240 Hz; treat it as a discrete-time artefact, not a physical frequency.

### Elbow muscle force application
**Design.** Each muscle computes length, speed, moment arm and tension from its line of action. The actuator sums `tau = r_f T_f + r_e T_e` and applies `+tau a` to the forearm and `-tau a` to the upper arm (`a` = world hinge axis). No endpoint force is applied.

**Why.** The extensor has a short moment arm, so it needs roughly 600 to 1100 N under braking load. Applied as two point forces, these produced a large angular velocity in `SimIntegrator.integrate_velocities` before the constraint solve, and the gyroscopic solve ran on it. The joint later removed the velocity but not the gyroscopic increment computed from it. The result was elbow flare ("chicken dance") that PD elbows did not show. This extends the Stage 3A.1 `shoulder_r` diagnosis.

**Measured** (`Tools/rider_muscle_flare.gd`; both elbows, motorcycle held, forward inertial load, 120 Hz, window 2 to 5 s; peak-to-peak sideways movement of `elbow_r`, mm). The load is a stand-in for braking, not the drivetrain.

| Load (m/s^2) | PD | Former (endpoint forces, `kd_scale` 0.25) | Current |
|---|---|---|---|
| 0 | 4.2 | 34.3 | 0.6 |
| 1 | 3.6 | 50.7 | 0.5 |
| 2 | 6.1 | 248.1 | 0.3 |
| 3 | 6.2 | 80.9 | 0.1 |
| 4 | 9.1 | 5.5 (elbow collapsed) | 9.0 |
| 5 | 12.5 | 1.9 (elbow collapsed) | 0.2 |
| Free motorcycle, closed throttle, 0.3 to 2.3 s | 86.8 | 118.4 | 84.1 |

At 2 m/s^2 the largest torque kick before the solve (`|I^-1 tau| dt^2`) on the forearm fell from 1.73 to 0.31 rad per step (PD 0.32). With hands released the former 8 Hz elbow cycle (rms 0.0135 rad) is gone.

**Rejected alternatives.** 300 solver iterations (measured at 3 m/s^2) left the shoulder error unchanged. 480 Hz removes the flare but quadruples the physics cost. Evaluating the gyroscopic solve on the previous angular velocity (temporary copy) removed most of the flare but changed PD behaviour.

**Limitations.**
- The integrator is unchanged: any large internal point-force pair can reproduce the problem.
- A step-to-step (about 60 Hz) buzz remains, with mean elbow rate change up to about twice the PD's.
- The extensor moment arm falls from about 3.7 to 1.1 cm near 0.97 rad hinge angle (no wrapping), where the elbow can give way. Not seen up to 5 m/s^2 with the current code; not tested further.
- Hinge anchor impulses no longer include muscle compression.
- `output_kind()` still returns `ENDPOINT_FORCES` and `diagnostic()` still reports `applied_joint_torque` 0, although a torque pair is applied.
- No visual inspection has been made.

## Gravito-Inertial Rider Controller (GIRC), Stage 1: read-only state and load
`Simulation/Rider/girc/`. Not connected to any scene, planner or actuator.

`MotorcycleStateEstimator` (assemblies -> `RiderDynamicState`) -> `GravitoInertialLoadEstimator`.

Update order: one `read()` per completed fixed step, then `update_rider_points()`, then `estimate()`. Accelerations are differences
of the estimator's own samples (`body.previous_state` equals the current state inside a force provider). The state carries no
player command; every field has frame, unit, sign, source (`RiderDynamicState.FIELDS`) and confidence, unavailable = NAN.

### Stage 2: motion prediction (read-only)
`MotorcycleMotionPredictor` EXTENDS `RiderTrajectoryPredictor`; path, timing and validity are the base class's. Inputs per step:
`RiderMotionState`, `RiderDynamicState`, optionally an already updated encounter estimator (no sampling of its own). Output
`RiderPrediction`: copies at 0.1 to 2 s with per-signal validity and heuristic confidence; load is split into attitude gravity,
path inertial and a decaying measured residual (longitudinal and vertical). LATERAL load is not forecast: the present
measurement is held, and the load vector carries confidence 0 (`LATERAL_LOAD_VALIDATED = false`). A divergence score (error of the 0.25 s forecast) lowers confidence.
No player intent is used. Support figures (load estimator) are NAN unless the rider point set is complete (`support_valid`).

### Stage 3: shadow task planner
`GircShadowObserver` takes one snapshot per step: estimator -> load -> predictor -> `RiderTaskPlanner` -> `RiderTaskSet`.
The planner receives snapshots, never an assembly, and publishes to nothing. `RiderPredictionPolicy` is its only route to
forecasts (position 0.1-0.5 s, speed 1-2 s, `vertical_load` 0.1-1 s, inside the tested speed range with both wheels down);
they are recorded in diagnostics and at present drive NO objective. Balance uses measured world-frame lateral acceleration;
bracing uses the measured inertial longitudinal acceleration, so attitude gravity and pedal inputs cannot trigger it.
Not present: allocation, impedance, pose manifold, steering effort, controlled mode.

### Diagnostics and viewer (follow-up)
`GircShadowObserver.snapshot()` is an independent, structured copy of one update. `Simulation/Debug/girc_tap.gd` (a force
provider applying no force) runs the observer once per step; `girc_recorder.gd` keeps at most 60 s at 20 Hz; `girc_view.gd`
renders snapshots only. The observer now owns the encounter estimator (10 Hz, along the path of the same sample). Scene:
`Scenes/girc_debug.tscn` (`-- --no-girc` removes the pipeline). Readiness needs environment status CLEAR or ENCOUNTERS.
Vertical-load forecast validity is separate (`RiderPredictionPolicy.vertical_hazard`): one accepted observation in the window,
or an attached UNKNOWN/stale environment, refuses it; readiness still needs three observations.

### Lateral observability (Stage 4A)
`girc/rider_lateral_observer.gd` reads bodies, constraints and last-step contact impulses; writes nothing. `RiderPoseSource`
adds its record (`lat_` columns) to the F6 per-step rows in every mode. `Debug/rider_seat_view.gd` (key I in `girc_debug`)
shows it through a force provider that applies no force. No controller consumes it.

### Interface map for later stages (inspected, not implemented)
| Need | Existing path | Gap |
|---|---|---|
| Pose targets | `RiderPoseController.set_continuous_target(s)`, `RiderPoseManifold` | the manifold consumes the old plan and solves arms against a turned bar; needs a grip-following arm input |
| Impedance | `RiderController.register_gain_schedule` / `apply_gain_schedule` (kp, kd per joint; torque limits untouched) | muscle co-contraction command not mapped |
| Steering effort | arm joint torques -> hand grips -> steering body; measured by `rider_steering_torque` | no task-space wrench to arm torque mapping exists |
| Legacy controls steering torque | `MotorcycleControls` lean PID, off by default | must stay off |
| Environment | `RiderEnvironmentProvider`, horizon sampler, encounter estimator | event identity and sampling cost, see `PHASE_PLAN.md` |
| Prediction | `RiderMotionReader` -> `RiderTrajectoryPredictor` (planar) | no roll/pitch/load forecast; Stage 2 should extend, not duplicate |
| Selection flag | `RiderSpec.steering_pose` (old pose on/off) | no existing / shadow / controlled selector yet |

## GIRC pose source (experimental, opt-in)
`girc/rider_pose_source.gd` is the single `RiderController.target_generator` with three modes. Only `Scenes/girc_debug.tscn`, tests
and tools install it; `RiderBuilder` still installs the legacy `RiderSteeringPose`.

| Mode | Publisher | Physics |
|---|---|---|
| `LEGACY` (default) | legacy pose | identical to not installing the source |
| `GIRC_SHADOW` | legacy pose; GIRC computes only | identical to legacy |
| `GIRC_LIVE` | GIRC only | built joint gains; no steering law |

### Legacy dependency map and replacement
| Legacy responsibility | Legacy owner | In `GIRC_LIVE` |
|---|---|---|
| All 14 joint targets (lumbar, neck, shoulders, elbows, wrists, hips, knees, ankles; joint-relative, chassis-frame IK) | manifold via `set_continuous_target` | `girc_pose_generator.gd`, same route |
| Neutral anatomy | manifold `capture()` at build | own capture of the same built pose |
| Arm IK to the bars | manifold, goal bar angle offset by `drive_gain` / `hand_damping` | same IK at the MEASURED bar angle, no offset |
| Counter-steering and lean balance | `rider_task_planner.gd` | **none** |
| Lumbar / hip / knee gain schedule, lift-shift-sit, gaze | scheduler, planner | none; built gains; head level with the horizon |
| Player commands | throttle, brake, steering | steering only, as a bounded torso yaw cue |
| Debug target pelvis | `rider.steering_pose.target_pelvis` | written by the source for the `O` skeleton view |

Rider-to-motorcycle loads pass only through the seat/pelvis contacts, the foot grips and peg contacts, and the hand grips on the
steering body. Other writers of the pose controller (`experimental/rider_bump_reference.gd`, tools) replace the generator and are
not combined with the source.

### Data flow and mapping
`GircShadowObserver.observe()` (state, load, prediction, tasks of one sample) -> `compute(state, tasks, now, intent, dt)` -> `set_continuous_target`.
The generator extends the legacy manifold only for its IK and reads no simulation object after `setup()`.

- Six posture parameters plus the intent cue pass a critically damped limiter with bounded rate and acceleration. IK is not filtered, so arms do not lag the bar.
- A released or unknown hand or foot blends its limb to neutral over 0.5 s.
- Lateral: only with both pegs held, both wheels down, planner confidence, |roll| below 0.6-0.8 rad and speed 10-12 m/s upwards; limit 6 cm. Otherwise neutral. No sign reversal.
- COM gains are calibrated from segment masses at `setup()`. The torso COM of the tucked pose is about 5 cm above the lumbar, so torso roll/pitch give about 0.03 m/rad; the pelvis supplies the rest.
- Fallback: missing, stale (> 0.05 s), mixed-sample or invalid snapshots ramp the parameters to neutral.
- Standing readiness is exposed, never executed. Predictions are not consumed by the mapping.

## Passive rider baseline (M3 Stage 3B0)
Stage 3B0.1 proposal (not implemented): anatomical frames fixed in segment coordinates, limb roll taken from the elbow / knee axis. The grip is a translation-only mechanical attachment whose position correction is not force-capped.

The passive rider is configuration only: `RiderSpec.active_control = false` builds no `RiderController`, hence no force provider, no pose targets and no muscles. No production code differs.

Complete inventory of what acts on a passive rider segment:

| Source | Mechanism |
|---|---|
| Gravity | `SimWorld`, per body |
| Contacts | `RiderSphereContact` normal impulse + Coulomb friction (ground; chassis box for pelvis/torso/head; steering box for head/torso/arms/hands; pegs for feet) |
| Attachments | two hand and two foot `RiderGripConstraint` (translation only, force-capped, releasable) |
| Joint constraints | 14 joints: anchor rows, hinge axis rows, hinge flexion limits, ball cone and twist limits |
| Position correction | split impulses (move poses, leave velocities) |
| Active actuator torques, muscle forces, motors, damping | none |

Harness: `Tools/rider_passive_fixture.gd` supports the motorcycle by removing its constraints and providers and making chassis and steering static (optionally moved kinematically); `Tools/rider_passive_baseline.gd` runs the experiments. Modes: passive, existing PD, and the existing `elbow_r` muscle alone (all other actuators disabled). The muscle applies its tensions as a torque pair; this revision has no endpoint-force mode.

**Ball joint limits are centred on the construction pose.** `RiderBallJoint.from_world` takes the initial limb axis as both cone and twist reference. They are not servos, but the range of motion depends on the initial riding configuration rather than on anatomy.

## Rider steering by movement (`RiderSteeringPose`)
A `target_generator` of the `RiderController`, on by default (`RiderSpec.steering_pose`). Each step it rebuilds the arm targets by two-bone IK to the grips where they are, rotated about the steering axis by a drive offset, so a zero offset is no spring on the bar. It also sets the body posture, with or without input, from the measured (inertial = minus chassis) acceleration, led by its filtered rate of change, plus a throttle / brake prediction that is washed out so a held control adds nothing by itself; the result braces quickly and relaxes slower, with no hard threshold. Lateral posture follows the lean led by the lean rate, pulled towards the commanded lean in proportion to the steering command: pelvis and torso pitch back and the knees squeeze under deceleration, the torso folds forward under acceleration, the trunk counterbalances to the high side at low speed and moves inside at high speed (inside knee out), and the head levels its roll at speed. The turning posture is scaled by the rider's own `posture_full_lean`, not by the max-lean command limit, and the low-speed extra lean shrinks in proportion to a lowered limit. Cruising posture follows speed: more upright than the built pose once rolling, crouching smoothly from 8 to 32 m/s; braking blends the trunk back towards the braced pose, the more the faster. When slow, the steering command may ask for up to 0.15 rad more lean (fading out below 5 m/s and by 12 m/s), with a larger counter-lean. The braking amplitudes grow with forward speed, and a hard stop at speed also raises the trunk away from the bar, extending the elbows. The pelvis has no actuator, so it is moved by two-bone leg IK to the pegs. Lumbar, hip and knee gains scale with effective gravity. Speed gating fades the longitudinal and counter-lean responses at rest, so a parked machine settling is not treated as riding. Target velocities are left to the pose controller's finite difference. The only physical effect is joint torques; the grips and footpeg attachments carry them to the motorcycle.
Rejected: a large torso raise under braking (0.22 rad) raised the hand-grip peak on this tuck, so it is 0.04 rad. The control law and its signs are in the script header.
While it is active it owns every rider joint target (including hips, knees and ankles) and the lumbar, hip and knee gains: code that commands those joints itself needs `steering_pose = false` (a running discrete transition is respected until it ends). A released hand or foot returns that limb to neutral.
Debug view (`Simulation/Debug/target_pose_skeleton.gd`, `O` under `F3` in `motorcycle_test`): presentation-only forward kinematics of the actuators' current targets, rooted at the generator's intended pelvis (measured pelvis without a generator), drawn with the physical skeleton for comparison.
Not covered by `reset_runtime_state()`: the generator's lean slew and trim and the pose controller's current targets.

### Layered structure (rider intelligence, Stage 1)
`RiderSteeringPose` is a facade: it owns the tunable parameters and diagnostics and runs one step through separate modules.

```
SimWorld / motorcycle / rider bodies, player commands
        | read only
RiderStateObserver -> RiderStateSnapshot (measurements, filtered estimates, commands)
        |
RiderTaskPlanner  (lean and bar, bracing, posture, lift, gaze) ----> RiderActuatorScheduler
        |                                                                  | scales
RiderPoseManifold -> RiderPoseTarget (joint references, reach error)   RiderController.apply_gain_schedule()
        |                                                                  | from the built gains
RiderPoseController.set_continuous_target() -> actuators -> physics <------+
```

Order within a step: observe, plan motion, schedule gains (with the previous step's lift), place the pelvis, plan support (lift),
solve limbs, publish. The scheduler runs before the lift update on purpose, preserving the earlier behaviour.

Not yet present: concurrent task objects with priorities, bump anticipation, tyre and suspension telemetry in the snapshot.

### Environment perception (Stage 2; nothing in the rider consumes it yet)

```
caller's predicted path (RiderTrajectory: world position, distance, time; max 64)
        v
RiderHorizonSampler --query(at, time, out)--> RiderEnvironmentProvider
        v                                        ^ SceneLayerEnvironmentAdapter (Simulation/Scene)
RiderHorizonProfile (points, features, horizons) ^ SyntheticEnvironmentProvider (Tests)
```

Injection point: `RiderSteeringPose.environment_provider` (default null, not read).

**Contract.** A query describes the vertical column through a world point. `RiderSurfaceSample.status` is one of VALID, NO_SURFACE,
UNSUPPORTED, INVALID_QUERY, INVALID_GEOMETRY, UNCERTAIN; position and normal may be read only when `has_surface()`. The base provider
answers UNSUPPORTED. An unknown column is never reported as flat ground. Solids entirely higher than `overhead_clearance` (1 m) above
the query point are overhead, not surface.

**Profile.** World coordinates; `position_in()` / `normal_in()` convert to a given frame. Behind entries (negative distance or time) are
dropped and counted; out-of-order or non-finite entries are kept as INVALID_QUERY. A feature is a change of surface source between two
consecutive known points; unknown stretches are not bridged. A horizon is complete only if the path reaches its limit and every point
within it is VALID. `trajectory_curvature` describes the supplied path, not the road; road curvature is not provided.

**SceneLayer adapter.** Ground plane y = 0 plus ramps and boxes at any orientation, by clipping the vertical line against their face
planes. Balls and cones make a column UNSUPPORTED (bounding sphere, so conservative). A dynamic object is VALID only at time 0 while
at rest (confidence 0.5); otherwise UNCERTAIN. Motion is not extrapolated; `has_moving_geometry()` warns that clear columns may not
stay clear. An object with a non-finite pose or unusable size makes every column INVALID_GEOMETRY.

**Limitations.** One line per point: no tyre or motorcycle width, and objects narrower than the point spacing can be missed. Feature
positions are only as fine as that spacing. The motorcycle's own collision boxes are not environment. Records are preallocated; no net
memory growth was measured over repeated sampling, which does not prove the absence of transient allocations.

**Debug view and test scene.** `Scenes/rider_perception_test.tscn` extends the `motorcycle_test` scene, builds the adapter after every
scenario build, injects it into `environment_provider` and samples it every frame. `Simulation/Debug/rider_perception_view.gd` draws the
profile (presentation only). `Simulation/Debug/perception_probe_path.gd` supplies a constant-curvature path chosen by the tester: it is a
test input, not a predictor, and nothing in `Simulation/Rider` depends on it.
The scene is a **permanent development and debugging tool**: keep it working when the perception interfaces change. It must show the
output of the real provider, sampler and adapter and never query the environment or compute samples itself
(`Tests/test_rider_perception_debug.gd` compares it with a fresh sampler and adapter).

### Trajectory prediction (rider intelligence Stage 3A; read-only, nothing consumes it yet)

`RiderMotionReader` -> `RiderMotionState` -> `RiderTrajectoryPredictor` -> `RiderTrajectoryPrediction` (front and rear `RiderTrajectory` paths).
The inputs are the machine's measured motion only; commands, actuator state and the environment are not inputs. Independent of the Stage 2
sampler: a consumer may pass `prediction.rear` or `.front` to `RiderHorizonSampler.sample()`; the predictor never queries the environment.

- **Model.** The rear contact continues along its velocity direction with constant curvature (filtered yaw rate / speed), up to 2 s and 60 m.
  The front contact is carried rigidly with the frame: its initial position includes the present steering articulation, assumed frozen
  afterwards, as are wheel motion relative to the chassis and ground height.
- **Filters (causal).** Yaw rate: first-order low-pass, 0.1 s. A 0.2 s filter has lower pooled lateral error at 2 s but about twice the lag
  and a worse slalom. The 8 Hz yaw oscillation is significant only near 8 m/s; physics was not changed. Longitudinal acceleration: rate of
  the horizontal velocity along its own direction (kinematic, so no gravity term), 0.2 s low-pass, held for at most 2 s, never past a stop.
- **Fallback.** Acceleration that is warming up (0.4 s), non-finite, above 15 m/s^2 or noisy gives constant speed (`acceleration_used = false`).
- **Validity** says whether there is a prediction at all: invalid state, below 1 m/s, airborne, fallen, or sliding (including backwards)
  give empty paths. **Confidence** is a heuristic reliability score, not a calibrated probability (rank or gate with it, never multiply it):
  fitted towards both contacts staying within 0.5 m on the tuning manoeuvres, capped at 0.5 at 2 s and 0.25 beyond. The lifted-wheel, unsettled-filter and constant-speed penalties are not fitted.
  Consumers must check `is_usable()`, then `confidence_at(t)`; `horizon` is the covered time (shorter when stopping).
- **Cost and rate.** Read once per completed step (filters), predict on demand, for example at 10 Hz. Median 13 us read, 124 us predict
  (one CPU, headless). The debug scene samples through `RiderMotionTap`, a force provider that applies no force.

### Environment and trajectory integration (rider intelligence Stage 3B-a)
Everything here reads only; no rider or physics code consumes it. The bump task below remains unimplemented.

```mermaid
flowchart TD
  M[Motorcycle bodies] --> R[RiderMotionReader] --> P[RiderTrajectoryPredictor, 10 Hz] --> T[front and rear paths]
  T --> E[RiderEnvironmentEncounterEstimator]
  A[SceneLayerEnvironmentAdapter] -->|query_segment| E
  E --> N[RiderEncounter events + horizon status]
  N -.-> K[proposed: closed-loop bump task]
```

**Segment query.** `RiderEnvironmentProvider.query_segment(from, to, half_width, y_min, y_max, time, out)`: every solid meeting the plan-view rectangle and height range, as intervals with entry and exit
distance, entry height, top, bottom, lateral extent, source id, surface, motion, status and confidence (`RiderSegmentResult`). The base answers UNSUPPORTED. The SceneLayer adapter is exact for
boxes and ramps: each face is clipped to the corridor, which is unbounded in height, so the clipped polygons hold every extreme point. Balls and cones are returned as UNSUPPORTED intervals from
their bounding sphere. Movable solids are UNCERTAIN at a later time or while moving. `begin_sweep` / `end_sweep` cull once per observation.

**Estimator.** Path points are joined into chords while within 1 mm; each chord is queried with the tyre half-width (front 0.06 m, rear 0.09 m), lengthened by the wedge left at a turn. Solids closer
than 0.05 m along a path form one obstacle; front and rear obstacles sharing a source form one event. Times are absolute simulation times interpolated from the path's time-distance pairs. A tyre
touches an edge before its contact point by sqrt(r^2 - (r - d - h)^2) (radius r, static deflection d from the ground tyre patch, edge height h). Exit times assume a ground-level exit edge.

**Status rules.** An event is KNOWN only if every solid in it is VALID, the query was complete, the entry is on the path and the obstacle does not reach the path's end. The horizon is CLEAR only when
everything was queried and empty, and only along the predicted path; unsupported, uncertain or moving geometry, missing ground or provider, overflow, or a stale or unusable prediction give
UNKNOWN. `accepted()` also requires an age of at most 0.2 s. `observations` counts consecutive observations whose absolute entry times agree within 50 ms (a future consumer requires three).
Identity follows shared sources and a compatible time; a passed wheel is kept as `held`, and an event missed by the path is remembered, unexposed, for 0.35 s.

**Limits.** The path is a prediction: `lateral_sigma` is reported, the corridor is not widened by it. Steps, holes, slopes of the ground itself, balls and cones are not described.

### Experimental bump reference (rider intelligence Stage 3B-b; oracle timing, off by default)
`Simulation/Rider/experimental/rider_bump_reference.gd`. Nothing installs it except the feasibility tool and its test; no perception is connected.

```mermaid
flowchart TD
  O[Test fixture: front and rear first-load times] --> K[keyed height profile and event weight]
  SP[RiderSteeringPose.update: normal targets] --> W[wrapper on controller.target_generator]
  K --> W
  W --> M[RiderPoseManifold.solve again: offset pelvis and trunk, IK to pegs and grips, level head]
  M --> C[RiderPoseController continuous targets] --> A[existing actuators] --> PH[physics]
```

Only the intended pelvis height and fore-aft position and the trunk pitch are offset; hips, knees, ankles, lumbar, neck, shoulders, elbows and wrists follow from the same whole-body solution.
With every offset zero the second solve is skipped. Gains, limits, grips and the steering pose's own lift are untouched (its gain scheduler still reacts to measured acceleration).

**Schedule** (tf, tr = arrivals minus `lead`): PRELOAD starts at tf - unweight - preload and elevation begins there; UNWEIGHT reaches `lift` at tf; ABSORB lowers by `flex` over `absorb` for
each wheel; RECOVER returns to zero over `recover`. The keys are joined by a monotone cubic (no overshoot, continuous velocity).

| Candidate | lift | flex | preload | unweight | lead | absorb | recover | preload_dip | pelvis_back | pitch |
|---|---|---|---|---|---|---|---|---|---|---|
| 5 m/s | 0.020 | 0.004 | 0.3 | 0.2 | -0.08 | 0.16 | 1.4 | 0.010 | -0.022 | -0.02 |
| 8 m/s | 0.020 | 0.000 | 0.3 | 0.3 | -0.08 | 0.10 | 1.4 | 0.000 | -0.030 | -0.02 |

A negative `lead` delays the schedule: full elevation arrives 0.08 s **after** the front wheel. The candidates are a gentle early lift and forward shift, not a deep absorption stroke.
A closed-loop task (Stage 3B-c, not implemented) would still need the gate and fallbacks: act only on a KNOWN, fresh, three-times-agreeing encounter within 1.0 s of lead; blend out on UNKNOWN
or a withdrawn path before UNWEIGHT; commit from about 0.1 s before contact.

## GIRC steering effort

Intent -> desired lean -> steering-axis effort (N m) -> arm-IK bar offset -> one composition in `RiderPoseSource._publish` ->
`RiderPoseController` -> actuators -> grips -> steering. Nothing writes motorcycle state or applies steering torque.
DISABLED is the default; SHADOW computes only; LIVE acts only with pose `GIRC_LIVE`.

**Transfer (held motorcycle, `Tests/girc_steering/gate_a.gd`).** The arms are solved for grips rotated by an offset about the steering axis.
The measured moment includes grip force moments AND the wrist-lock couple. Both hands: about 395 N m/rad, linear and mirrored to +-0.25 rad
(+-96 N m), no saturation. One hand: about 172 N m/rad on a bias of roughly 12 N m. The mapper uses `offset = effort / gain`, |offset| <= 0.15.

**Controller.** `delta_d = atan(L g tan(phi_d)/v^2) - k(v)(Kp(phi_d - phi) - Kd phi_rate) + trim`, `tau = Kb(delta_d - delta) - Db delta_rate`,
`k = (14/v)^2` clamped to 0.4..2, trim bounded to 0.02 rad (without it, about -0.07 rad steady lean at 25 m/s). Roll, delta, tau: + left.
To lean left the bar first goes right. Authority fades in from 2.5 to 3.5 m/s; output is zero on stale or invalid state or lost wheel contact.
Inputs are simulator truth. Limits and open points: `HANDOFF.md`.

## Longitudinal intent and anticipation

**Control paths.** Throttle: key target -> ramp in `motorcycle_test.gd` (2.5 / s up, 8 / s down) -> `MotorcycleControls.throttle`.
The target is now also reported with `set_throttle_request` (diagnostic / rider input only). Brakes: shared and per-wheel requests ->
target = max -> one ramp per lever in `MotorcycleControls` (1 / time, both directions, 0 = instant) -> axle friction torque bound
lever x maximum -> measured motor impulse (previous step). Motion comes from the state estimator, never from a request.

**Flow.** `rider_control_intent` (timestamped, same step as the state) -> `rider_longitudinal_anticipator` (lever / throttle
LEAD = 0.3 s ahead on their own ramps -> expected acceleration -> demand on the planner's scale) -> a COPY of the planner tasks taking
max(measured, anticipated), lateral objective and steering cue removed -> the existing generator and single publisher.
The forecast fades 0.25-0.75 s after the controls settle, so measurement alone holds the posture; none below about 0.5 m/s.
Nothing here reads slip or changes a command.

**Brake mapping (measured, `brake_char.gd`, 270 kg).** Deceleration follows `(T_f/0.31 + T_r/0.32)/m` within a few percent
(full lever, N m -> m/s^2: front 100 -> 1.30, 300 -> 3.58, 600 -> 6.76; rear 100 -> 1.26, 400 -> 4.09; 200+100 -> 3.56;
400+200 -> 7.13; 600+400 -> 8.42). Forecast caps: rear 4.1 - 0.3 x front, total 8.4. Maximum torque sets the size of the
forecast, application time its progression; neither is read as measured deceleration.

**Drive mapping (`drive_char.gd`).** Torque curve x ratio x efficiency / radius / (mass + engine inertia x ratio^2 / radius^2);
measured / forecast 0.88-0.93 over gears 1-6 and 25-100 % throttle.

## Longitudinal timing

Order in one step: inputs set -> force providers (suspensions, then controls: levers ramp) -> rider controller (state from the last
completed step, intent, forecast, planner, trajectory, targets, actuator torques) -> solver. A request is therefore seen on its own step;
measured acceleration, brake torque and body positions describe the previous step.

**Forecast (replaces the LEAD description above).** `D = demand(acceleration of the requested levers)`,
`s = acceleration the levers give 0.35 s from now / that`, `anticipated = D (0.4 + 0.6 s)`. Drive: the same with the torque curve;
`s` is limited by the biting clutch, `D` is not. Then `max(measured, anticipated)`; braking gated by speed, drive by capability.

**Trajectory (longitudinal modes only).** OMEGA 9 -> 18; Z rate 0.25 -> 0.4 m/s, accel 1.5 -> 5; BRACE / LEG rate 6, accel 60.
Full braking, target COM 90 % / real COM effect 90 % (s): OMEGA 9: 0.43 / 0.61; 12: 0.34 / 0.33; 18: 0.24 / 0.28; 24: 0.19 / 0.26.

**Before -> after, time to half way (s), default torques** (`latency.gd`; body = COM minus a neutral-posture run):

| apply time | brake torque | target pose | body |
|---|---|---|---|
| 0 | 0.008 | 0.21 -> 0.13 | 0.23 -> 0.19 |
| 0.15 | 0.08 | 0.21 -> 0.13 | 0.27 -> 0.21 |
| 0.4 | 0.21 | 0.22 -> 0.13 | 0.30 -> 0.18 |
| 0.8 | 0.40 | 0.39 -> 0.15 | 0.62 -> 0.21 |
| 1.5 | 0.75 | 0.80 -> 0.21 | 1.12 -> 0.20 |

"Half way" is of each run's own value 1.5 s after the request.
