# Drivetrain simulation specification

Version: `drivetrain-component/1`, `drivetrain-system/1`, `drivetrain-controller/1`, `drivetrain-scenarios/1`,
`drivetrain-expected/1`.

This document defines a rotating-mechanism simulation independently of any language or engine.
A mechanism is **data** (a *component* document). An **engine** reads that data and steps it in time.
**Conformance vectors** pin what an engine must produce. The JavaScript engine (`engine.js`) is the
reference implementation. An engine written for Godot, or anything else, is correct when it
reproduces the vectors.

The 2004-2005 DCCD is the first component (`components/dccd_2004_2005.json`). The transmission
will be described the same way, and the two will be joined into one system (section 9).

Contents: 1 Files · 2 Conventions · 3 The component document · 4 Dynamics · 5 The step ·
6 Outputs · 7 Engine interface · 8 Visual binding · 9 Systems (joining components) ·
10 Conformance · 11 Assumptions and limits · 12 Controllers

---

## 1. Files

| file | role |
|---|---|
| `schema/drivetrain-component.schema.json` | JSON Schema of a component document |
| `components/<id>.json` | a component (generated: `build_viewer.py` from the spec and the CAD parts) |
| `conformance/scenarios.json` | engine-neutral scenarios (inputs over time, checkpoints) |
| `conformance/<id>.expected.json` | expected values at every checkpoint, with tolerances |
| `conformance/runner.js` | reference scenario runner (about 40 lines; port it with the engine) |
| `engine.js` | reference engine |
| `dccd_sim.js` | DCCD naming layer used by the viewer (optional for other engines) |
| `schema/drivetrain-controller.schema.json`, `controllers/<id>.json` | a controller (section 12; generated: `python -m drivetrain.system`) |
| `dccd_ecu.js` | reference implementation of the DCCD control module (section 12) |

## 2. Conventions

- **Units are SI** everywhere: m, kg, kg·m², s, rad, rad/s, N, N·m, V, A, Ω, H, W, J/(kg·K), °C.
  Interfaces in rpm are a presentation concern (1 rpm = π/30 rad/s).
- **One rotation axis per component.** Every body turns about an axis parallel to `frame.axis`.
  Positive angles and speeds are right-handed about `frame.axis`. Most bodies turn about the
  axis through the origin; an orbiting body turns about its own pivot (section 3.1).
- **Port torque** is the torque *the outside applies* to the port's body, in the positive sense.
  A shaft delivering drive has a negative port torque. Presentation layers may flip the sign
  and call it "delivered torque". `dccd_sim.js` does this for the outputs.
- **Clutch torque and slip:** for a clutch `between: [a, b]`, slip = ω_a − ω_b, and the reported
  torque is the torque the clutch applies to `a` (`b` receives its negative).
- **Speeds are absolute** (relative to ground), including those of orbiting bodies.

## 3. The component document

The schema is authoritative for the structure. This section gives the meaning of each part.

### 3.1 Bodies

A body is a rigid set of parts turning together.

- `inertia`: kg·m² about the body's own axis. An **orbiting** body (`orbits: {carrier, pivot}`, for
  example a planet pinion) lists only its spin inertia. Its orbit inertia (m·r²) is included in the
  carrier's `inertia`. `mass` is informational.
- `fixed: true`: the body does not turn (ground, housings). Its speed is 0.
- `axis` and `origin` (visual only): the body turns about this direction (a unit vector in the visual
  model's frame) through `origin` (m), not about the frame's axis: the other shaft of a bevel or hypoid
  gear set (the rear differential's case and side gears, on the axle). Its speed and angle are
  right-handed about its own axis, as every body's are. The dynamics do not use these fields:
  relations, inertia and ports are already about each body's own axis.
- `parts`: the visual nodes that move with the body (section 8).

### 3.2 Relations

Relations are linear equations between body speeds. Each one is a row `r` with `r · ω = 0`.

| type | equation |
|---|---|
| `gear_mesh` (external) | z_a (ω_a − ω_c) + z_b (ω_b − ω_c) = 0 |
| `gear_mesh` with `internal: true` (b is the internal gear) | z_a (ω_a − ω_c) − z_b (ω_b − ω_c) = 0 |
| `ratio` | ω_a − ratio · ω_b = 0 |
| `rolling` (`a` rolls between `races` r0, r1 at the same radius: balls, rollers) | 2 ω_a − ω_r0 − ω_r1 = 0 |

Here ω_c is the speed of `carrier` (0 if absent, i.e. fixed axes). Fixed bodies contribute 0.

### 3.3 Coordinates and degrees of freedom

`coordinates` lists the bodies whose speeds are the generalised coordinates q (dof = their count).
An engine builds the map **ω = N q** (N is n_bodies × dof):

1. Coordinate body j: N row = unit vector e_j. Fixed bodies: zero row.
2. Every other ("free") body: for each j, solve the relations for the free speeds with q = e_j, in the
   least-squares sense: (C_fᵀ C_f) x = −C_fᵀ C_q e_j. Here C_f holds the relation columns of the
   free bodies, and C_q the column of coordinate j.
3. **Reject** the component if C_fᵀ C_f is singular. That means some body's speed is not determined:
   "the relations do not determine the speed of every body from the coordinates".
4. **Reject** it if any relation is violated: |r · N_j| > 1e-9 · max(1, Σ|r_i N_ij|). That means the
   gears do not assemble, or the coordinates are not independent: "the relations are inconsistent".

Angles integrate the same way: θ_body = N_body · θ_q, because the relations are linear in angle too.

### 3.4 Ports

`rotational` ports act on a body, with port vector G = N_body. Each port has a *setting*.
Setting a port **replaces** its whole setting; fields not given take the defaults below. The
initial setting is `{mode: "torque", torque: 0}`.

| mode | fields (default) | torque the outside applies, T(v) at port speed v = G·q |
|---|---|---|
| `torque` | `torque` (0) | T = torque |
| `speed` | `speed` (0), `follow` (0.05 s) | a constraint: the port speed moves toward `speed` with time constant `follow`; T is the constraint's reaction |
| `load` | `road_speed` (0), `grip` (1), `stiffness` (400 N·m·s/rad), `load_inertia` (0) | T = −grip · tanh(stiffness · (v − road_speed) / grip), plus `load_inertia` added to the port body |

A rotational port may carry `via` (`kind`: spline, gear, shaft or flange; `teeth`; `part`; `outside`): how
the outside joins the body. It is descriptive, for power-flow charts and documentation, and has no
effect on the dynamics.

`load` is a smooth tyre: linear (stiffness) at small slip, limited to ±grip. A low `grip` is a
wheel on ice. `voltage` ports set the average voltage on a solenoid element (initially 0). Named
**inputs** (`set_input(name, value)`) feed `normal_force` sources of type `input`.

### 3.5 Elements

**solenoid**: coil current i with L di/dt = V − R i.

- **Drive.** V comes from the element's electrical port. A `voltage` port sets the average voltage.
  A `duty` port sets a PWM duty d (0 to 1) of `supply_voltage`, so the average is d · supply_voltage.
  With the run option `pwm_switching` (section 7), V is instead the supply while the PWM phase
  (t · f mod 1) is below d, and 0 otherwise. f is the option `pwm_frequency`, or the element's
  `pwm_frequency`.
- **Resistance.** With `temp_coeff`: R = resistance · (1 + temp_coeff · (T − resistance_temp)), with T
  the winding temperature. Copper rises about 0.39 % per kelvin.
- **Heat.** With `thermal`, the winding heats by R · mean(i²) over each step and loses h (T − ambient)
  to its surroundings, like a clutch pack.
- **Pull.** Law `saturating_square`: F = F_sat · x² / (1 + x²), with x = |ī| / i_knee, where ī is the
  mean current over the step. When switching is faster than the step, the pull follows the
  average, not a sample.
- **Rating.** `max_current` is a rating. Exceeding it is reported by presentation layers and is not limited.

**friction_clutch** `between: [a, b]`: capacity = mu · faces · r_eff · F_n, where F_n comes from `normal_force`:

| source | F_n |
|---|---|
| `solenoid` | F(i) of that solenoid |
| `cam` | the axial force of that `ball_cam` element at the start of the step, plus `preload` (N, if given: springs that hold the pack closed, a clutch's initial torque) |
| `ball_cam` | capacity of `clutch` × `force_per_torque`: a cam taken as wound up at once (no cam element; V ramps act both ways) |
| `constant` | `force` |
| `input` | the named input's value, floored at 0; with `full` (N), the input is a fraction: F = full · x, x the input held to 0..1; with `release: true` as well, F = full · (1 − x) (a pedal that takes a spring's clamp off: 0 engaged) |

Sources may chain, like the DCCD's ball cam reading the pilot clutch. A loop is an error.
Friction torque on `a` is T = −capacity · tanh(slip / ε), with ε = the clutch's `slip_smoothing`, or
else `integration.slip_smoothing`. A clutch is *holding* (locked) when |T| < capacity. It then creeps by
less than ε. A clutch that holds a spring wound (a ball cam's pilot) needs a small ε, or the spring
slowly unwinds through the creep.

Optional `thermal` gives one lumped temperature: m c dT/dt = P_slip − h (T − ambient), where P_slip = |T · slip|.
It starts at `ambient`.

**ball_cam** `between: [a, b]` (both on the same axis): the relative angle φ = θ_a − θ_b (from the
bodies' angles, so 0 at reset) lifts the balls by x = `lead` · |φ|, with lead = r_cam · tan(ramp angle).
The lift first closes the pack's `clearance`, then compresses it. Past `stop.depth` the balls bottom out:

- force F(φ) = `stiffness` · max(0, x − clearance) + stop.stiffness · max(0, x − stop.depth);
- energy U(φ) = ½ stiffness · max(0, x − clearance)² + ½ stop.stiffness · max(0, x − stop.depth)²;
- torque on a: −dU/dφ = −sign(φ) · lead · F, and the opposite on b.

A cam that spreads two rings apart, each clamping its own pack (the rear differential's pressure
rings), opens the gap between them by `lead` = 2 r_cam tan(ramp angle) per radian; `stiffness` is then
the two packs in series (half of one), and F is the force on each pack.

U is convex and has a continuous first derivative, so it is a potential term like the others
(section 4). In steady slip, the clutch that drives the cam winds it until lead · F equals that
clutch's capacity: F = capacity / lead, the wound-up value of the `ball_cam` source. Clutches read the cam's force
through the `cam` source.

### 3.6 Integration

`step` (s) is the only step size. Engines always advance in whole steps of exactly this size
(section 5). `slip_smoothing` is ε above. `max_speed` guards each coordinate (section 5, step 6).

## 4. Dynamics

With every force written on a relative speed b · q:

- **Mass matrix** M = Σ_bodies I_b N_bᵀ N_b, plus `load_inertia` · G Gᵀ for each load port.
- **Generalised force** Q(q) = Σ_terms b_t · T_t(b_t · q). The terms are the ports in torque and load
  mode (b = G), the clutches and the ball cams (b = N_a − N_b).
- Speed ports add constraints G_c · q = target, with reaction torques λ: M q̇ = Q(q) + G_cᵀ λ.

Every term is the derivative of a potential, so the implicit step is a convex minimisation (section 5):

| term | torque T(v) | slope dT/dv | potential Ψ(v) |
|---|---|---|---|
| constant torque | T | 0 | T v |
| load | −g tanh(y), y = c (v − v_r)/g | −c (1 − tanh² y) | −(g²/c) log cosh y |
| clutch | −C tanh(v/ε) | −(C/ε)(1 − tanh²(v/ε)) | −C ε log cosh(v/ε) |
| ball cam, at the step's end angle φ = φ₀ + h v | −U′(φ) | −h U″(φ) | −U(φ) / h |

φ₀ is the cam angle at the start of the step. U″ is lead² · (stiffness [x > clearance] + stop.stiffness [x > depth]).

Compute log cosh x stably as |x| + log1p(exp(−2|x|)) − log 2.

## 5. The step

One step advances time by exactly h = `integration.step`. Inputs (port settings, voltages, named
inputs) are read at the start of the step and held through it. In order:

1. **Solenoids.** R from the winding temperature. Split the step into pieces of constant V: one piece
   when averaging, and one per PWM edge when switching. Within each piece, i ← i∞ + (i − i∞) ·
   exp(−(R/L) δ) with i∞ = V / R, accumulating the exact integrals of i and i² over the piece. Then
   ī = ∫i / h, the heat is R ∫i² / h, and the temperature updates (Heat above). This is exact at any
   PWM frequency, whatever the step size.
2. **Capacities** of all clutches, from the new currents and the cams' forces at the start of the step (section 3.5).
3. **Collect** the mass matrix (with load inertias), the force terms, and the speed ports in
   component port order. If the speed ports' vectors G are more than the degrees of freedom allow
   (not linearly independent, or more than dof), drop speed ports **from the start of the port list**
   until they are independent. A dropped port acts with torque 0, and a warning is reported.
4. **Allowed speeds.** Each speed port's target is t_k = v_k + h (speed_k − v_k) / max(follow_k, h), where
   v_k = G_k · w. Particular solution v₀ = w + G_cᵀ (G_c G_cᵀ)⁻¹ (t − G_c w), and Z is an orthonormal
   basis of the null space of G_c (identity if there are no speed ports). Candidate speeds are v = v₀ + Z z.
5. **Solve** backward Euler as the minimum of
   Φ(v) = (v − w)ᵀ M (v − w) / (2h) − Ψ(v),  Ψ(v) = Σ_terms Ψ_t(b_t · v), over z:
   - start at z = 0;
   - repeat (at most 40 times): gradient g = Zᵀ(M (v − w)/h − Q(v)), Hessian H = Zᵀ(M/h − J(v))Z, with J = Σ T′_t b_t b_tᵀ.
     Stop if |g| < 1e-9. Otherwise Newton direction d = −H⁻¹ g, then backtrack: step s = 1, halve
     (at most 30 times) until Φ(v + s Z d) ≤ Φ(v) + 1e-4 · s · (g · d). Take that step, and stop if
     the speeds moved by less than 1e-12 (sum of absolute changes).

   Φ is strictly convex (M is positive definite and −J is positive semidefinite), so this converges from
   any start. That holds when the friction is flat (slipping) and when it is steep (near lock).
6. **Guard.** Clamp each coordinate speed to ±`max_speed` and report a warning if any is clamped.
   This is a guard against runaway, not physics; the conformance scenarios never reach it.
7. **Torques at the new speeds v.** Port torques (torque/load modes) and clutch torques are T_t(b_t · v).
   These are exactly the torques the step used. Speed-port reactions solve
   (G_c G_cᵀ) λ = G_c (M (v − w)/h − Q(v)).
8. **Advance.** q ← v, θ_q ← θ_q + h v, step count += 1, t = step count · h.
9. **Heat.** For each clutch with `thermal`: T ← T + h (P_slip − h_th (T − ambient)) / (m c), with P_slip at the new speeds.
10. **Cams.** Each ball cam's angle, lift, force, torque and energy at the new angles.

**Energy check** (not part of the step; useful in tests): Σ_ports T_p ω_p = Σ_clutches P_slip + dKE/dt + dU/dt,
with KE = ½ qᵀ M q (load inertias included) and U the cams' energy. The reference engine holds this
within 1% at every step without cams. With a stiff cam, backward Euler damps the impact when the
balls reach the pack, so check the energy summed over a run (the reference holds 0.1%).

## 6. Outputs

Engines expose values by these names. The conformance files use them.

| name | meaning |
|---|---|
| `t` | time, s |
| `bodies.<id>.speed`, `bodies.<id>.angle` | absolute, rad/s and rad |
| `ports.<id>.torque`, `.speed`, `.power` | rotational ports: torque applied by the outside, port speed, their product |
| `ports.<id>.voltage` | voltage ports |
| `elements.<id>.current`, `.current_mean`, `.force`, `.voltage`, `.duty`, `.resistance`, `.temperature`, `.power` | solenoids: current at the step's end, mean over the step, pull (from the mean), average voltage, duty (null for a voltage port), resistance now, winding temperature, heat (R · mean i²) |
| `elements.<id>.torque`, `.capacity`, `.slip`, `.power`, `.normal_force`, `.temperature` | clutches |
| `elements.<id>.angle`, `.lift`, `.compression`, `.force`, `.torque`, `.energy` | ball cams: φ (rad), lift x (m), max(0, x − clearance) (m), axial force F (N), torque on a (N·m), U (J), at the step's end |
| `energy.ports`, `energy.heat`, `energy.kinetic`, `energy.spring` | Σ port power, Σ slip power, dKE/dt, dU/dt over the last step |

Values that depend on forces (torques, slip power) are those of the last completed step.
Before the first step, an engine may evaluate them at the current state without advancing time.

## 7. Engine interface

Language-neutral. Names may follow each language's conventions (e.g. `SetPort` in C#).

```
load(component)                    validate (section 3.3) and reset
reset()                            t = 0, speeds and angles 0, currents 0, temperatures ambient, default settings
set_speed(w)                       every coordinate at w (rad/s)
set_port(id, setting)              rotational port; replaces the setting (section 3.4)
set_input(id, value)               electrical port (voltage: V; duty: 0 to 1), or a named input
set_option(name, value)            pwm_switching (false = average voltage), pwm_frequency (Hz, null = the element's)
step()                             one step of exactly h (section 5)
advance(dt)                        whole steps covering dt; the remainder carries to the next call
read(name)                         section 6
body_angle(id), body_speed(id)     shortcuts
warnings                           messages from the last step
```

A frame-driven host (a game loop) calls `advance(frame_dt × playback_rate)` each frame, then reads
angles for the visuals.

## 8. Visual binding

- `frame.axis` is the rotation axis in the frame of the visual model's part nodes (for the DCCD:
  +Z of the CAD frame; the glTF root node turns it to +Y).
- Each body's `parts` lists the nodes it moves. An entry matches a node whose label equals it or
  starts with it (`lsd_clutch_inner` covers `lsd_clutch_inner_2`). If entries of several bodies
  match, the longest entry wins. A node no entry matches does not move. In glTF the label is the
  node name. `viewer/data/model.json` also records each part's body (`parts[].body`).
- **Pose of a node** with rest transform X (its transform with all angles 0):
  - body on the main axis, angle θ: R(axis, θ) · X;
  - orbiting body (carrier angle θ_c, own absolute angle θ, pivot p): R(axis, θ_c) · T(p) · R(axis, θ − θ_c) · T(−p) · X;
  - body with its own `axis` through `origin` (angle θ): T(origin) · R(axis, θ) · T(−origin) · X;
  - fixed body: X.

  R(axis, a) is a rotation about the axis through the origin. T is a translation in the plane
  normal to the axis. Explode-style offsets, if any, are applied after (outside) these.

## 9. Systems: joining components

Components that touch (the DCCD and the transmission, the DCCD and the axles) run as **one**
system in **one** solver, not as separate simulations exchanging values each frame. Locked
clutches and gear meshes make the couplings infinitely stiff, and splitting them across solvers
makes them oscillate or lag.

Format `drivetrain-system/1` (schema `sim/schema/drivetrain-system.schema.json`):

```json
{ "format": "drivetrain-system/1", "id": "drivetrain_2004_2005",
  "integration": {"step": 0.0002, "slip_smoothing": 0.05, "max_speed": 1256.6},
  "coordinates": ["dccd.sun", "dccd.carrier", "dccd.pilot_hub"],
  "components": [{"id": "dccd", "file": "components/dccd_2004_2005.json", "status": "modelled"},
                 {"id": "propshaft", "file": "components/stub_shaft.json", "status": "stub"}],
  "connections": [{"type": "ratio", "a": "propshaft.shaft", "b": "dccd.carrier", "ratio": 1}],
  "ports": [{"id": "rear", "from": "propshaft.out"}, {"id": "coil", "from": "dccd.coil"}] }
```

An engine **merges** a system into one component, then runs it as in sections 3 to 8:

- prefix every body, relation, element and port reference with the component's prefix (bodies,
  `a`, `b`, `carrier`, `races`, `orbits.carrier`, `between`, normal-force `element`, `clutch` and
  `input`). The prefix is `<component id>.` unless the entry gives `prefix`; one component, the
  *root*, may give `"prefix": ""` so its ids stay as they are (the drivetrain's root is the DCCD, so
  `bodies.carrier.speed` reads the same alone and in the system). Two bodies of one id are an error;
- concatenate the bodies, relations and elements; add the connections as relations (an unknown
  body is an error);
- the coordinates are the system's `coordinates`;
- only the listed `ports` are driven from outside, under the system's ids. A component's other
  ports are not driven (torque 0), which is right for the ends that connections join.

Values are read with the prefixed ids, e.g. `bodies.transfer_gears.driven_gear.speed`; the root's
without a prefix (`elements.lsd.torque`). A system port names its source as `<component id>.<port id>`.
`integration` replaces the components' own.

**Stubs.** A stage that is not built yet is `components/stub_shaft.json`: one massless shaft,
joined 1:1 to its neighbours. It adds no inertia and no degree of freedom, so a system of real
components and stubs gives exactly the results of its real components. The 2004-2005 drivetrain
(`sim/systems/drivetrain_2004_2005.json`, from `specs/drivetrain_2004_2005.yaml`) is the DCCD
(root), the gearbox (`components/transmission.json`; section 9.0), the transfer gears (`components/transfer_gears.json`: the drive gear, splined 1:1 to the
carrier, meshing the driven gear 1:1), the propeller shaft (`components/propshaft.json`: one rigid
body on the driven gear's axis, splined 1:1 to it), the rear differential (`components/rear_diff.json`:
the pinion bolted 1:1 to the shaft; section 9.1), the front differential (`components/front_diff.json`:
the drive pinion shaft splined 1:1 to the sun; section 9.2), the four drive shafts (`components/front_axle_left.json`
and so on; section 9.3), and the hubs, wheels and tyres beyond them (`components/front_wheel_left.json` and so
on; section 9.4), so the system's wheel ports are `front_left`, `front_right`, `rear_left` and `rear_right`, each a
wheel's `out`.

The system's `coordinates` are the root's, then each built stage's own less the body its connection
joins (that body's speed follows from the stage before): the gearbox adds `transmission.main`, the front differential adds
`front_diff.followers` and `front_diff.left`, the rear `rear_diff.cross` and `rear_diff.left`.

### 9.0 The gearbox

`components/transmission.json` (from `specs/gearbox_2004_2005.yaml`): the clutch's disc drives its `main` shaft
(section 9.5; the engine drives the clutch's flywheel, the system's `input` port) and its `driven` shaft is splined
to the DCCD's case. Every pair is a `gear_mesh`, always
in mesh. One gear of each pair turns free (`gear_1` ... `gear_6`, `idler_a`); a `friction_clutch` per gear
(`dog_1` ... `dog_6`, `dog_r`) stands for the synchroniser that locks it to its shaft, closed by its named input
(`gear_1` ...; in the system `transmission.gear_1` ...). Select a gear by giving that input a force large enough not
to slip and the others 0; all 0 is neutral. A shift under torque is sudden unless the clutch's pedal is down (section 9.5).

**Direction.** The engine and main shaft turn +Z (clockwise seen from the front of the car). A forward pair is one
external mesh, so the driven shaft, the DCCD and the front drive pinion turn -Z and the wheels turn about -X: the car
rolls forward (toward -Z). Reverse goes through the idler gears, two meshes instead of one, and turns them all the other way.
`dccd_sim.js` reports the outputs positive when the car rolls forward whenever the system has the gearbox.

### 9.1 The rear differential

A T-type differential, hypoid 3.900 (39/10), with a mechanical LSD (2004 service manual DI-2 to DI-14).
Bodies: `pinion` (on the propeller shaft's axis), and on the axle axis (`axis` [1, 0, 0]) the `case`
with the crown gear, pressure rings and friction plates, the `cross` (the pinion shaft and its
pinions) and the side gears `left` and `right` with their friction disks.

- `ratio` pinion : case = −3.9: the crown gear is on the pinion's left, so a pinion turning as the
  engine does drives the wheels forward.
- `rolling` cross between left and right: a bevel differential, ω_left + ω_right = 2 ω_cross.
- `ball_cam` `cam` between cross and case: the pressure rings take the case's torque on their lugs and
  pass it to the pinion shaft's chamfered ends in their V-grooves, which spreads them (P = F cot θ).
- `friction_clutch` `lsd_left`, `lsd_right` between each side gear and the case, clamped by the cam's
  force plus a `preload` (the spring plates and disks).

At steady slip the side gears' torques differ by twice a pack's capacity: with T_s through the
cross, T_low = T_s/2 − C and T_high = T_s/2 + C, C = mu · faces · r_eff · (T_s / lead + preload). The
cam angle, friction, pack stiffness and preload are estimates (`specs/rear_diff_2004_2005.yaml`), so the
bias (about 2.75 on drive) is too. Only faces between a plate (on the case) and a disk (on the side gear)
slip, so `faces` counts those: four a side in the pack's drawn order. The cam is symmetric (2-way): the
format has one ramp angle.

**Off-axis bodies.** A body on a parallel axis that does not orbit (a countershaft, the transfer
driven gear) uses `orbits` with a fixed body as its `carrier`: its pose is then a turn about its
own `pivot` by its own angle.

### 9.2 The front differential

The drive pinion shaft (splined into the sun), hypoid 3.900 (39/10), and an APTRAC differential (2004
service manual 6MT-36 to 6MT-41). Bodies: `pinion` (on the DCCD's axis), and on the front axle (`axis`
[1, 0, 0]) the `case` (crown gear, hubs, cage), the 16 cam `followers` and the face cams `left` and `right`.

- `ratio` pinion : case = +3.9: the pinion points forward, behind the axle (the rear pair's form mirrored
  front to back), so the front wheels turn as the rear ones do.
- `rolling` followers between left and right: each follower sits mid-slope on both cams, so the cams
  turning apart relative to the cage keep it between them; the cage is the cams' mean.
- `ball_cam` `cam` between followers and case: stiff (the followers sit in the cage's slots); it carries
  the case's torque T and gives F = T / lead.
- `friction_clutch` `aptrac_left`, `aptrac_right` between each cam and the case: the followers' friction on
  the cams' slopes. A follower passing torque through a slope at lift angle beta presses it with
  N = T_side / (r sin beta) and slides r psi / cos beta along it as the cams turn apart by psi, so the
  sides' torques differ by 2 mu T / sin(2 beta): with capacity mu r_eff F per side, lead = r_eff sin(2 beta).
  `preload` is the Belleville spring's initial torque. Bias about 1.7 (mu 0.1, an estimate; beta 25 degrees
  from the cams' drawn lift).

### 9.3 The drive shafts

Each shaft (`components/<axle>_axle_<side>.json`, from `drivetrain/drive_shafts.py`) has five turning bodies:
`doj` (the DOJ's race and stem, about the differential's axle), `doj_cage` (its cage and balls), `shaft` (the
shaft with both inner races), `bj_cage` and `bj` (the BJ's race and stub, about the hub's axis), plus `ground`
for the boots. Each body has its own `axis` through its `origin`: the races' along X, the shaft's along its
line (the front shafts lean 6 degrees forward to their hubs), the cages' along the line halving the angle
between the race and the shaft, where constant-velocity joints hold their balls. `ratio` relations of 1 tie
them all to `doj`, the one coordinate, which the system joins 1:1 to the differential's output (`in`); the
wheel's stub joins `bj` (`out`). So a shaft adds inertia but no freedom. The boots are `ground`: they turn
with the shaft, but being round about their bent axis they look the same at every angle, and their mass
is small.

### 9.4 The hubs, wheels and tyres

Each corner (`components/<axle>_wheel_<side>.json`, from `drivetrain/wheels.py`) has two turning bodies: `hub`
(the hub, the bearing's inner rings, the hub bolts and axle nut, the tone wheel, the disc, the wheel, its nuts and
the tyre, about the hub's axis, tilted by the camber) and `balls` (the bearing's balls and cages), plus `ground`
(the axle housing, the bearing's outer ring, the snap ring and seals). `hub` is the coordinate; the system joins it
1:1 to the drive shaft's `bj` (`in`), so a corner adds inertia but no freedom. `balls` follows by a `ratio`: a ball
rolling between a still outer ring and the inner ring carries its cage at (1 - d/D)/2 of the inner ring's speed (d
the ball's diameter, D the balls' pitch diameter). The `out` port is the tyre on the road; it carries
`rolling_radius_m` (descriptive: the road's speed in m/s is the port's speed times it).

### 9.5 The clutch and flywheel

`components/clutch.json` (from `specs/clutch_2004_2005.yaml`, `drivetrain/clutch.py`): two bodies on the main shaft's
axis, `flywheel` (the flywheel and ring gear, the pressure plate, cover and diaphragm, the release bearing's outer
ring: all that turns with the crankshaft) and `disc` (the facings, damper and hub, splined 1:1 to `transmission.main`
in the system), plus `ground` (the release bearing's inner ring and guide). The engine drives `flywheel` (`in`, the
system's `input` port). The `friction_clutch` `facings` joins them: two faces at the facings' mean radius (100 mm),
mu 0.30 (an estimate), clamped by the diaphragm's set load (930 kgf, CL-2) less the pedal's share: its input `pedal`
(in the system `clutch.pedal`) runs from 0 (up, engaged) to 1 (down, free), a `normal_force` of source `input` with
`full` and `release` (section 3.5). At the set load it holds 547 N·m, more than the engine's 407. `dccd_sim.js`
drives the input port on the flywheel when the system has this clutch and sets the pedal from its `pedal` (0 to 1).

**The engine.** A system's input port may carry `engine` (`specs/drivetrain_2004_2005.yaml`, the clutch stage's port):
`idle_rpm`, `rev_limit_rpm`, `rev_resume_rpm`, `friction_nm` [at 0 rpm, per 1,000 rpm], `idle_gain_nm_per_rpm`,
`idle_max_nm`. `mergeSystem` keeps it on the merged port. With it (and the clutch), `dccd_sim.js` in torque mode sets the
port's torque every 2 ms from the flywheel's speed n (rpm): the fuel is cut above `rev_limit_rpm` and restored below
`rev_resume_rpm`, and then the torque is the friction, −(f0 + f1·|n|/1000), smoothed through 0 within 50 rpm; with fuel,
a non-zero setting is delivered as it is; at 0 (the throttle shut, or `lift`, set while a shift is under way) it is
max(−friction, min(`idle_max_nm`, `idle_gain_nm_per_rpm`·(`idle_rpm` − n))): engine braking down to idle, which the idle
control holds. So in neutral the engine idles, or runs to the limiter, instead of running away. The engine's own
inertia is the flywheel's (the crankshaft's and the pistons' are not added). The gearbox's own drag (bearings, seals,
oil) is two `friction_clutch` elements to its case with a constant clamp, `drag_main` and `drag_driven` (1.5 and 1.0
N·m, estimates, `specs/gearbox_2004_2005.yaml` simulation.spin_loss_nm): with the pedal down in neutral the main
shaft's side coasts down in seconds. `dccd_sim.js` leaves any element named `drag_*` out of the locked state (it only
slows, it does not hold).

### 9.6 On the dyno

`dccd_sim.js` has a port mode `dyno` for the front and rear outputs, set with `left` and `right` (N·m): each wheel on
its own roller, which resists its turning by that torque at the wheel, at any speed. It sets each wheel's port (the
pair behind the output, `<output>_left` and `<output>_right`) to `load` with `road_speed` 0, `grip` the torque and
`stiffness` the torque / 0.2 rad/s: the resistance is smoothed through standstill, so a wheel the drive cannot turn stays
still. A single output port (the DCCD alone) takes the sum, brought to the member. Nothing holds the speed: it builds
while the engine out-pulls the rollers (up to the rev limiter, section 9.5) and falls while they out-pull it. The car
itself (its mass, drag) is not modelled.

## 10. Conformance

`conformance/scenarios.json` lists scenarios. Each has:

- `initial.speed` (rad/s), applied with `set_speed`;
- `events` at times t (s), each giving engine options (`set_option`), port settings (`set_port`) and inputs (`set_input`), applied in that order;
- `checkpoints` (s).

All times are whole multiples of the component's step.

**Runner** (as `conformance/runner.js`):

```
set_speed(initial.speed)
for n = 0 .. last checkpoint step:
    apply every event with round(t / h) == n          (ports first, then inputs, in file order)
    if n > 0: step()
    if n is a checkpoint step: record read(name) for each name in the expected file's `values`
```

**Pass** when, for every recorded value, |got − expected| ≤ abs + rel · |expected|.
`rel` and `abs` (per quantity name, or `default`) come from the expected file. The current tolerance
is rel 1e-6, abs 1e-6. An engine following section 5 in double precision lands far inside it: the
reference engine reproduced the original DCCD implementation to 1.2e-7. Single precision (32-bit
float) is not enough. Use doubles.

`component_sha256` in the expected file ties the vectors to the exact component file.
When the component or the engine changes on purpose:

1. run `node sim/tools/make_conformance.js <id>`;
2. review the diff;
3. commit both files.

Every engine is then held to the new values.

Run the reference checks: `node --test sim/test` (engine, DCCD physics, conformance); pytest runs these too.

## 11. Assumptions and limits

- Rigid bodies and gears: no backlash, mesh compliance, or shaft twist. Spline play is not modelled.
- Gear meshes are kinematic: no mesh friction or efficiency loss. Bearings and oil drag are lossless.
- Clutches: constant `mu` (no Stribeck curve or temperature dependence), one lumped temperature per pack.
- Ball cam: a spring in its angle (pack clearance, linear pack stiffness, a stiff stop). No friction
  in the balls or ramps, and no axial inertia: the carrier's axial travel follows the cam angle at once.
  The armature's own travel (its air gap) is not modelled.
- Solenoid: no back-EMF from armature motion, no magnetic hysteresis or eddy currents, and the
  inductance is constant (no dependence on the air gap or on saturation). The drive is open loop:
  a current-regulating ECU would hold the current as the coil warms; this model holds the duty.
- Load mode stands in for a tyre on a road moving at `road_speed`. Vehicle dynamics are outside the component.
- The `max_speed` guard is not physics (section 5, step 6).

Each of these could become a new element type or field. Version the format (`drivetrain-component/2`)
when a change would alter results for an existing document.

## 12. Controllers

A **controller** is a control module: it reads its own inputs (switches, a dial) and sets one of the
system's ports. It is not part of the mechanism and holds no state, so it is not solved with it:
before each step (or whenever an input changes) the engine evaluates the controller and sets the
port to its output. A system lists its controllers:

```json
"controllers": [{"id": "dccd_ecu", "file": "controllers/dccd_ecu_2004_2005.json", "drives": "coil"}]
```

Format `drivetrain-controller/1` (schema `sim/schema/drivetrain-controller.schema.json`). The DCCD
control module (`controllers/dccd_ecu_2004_2005.json`, from `specs/drivetrain_2004_2005.yaml`
`dccd_ecu`) sets the `coil` port's duty:

| field | meaning |
|---|---|
| `drives` | `{port, quantity}`: the system port it sets and what it sets (`duty`, 0 to 1) |
| `inputs` | `mode` (`manual` or `auto`), `dial` (integer, `min` to `max`), `parking_brake` (boolean); each with its `default` |
| `manual.levels` | one row per dial position: `{dial, lock_pct, duty}` |
| `parking_brake` | `free`: applied, it frees the differential |
| `auto.placeholder` | `free`: what auto mode does until its logic is known |

Evaluation, given the inputs (a missing one takes its default; `dial` is rounded to the nearest
integer and held to `min`..`max`; an unknown `mode` is an error):

1. `level` = the row of `manual.levels` whose `dial` equals the input, in manual mode; none in auto.
2. `freed_by` = `parking_brake` if the parking brake is applied, else `auto_placeholder` in auto
   mode, else none. The parking brake wins in both modes.
3. The outputs:

| output | value |
|---|---|
| `duty` | 0 if `freed_by`, else `level.duty` |
| `lock_pct` | 0 if `freed_by`, else `level.lock_pct` (the lock the module commands) |
| `selected_lock_pct` | `level.lock_pct` in manual mode (the dial still reads under the parking brake), else null |
| `auto_light` | true in auto mode |
| `freed_by` | `parking_brake`, `auto_placeholder` or null |
| `placeholder` | true in auto mode |

The DCCD module's lock ratios (0, 15, 35, 65, 85, 100 %) and the parking brake are documented for
2004-2005. The duties are the 2008MY ECU's table for the same lock ratios, an estimate (its 53.9 % at
full lock gives 6.6 V from a 12.3 V battery, inside the 6.0-7.0 V the 2004-2005 manual gives at lock).
Auto mode is not documented: the model frees the differential and lights AUTO, and says so
(`placeholder`). The documented inputs auto mode would use (wheel speeds, lateral G, throttle,
brakes, ABS) are listed under `provenance.inputs_not_used`.

A controller is a small table, so it needs no separate vectors: an engine is correct when it gives
the outputs above for every combination of `mode`, every `dial` position and `parking_brake`
(`test/ecu.test.js` checks the reference implementation the same way).

## 13. Power flow

`sim/flow.js` (`DrivetrainFlow.flows(engine)`) reads a running engine after a step and reports, for every body, the
power going through it, the torque carrying it, and where it comes from and goes to. It changes nothing.

Each relation is held by a constraint torque, on body i `row_i * lambda`. Every body that turns balances these against
the torques from outside (ports), from the elements (clutches, cams) and its inertia (the step's change of speed):
`sum_r row_ri lambda_r = I_i alpha_i - tau_i`, solved for the lambdas by least squares. A constraint does no work in all,
so what one body loses through a relation the others gain: `row_ri lambda_r w_i` is the power entering body i through
relation r. It is shared out between the givers and takers of each relation and netted between each pair (pin forces in
a planetary set trade power back and forth between a pinion and its carrier). A body's power is what enters it, its
torque that power over its speed; a pinion turning with its carrier is shown by its largest tooth load at its speed.
`loss` is the clutches' heat. The 3D page's Simulate tab ("Show power flow") colours each part by its body's power as a
share of the engine's at the input port.

