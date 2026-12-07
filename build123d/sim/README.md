# DCCD mechanism simulation

`dccd_sim.js` simulates the 2004-2005 STi DCCD as one drivetrain component. It runs in the
viewer (as a plain script, `window.DCCDSim`) and headless in node (`require`), so the same code
can be driven by hand now and by a transmission model later.

```
node --test sim/test            # physics tests (also run by pytest: test_simulation_physics)
```

## The component

```js
const { DCCD } = require("./sim/dccd_sim.js");
const dccd = new DCCD(require("./sim/params.json")).setSpeed(100);   // rad/s, all shafts
dccd.ports.input = { mode: "torque", torque: 300 };                  // N*m into the case
dccd.ports.front = { mode: "load", roadSpeed: 100, grip: 1500, stiffness: 400 };
dccd.ports.rear  = { mode: "load", roadSpeed: 100, grip: 1500, stiffness: 400 };
dccd.coil.voltage = 6;                                               // average volts
const out = dccd.step(0.01);                                         // advance 10 ms
```

| port | member | in the car |
|---|---|---|
| `input` | differential case (ring gear) | driven by the transmission's output |
| `front` | sun gear | front drive pinion shaft, to the front axle |
| `rear` | planetary carrier | transfer drive gear, to the rear axle |
| `coil.voltage` | electromagnet | the DCCD ECU's PWM, as an average |

Each mechanical port has a `mode`:

- `torque`: the outside applies `torque` (N·m) to the shaft.
- `speed`: the outside holds the shaft at `speed` (rad/s), approached with time constant
  `follow` (s). The torque it takes is reported. At most two ports can be speed-driven,
  because the planetary has two degrees of freedom; a third is ignored, with a warning.
- `load`: a tyre-like load, `T = -grip * tanh(stiffness * (w - roadSpeed) / grip)`, plus an
  optional `loadInertia` (kg·m²). A low `grip` stands for a wheel on ice.

Sign convention: positive = the case's forward rotation. Port torques are what the outside
applies to the DCCD. `out.torque.front` and `out.torque.rear` are reported as the torque the
DCCD **delivers**, with that sign flipped.

To join a transmission model later, set the input port to the transmission's output torque,
or speed, each step, and feed the shaft speed in `out.speed.input` back to it. Use the same
pattern for the axles at the outputs.

## Mechanics

- **Kinematics.** Double-pinion planetary with the ring (case) as input:
  `w_ring = k w_sun + (1 - k) w_carrier`, with `k = Zs / Zr = 23/65`. Relative to the carrier, an
  inner pinion turns at `-(Zs/Zp)(w_sun - w_carrier)` and an outer pinion at the opposite rate.
  The outer pinion meshes the ring: `(w_ring - w_carrier) = (Zp/Zr) * outer`.
- **Open split.** With no clutch torque, the sun gets `k` of the input torque and the carrier
  `1 - k`, so front : rear = 35.4 : 64.6. That matches the documented 35:65.
- **Dynamics.** Generalised speeds `q = [w_sun, w_carrier]`. Every body `b` has a velocity
  vector `a_b` (`w_b = a_b·q`), so the mass matrix is `M = Σ I_b a_b a_bᵀ`. The inertias come
  from the CAD solids, and each pinion contributes its own spin plus its orbit mass on the carrier.
- **Electromagnet.** `L di/dt = V - R i`. Magnet pull `F = F_sat x² / (1 + x²)`, `x = i / i_knee`.
- **Pilot clutch** (case ↔ pilot hub, which turns with the carrier). Its capacity is
  `μ_p n_p r_p F`, acting on the slip `w_ring - w_carrier = k (w_sun - w_carrier)`.
- **Ball cam** (3 balls in V ramps between the pilot hub and the carrier). It turns pilot torque into axial force:
  `F_ax = T_p / (r_cam tan α)`. The cam is treated as wound up, so the LSD capacity is
  `μ_L n_L r_L F_ax(T_p capacity)`. The V ramps work in both directions.
- **LSD clutch** (sun ↔ carrier, 12 plates, 11 faces). It acts on the slip `w_sun - w_carrier`.
- **Friction** is Coulomb, `T = -cap tanh(slip / ε)` with a small `ε`. A locked clutch is one that
  carries less than its capacity, creeping by less than `ε`.
- **Integration.** Implicit (backward Euler) steps of at most 0.2 ms. Every force is a constant
  or dissipative, so each step is the minimum of a convex function. It is solved by Newton with a
  line search, over the speeds the speed ports allow, so locking and full slip are both stable.
  The power balance (input = outputs + clutch heat + kinetic energy change) holds within 1%.
- **Heat.** Each pack has a lumped temperature: slip power in, `h (T - T_oil)` out.

## Where the numbers come from

`params.json` is written by `build_viewer.py` (`dccd/dccd_0405/sim_data.py`) from the spec and the
built parts. pytest checks that it matches the model.

| | source |
|---|---|
| tooth counts, clutch radii, plate counts, ball cam radius and angle, inertias | the CAD model (spec + solids) |
| coil resistance 1-2 Ω, 4 A maximum, PWM 300-2000 Hz | documented (TRB p81, p94) |
| friction coefficients, magnet force curve, coil inductance, heat transfer | **estimates** (spec `simulation:`) |

The estimates set the absolute torque levels. With the current values, the LSD can hold
about 720 N·m at 4 A. The shape of the behaviour (open 35:65, progressive locking with
current, slip heat) follows from the mechanism. One measured locking torque, or a dyno plot of
torque transfer against duty, would calibrate it.
