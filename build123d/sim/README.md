# Drivetrain simulation

The DCCD (and later the transmission) as a mechanism simulation that any engine can run.

| | |
|---|---|
| [`SPEC.md`](SPEC.md) | the engine-neutral specification: data model, equations, the step, outputs, conformance |
| [`GODOT.md`](GODOT.md) | how to port the engine to Godot |
| `schema/drivetrain-component.schema.json` | JSON Schema for a component document |
| `components/dccd_2004_2005.json` | the DCCD as data (generated; do not edit by hand) |
| `conformance/` | scenarios, expected values, and the reference runner |
| `engine.js` | reference engine (browser and node) |
| `dccd_sim.js` | DCCD naming layer the viewer uses |
| `controllers/dccd_ecu_2004_2005.json`, `dccd_ecu.js` | the DCCD control module as data (generated: `python -m drivetrain.system`) and its reference implementation (SPEC.md section 12) |
| `test/` | engine tests, DCCD physics tests, conformance tests |

```
node --test sim/test                          # all simulation tests (pytest runs them too)
node sim/tools/make_conformance.js            # regenerate expected values; review the diff
```

## Where the component comes from

`build_viewer.py` writes `components/dccd_2004_2005.json` with `dccd/dccd_0405/sim_data.py`:

| | source |
|---|---|
| bodies, parts per body, ports | spec `simulation:` block |
| gear meshes (tooth counts), clutch radii, plate counts, ball cam radius and angle, inertias | the CAD parts |
| coil 1-2 Ω, 4 A maximum, PWM 300-2000 Hz | documented (TRB p81, p94) |
| friction coefficients, magnet force curve, coil inductance, heat transfer | **estimates** (spec `simulation:`) |

pytest checks that the committed component matches the model and the schema. The conformance
test checks that the expected values were made from this exact component file (`component_sha256`).
After a change to the model, rebuild, regenerate the vectors, and review them before committing.

The estimates set the absolute torque levels: with the current values, the LSD holds about
720 N·m at 4 A. The behaviour's shape (open 35:65, progressive locking with current, binding in
a turn, slip heat) follows from the mechanism. One measured locking torque, or a dyno plot of
torque transfer against duty, would calibrate it.

## Using the engine

```js
const { Engine } = require("./sim/engine.js");
const sim = new Engine(require("./sim/components/dccd_2004_2005.json")).setSpeed(100);  // rad/s
sim.setPort("input", { mode: "torque", torque: 300 });                                  // N*m applied
sim.setPort("front", { mode: "load", road_speed: 100, grip: 1500, stiffness: 400 });
sim.setPort("rear",  { mode: "load", road_speed: 100, grip: 1500, stiffness: 400 });
sim.setInput("coil", 6);                                                                 // volts
sim.advance(0.5);                                                                        // seconds
sim.read("ports.rear.torque");      // N*m the outside applies (negative: the DCCD drives it)
sim.read("elements.lsd.torque");    // clutch torque on the sun
```

## Seeing how power moves

The viewer's Simulate tab has a power-flow chart (`viewer/flow_chart.js`) with live speeds and torques.
- **Splines:** transmission → case (43 teeth), sun → front drive shaft (24), carrier → transfer gear (32).
- **Gear meshes:** ring and outer pinions (65 : 19), outer and inner pinions (19 : 19), inner pinions and sun (19 : 23).
- **Pinion pins:** carry the pinions' torque into the carrier.
- **Clutches:** the LSD clutch, and the control chain that clamps it (coil, armature, pilot clutch, ball cam).

**When do the pinions turn on their pins?** Only when the two outputs turn at different speeds. When
the front and rear turn together, the whole planetary turns as one block with the case. "Watch from
the carrier" holds the carrier still on screen, so the gears are seen rolling against each other. The
"Bench: carrier held, sun driven" scenario reproduces the classic textbook case: the planets spin in
place and turn the case at Zs/Zr of the sun's speed (300 rpm → 106 rpm).

**How the clamping force builds.** The pilot clutch drags the pilot hub towards the case's speed. The
hub is its own body, tied to the carrier only by the ball cam: as it winds ahead of (or behind) the
carrier, the 3 balls climb their 12° V-ramps (about 0.07 mm of lift per degree) and push the carrier forward into
the LSD pack. The pack first closes its play (0.3 mm, estimate), then compresses (40 kN/mm, estimate).
That compression is the LSD's clamping force, so the force lags the coil by the hub's travel (about
10 ms from rest), holds while the pilot keeps the cam wound, and drops when the slip reverses and the
cam passes its centre. In steady slip it equals pilot torque / (r tan 12°). Once the LSD locks, the
slip that winds the cam stops, so the cam stays a little short of its fully wound force. The viewer
turns the hub and balls at their true angles; "Magnify axial motion ×10" draws the carrier's and the
plates' axial travel ten times larger (the armature's travel is drawn, not simulated).

In the browser, load `engine.js` (`window.DrivetrainSim`) and, for the DCCD naming layer,
`dccd_sim.js` (`window.DCCDSim`).

## The drivetrain around the DCCD

`specs/drivetrain_2004_2005.yaml` lists every stage from the transmission out to the tyres. Each is
built like the DCCD, CAD and physics together from evidence; until then it is a stub
(`components/stub_shaft.json`, massless, 1:1). `python -m drivetrain.system` (also run by
`build_viewer.py`) writes `systems/drivetrain_2004_2005.json`; `mergeSystem` in `engine.js` joins it
into one component; the DCCD is its root, so its ids keep no prefix.

Built so far: the **transfer driven gear** (`specs/transfer_gears_2004_2005.yaml`,
`drivetrain/transfer.py`, `components/transfer_gears.json`, both gears). 1:1 and helical (2004 service
manual), so the rear path past it turns the other way. The viewer runs the whole system; the DCCD
layer (`dccd_sim.js`) gives port settings and readings in the DCCD members' sense (the rear port in
the carrier's), so its controls mean the same with or without the stages around it. A test holds
the system's steady results to the DCCD's alone (`test/system.test.js`).

The **extension case** (`specs/extension_case_2004_2005.yaml`, `drivetrain/extension_case.py`) and the
parts in it on the power path (the drive gear's flanged ball bearing with its bolts and snap ring, the
extension guides, oil plate, propeller shaft seal, dust cover, flange bolts) are static: CAD only, no
simulation body. Their friction and the bearings' drag are not modelled (SPEC.md section 11).

The **propeller shaft** (`specs/propshaft_2004_2005.yaml`, `drivetrain/propshaft.py`,
`components/propshaft.json`) is one rigid body on the driven gear's axis (its joints kept at 0
degrees). The **rear differential** (`specs/rear_diff_2004_2005.yaml`, `drivetrain/rear_diff.py`,
`components/rear_diff.json`, the internals so far) turns it down 3.9:1 onto the axle and splits it
between the side gears, with its mechanical LSD (SPEC.md section 9.1); the system's rear ends in a
port per wheel (`rear_left`, `rear_right`). The DCCD layer shares its rear setting between them and sums
their torques, and its port factors are taken with every clutch and cam held (each differential
locked), so the rear factor is 1/3.9 and the rear controls still read in the carrier's sense.
