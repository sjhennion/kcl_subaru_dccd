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

In the browser, load `engine.js` (`window.DrivetrainSim`) and, for the DCCD naming layer,
`dccd_sim.js` (`window.DCCDSim`).
