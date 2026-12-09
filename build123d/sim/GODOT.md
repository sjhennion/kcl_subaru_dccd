# Porting the simulation to Godot

What moves to Godot is **the engine** (`SPEC.md`, sections 3-7). The component files,
scenarios and expected values move unchanged: they are the specification's data. The port is
done when the Godot engine passes `conformance/*.expected.json`, the same vectors the
JavaScript engine passes.

## Recommended shape

| piece | where | notes |
|---|---|---|
| Engine | C# class library, no Godot types | `Component` (data classes for the JSON), `Engine` (sections 3.3, 4, 5), small dense linear algebra |
| Tests | xUnit (or NUnit) project | port `conformance/runner.js` (about 40 lines); one test per scenario; run with `dotnet test`, without Godot |
| Godot node | `DrivetrainComponent : Node3D` | loads a component and a model, advances in `_PhysicsProcess`, poses part nodes, exposes ports |
| Data | `res://drivetrain/components/*.json`, `res://drivetrain/conformance/*` | copied from this repository (see "Keeping the data in step") |

**Why C# and not GDScript.**

- **Speed.** The reference engine takes about 17 µs per step in JavaScript (JIT). Real time is
  5,000 steps per simulated second (h = 0.2 ms), about 85 ms of CPU per second. C# runs at a
  similar speed. GDScript is interpreted, many times slower on tight numeric loops like these,
  and would likely fall below real time.
- **Precision.** GDScript's `float` is a 64-bit double, so it would be precise enough. Speed is the problem.

C++ through GDExtension is the other good option. Keep the engine free of Godot types either way,
so it can be tested on its own and reused by tools.

**Precision.** Use `double` for all engine state and arithmetic. The conformance tolerance (1e-6
relative) assumes double precision. Only the final node poses need Godot's (single-precision)
`Transform3D`.

**Allocation.** The step runs 5,000 times per simulated second. Preallocate its arrays (dof is
3 for the DCCD: sun, carrier and pilot hub, and perhaps 10-20 for a whole transmission) instead of allocating per step.

## Engine checklist (map each item to SPEC.md)

1. Parse and validate the component (schema rules plus section 3.3). Build N, M₀, the port vectors G,
   and the clutch and cam vectors b. Relations: `gear_mesh`, `ratio`, `rolling`. Report the two rejection errors with the same meaning.
2. State: q, θ_q, step count, solenoid currents, clutch temperatures, port settings, named inputs.
   Ball cams have no state of their own: their angle is b · θ_q.
3. `Step()`: exactly section 5, steps 1-10, in order. The cam's potential term uses the angle at the
   start of the step plus h v (section 4), and a clutch's own `slip_smoothing` replaces the global ε. Keep the constants: Newton gradient
   tolerance 1e-9, at most 40 iterations, Armijo 1e-4, at most 30 halvings, 1e-12 movement
   stop, port drop order.
4. `Advance(dt)`: whole steps; the remainder carries over (an accumulator with `floor(acc / h + 1e-9)`).
   `SetOption("pwm_switching", …)` / `SetOption("pwm_frequency", …)`: the solenoid step of section 5.1
   resolves every PWM edge inside a step analytically, so switching at 2000 Hz needs no smaller step.
5. `MergeSystem(system, components)`: section 9. Ids are prefixed, so `Read` takes ids with dots
   (`bodies.dccd.sun.speed`): the kind is the first part, the quantity the last.
6. `Read(name)`: the names in section 6. The conformance runner uses only these.
7. Run the conformance tests, and the system test (the stubbed drivetrain must give the DCCD's vectors). When one fails, compare checkpoint by checkpoint against the JS engine
   (`node sim/tools/make_conformance.js` shows the reference values; `runner.js` can print any value
   at any step).
8. `EvaluateController(controller, inputs)`: section 12, a table lookup with two overrides (the
   parking brake, the auto placeholder). Call it whenever an input changes and set the port it
   `drives` to its `duty`; check every mode, dial position and parking brake state as `test/ecu.test.js` does.

## The Godot node

```csharp
public partial class DrivetrainComponent : Node3D
{
    [Export] public string ComponentPath = "res://drivetrain/components/dccd_2004_2005.json";
    [Export] public NodePath ModelRoot;          // the instanced glTF scene
    [Export] public double PlaybackRate = 1.0;   // < 1 for slow motion
    public Engine Sim { get; private set; }

    readonly List<(Node3D node, Transform3D rest, Body body)> _bound = new();

    public override void _Ready()
    {
        Sim = Engine.Load(FileAccess.GetFileAsString(ComponentPath));
        // Bind every node of the model to a body (SPEC.md section 8: longest matching entry wins).
        foreach (var node in Walk(GetNode(ModelRoot)).OfType<Node3D>())
            if (Sim.BodyForPart(node.Name) is Body b) _bound.Add((node, node.Transform, b));
    }

    public override void _PhysicsProcess(double delta)
    {
        Sim.Advance(delta * PlaybackRate);
        var axis = new Vector3(0, 0, 1);         // component frame.axis, in the part nodes' parent frame
        foreach (var (node, rest, b) in _bound)
        {
            if (b.Fixed) continue;
            if (b.Axis is { } ax)                // its own axis through b.Origin (a hypoid's other shaft)
            {
                var o3 = new Vector3((float)b.Origin[0], (float)b.Origin[1], (float)b.Origin[2]);
                var turn = new Transform3D(new Basis(new Vector3((float)ax[0], (float)ax[1], (float)ax[2]).Normalized(), (float)Sim.BodyAngle(b.Id)), Vector3.Zero);
                node.Transform = Transform3D.Identity.Translated(o3) * turn * Transform3D.Identity.Translated(-o3) * rest;
            }
            else if (b.Orbits is { } o)
            {
                double thc = Sim.BodyAngle(o.Carrier), th = Sim.BodyAngle(b.Id);
                var p = new Vector3((float)o.Pivot[0], (float)o.Pivot[1], 0);
                var spin = new Transform3D(new Basis(axis, (float)(th - thc)), Vector3.Zero);
                var orbit = new Transform3D(new Basis(axis, (float)thc), Vector3.Zero);
                node.Transform = orbit * Transform3D.Identity.Translated(p) * spin * Transform3D.Identity.Translated(-p) * rest;
            }
            else node.Transform = new Transform3D(new Basis(axis, (float)Sim.BodyAngle(b.Id)), Vector3.Zero) * rest;
        }
    }
}
```

`Engine`, `Body` and `BodyForPart` are the port's own types: a sketch, not Godot API. Ports are
driven from game code: `Sim.SetPort("front", new PortSetting { Mode = "load", RoadSpeed = ..., Grip = ... })`,
`Sim.SetInput("coil", volts)`. Read results with `Sim.Read("elements.lsd.torque")` or typed accessors.

**Frames and axes.** The model is exported from build123d to glTF.

- The **root node** turns the CAD frame (Z up) to glTF's Y up. Godot's glTF importer keeps that
  node and its rotation.
- The **part nodes** sit under group nodes with no transform of their own, so in their parent's frame
  the case axis is +Z, and `frame.axis` is `[0, 0, 1]`. Rotating a part node about its parent's +Z
  therefore turns it about the case axis.
- Godot's `Basis(axis, angle)` is right-handed, matching the specification's sign convention.
- **Node names** are the part labels (`pinion_inner_1`, `lsd_clutch_outer_3`, ...). Binding is by name.

**Time.** With Godot's default 60 physics ticks per second, each tick is 83⅓ engine steps. `Advance`
carries the remainder, so no time is lost or gained. A slow-motion `PlaybackRate` simply advances
less simulated time per tick. Rendering interpolation is unnecessary: angles are exact at each tick.

## Joining the transmission

Describe the transmission as a component in the same schema: its shafts and gears are bodies,
gear pairs are `gear_mesh` relations, and synchronisers and clutches are `friction_clutch`
elements with `input` normal forces. Then join it to the DCCD with a `drivetrain-system/1` file
(SPEC.md section 9). The Godot engine merges the system into one component and solves it in one
step. That solver is unchanged; only the loading code grows.

## Keeping the data in step

This repository is the source of truth: the CAD spec produces the component file, and the
reference engine produces the expected values. Copy these into the Godot project, unchanged:

- `sim/components/*.json`, `sim/systems/*.json` and `sim/controllers/*.json`
- `sim/conformance/scenarios.json` and `sim/conformance/*.expected.json`
- `sim/schema/drivetrain-component.schema.json` (to validate on load, if wanted)
- the model (`viewer/models/<model>/<stage>.glb`, one file per drivetrain stage, built by `build_viewer.py`)

`component_sha256` in each expected file lets the Godot tests confirm that the copied component
is the one the vectors were made from. A Git submodule, or a small copy script run from CI,
keeps the two repositories in step.

## When results differ

- **Off by a constant factor**: check units (rpm vs rad/s) and the port torque sign (SPEC.md section 2).
- **Matches at first, then drifts**: check that the step size is exactly `integration.step`, and that
  events apply before the step at their step number (runner order).
- **Near-lock values wrong** (slip, clutch torque): check the line search and the Newton stopping
  constants. A missing line search converges to the wrong point, or not at all, when the friction is steep.
- **Speed ports**: check the target formula, and the port drop order when more speeds than degrees of freedom are set.
