# build123d port

A port of the KCL DCCD parts to [build123d](https://github.com/gumyr/build123d),
to compare the two on the same parts. The KCL files in the repo root are unchanged.

![Housing](images/housing.png)

## Layout

| Path | What it is |
|---|---|
| `specs/dccd.yaml` | Every dimension, with a `source` for each. Shared interfaces (splines) are defined once. |
| `dccd/features.py` | Reusable features: lug/spline profile, oil slots, grooves (the KCL helper files). |
| `dccd/parts/` | One function per part. They read the spec; no dimensions in code. |
| `dccd/assembly.py` | Places the clutch pack in the housing with a `LinearJoint`, optional exploded view. |
| `tests/` | Checks: valid solids, spline maths, plates fit through the bore, no interference. |
| `build.py` | Writes `out/`: STEP + GLB per part, assembled/exploded GLB + STEP, `catalog.json`. |

## Run

Setup, commands and timings: `docs/LOCAL_SETUP.md`. Where the work stands and what is open:
`docs/STATUS.md`.

```sh
pip install -r requirements.txt && pip install --no-deps bd_warehouse==0.4.0 bd_materials
python -m pytest -n auto tests   # whole suite in parallel (the 2004-2005 model's checks dominate)
python build.py                  # the original KCL port's parts (~12 s)
python build_viewer.py           # the 2004-2005 model, viewer, simulation files (~6 min)
```

The GLB files are in metres with Y up, so they drop into Godot without the x10 scale
the KCL exports needed. Each node carries glTF `extras` (part id, material, mass,
interfaces, source), which Godot 4 imports as node metadata.

## Port status

| KCL file | Ported | Notes |
|---|---|---|
| `constants.kcl` | yes | Now `specs/dccd.yaml`; housing radii are derived from the spline interface. |
| `drive_lug_ring.kcl` | yes | `features.lug_profile`, same straight-chord construction. |
| `clutch_plate_front_base.kcl` | yes | Oil grooves as `SlotCurve` kidney slots. |
| `clutch_plate_front_outer_spline.kcl` | yes | Lug height changed, see below. |
| `clutch_plate_front_inner_spline.kcl` | yes | |
| `ring.kcl`, `housing*.kcl` | yes | All five subtractions, including `outer_groove_cutout`, build in ~0.5 s. |
| `main.kcl` | yes | Replaced by `assembly.py` (joint-based, not hand-placed). |
| `planetary_gear_assembly.kcl` | no | Work in progress in the KCL; next candidate. |
| `straight_gear.kcl` | no | Zoo sample (pressure angle 1 deg); gears want a proper involute module. |

## Differences from the KCL, on purpose

- **Outer plate lug height.** The KCL plate used `lug_height = 5mm` while the housing
  groove was `clutch_plate_outer_drive_lug_height = 2mm`, so the plate lugs would cut
  3 mm into the housing wall (about 587 mm^3 of overlap per plate when re-created here).
  Both parts now read `interfaces.housing_drive_spline`; the plate lug is the groove
  depth minus a 0.1 mm radial clearance. `test_no_plate_intersects_the_housing` fails
  if they drift apart again.
- **Oil port angles** are kept as `[22.5, 112.5, 205.5, 295.5]`, but flagged in the spec:
  the last two break the 90-degree spacing and may have been meant as 202.5/292.5.
- **Oil slot start direction** assumes KCL's first `tangentialArc` runs counter-clockwise
  from `[0, -outer_r]`. Worth checking against Design Studio.
- **Clutch pack pitch** (2 mm) is an estimate; `main.kcl` only had a 60 mm display spacing.

All dimensions are still the estimates from the KCL. Replacing them with measured or
FSM values is a matter of editing `specs/dccd.yaml` and updating each `source`.

## 2004-2005 DCCD layout model

![Layout model next to the factory section](images/dccd_0405_vs_factory.png)

`specs/dccd_2004_2005.yaml` + `dccd/dccd_0405/` model the whole 2004-05 unit
(electromagnetic-only DCCD) at layout fidelity: every part is in the right place
and proportion, sized from the cross-section in the 2008 technician reference
booklet (p85, fig 224). Run `python build_0405.py` for STEP/GLB files (assembled,
exploded, cutaway) in `out/dccd_2004_2005/`.

- **One scale input: the gear module.** Dimensions are stored in drawing pixels;
  the module (1.5 mm, or the other candidate 2.0 mm) sets mm per pixel. One real
  measurement picks between them and rescales everything.
- **Double-pinion planetary**, derived rather than assumed: the carrier photo
  (TRB p82) shows the six pins in three pairs, and only a double-pinion set can
  split ring-gear input between the sun and the carrier. The documented 35:65
  split then fixes the sun size; the pinion pairs are placed so they mesh.
- **Tooth counts:** sun 23 (counted in a teardown photo), ring 65 (derived;
  photo agrees within its accuracy), pinions 16 (drawing, snapped). Gears are
  still pitch-diameter cylinders.
- **LSD clutch: 12 plates**, alternating case / sun gear (blingstrom teardown);
  the case has an 8-slot rim closed by a top cap, washer and snap ring.
  Pilot clutch plate counts are still estimates.
- `tests/test_dccd_0405.py` checks the documented counts and split, that each
  pinion pair meshes, and that none of the 35 parts overlap.

Open items, in order of value: one real dimension (anything: case OD, plate OD,
or the gear module), a clean ring-gear count, pilot plate count, plate thickness.

## Web viewer

`viewer/index.html` opens on a 2D page with no WebGL: sections of the CAD parts (an end view
through the planetary with the real gear teeth, and a cross-section through the axis) drawn
on a canvas from `viewer/data/sections.json`, with the parts list and the simulation; the
end view turns with the simulation. It works where WebGL does not (e.g. inside some app web
views) and downloads about 0.3 MB instead of the 16 MB model.
`viewer/3d.html` is a three.js page to inspect the current model: orbit,
explode, a movable section plane, click a part for its size, mass and evidence,
and colour parts by how well each is known. `python build_viewer.py` writes the
files it loads (`viewer/models/*.glb`, `viewer/data/model.json`); then
`node viewer/tools/render_frames.js` (Playwright + Chromium) renders the
turntable frames the page falls back to where WebGL is unavailable, such as
the Claude iOS app. Serve the
folder with any static server, e.g. `python -m http.server -d viewer`. The hosted copy is on
Cloudflare (a Worker serving static assets): `npm run deploy` after a build (see `docs/LOCAL_SETUP.md`).
three.js r147 (MIT, classic script builds, which load in the iOS app) is vendored in `viewer/lib/`.

## Mechanism simulation

`sim/` simulates the DCCD as a mechanism: set the case, front and rear shafts (by torque,
speed or a tyre-like road load) and the coil voltage, and it computes speeds, the torque split,
clutch slip, locking and heat. The mechanism is data (`sim/components/dccd_2004_2005.json`,
generated from the spec and the CAD parts), defined by an engine-neutral specification
(`sim/SPEC.md`). The JavaScript engine is the reference implementation, and conformance vectors
pin its results so that a Godot engine (`sim/GODOT.md`) can be checked against it. The viewer's
Simulation panel runs the same engine. See `sim/README.md`.
