# 2004-2005 WRX STi drivetrain in build123d

A spec-driven, evidence-tracked model of the 2004-2005 USDM Subaru WRX STi drivetrain in
[build123d](https://github.com/gumyr/build123d), starting with the DCCD (driver's control centre
differential) and working outward one stage at a time, CAD and simulation together. It began as a
port of the original KCL model; that port has been removed, and the model is now built from the
2004-2005 service documents, teardown photos and videos.

## Layout

| Path | What it is |
|---|---|
| `specs/*.yaml` | The source of truth: every value carries a status and a source. |
| `dccd/dccd_0405/` | The DCCD: layout, parts, carrier, details, sections, simulation data. |
| `dccd/gears.py`, `dccd/gltf.py` | Involute gears and splines; glTF node metadata. |
| `drivetrain/` | The stages around the DCCD: the drivetrain system, transfer gears, extension case. |
| `sim/` | The simulation engine, components, systems and conformance vectors. |
| `viewer/` | The web viewer (2D sections page, 3D page, simulation panel). |
| `tests/` | Checks: valid solids, meshing gears, no overlaps, specs against the CAD, the simulation. |
| `build_viewer.py` | Builds the viewer's models and data and the simulation files. |
| `build_0405.py` | STEP and GLB files of the DCCD (assembled, exploded, cutaway) in `out/`. |

## Run

Setup, commands and timings: `docs/LOCAL_SETUP.md`. Where the work stands and what is open:
`docs/STATUS.md`.

```sh
pip install -r requirements.txt && pip install --no-deps bd_warehouse==0.4.0 bd_materials
python -m pytest -n 4 tests      # whole suite in parallel (the 2004-2005 model's checks dominate)
python build_viewer.py --jobs 4  # the model, viewer and simulation files (cached: out/cache/)
npm run deploy                   # publish the viewer (Cloudflare)
```

The GLB files are in metres with Y up, so they drop into Godot unscaled. Each node carries glTF
`extras` (part and group ids), which Godot 4 imports as node metadata.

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
views) and downloads about 0.3 MB instead of the 3D model.
`viewer/3d.html` is a three.js page to inspect the current model: orbit,
explode, a movable section plane, click a part for its size, mass and evidence,
and colour parts by how well each is known. The model is split by drivetrain stage (DCCD,
transfer gears, extension case; `STAGES` in `build_viewer.py`): one file per stage, which the
parts panel can switch on and off, and a stage not marked `load` is fetched only when switched
on. `python build_viewer.py` writes the files it loads (`viewer/models/<model>/<stage>.gltf.json`,
`viewer/data/model.json`); then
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
