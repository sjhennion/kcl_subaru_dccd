# Working locally

How to build, test and view the model on your own machine (Windows commands shown; macOS and
Linux are the same with `source .venv/bin/activate` and `python3`). Then read `docs/STATUS.md`.

## Install once

- Git, Python 3.13 (64-bit; 3.12 also works), Node.js 22 LTS.
- Clone and switch to the working branch:

```bat
git clone https://github.com/sjhennion/kcl_subaru_dccd
cd kcl_subaru_dccd
git checkout build123d-port
cd build123d
```

- Python packages, in a virtual environment. bd_warehouse 0.4.0 declares `build123d<0.14` but works
  with 0.14.0, so it goes in without its dependencies:

```bat
py -3.13 -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
pip install --no-deps bd_warehouse==0.4.0 bd_materials
```

- Node packages (only the frame renderer needs Playwright; the simulation needs none):

```bat
npm install
npx playwright install chromium
```

## Everyday commands (from `build123d/`, venv active)

| What | Command | Time (cloud, 4 slow cores) |
|---|---|---|
| All Python tests, in parallel | `python -m pytest -n auto tests` | 7 min on 4 workers (20 min serial) |
| One test file / one test | `python -m pytest -q tests/test_drivetrain.py -k mesh` | |
| Simulation tests (node) | `npm run test:sim` | seconds |
| Rebuild the viewer (CAD -> glTF, sim components, the single-file page) | `python build_viewer.py --jobs 4` | ~6 min before the cache; see below |
| Regenerate conformance vectors (after a DCCD component change, review the diff) | `npm run conformance` | seconds |
| Regenerate the drivetrain system file | `python -m drivetrain.system` | seconds |
| View the viewer | `python -m http.server -d viewer 8000`, then http://localhost:8000 | |
| Single-file page (the light page for phones, deployed with the rest) | `viewer/standalone_3d.html` (written by the build) | |

`-n auto` uses one worker per core. Each worker builds the DCCD model once (about two minutes on the
cloud machine, less on a desktop CPU) before running its share, so the gain is largest on many cores.
The slow pairwise checks (overlaps, explode, valid solids) are split into 8 chunks each so the workers
share them. The tests take their parts from the build cache (below), so after a build no worker
rebuilds the model.

## The build cache (`out/cache/`)

The heavy steps keep their results in `out/cache/` (not committed; delete it at any time):

- the parts, one entry per group (case, planetary, ..., transfer_driven, extension, propshaft, rear_diff, rear_diff_housing, transmission) and model
  variant (the light phone model rebuilds only the pilot plates and shares every other group);
- the model files, one per drivetrain stage and variant.

Each entry's key is a hash of everything it depends on. For a group of parts: the code its module
imports, directly or through other modules of `dccd/` and `drivetrain/` (found by reading the import
statements, less the files that shape no part, listed in `dccd/cache.py`), the spec files that code
reads (those whose names appear in it, so editing the drivetrain spec, part numbers or references
rebuilds no part), and the build123d, bd_warehouse and OCP versions. So editing a stage's own file
(`drivetrain/rear_diff.py`, its spec) rebuilds that stage only, and stages that import it (the rear
differential imports the propeller shaft's layout); editing the DCCD's code or spec rebuilds
everything, since every stage is placed from it. The exports add their own code and
settings. A change to any of them makes a new entry, so a stale result is never used. Entries are written
atomically, so stopping a build (Ctrl+C, closing the window, a reboot) loses only the steps that
were running: run it again and it carries on from there.

`--jobs N` (default 4) runs the missing steps N processes at a time: first the groups, then the
model files (one per stage, full and light). Use a higher count when you are not using the machine.

`tests/conftest.py` loads the parts through the same cache: after a build the suite rebuilds
nothing, and on a cold cache each test worker builds what it needs and saves it for the others.
Old entries are not removed; delete `out/cache/` now and then to reclaim the space.

## Order after a model change

1. Edit the spec (`specs/*.yaml`), then the code that reads it.
2. `python build_viewer.py --jobs 4` (rewrites `sim/components/*.json` and `sim/systems/*.json` too;
   only the groups whose inputs changed are rebuilt).
3. If `sim/components/dccd_2004_2005.json` changed: `npm run conformance`, and review the diff of
   `sim/conformance/dccd_2004_2005.expected.json` (every other engine is held to it).
4. `python -m pytest -n auto tests` (includes the node simulation tests).
5. Commit; the build stamps the commit into `viewer/data/model.json` the next time it runs.

## Windows notes

- Line endings: the repo's `.gitattributes` keeps text files LF even with `core.autocrlf=true`. The
  conformance test hashes `sim/components/dccd_2004_2005.json` byte for byte, so a CRLF copy fails it.
  A clone made before `.gitattributes` existed needs its files checked out again (from the repo root,
  with no local changes): `git ls-files -z | xargs -0 rm -f` then `git checkout -- .` (Git Bash).
  The Python build writes its files UTF-8 with LF endings for the same reason.
- Masses and inertias from the CAD kernel differ from the committed (Linux-built) files in the last
  digits; the component tests compare floats to 1e-6 relative. So `build_viewer.py` on Windows
  rewrites `sim/components/dccd_2004_2005.json` and `transfer_gears.json` with only that noise
  (about 1e-11 relative), which changes the DCCD file's hash and fails the conformance test. When the
  model did not change, restore them: `git checkout -- sim/components`.
- Workers: `-n auto` takes every hardware thread and makes the machine sluggish while it runs. On a
  machine you are using, prefer a fixed count such as `python -m pytest -n 4 tests`. On a 16-thread
  desktop, 4 workers at below-normal priority took about 40 minutes for the full suite.

## Notes

- Generated files are not committed: `viewer/models/`, `viewer/data/`, `viewer/sim/`,
  `viewer/standalone*.html`, `out/` (see `.gitignore`). The specs, code, components, systems and
  conformance vectors are.
- The viewer is published to Cloudflare (a Worker serving static assets; see below), no longer
  as Claude artifacts. The single-file page (`standalone_3d.html`) began for the Claude iOS app; it
  is still built and served as the light page for phones. The 2D sections page was removed on
  2026-12-11 (the 3D page does all it did); `index.html` now only sends the site's root to `3d.html`.
- Godot work (later) needs the GPU and runs locally; see `sim/GODOT.md`.
- Video evidence: the tools are in `video/tools/` (`pip install -r video/requirements.txt` into the
  same environment); the videos, frame dumps and proof crops stay in `video/data/` (not committed).
  See `video/README.md`.

## Deploying the viewer (Cloudflare)

The site is the built `viewer/` folder, served by a Cloudflare Worker with static assets (no Worker
code) and uploaded from your machine with Wrangler (installed by `npm install`). `wrangler.toml`
names the Worker (`flat-field-9d3b`, created in the Cloudflare dashboard) and the folder it uploads
(`out/site/`). The site's address is `https://flat-field-9d3b.<your-subdomain>.workers.dev`
(`wrangler deploy` prints it), or a custom domain added in the dashboard.

Once per machine: `npx wrangler login` (opens a browser to authorise Wrangler on the Cloudflare
account). For a script or CI instead, set `CLOUDFLARE_API_TOKEN` (a token with
*Account / Workers Scripts / Edit*) and `CLOUDFLARE_ACCOUNT_ID`.

Each release:

| What | Command |
|---|---|
| Build the viewer (CAD -> glTF, data, single-file pages) | `python build_viewer.py --jobs 4` |
| Optional: the no-WebGL frames for the 3D page | `npm run frames` |
| Stage `out/site/` only (checks the build is there and every file is under 25 MiB) | `npm run site` |
| Try the staged site locally as Cloudflare serves it | `npm run serve` |
| Upload a preview version (prints its own preview URL; the live site does not change) | `npm run deploy:preview` |
| Deploy to the live site | `npm run deploy` |

The Worker's settings come from `wrangler.toml` on every deploy; settings changed only in the
dashboard are replaced (Wrangler warns when they differ).
