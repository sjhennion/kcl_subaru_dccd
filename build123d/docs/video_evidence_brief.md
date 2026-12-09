# Brief: extract DCCD evidence from YouTube teardown videos

You are a Claude Code session on the user's PC. Your job is to download teardown
videos of the **2004-2005 Subaru WRX STi DCCD** (the electromagnetic-only centre
differential), find the frames that show the parts clearly, and turn them into
**measured facts with their evidence**, for a CAD model built in another session.

You produce evidence, not CAD. Do not change files under `build123d/dccd/` or
`build123d/specs/`.

## 1. Context: read these first

Clone the repo and check out the working branch:

```sh
git clone https://github.com/sjhennion/kcl_subaru_dccd
cd kcl_subaru_dccd && git checkout build123d-port
```

- `build123d/specs/dccd_2004_2005.yaml`: every dimension in the current model,
  with its status (documented / photo / drawing / estimate). Values marked
  `estimate` are what you are here to replace.
- `build123d/specs/references.yaml`: facts already found, with sources. Use the same style.

What is already known (don't spend time re-proving it unless a video contradicts it):

- Double-pinion planetary: 1 sun, 3 pairs of pinions (6), ring gear inside the case.
  Sun 23 teeth (counted). Ring 65 and pinion 16 are derived, not counted.
- 12 LSD plates: 6 outer with 8 tabs, 6 inner with a bow-tie bore on the sun gear's teeth.
- Ball cam with 3 balls, pilot clutch, armature, electromagnet coil at the rear.
- Top cap with 8 tabs, held by a snap ring; it carries a helical gear (probably the oil pump drive gear).
- The carrier front plate has 3 countersunk cross-recess screws and 6 pin ends.

## 2. Which unit is in the video

Only the 2004-2005 ("early style") unit is wanted. Tell it apart from the
2006+ hybrid unit like this:

| 2004-2005 (wanted) | 2006+ (not wanted) |
|---|---|
| 3 steel balls in the ball cam | 6 balls |
| No torque cam on the sun gear | Torque cam (V-shaped cam faces) between sun and planetary shaft |
| Clutches: LSD (12 plates) + pilot | Main + intermediate + pilot clutches |
| Videos often say "early style", "04-05", "35/65" | "06+", "41/59", "mechanical LSD" |

Record which you think it is and why. If a video mixes both, say so per segment.

## 3. Videos

Start with this one (a complete rebuild of the early-style unit):

- https://youtu.be/LoJvThX5nyk ("Subaru STI DCCD complete rebuild 'early style' 2004-2006", Jonny trans)

Then search for more: "STI DCCD rebuild", "DCCD teardown", "STI center diff
plates", "6 speed DCCD disassembly", "DCCD pilot clutch". Prefer videos that
take the pilot clutch apart (most stop at the LSD plates) and that show
calipers, rulers or feeler gauges. Keep a list of every video you looked at,
including ones you rejected and why.

## 4. Setup

```sh
pip install -U yt-dlp opencv-python numpy pillow imagehash pyyaml
# ffmpeg must be on PATH
```

(Since 2026-12-09 the tools live in `video/tools/`, with `video/requirements.txt` and the data in
`video/data/`; `video/tools/fetch.py` runs the download below. See `video/README.md`.)

Download at the best available resolution, with metadata and subtitles:

```sh
yt-dlp -f "bv*[height<=2160]+ba/b" --merge-output-format mp4 \
  --write-info-json --write-subs --write-auto-subs --sub-langs "en.*" \
  -o "videos/%(id)s.%(ext)s" URL
```

If YouTube asks to confirm you are not a bot, add `--cookies-from-browser chrome`
(or the browser the user is signed in with).

Keep videos and full frames **local** (they are other people's work). Only the
derived facts, timestamps and small reference crops are deliverables.

## 5. Finding the useful frames

1. **Use the transcript first.** Search the subtitles for: plate, pilot, armature,
   snap ring, ball, carrier, sun, ring gear, cap, bearing, coil, measure, caliper,
   mm, thousandths, thickness, torque, part number. Note the timestamps.
2. **Candidate frames.** Around those times (and across the whole teardown),
   extract frames at scene changes and when the camera is still:
   `ffmpeg -i v.mp4 -vf "select='gt(scene,0.25)',showinfo" -vsync vfr cand/%05d.png`
   plus one frame every 0.5 s in the teardown segments.
3. **Keep only sharp, distinct frames.** Score sharpness with the variance of the
   Laplacian (OpenCV) and drop the blurriest half; drop near-duplicates with a
   perceptual hash (`imagehash.phash`, distance < 6).
4. **Export winners as lossless PNG at the video's native resolution**, never
   screenshots of a player (compression destroys tooth edges). Name them
   `<video_id>_<hh-mm-ss.s>_<subject>.png`.
5. Make one contact sheet per video (thumbnails with timestamps) so a person can
   scan what you kept.

## 6. What to extract, in priority order

1. **Any absolute dimension.** Calipers, a ruler or a known object next to a
   part: case outside diameter, plate OD / ID / thickness, gear OD, snap ring
   thickness, feeler gauge readings. One trustworthy number fixes the scale of the
   whole model (it decides between gear module 1.5 mm and 2.0 mm).
2. **Pilot clutch**: number of outer and inner plates and their order; outer plate
   tooth count (they key into splines inside the case); inner plate tooth count
   (onto the pilot hub); plate thickness; friction pattern.
3. **Ring gear tooth count** inside the case, from a face-on view.
4. **Gear counts to confirm**: sun 23, pinions 16; pin diameter; that the pins sit in pairs.
5. **LSD plates**: thickness, OD / ID, the bow-tie bore's size, the friction pattern,
   which plate is first and last.
6. **Top cap**: helical gear tooth count and helix hand (left / right); internal
   spline tooth count; number of holes.
7. **Carrier**: screw head markings or size; output spline tooth count; drum slot
   count and width; shape of the ball ramps.
8. **Armature**: confirm the 4-tab, 4-hole plate is the armature; where it sits.
9. **Electromagnet end**: any bearing markings (a bearing number gives exact sizes),
   connector type, the stopper loop.
10. **Any stamped part number** on any part, and the snap ring / washer thickness.

## 7. How to count and measure

- **Counting teeth or plates**: use the most face-on frame. Count by marking each
  tooth on a copy of the frame (draw numbered dots) and save that marked image as
  the proof. Count in at least two different frames; if they disagree, report both.
  An FFT around the gear's outline can cross-check, but a marked manual count is
  the primary evidence. If part of the gear is hidden, count the visible teeth and
  the angle they span, and say the total is extrapolated.
- **Measuring from images**: only against a reference in the same plane (a ruler,
  calipers' jaws, a part of known size). Correct perspective first (OpenCV
  homography on the reference plane). Give a margin of error.
- **Readings on instruments**: transcribe what the caliper or gauge shows, with
  the timestamp. Note the units (mm vs inches).
- Never fill a gap with a guess. If something cannot be determined, record it as
  unresolved with what would resolve it.

## 8. Deliverable

Produce a folder `dccd_video_evidence/` (outside the repo, or git-ignored):

```
dccd_video_evidence/
  summary.md                 # what you found, in priority order, and what is still open
  videos.yaml                # every video considered: url, title, channel, unit (04-05 / 06+), used or rejected and why
  <video_id>/
    evidence.yaml            # facts from this video (schema below)
    contact_sheet.jpg
    proof/                   # marked-up crops used as proof (counts, measurements), small
```

`evidence.yaml` entries, matching `build123d/specs/references.yaml`:

```yaml
- id: pilot_outer_plate_count
  value: 4
  unit: count
  applies_to: 2004-2005
  source: {video: LoJvThX5nyk, timestamp: "07:42.5"}
  method: "plates laid out on the bench; counted in two frames (07:42.5, 07:49.0)"
  proof: [proof/LoJvThX5nyk_07-42.5_pilot_plates_marked.png]
  confidence: high          # high / medium / low
  notes: ""
- id: case_outside_diameter
  value: 116.4
  unit: mm
  tolerance: 0.2
  source: {video: ..., timestamp: "..."}
  method: "caliper reading visible on screen"
  confidence: high
```

Use these ids where they apply so they map straight onto the spec:
`case_outside_diameter`, `ring_gear_teeth`, `sun_gear_teeth`, `pinion_teeth`,
`pin_diameter`, `lsd_plate_thickness`, `lsd_outer_plate_od`, `lsd_inner_plate_id`,
`pilot_outer_plate_count`, `pilot_inner_plate_count`, `pilot_outer_teeth`,
`pilot_inner_teeth`, `pilot_plate_thickness`, `top_cap_gear_teeth`,
`top_cap_gear_helix_hand`, `top_cap_spline_teeth`, `carrier_output_spline_teeth`,
`carrier_screw_size`, `bearing_number`, `snap_ring_thickness`. Invent clear new
ids for anything else.

When done, zip `dccd_video_evidence/` (keep it under about 200 MB; proof crops
only, not full videos) for the user to upload to the cloud CAD session. If the
user prefers, commit only the `*.yaml` and `summary.md` files to a branch named
`evidence/videos` in the repo, and leave images out of git.
