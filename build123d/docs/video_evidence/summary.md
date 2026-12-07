# DCCD video evidence (2004-2005 STi, electromagnetic-only DCCD)

Three teardown videos of early-style units were analysed frame by frame (`LoJvThX5nyk`, `bohp6JDQqv0`,
`c2Zt887PEjc`), plus one manufacturer statement from a transcript (`00aPoa7kK-U`). All three teardowns
show a 3-ball cam, so all are 2004-2005-type units. The second unit in `LoJvThX5nyk` after 07:37 is a
later style and was not used. Each folder has `evidence.yaml` (ids match `specs/dccd_2004_2005.yaml` where
possible), a `contact_sheet.jpg` of the frames kept, and `proof/` with marked crops. `videos.yaml` lists
every video considered and why it was used or rejected.

## Findings, in the brief's priority order

### 1. Absolute dimension: one found
- **LSD pack (12 plates) = 16.6 ± 0.3 mm (0.652 in)**, `bohp6JDQqv0` 03:06. A steel rule graduated in
  0.1 in / 0.02 in is pressed against the stack's edge; scale taken from the tick period, edges read on a
  4x zoom. The narrator's own reading ("about .653 in on the old pack") agrees.
  → mean plate pitch **1.38 mm** (friction + steel averaged; worn pack).
  The narrator also says new plates stack to 0.675 in (17.1 mm); the second stack on camera reads only
  0.63 ± 0.02 in, so that number is spoken, not verified.
- How to use it: the spec's LSD x-range is 466-566 px (100 px) for 12 plates (`plate_thickness_px: 7`).
  If that pack is 16.6 mm, the drawing scale would be 0.166 mm/px. The spec's two module candidates
  imply 0.196 mm/px (module 1.5, case OD ~117 mm over the drawing's 596 px) or 0.262 mm/px (module 2.0,
  ~156 mm). The pack length therefore sits closer to module 1.5, but the drawing's plate pack (and any
  gaps or washer in it) is schematic. Treat it as a check on plate thickness and a weak pointer toward
  module 1.5, not a scale for the whole model.
- No caliper, ruler or known object appears next to the case, carrier or gears in any video. Case OD,
  gear module, screw size and bearing numbers remain open.

### 2. Pilot clutch: partly resolved
- Two kinds of plate, **both waffle-faced**. Outer plates have fine external teeth (into the case's
  lower splines). Inner plates have internal teeth, a smooth OD and **4 arc-shaped oil slots**. A thick
  plain steel plate sits on top of the pack, and a Torrington thrust needle bearing sits on the hub
  (`bohp6JDQqv0` 04:04, `c2Zt887PEjc` 07:32-08:41, `LoJvThX5nyk` 01:02-01:57).
  → Spec change: `inner_plate_waffle` applies to the outer plates too, and the arc slots belong to the
  inner plates.
- Narration says to stagger the inner plates' slots so oil can pass (`bohp6JDQqv0` 04:22).
- **Still open:** plate counts (every view is blurred, overlapping or under hands; the edge-on view
  shows roughly 5-6 thin plates plus the thick one), outer and inner tooth counts (the waffle texture
  defeats the FFT), and plate thickness.

### 3. Ring gear: first direct count = **65**
- `LoJvThX5nyk` 03:47.0, 03:48.5 and 03:49.0: the empty case is seen from the open end, an ellipse is
  fitted to the tooth band and the image unwrapped along it. The FFT peaks at 65 in all three frames;
  the marked counts give 64 + 1 hidden tooth (twice) and 65 (once). Confidence medium, because one
  tooth is interpolated in two frames and 64 is the runner-up.
- This agrees with the documented 35:65 split (23/65 = 0.354) and the assembly condition.

### 4. Gear counts and the carrier
- **Sun = 23**, counted in two frames (`LoJvThX5nyk` 00:42.5, 04:22.5). Confirms the spec.
- **Pins in 3 pairs**, measured over three frames: 49.6° within a pair, 70.4° between pairs. Inner pins
  sit at 0.922 × the outer pins' radius.
- **Pinions are probably not 16 teeth.** With unshifted gears, sun 23 and ring 65, the measured pin
  layout fits 19-tooth pinions (rms 1.1 px). 16 teeth would need a 40.7° pair angle and a 0.80 radius
  ratio, against the measured 49.6° and 0.92 (rms 8.7 px). The best fit of all is 23/18/62 (rms
  0.5 px), but that contradicts the ring count and the 35:65 split.
  Not counted directly (confidence low): no face-on pinion appears in any video. **This is the most
  important open item for the gear model.** Either the pinions are about 19 teeth, or the gears carry
  large profile shifts.
- **3 countersunk cross-recess screws**, one in each gap between pin pairs, and **8 drum slots**.
  Confirms the spec.

### 5. LSD plates
- 12 plates confirmed: rule view (6 friction + 6 steel edges), narration "13 total, top one reused"
  (the 13th is the thin washer), and MooreSport's statement "2002-2005: 12 plates, 2006+: 6".
- Outer plates have 8 tabs and a radially grooved band. Inner plates have concentric grooves and a
  bow-tie bore with teeth on two arcs plus two rectangular wings.
- Order: **the first plate on the carrier is an outer plate**, and all inner plates' windows line up
  (two sources).
- Bow-tie sizes are not measured: the one clean silhouette (`c2Zt887PEjc` 04:02) could not be rectified.

### 6. Top cap: two corrections
- **8 tabs and 4 holes** (the spec has 3 holes), seen in two videos.
- **The helical gear is a separate part.** It comes off with its internally splined hub before the cap
  (`c2Zt887PEjc` 03:14, 03:38). Model it as its own part, not as features of the cap.
- **Helix hand = left** (the spec estimate is right). Seen in two videos (`bohp6JDQqv0` 00:48,
  `c2Zt887PEjc` 03:08), with the gear axis vertical and the image not mirrored. Medium confidence.
  The gear's tooth count is still open.
- **The "4-tab plate, probably the armature"** in `references.yaml` (from the Jonny trans screenshots)
  is this 8-tab top cap. It is the "pressure plate" removed right after the main snap ring, with the
  LSD plates directly under it.

### 7-10. Other
- Cam: 3 balls, each in an elongated V ramp. A large flat washer (one side shiny) goes on after the
  balls (`bohp6JDQqv0` 04:51).
- Inside the case there are two sets of internal teeth: the ring gear near the open end and fine
  splines lower down for the pilot plates.
- The sun gear is about 1.2 × as long as its tip diameter (low confidence).
- The armature, the electromagnet end, bearing numbers, part numbers and the carrier output spline
  count were not seen or not resolvable. No video opens the coil end.

## Still open, and what would settle each
| item | what would settle it |
|---|---|
| gear module / case OD (scale) | a caliper or rule next to the case or any gear; or a parts listing |
| pinion tooth count (16 vs ~19) | any face-on photo of one pinion, or the carrier opened |
| pilot plate counts and tooth counts | plates laid out flat and separated, photographed straight on |
| top-cap helical gear tooth count | a face-on photo of the gear |
| bow-tie window sizes | one inner plate photographed straight on, ideally with a rule |
| screw size, bearing number, part numbers | close-ups of the heads, the bearing marking and part stamps |
| ring gear 65 vs 64 | `c2Zt887PEjc` 06:52 shows ~3/4 of the tooth ends; a manual count by a person |

## Method notes
- Videos were downloaded at their best formats (all 1080p; `bohp6JDQqv0` is portrait, so its picture is
  only 608 px wide). Full videos and full frames are kept locally, not in this folder.
- Candidate frames: every 0.5 s plus scene changes, Laplacian sharpness (blurriest half dropped), and
  phash de-duplication; then targeted frame grabs at native resolution (lossless PNG).
- Counts: polar or ellipse unwrap, FFT plus one numbered dot per tooth, checked by eye on the saved proof.
- Scripts are in `d:\yt-dump\tools\` (not part of this deliverable).
