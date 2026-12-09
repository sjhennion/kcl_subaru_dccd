# DCCD video evidence (2004-2005 STi, electromagnetic-only DCCD)

Three teardown videos of early-style units were analysed frame by frame (`LoJvThX5nyk`, `bohp6JDQqv0`,
`c2Zt887PEjc`), plus one manufacturer statement from a transcript (`00aPoa7kK-U`). All three teardowns
show a 3-ball cam, so all are 2004-2005-type units. The second unit in `LoJvThX5nyk` after 07:37 is a
later style and was not used. A fourth video, the FlatironsTuning explainer `PLmh4UDFyMY`, was added
later: its Rally Spec segment (00:55-01:32) handles another 3-ball unit, and the rest is about how the
DCCD works (Subaru booklet pages, dyno and rally-car tests). Its full transcript is included as
`PLmh4UDFyMY/transcript.json` (parseable: chapters, speakers, caption corrections, timed segments). Each folder has `evidence.yaml` (ids match `specs/dccd_2004_2005.yaml` where
possible), a `contact_sheet.jpg` of the frames kept, and `proof/` with marked crops. `videos.yaml` lists
every video considered and why it was used or rejected.

Three more videos were processed later to move outward from the DCCD (section 12): two gearbox rebuilds
by Sleeper (`yUJaT_3eyJM`, `sWKKvqmp4TA`) and a gearbox teardown by Jonny trans (`XobyzwOsyno`). The DCCD
is not opened in any of them and none states the gearbox's model year, so their facts are tagged
"STI 6MT, year unknown". Each has its full transcript as `transcript.json` / `transcript.txt`.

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
- **Sun = 23**, counted in two frames (`LoJvThX5nyk` 00:42.5, 04:22.5) and again on a second unit
  (`PLmh4UDFyMY` 01:28, finger-free arcs). Confirms the spec.
- **Sun bore spline: 24 or 25, unresolved** (`PLmh4UDFyMY` 01:28-01:29). Full-circle FFT says 25, the
  centre-calibrated fits lean to 24; the lower third of the bore is too dark to count. The spec's 24 stands.
- **Carrier output spline ≈ 32 (30-34)** (outside of the rear stub; but see section 12: the transfer drive gear enters an internal spline in the hub bore), from one side view (`PLmh4UDFyMY` 05:48); the spec's 30 is at
  the low edge. Low confidence.
- **The output stub is larger than drawn:** stub OD / carrier body OD = **0.37 ± 0.015** in the same side
  view (spec 70/268 = 0.26). The oblique rear view at 01:31.5 gives ~0.32 from half the outline.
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
  The gear's tooth count is still open (`PLmh4UDFyMY` 01:04 shows only the lower ~200° of it).
- **Cap hub internal spline ≈ 43** (`PLmh4UDFyMY` 01:03.5-01:04.5, three frames; 44 not excluded), against
  the spec's estimate of 40. The narrator says this spline is "driven off the output shaft of the
  transmission", i.e. it is the case's input. Two straight-knurled pins stand in two adjacent cap holes
  in that video and in the 2004 booklet's photo 179.
- **The "4-tab plate, probably the armature"** in `references.yaml` (from the Jonny trans screenshots)
  is this 8-tab top cap. It is the "pressure plate" removed right after the main snap ring, with the
  LSD plates directly under it.

### 7-10. Other
- Cam: 3 balls, each in an elongated V ramp. A large flat washer (one side shiny) goes on after the
  balls (`bohp6JDQqv0` 04:51).
- Inside the case there are two sets of internal teeth: the ring gear near the open end and fine
  splines lower down for the pilot plates.
- The sun gear is about 1.2 × as long as its tip diameter (low confidence).
- The armature, the electromagnet end, bearing numbers and part numbers were not seen or not
  resolvable. No video opens the coil end.

### 11. How the unit works (function data)
All in `PLmh4UDFyMY/evidence.yaml` (`category: function`) with timestamps; check `applies_to`.
- **New source for the project:** the Subaru *Technicians Reference Booklet, 2004 New Model Update*
  (module 913, April 2003), DCCD pages with photos 179-190, is shown on screen. It is the 2004-specific
  booklet and is not among the `references.yaml` sources; the evidence file quotes items 1 and 3-8
  verbatim: the coil runs on a 300-2000 Hz chopper signal, 4 A max; armature on the pilot plates; 3 balls
  push the planetary up into the LSD clutch on top; case → planets → carrier (rear, via the splined stub
  and transfer drive gear) and sun (front).
- **Duty → lock → split table** (2008 booklet, **2008MY 41:59 unit only**): 0 % duty = 0 % lock =
  41:59 front:rear; 53.9 % duty = full lock = 50:50; the front share is 41 + 9 × lock ratio. No 2004-2005
  table is shown.
- **Dyno, rollers locked:** the split stayed at ~51 % rear from full open to full lock, because with front
  and rear forced to the same speed the planetary has nothing to act on. **Dyno, rear roller unloaded:**
  the split moved between ~23 and ~35 % rear. **Rally car, tight circles:** full lock binds hard; open
  turns freely. These are Flatirons' later cars, not 2004-2005 units.

### 12. Outward from the DCCD: pinion shaft, transfer gears, gearbox (videos `XobyzwOsyno`, `sWKKvqmp4TA`, `yUJaT_3eyJM`)

Year of both gearboxes unknown (see above); the arrangement below is the same in both where both show it.

- **Output spline question (`carrier.output_spline_conflict`): the service manual's reading, in these two
  gearboxes.** The DCCD's rear end, face-on with the shaft out, has an **internal spline in the carrier hub**
  and nothing splined standing out (`XobyzwOsyno` 07:45). The **transfer drive gear has a hollow forward stub
  with an external spline** (`XobyzwOsyno` 08:40, extension case on the bench). So the drive gear's stub goes
  into the carrier hub. Caveat: the bare early (3-ball) carrier in `PLmh4UDFyMY` 05:48 does have an externally
  splined stub on its rear. Both can be true if that stub's outside carries parts inside the DCCD (cam / pilot
  hub side) and its bore is the internal spline the drive gear enters, but that is an inference; and neither
  gearbox's year is known (Jonny's is probably not an 05). One frame disagrees: `sWKKvqmp4TA` 33:21 shows that
  gearbox's drive gear stub smooth outside with teeth in its bore, but the case is out of focus there; noted,
  not used.
- **Needle bearings (MT-00945 items 8, 9)**: both go on the front drive pinion shaft, on two plain journals
  above its sun-gear spline, before the centre diff slides over (`sWKKvqmp4TA` 30:49-31:23). Once the diff is
  seated the upper one stands out of its rear end, so it runs inside the drive gear's stub; the lower one is
  inside the carrier hub (31:23, 31:35).
- **Transfer driven gear**: one piece with its shaft, tapered roller cone each end; **right-hand helix**
  (agrees with the spec); **about 27 teeth (26-29), not 22**: no face-on view, counted from tip spacing on
  the edge and by eye on 5x crops (`sWKKvqmp4TA` 34:09). Its tip width is ~0.75-0.80 of the DCCD rear face
  in the same frame. With the spec's 85 mm centre distance and 1:1 ratio, 27 teeth means transverse module
  ~3.15 mm and tip ~91 mm (spec tip estimate ~92 mm): the count and module change, the centre distance need
  not. The drive gear's count was not seen (a 2006+ box would be 1.100, counts ~10% apart).
- **Layout**: the transfer drive gear stays in the extension case; the driven gear goes in first, its front
  bearing in a cup in the oil pump plate beside the output shaft, and sits level with the DCCD's rear face; the
  thrust washer is laid on the diff's rear end just before the extension case (34:04).
- **Centre diff comes out with the extension case** and "little bearings pop out" (`XobyzwOsyno` 06:50-07:33),
  consistent with the stub in the hub.
- **Oil pump plate** over the gearbox's rear face, T40 screws (four cone-head), 25 N.m spoken; the output
  shaft's splined collar (which drives the DCCD case through the 43/44-tooth input spline) shows at 21:39, but
  its count could not be resolved. Jonny says an 05's oil pump area differs (12:22). (His 07:50 frame, once read
  as the gearbox's rear face, is the extension case's joint face with the transfer gears: corrected 2026-12-09,
  so it says nothing about a year difference.)
- `yUJaT_3eyJM` (gear shafts): no DCCD content; the driven shaft is hollow with an internally splined, threaded
  rear end; gear tooth counts not attempted (ratios are documented).

## Still open, and what would settle each
| item | what would settle it |
|---|---|
| gear module / case OD (scale) | a caliper or rule next to the case or any gear; or a parts listing |
| pinion tooth count (16 vs ~19) | any face-on photo of one pinion, or the carrier opened |
| pilot plate counts and tooth counts | plates laid out flat and separated, photographed straight on |
| top-cap helical gear tooth count | a face-on photo of the gear |
| bow-tie window sizes | one inner plate photographed straight on, ideally with a rule |
| screw size, bearing number, part numbers | close-ups of the heads, the bearing marking and part stamps |
| sun bore spline (24 vs 25) | the sun gear's bore photographed straight on, fully lit |
| cap hub spline (43 vs 44) | the cap end photographed straight on without glare |
| transfer gear teeth (27 vs 26-29; drive gear count) | a face-on photo of either transfer gear, or a parts listing |
| model year of the two gearboxes | DCCD opened (3 vs 6 balls), a tag or part number, or both transfer gear counts (1.000 vs 1.100) |
| transfer gear centre distance | a scale on the gearbox rear face (`sWKKvqmp4TA` 20:43/21:39 is face-on: pinion shaft and the driven shaft's bearing cup) |
| carrier rear stub: outside spline vs bore spline, and what each carries | the carrier's rear end photographed end-on (bore) next to `PLmh4UDFyMY` 05:48 (outside) |
| Sleeper's drive gear stub (smooth outside?) | a sharp view of that stub; `sWKKvqmp4TA` 33:21 is out of focus |
| ring gear 65 vs 64 | `c2Zt887PEjc` 06:52 shows ~3/4 of the tooth ends; a manual count by a person |

## Method notes
- Videos were downloaded at their best formats (all 1080p; `bohp6JDQqv0` is portrait, so its picture is
  only 608 px wide). Full videos and full frames are kept locally, not in this folder.
- Candidate frames: every 0.5 s plus scene changes, Laplacian sharpness (blurriest half dropped), and
  phash de-duplication; then targeted frame grabs at native resolution (lossless PNG).
- Counts: polar or ellipse unwrap, FFT plus one numbered dot per tooth, checked by eye on the saved proof.
- Scripts are in `d:\yt-dump\tools\` (not part of this deliverable).
