# Project status and handoff

State of the work as of 2026-12-08 (branch `build123d-port`), written when the project moved from a
cloud session to a local machine. Read this first in a new session; `LOCAL_SETUP.md` says how to
build and test.

## Goal

A spec-driven, evidence-tracked model of the 2004-2005 USDM Subaru WRX STi drivetrain, starting
with the DCCD (driver's control centre differential) and working outward one stage at a time,
CAD and physics together, built from measured or estimated real-world parts. Later: port the
simulation to Godot (`sim/GODOT.md`; demo repo `sjhennion/godot-dccd-demo`).

## Where things are

| What | Where |
|---|---|
| Specs (the source of truth; every number has a status and a source) | `specs/*.yaml` |
| Sources (manuals, videos, vendor pages; facts and page refs only, no documents) | `specs/references.yaml` |
| OEM part numbers, with sources | `specs/part_numbers.yaml` |
| Video evidence (findings per video; frames and transcripts are not stored) | `docs/video_evidence/` |
| DCCD CAD | `dccd/dccd_0405/` (layout, parts, carrier, details, sections, sim_data) |
| Drivetrain stages around it | `drivetrain/` (`system.py`, `transfer.py`, `extension_case.py`) |
| Simulation engine (generic), DCCD layer, components, systems, conformance | `sim/` (`SPEC.md` is the engine-neutral spec) |
| Web viewer (3D page, simulation panel, flow chart) | `viewer/` |
| Viewer build (CAD -> glTF, sections, components, single-file bundles) | `build_viewer.py` |

## Built so far

- **DCCD** (`specs/dccd_2004_2005.yaml`): case, top cap, oil pump drive gear, double-pinion planetary
  (sun 23, pinions 19, ring 65, module 1.5), 12-plate LSD, ball cam (3 balls), pilot clutch, armature,
  electromagnet, carrier with an internal output spline in its rear bore. Simulation: planetary,
  LSD and pilot clutches, solenoid with PWM duty and temperature-dependent resistance, ball cam
  as a spring (pack clearance and stiffness).
- **Transfer gears** (`specs/transfer_gears_2004_2005.yaml`): drive gear (hollow, externally splined
  stub into the carrier) and driven gear with the rear drive shaft, 1:1, ~27 teeth, helical.
- **Extension case** (`specs/extension_case_2004_2005.yaml`): casting (sized to its contents),
  flanged drive gear bearing, needle bearings on the front drive pinion shaft, guides, seals, bolts.
- **Propeller shaft** (`specs/propshaft_2004_2005.yaml`, `drivetrain/propshaft.py`): two pieces, three
  cross joints, centre bearing, flange coupling at the middle joint, joint to joint 574 and 706 mm, tubes
  63.5 and 57.0 mm (all documented, 2004 service manual DS-2, DS-4); the rear flange 103 mm (the
  differential's companion flange in the manual's section view DI-00330); yoke and cross sizes estimated; joints kept at 0 degrees, so one rigid body (8.2 kg) on the driven gear's axis. A viewer stage
  that loads when switched on.
- **Rear differential, internals** (`specs/rear_diff_2004_2005.yaml`, `drivetrain/rear_diff.py`): drive
  pinion with its companion flange, nut, pilot/front/rear bearings, collar, preload spacer and washer and
  height shim (order and the spacer, washer and shim sizes documented, DI-4 to DI-7), the axle 405.5 mm behind
  the flange, a collar of about 130 mm in the nose, the hypoid offset 30.5 mm and the case centred 20 mm to the
  left of the pinion (all from the STi section view DI-00330, scaled by the 180 mm crown gear); hypoid 39/10 with a
  180 mm crown gear on the pinion's left (documented ratio and size; the side from DI-00330 and a video), real
  teeth that mesh (`drivetrain/hypoid.py`): a Formate crown gear (straight-sided spaces curved along a face-mill
  cutter, cone angles, spiral and pressure angle estimated) and a pinion generated from it, its sections computed
  from the gear's flanks as the pair turns (backlash 0.25 mm, clearance 1 mm; about 10 s to build), checked
  turning together at several angles;
  differential case, mechanical LSD type, in its two halves (DI-11: RH barrel with the bolting flange, windows,
  lug grooves ribbed outside; LH flange cover), the crown gear's 8 bolts through both from the left and two
  screws holding the halves; the pinion shaft a one-piece cross (DI-11), each arm's end a diamond in the
  pressure rings' V-notches (the cam, DI-12); four pinions and two side gears as straight bevel gears of
  exact form (`drivetrain/bevel.py`, spherical involute; 10 and 14 teeth estimated), checked turning;
  pressure rings, friction plates and spring plates with four lugs in the case (DI-10), friction and
  spring disks with six tabs into the side gears' rims (DI-10: 4 or 6), the spring pieces dished
  (Belleville), the pack in DI-11's order (plate, disk, plate, disk, spring disk, spring plate), thrust
  washers; the bearings drawn as their parts (`drivetrain/bearings.py`: rings, rollers in a cage; the pilot
  cylindrical, the pinion's two taper bearings and the side bearings taper, back to back), side bearings
  20 mm wide (documented); the hex pinion nut, and four M8 bolts to the propeller shaft's flange yoke
  (holes about 90 degrees apart in a photo). Simulation (SPEC.md section 9.1): the hypoid as a ratio,
  the bevel differential as a rolling relation, the pressure rings as a cam clamping both packs, plus the
  spring preload; four faces slip a side (plate against disk), the cam at DI-12's 45 degrees (schematic; a
  video reads about 37), a drive torque bias of about 2.75. The system's rear now ends in a
  port per wheel. A viewer stage that loads when switched on.
- **Rear differential, housing** (`housing` in the same spec, `drivetrain/rear_diff_housing.py`; its own
  group in the rear differential's stage): cast carrier (a box round the crown gear, tapering to a long
  nose with four mounting bosses), rear cover on a gasket (raised panel, two rear mount studs, eight
  bolts in pockets, air breather, oil temperature switch, drain plug), side bearing retainers with five
  bolts and an oil seal each, front oil seal. Parts and counts from the exploded view (DI-7); shape and
  proportions from 13 photos of a unit (`refs/rear_diff/photos/`, not committed), scaled by its bolts
  and studs (about 15%); walls and bores estimated round the internals. Not drawn: the retainers'
  shims and O-rings, the switch's wire, the bolts' shanks (heads only). Fixed parts, no simulation body.
- **Transmission case, step 1: the rear end** (`specs/transmission_case_2004_2005.yaml`,
  `drivetrain/transmission_case.py`; its own viewer stage, loaded when switched on). The 6MT has no
  separate transfer case: the DCCD sits on the transmission case's rear face behind the oil pump, and
  the extension case closes over it (service manual 6MT-5, 6MT-6, 6MT-60 to 6MT-62). Drawn: the case's
  rear section (the extension case's joint outline and bolt holes, the shell round the DCCD's front
  half, a bulkhead with the driven and main shafts' rear bearing bores and the pump's rotor pocket),
  the oil pump cover (12 bolts) with its tall cup holding the transfer driven gear's front bearing
  round the main shaft's end, the pump's rotors, its driven gear (meshing with the DCCD's oil pump
  drive gear, 44 teeth estimated) and plate. Shapes and layout from the manual's figures, which carry
  no dimensions; sizes estimated. Static parts (the pump gear does not turn yet).
- **Transmission skeleton, step 2: the front output** (`specs/front_diff_2004_2005.yaml`, `drivetrain/front_diff.py`;
  the driven shaft in `transmission_case`): read off the 6MT cross section MT-00981 (6MT-3), a vector drawing,
  at 1.893 mm/pt (the transfer gears' 85 mm; the DCCD's case then reads 115 against 117). The drive pinion
  shaft continues the DCCD spec's piece forward inside the hollow driven shaft (50 x 32 mm; its rear end
  splined into the DCCD's case with teeth matching the oil pump drive gear's, through a ball bearing in the
  bulkhead), with a blind centre bore, on a back-to-back pair of taper bearings in the adapter plate, to the
  front hypoid pinion pointing forward. The front axle is 420 mm ahead of the DCCD and 26 mm below its axis
  (MT-00981; the videos read 410-450, the wheelbase alone 469); the crown gear about 178 mm across with 8
  bolts, on the car's left (the drawing shows its bolt heads), the pair the rear's form (hypoid.py) mirrored
  front to back, 39/10 for the documented 3.900. Simulation: a front differential component (pinion with
  the sun, crown gear the output, +3.9) replaces the 1:1 stub, so both axles turn the same way at the same
  speed when the centre differential is locked. The APTRAC internals come in step 3. hypoid.py now
  generates from the gear's own tooth spaces narrowed by the backlash: raising its tilted cutter by the
  clearance had also turned the spaces round the gear (0.16 degrees), using up one flank's backlash.
- **Transmission skeleton, step 3a: the APTRAC front differential** (`specs/front_diff_2004_2005.yaml`
  `differential`, `drivetrain/front_diff.py`, `drivetrain/aptrac.py`): traced off its section MT-00928 (6MT-37),
  scaled 0.91 mm/pt so that its cage is the 108 mm circle MT-00981 draws round the axle; the hubs', cage's and
  cams' outlines are the drawing's paths, in its points, in the spec. The cage with the crown gear's flange
  and pilot (8 bolts from the left) and 16 slots, a hub screwed into each end, two face cams and 16 cam followers
  (MT-00929), needle thrust bearings and washers behind the cams, the Belleville spring and shim, the centre
  spacer and the cams' needle bearings the drawing shows unnumbered, taper side bearings on the hubs. The cams'
  faces are zigzags of 8 lobes on a cone, lift 6 mm (the drawn valley and peak lines), peaks facing; each
  follower sits mid-slope on both with a V each end (MT-00930's hexagons), so turning the cams apart keeps its
  length and slides it (the cage is the cams' mean); turning them together jams it (the cage drives). MT-00928
  draws the followers too short to touch both drawn cams, so the model's fill the space between them. The
  tests turn the cams through most of a lobe. Simulation: the followers roll between the cams; their friction
  on the slopes (25 degrees at the friction radius) acts as a clutch per side clamped by the case's torque,
  plus the Belleville spring's initial torque (20 N.m, estimated): torque bias about 1.7 with mu 0.1. The
  front now splits into left and right (front_axle_*, front_wheel_*). Estimates: mu, the preload, the side
  bearings, the followers' length (from the cams).
- **Gearbox** (2026-12-10; `specs/gearbox_2004_2005.yaml`, `drivetrain/gearbox.py`): the main shaft is where the
  drivetrain now begins. Six forward pairs, the reverse idler and four synchronisers, placed off MT-00981; tooth
  counts 11/40, 16/38, 21/37, 26/35, 35/34, 41/31 and 39/11 through 25-tooth idlers give the documented ratios, and the
  idlers then put their shaft 60 mm from the main shaft, as drawn. MT-00981 draws another market's 5th and 6th (6th reads
  about 0.84): ours follow the documented 0.971 and 0.756. Simulation: every pair in mesh, a synchroniser locks the selected
  gear; R, N and 1 to 6 in the Simulate tab. This also fixed the direction: the DCCD's case had been driven the way reverse
  drives it, so the wheels rolled back. Not drawn: needle bearings under the free gears, synchro keys (the forks and the
  clutch came later). Estimates: helix, tooth forms, synchro splines (the idler's side, first estimated, is now from a photo).
- **Power flow view** (2026-12-10; `sim/flow.js`, SPEC.md section 13, `viewer/3d.html`): the Simulate tab's "Show
  power flow" colours each part by the power going through it, as a share of the engine's at the main shaft, with bands
  moving the way it flows; idle parts and housings go dark; hovering a part shows its speed, torque, power and share
  (bottom right), the scale sits bottom left. The flows come from the constraint torques of every gear mesh and spline,
  so they follow the selected gear, the split at the centre differential, the clutches' heat and each wheel.
- **Transmission housings** (2026-12-10; `drivetrain/casting.py`, `clutch_housing.py`, `transmission_case.py`,
  `extension_case.py` and their specs): clutch housing with the front differential's drum, adapter plate, transmission case,
  extension case, side retainers with their seals, oil pan and strainer. Lofted shells: heights and lengths from MT-00981
  (the overlay `tools/section_overlay.py gearbox` lays them on it), widths estimated from the parts inside and the photos,
  except the joint between the two cases: its outline now comes from the rear face seen square on (sWKKvqmp4TA 21:32, 232 x
  238 mm), which also showed that the old trace had been entered mirrored. The bellhousing face is at z -586 (the -607 noted
  before was the flywheel's side). A test checks that the castings can be assembled round their parts. Not drawn: most ribs,
  the release fork and its opening, the starter's opening, the gear lever's parts, the strainer's pipe.
- **Front diff and Rear diff sliders** (2026-12-10; `drivetrain/axle_explode.py`, `viewer/3d.html`): each
  differential comes apart along its axle in the order its parts come off, the crown gear staying with its
  pinion; a slider shows its stage if it is off, and draws the differential whole (the section plane lies
  across the axles). Working out that order corrected the APTRAC: MT-00928's double lines are threads, so the
  flange is the cage's and the hubs screw into it. The rear carrier stays put: the parts pass its side wall.
- **Section overlays** (`tools/section_overlay.py`, local only: it reads the manual's PDFs in `refs/` and writes
  to `out/overlays/`): cuts the model in a drawing's plane and draws its outline over the drawing at the
  drawing's scale, so every part's size, shape and place is checked against it at once. Done for MT-00928;
  MT-00981 (the whole 6MT), DI-00330 (the rear differential) and the DCCD drawing to follow. Needs PyMuPDF.
- **Drive shafts** (2026-12-10; `specs/drive_shafts_2004_2005.yaml`, `drivetrain/drive_shafts.py`): four shafts,
  a DOJ at the differential and a Birfield joint (BJ) at the hub. Documented (service manual 2004 DS-3, DS-4): front
  BJ92+DOJ87, 28 mm, 250 mm between the boots' bands; rear BJ87+DOJ87, 25 mm, 295.2 mm, one identification ring,
  the same both sides; the parts list (DS-6, DS-7); the wheelbase and treads (SPC). The size codes are the races'
  diameters, which scale DS-00199 and DS-00224 (half sections, not to scale along the shaft) for the joints',
  stems' and stubs' proportions. The joints are built at the shafts' angle (front 6 degrees, rear straight): the
  balls in the plane halving it, in straight grooves (DOJ) or arc grooves whose centres sit either side of the
  joint (BJ), held by the cages. The DOJ's stem plugs into the face cam (front: late MY04 on, no stub axle; the
  manual still draws the early stub axle) or the side gear (rear; its bore widened to 32 mm for the stem).
  Estimates: the hubs' places (treads, +53 wheels), the joints' insides, and the boots, whose drawn reach (about
  0.8 of it) lets the documented shafts fit between the hubs and the seals with each DOJ near mid travel (43 of
  24 to 66 mm). Simulation: one component per shaft, its races, cages and shaft each turning about its own axis
  at the same speed, in place of the stubs; the boots are drawn still (round about their bent axis). The Front
  and Rear diff sliders take the shafts off first. Since 2026-12-11 the BJs turn on the hubs' axes, tilted by
  the camber (FS-2, RS-2: -0 30' front, -1 40' rear).
- **Hubs, wheels and tyres** (2026-12-11; `specs/wheels_2004_2005.yaml`, `drivetrain/wheels.py`): at each corner
  the hub on the BJ's stub, a double-row ball bearing in the axle housing (knuckle) with its snap ring and oil
  seals, the hub bolts and axle nut, the ABS tone wheel, the ventilated disc, the wheel and its nuts, the tyre.
  Documented (service manual 2004): 225/45R17 90W on 17 x 7 1/2JJ, offset 53, P.C.D. 100 x 5, centre hole 56
  (WT-2, WT-3); the rim's contour from WT-00031 scaled to that rim; the STi wheel's ten spokes in five V pairs
  (WT-00036); discs 30 x 326 front, 20 x 316 rear with the parking brake's 170 mm drum in the hat (BR-2); the
  parts and their order (DS-6, DS-7: the front snap ring inboard of the bearing, the rear's outboard); the
  alignment (FS-2, RS-2). Estimates: the bearings' insides (rear 42 x 72 from vendor listings), the hubs', the
  housings' (a web with lobes, arms out to the strut's clamp, the front's ball joint and tie-rod end, the rear's
  lateral and trailing links, the caliper's ears) and the discs' shapes, the spokes' thicknesses, the tyre's
  section. Simulation: one component per corner, the hub with all that turns on it (31 to 34 kg, about 1.4 kg
  m^2), the balls and cages at (1 - d/D)/2 of its speed, the housing still, in place of the last stubs. The
  Front and Rear diff sliders take each corner off first, whole. Open: the 2005 car's hubs (5 x 114.3 recalled,
  no 2005 source read).
- **Suspension, first step** (2026-12-11; `specs/suspension_2004_2005.yaml`, `drivetrain/suspension.py`): at each
  corner the strut (the STi's upside-down type, FS-5: its proportions from FS-00101) with its bracket bolted round
  the housing's tongue, the lower spring seat, the damping tube up into the strut mount, the helper and dust cover,
  the upper and rubber seats and a coil spring of round wire; at the front the L-shaped aluminium transverse link
  with its ball joint into the housing, its front bushing and its rear bushing in a bracket to the body; at the rear
  the front and rear lateral links (steel pipe) on one bolt through the housing's boss, and the trailing link.
  Documented: the parts and how they join (FS-3, RS-3), the front strut's top mount on the steering axis through
  the ball joint at the kingpin angle and caster (FS-2). Estimates: every size and inner point (crossmember, body),
  the springs (no spring data in the manual). CAD only: the simulation does not move the suspension. The Front and
  Rear diff sliders take each corner's strut and links off with its wheel end. Not yet: the stabilizers and their
  links, the crossmembers and subframe, the steering tie rods.
- **Clutch and flywheel** (2026-12-11; `specs/clutch_2004_2005.yaml`, `drivetrain/clutch.py`): the conventional
  flywheel (CL-8) with its ring gear, crank bolts and the pilot ball bearing that carries the main shaft's nose; the
  disc (facings 240 x 160, 3.2 and 3.5 thick, CL-2), its cushion plate, damper side plates and six springs round the
  hub, the hub's spline (24 teeth, 25.2 across, CL-2) on the main shaft's new front spline; the pressure plate, the
  cover bolted to the flywheel's rim, the pull-type diaphragm spring (set load 930 kgf, CL-2) with its 18 fingers,
  the release bearing with its collar on the fingers' tips and its guide sleeve. Shapes and places from CL-00237, the
  STi's section, which is drawn to scale (0.941 mm/pt by the facings). Estimates: the ring gear's teeth, bolt counts,
  the friction coefficient (0.30). Simulation: the clutch component between the engine and the main shaft (the
  system's input now on the flywheel), a dry friction clutch holding 547 N*m at the set load; the Simulate tab's
  clutch pedal takes the clamp off, so shifts can be made smoothly. Not yet: the release lever, its spring and the
  operating cylinder, the pedal's hydraulics, the diaphragm's load curve.
- **Shift and select mechanism** (2026-12-11; `specs/shifter_2004_2005.yaml`, `drivetrain/shifter.py`): the four fork
  rods with their forks in the sleeves' grooves (aluminium die castings, 6MT-7) and shifter arms; the striking rod with
  the interlock arm and reverse interlock arm, whose fingers sit in one shifter arm's notch at a time, and the two
  interlock blocks, which turn with them but do not slide, so they hold every other arm (MT-00900, MT-00901); the shifter
  arm shaft (hollow, its pin hole for the gear lever's joint) with the No. 1 selector arm, the No. 2 selector arm's ball
  in No. 1's slot, the neutral set spring pinching No. 1 back to the 3rd-4th gate (MT-00899); three shift detents
  (plunger, ball, spring and plug, MT-00898) in the adapter plate's rim, each ball in the middle of three grooves on its
  rod. Where they run: the fork rods in a column on the right beside the gears (the plate's three bosses, sWKKvqmp4TA
  05:34; the three detent plugs on the plate's rim, photo 02), the shifter arm shaft above the main shaft (MT-00953 and
  the rear face, 21:32). The plate photo also put the reverse idler on the left, away from the rods: the gearbox's idler
  moved there (it had been estimated on the right), and the case's front-left was widened round it. In the Simulate tab
  each gear now moves its mechanism: the lever across to the gate (both shafts turn, the blocks with them), then along
  it (the selected rod with its fork, arm and sleeve, and the two shafts). A change of gear is animated over the
  Shift time slider (0 to 2 s; 0 is instant): out to neutral, across the gate, into the new gear, with the drive in
  neutral until the new sleeve is home. Estimates: all sizes and the exact
  positions; the shafts' separation, the selector's ball slot and the gate angle (18 degrees). Not drawn: spring pins,
  the slidable ball bearings.
- **Reverse check and gear lever** (2026-12-11; same spec and module, group `gear_lever`): the reverse check in a
  housing on the extension case's top (6MT-14 to 6MT-17, MT-00902 to MT-00905): No. 1's leg meets the plunger at the
  5th-6th gate; the interlock plunger, held in the plunger's groove by the shaft's cam, stops it going on to reverse
  until the cable turns the shaft (its spring does so if the cable breaks). The selector arms moved back into the
  extension case for it (the manual has the reverse check there). Outside (CS-5, CS-00218): the gear lever on its ball
  in the stay, the rod pinned to the lever above the ball and forward to the joint, a crank spring-pinned on the shifter
  arm shaft's end (along the gate the rod slides the shaft, across it swings the crank and turns the shaft); the stay's
  front on a bracket bolted to the extension case, its rear on the cushion rubber; the knob, the slider lifted for
  reverse, and the reverse check cable from the bracket's cable plate to the lever. In the Simulate tab the lever moves
  through the gate with each change; reverse lifts the slider, turns the reverse check and pushes its plunger. All
  places and sizes estimated (the lever above the propeller shaft, behind the extension case); not drawn: the console,
  the floor boot, the lever's inner bushes.
  Where the mechanism runs in the castings (rods, shafts, detents, reverse check, the lever's bracket) is in its own
  spec, `specs/shifter_layout_2004_2005.yaml`, which the castings read alone (`drivetrain/shifter_bores.py`): editing
  the rest of the mechanism no longer rebuilds them or the gearbox.
- **Engine at the input** (2026-12-11; `specs/drivetrain_2004_2005.yaml` clutch port, `sim/dccd_sim.js`, SPEC.md 9.5):
  the input had been a bare torque, so in neutral the engine ran away to the solver's 12,000 rpm cap. Now its torque
  follows its speed: the Engine torque setting while below the rev limiter (7,900 rpm, estimate), only its friction
  above it; with the throttle shut it slows to idle and the idle control holds 700 rpm (documented, STi). The throttle
  lifts while a shift is under way. In neutral the wheels' side still turns with the road (the car rolling) and the
  main shaft's side with the idling engine, as in the car. The gearbox's own drag (1.5 N*m on the main shaft, 1.0 on
  the driven, estimates) slows its free side: with the pedal down in neutral the main shaft coasts to a stop. Not
  yet: the engine's torque curve and its own inertia.
- **Clutch slider** (2026-12-11; `drivetrain/axle_explode.py`, `viewer/3d.html`): spreads the clutch along the main
  shaft as it comes apart: the flywheel stays on the crankshaft, its ring gear and pilot bearing go forward; behind it
  the crankshaft bolts, the disc, the cover with its pressure plate and diaphragm (riveted, one step), the cover bolts,
  the release collar, bearing and guide sleeve.
- **On the dyno** (2026-12-11; `sim/dccd_sim.js`, SPEC.md 9.6, the Simulate tab): a Dyno mode for the front and rear
  outputs, the page's default: each wheel on its own roller that resists by a set torque (Left wheel, Right wheel, N*m
  at the wheel), at any speed; nothing holds the speed, so it builds while the engine out-pulls the rollers, up to the
  rev limiter, and a roller resisting more than its wheel gets keeps that wheel still. The Road load mode (the road's
  speed held, the car as if infinitely heavy) stays for the presets that need it; with it a clutch slips once the
  engine is held faster than the road lets the gearbox turn. The car itself (mass, drag) is not modelled.
- **2D page removed** (2026-12-11): the sections page (`viewer/index.html`, its single-file `standalone.html` and
  the build's 2D sections, `dccd/dccd_0405/sections.py`) is gone; the 3D page does all it did. `index.html` now
  only sends the site's root (and old links) to `3d.html`. A per-part 2D view may come back in another form.
  The Simulate tab's "Watch from the carrier" view went with it (no longer needed).
- **Chassis, first pass** (2026-12-11; `specs/chassis_2004_2005.yaml`, `drivetrain/chassis.py`, stage "Chassis"): the
  body's mounting holes are documented (service manual BODY STRUCTURE, BS-12, BS-13: underbody datum points with their
  spacing across, heights from the standard line and spacing along; the solved points give every documented diagonal
  within 2 mm). The body is placed level with the car, its standard line 201 mm above the ground (estimate) and (82)
  146 mm ahead of the front wheels (fit: (83) and (88) then sit over the front links' rear bushings and the rear lateral
  links within 10 mm along the car). Drawn: the front, floor and rear frames on the documented holes; sills, floor pans,
  the tunnel (stepped round the drivetrain's envelope, a hole for the gear lever), toe board, dash, rear floor over the
  differential; the strut towers at the documented heights with the top mounts' studs through them. Mounts: the front
  crossmember on (82) with clevises for the transverse links' front bushings and two engine mounts (no engine yet);
  pads at (83) under the links' rear bushings; brackets at the sub frame's (92); the transmission's rear mount on (85)
  (crossmember, cushion, saddle under the extension case's neck); the rear crossmember on (88) over the differential,
  the lateral links' inner bushings in its clevises, the differential's rear mount on its studs; the differential's
  front member on (87) to its nose; the trailing links' front brackets on the sills; the centre bearing's strap; the
  gear lever stay's bracket; bolts at the holes. The documented towers were ~100-200 mm lower than the struts had been
  estimated: the struts are now shorter, their tops on the towers (front still on the documented steering axis), the
  knuckles' strut clamps lower; the front links' rear bushings moved 32 mm outboard so their flanges' outer bolts are
  on the documented (83). Corrections expected: the rear wheels are centred on the rear differential's case, 20 mm
  left of the body's centre line (so the rear towers are 20 mm off the documented holes' symmetry); the front towers'
  stud holes fit the documented (90) if a stud points fore or aft (within ~30 mm); the body's height (one more measured
  height would fix it); every panel's shape. Not drawn yet: the engine, steering, exhaust, fuel tank, wheel housings,
  the radiator support, the front sub frame itself.
- **Body shell, first pass** (2026-12-11; `specs/body_shell_2004_2005.yaml`, `drivetrain/body_shell.py`, stage "Body
  shell"): the upper body's datum points are documented as distances between holes (BS-14 to BS-16, BS-19, BS-20; 79
  distances, sedan values): `solve` fits 34 points to them, anchored on BS-13's underbody points, every distance within
  0.5 mm. Where the distances leave a point free (the fender's lower holes (7), (18), (19), the centre pillar's gauge
  holes (20) to (22), the rear glass's (51), the rear bumper's and lights' (55), (56), (58), the radiator's (1), (5)) it
  stays at its start, read off the drawings; the fender rail's holes (2), (3) sit where two distance circles cross at a
  shallow angle, so ~0.5 mm of error in the others moves them ~50 mm. Drawn round the points and photos of an empty
  shell: the side panels (sill, hinge pillar, front pillar, roof rail, centre pillar, rear pillar, quarter; the door
  openings and the rear arch, 366 above the wheel's centre (documented), cut from them), the roof (its front edge on
  (24), (12), its rear on (50), (51)) and headers, the windshield's and rear window's flanges, the pillars' inners on
  (62), (70), (74), (63), the cowl on (10), the fender rails on (2), (3), (4), the front aprons with the strut's way
  through and housed inboard, the radiator panel on (1), the rear wheelhouses ((73) on their front), the parcel shelf
  on (60), the bulkhead behind the rear seat on (66), the trunk floor, spare wheel well, gutters and the rear panel
  ((69), (76)). Changed in the chassis: the sills narrower (inside the side panel), the dash between the aprons, the
  rear floor's hole for the spare well. Questions for corrections: the documented fender rail runs from (2) at 363 mm
  above the standard line through (3) at 462 to the hood hinge (4) at 549, ~50 mm over the front tyre's top, below the
  front arch's documented 386 mm lip: either the body sits higher than the estimated 201 mm standard line (one measured
  height on the car would settle it) or the fender bolts there are on the rail's side; the doors, hood, fenders, trunk
  lid and glass are not drawn (bolted or bonded on).
- **Crossmembers and sub frames, factory shapes** (2026-12-11; `chassis.py` `_front_members`, `_transmission_members`,
  `_rear_members`): replacing the first pass's blocks with the parts the service manual draws. Front (FS-00093, FS-00077,
  FS-00100, STi): the front crossmember, a pressed box under the engine with the engine mounts' pads, arms inboard of
  the transverse links' front bushings with ears out round them (the link bolt's 6.6 mm clevis), risers to (82) ahead
  of the drive shafts; the sub frame, a ring of pressed channel bolted up at (92) and to the crossmember's arms; the STi
  front support arm between the arms under the bellhousing; the jack-up plate. Transmission (6MT-13, MT-00972): the rear
  crossmember on (85), the centre crossmember hung under it and over the front crossmember on cushions D, the rear
  cushion rubber on it under the extension case's neck (the case's body ends ~790 mm back; the cushion sits behind it).
  Rear (RS-00111, RS-00114, DI-00312, STi): the rear crossmember arched over the differential from cups on metal
  spacers under (88), the reinforcement brackets under them, the lateral links' clevises hung from it; the
  differential's rear member on its rear studs behind the cover, its bushed ends in brackets on the crossmember's back;
  the differential's front member, a V from bushed ends under (87) (mount brackets, stoppers) to a box under the nose,
  a dynamic damper on each arm. Estimated: every section and route; the transmission front crossmember's body holes
  (not in BS-13; placed under the floor frames at (84)'s place along). The cradle and the crossmember hang to 80-110 mm
  above the ground at the estimated 201 mm standard line, under the STi's ~145 mm ground clearance: another sign the
  body sits higher.
- **Front crossmember from photos** (2026-12-11; `chassis.py` `_front_members`; the owner's four photos of an '04 STi
  crossmember, off the car, top and underside, read with FS-00093's drawing): the box-and-arms of the pass above
  replaced by the real part's shape, a closed pressed cradle lofted through sections along its length (`stations`):
  flat at each end under the front frame (70 wide, three holes along the car, (82) the middle one, the stud bolts
  through the outer two), dished down to a low middle under the engine, its rear edge forward in the middle (ahead of
  the bellhousing and the drive shafts). On it, as the photos show: the floor's openings (one behind each engine
  mount's seat, an oval between), the engine mounts' slotted seats on its front edge, the steering gearbox's brackets
  with their nuts on its rear edge (the gearbox not drawn), the sub frame's tabs forward from its front corners (the
  sub frame's rails now end under them, flat at (92)'s height), the clevis under each end round the transverse link's
  front bushing. The STi support arm (FS-27: a plate under the middle on the jack-up plate's four bolts, a strap out
  each side to two studs) and the jack-up plate under it. Estimated: the sections' sizes, from the photos' proportions
  (the end holes 860 apart scale them). Also: the chassis bolts' hex heads now turned up their bolts (they lay along
  the car).
- **Drivetrain system** (`specs/drivetrain_2004_2005.yaml`, `sim/systems/`): every stage out to the
  tyres, all built since 2026-12-11 (a stage not yet built would be a massless 1:1 stub that changes no result).
- **Viewer models split by drivetrain stage** (`STAGES` in `build_viewer.py`): DCCD, transfer gears,
  extension case, one glTF file each in the same frame. The 3D page's parts panel switches stages on
  and off; a stage with `load: false` is fetched only when switched on. A new stage (propshaft, rear
  diff) adds an entry there, and the build refuses a group that is in no stage.
- **Build cache** (`dccd/cache.py`, `drivetrain/model.py`; `LOCAL_SETUP.md`, "The build cache"):
  the parts per group and the model files per stage are cached in `out/cache/`
  under keys from their inputs, built `--jobs N` at a time; a stopped build resumes, and the tests
  load their parts from the same cache. Each group is keyed on the code its module imports and the
  specs that code reads, so editing one stage rebuilds only that stage.
- The original KCL port (its parts, spec, tests and the viewer's "Original KCL parts" model) was
  removed on 2026-12-08; the 2004-2005 model replaced it.

## Open questions (what would settle each)

1. **Absolute scale of the DCCD.** Module 1.5 is the best estimate (it fits the documented
   36.3 x 52 mm thrust washer); nothing measures a diameter. One caliper reading settles it: the
   DCCD case OD (model ~117 mm), an LSD plate OD, or the ring/sun gear tip diameter.
2. **Transfer gear centre distance** (85 mm used; two photo readings give ~57 and ~97 mm): measure
   the gearbox rear face from the output shaft's centre to the transfer driven gear's front bearing
   cup (in the oil pump plate). Tooth count ~27 is from video, low confidence.
3. **The housings' widths.** MT-00981 gives their heights and lengths but is a side view. The joint between the two cases
   is measured in ratio (as wide as it is tall, sWKKvqmp4TA 21:32: 232 x 238 mm at MT-00981's scale; bolt heads and
   openings in the frames gave 210-245); the case ahead of it (236 mm) and the bell (about 380) are estimates. Just behind
   the joint's flange the real case narrows to a finned lobe round the DCCD, about half as wide (MT-00973's 175 mm),
   which the model does not follow. The flange shows 12 tapped holes and 2 dowels in that frame, against 10 bolts in
   MT-00476 (10 modelled). The front axle is at z -420 and the bellhousing face 166 mm ahead of it (MT-00981; the videos
   read 180-210).
4. **The drive pinion shaft's diameter.** MT-00981 draws it about 28 mm across inside the driven shaft with
   a 9 mm blind bore; the DCCD spec's piece (splined into the sun gear) is 16 mm, from the sun's bore in the
   DCCD drawing at module 1.5. Both rest on scale estimates (question 1): a caliper reading of either sets it.
5. Others are listed in the viewer's "Known so far / open" panel (from `build_viewer.py`) and in
   `docs/video_evidence/summary.md`.

## Next, as agreed

1. ~~Local setup and faster tests~~ (this move).
2. ~~**DCCD controller**, manual mode~~ (2026-12-08): dial -> lock ratio (0/15/35/65/85/100 %,
   documented) -> PWM duty (the 2008MY table, an estimate); the parking brake frees the diff
   (documented); auto mode a placeholder that leaves it free. `specs/drivetrain_2004_2005.yaml`
   `dccd_ecu` -> `sim/controllers/dccd_ecu_2004_2005.json` (`drivetrain/ecu.py`), `sim/dccd_ecu.js`,
   SPEC.md section 12; the viewer's Simulate tab drives the coil through it. Auto mode needs its
   logic documented, and the wheel speeds from the stages out to the tyres.
3. **Rear driveline**: ~~propshaft~~ (2026-12-08); ~~rear differential internals and housing~~
   (2026-12-09, above). Under way: the differential's parts to the drawings, in steps: ~~layout from
   DI-00330~~, ~~hypoid teeth that mesh~~, ~~bevel gears (four pinions on a cross, side gears with grooved rims)~~, ~~the LSD
   and case (case halves, pressure rings with lugs and V cams, plates and disks with their tabs, Belleville
   springs; the simulation's cam angle and counts with them)~~, ~~bearings as cups, cones and rollers, the
   flange's bolts, the hex nut~~. Then:
   ~~the rear drive shafts~~ (2026-12-10, above). Open: the LSD's cam angle, plate counts and initial torque (a bench or on-car check of the
   initial torque would set the last); the hypoid offset; whether 2005 USDM cars kept the mechanical
   LSD (no 2005 source read yet).
4. **Transmission** (agreed 2026-12-09; the main shaft and gears added 2026-12-10; ~~the shift and select mechanism~~
   2026-12-11, above; ~~the gear lever, its linkage and the reverse check~~ 2026-12-11, above):
   ~~step 1, the transmission case's rear end and the oil pump~~ (2026-12-09, above); ~~step 2, the drive
   pinion shaft from the DCCD's sun forward inside a plain hollow driven shaft, its taper bearings in the
   adapter plate, the front hypoid pair, as the front output's simulation body~~ (2026-12-09, above); step 3:
   ~~3a, the APTRAC front differential with its side bearings, the front split into left and right~~
   (2026-12-10, above); ~~the main shaft, gears and reverse~~ (2026-12-10, above); ~~3b, the housings~~ (2026-12-10, above). One measured
   width of the case or the bellhousing, or a photo from straight above, would set the widths. Next here: the clutch and flywheel
   (shifts are sudden without them); ~~the drive shafts~~ (2026-12-10, above). A measured overall length of a front or rear
   shaft, or the distance between the differential's seals, would replace the boots' estimate.
5. **Chassis** (agreed 2026-12-11): ~~hubs, wheels and tyres~~ (2026-12-11, above); the suspension: ~~struts, springs
   and links~~ (2026-12-11, above), then the stabilizers, crossmembers and tie rods; ~~the clutch and flywheel~~ (2026-12-11, above). The brakes' calipers,
   the ABS sensors and the parking brake's shoes are not modelled yet.

## Conventions

- Specs first: change the YAML, then the code that reads it. Every value carries a status
  (documented / video / photo / figure / measured_drawing / estimate) and a source.
- Facts only from sources: no copyrighted documents, frames or transcripts in the repo.
- Recalled (unverified) facts are marked and never set a number.
- Part labels are the names everything else keys on (bodies, part numbers, viewer); a group label
  must never equal a part label (the glTF export refuses it).
- After a model change: rebuild (`build_viewer.py`), review and regenerate the conformance vectors
  if the DCCD component changed (`node sim/tools/make_conformance.js`), run all tests.
- The viewer is published to Cloudflare (Worker `flat-field-9d3b`, static assets; https://flat-field-9d3b.shiny-field-7698.workers.dev) from a local build (`npm run deploy`;
  `LOCAL_SETUP.md`, "Deploying the viewer"). It was formerly published as Claude artifacts; the
  single-file pages from that time are kept as the light pages for phones.
