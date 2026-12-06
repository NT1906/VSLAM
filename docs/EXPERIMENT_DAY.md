# Experiment day: survey, five experiments, device checks

One pass through everything still open: the room survey, the handout's five
experiments (section 8) and the WP6, WP7 and WP8 device checks. About 2–3
hours. Do the steps in order; each recording takes 1–3 minutes.

Bring: tape measure (5 m or longer), masking tape, a pen, the printed
markers (IDs 0–9, `docs/markers_4x4_50_ids0-9.pdf`), the phone, the Mac
and its cable.

## A. Install the latest build (5 min)

1. Phone connected by cable and unlocked. On the Mac, in the project:
   `flutter run --release`. Do **not** use `flutter install`: it deletes
   the app first, and with it the calibration, sessions and surveys.
2. Home screen status line ends with **calibrated K**. If it says ARKit K
   instead, calibrate first: grid icon (DEVICE_CHECKS 2.2).

## B. Markers and room frame (20 min)

1. Tape **6–10 markers** flat on the walls at about 1.2–1.6 m (centre
   height), spread over all four walls, upright as printed. Not all on one
   wall; at least two on each wall you will face.
2. Pick the **origin**: one floor corner. **x** runs along one wall from
   it, **y** along the other wall. Write it down in one sentence (e.g.
   "corner by the door; x along the window wall, y along the door wall").
3. Measure the **printed black square** of one marker in cm (e.g. 14.2).

## C. Measure (30 min)

For each marker, measure its **centre**:
- **x**: distance along the floor from the y-axis wall (the wall x runs
  away from); **y**: from the x-axis wall; **z**: centre height above the
  floor. Metres, to the nearest 0.5 cm.
- A marker **on the x-axis wall** has y = 0; **on the y-axis wall** x = 0;
  on the far walls, x or y is the room's length or width (measure across
  the room).
- Note which wall it is on.

Then tape **3–5 crosses on the floor** along where you will walk (one at
the start point), name them A, B, C, … and measure x, y of each cross.

Tip: x and y are measured square to the walls; a second person holding the
tape end helps.

## D. Enter the survey on the phone (10 min)

Folder icon → ruler icon (**Room survey**):
1. Room name (e.g. `lab`), the origin sentence, marker side in cm.
2. **Add marker** for each: ID, x, y, z, wall. **Add checkpoint** for each
   cross: name, x, y.
3. **Save**. Fix anything it lists under "Not saved". Read the "Check"
   warnings (e.g. a marker on the y = 0 wall whose y is not 0 means a typo
   or the wrong wall).

## E. Recordings

Before **every** recording: tap the settings row, set the **label** and
**experiment** type, check the marker size. Press Start, **hold still
about 5 s** (IMU rest), then walk at a slow, normal pace, phone upright,
camera facing the walls. At a floor cross: camera **straight down**, cross
in the middle of the view, still for a second, tap **Checkpoint** → its
name. Stop at the end.

1. **Simple path** (experiment Simple path). Start on cross A, mark A.
   Walk a rectangle or an L through the room, marking each cross you pass.
   Stop.
2. **Closed loop** (Closed loop). Start on A, mark A. Walk once around the
   room looking at the markers, come back to A, see the first marker again,
   mark A again. During this walk open the **map icon** and watch the live
   map (WP7 check: the line grows, markers appear, a small jump when the
   first marker is seen again). Before Stop, open the **heart icon** and
   note "Live graph" re-optimization time.
3. **Marker loss** (Marker-loss path). Start on A, mark A. Walk across the
   room facing **away from all markers** (a blank wall, door, window) for at
   least **10 s**, then turn back to the markers and mark the next cross.
4. **Save the map.** Folder icon → the closed-loop session → **Optimize**
   → Mode Mapping → Evaluate against ground truth: your room → **Process**.
   Then **Save map** → room name `lab`.
5. **Repeat run** (Repeat run). Settings → **Relocalize against map: lab**.
   Start somewhere else in the room facing a different way, hold still,
   walk. The line under the settings row should change to **"located after
   t s from ID i"**. Mark crosses as you pass. Stop. Then set Relocalize
   back to **None**.
6. **Difficult condition** (Difficult condition). Pick one and write it in
   the notes: fast walking (about twice normal pace), or the room lights
   dimmed, or looking at markers from a steep angle. Same walk as the
   closed loop, marking crosses.

## F. Process each recording (2–3 min each)

Folder icon → session → **Optimize** → **Process** (with "Evaluate against
ground truth" = your room), then **Results**. For each session run:

| Session | Runs (Optimize again for each) |
| --- | --- |
| Simple path | Mapping; Mapping with **Marker observations off** (the baseline without ArUco); Anchoring |
| Closed loop | Mapping; markers off; Anchoring; Mapping with half the marker chips off (**sparse markers**) |
| Marker loss | Mapping; markers off |
| Repeat run | Relocalize (room lab); markers off |
| Difficult | Mapping; markers off |

Open **Map** on one or two to see the trajectory over the markers (tap a
marker to see its pose).

## G. Export (5 min)

Folder icon → **table icon** → AirDrop `all_metrics.csv` to the Mac. Also
**Export** (zip) the closed-loop session (the dataset deliverable) and the
room survey (`VSLAM/ground_truth/lab.json` via Files or Finder).

## H. What to report back

- Results screen numbers of the closed loop (checkpoint RMS Optimized vs
  ARKit only, drift %, marker error) — or just send `all_metrics.csv`.
- Time to first fix of the repeat run.
- Live map: smooth or stuttering, and the re-optimization time.
- Anything that looked wrong, with a screenshot.

These cover DEVICE_CHECKS 6.1, 6.2, 7.1 and 8.1.
