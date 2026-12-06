# Experiments

The handout (section 8) requires five experiments in a room with six to ten
ArUco markers. This file covers what the app supports today: recording and
labelling them, surveying the room (ground truth, WP6) and relocalizing
against a saved map. Evaluation is added with WP8.

## Recording an experiment

1. On the main screen, tap the settings row. Set:
   - Label: short and unique, e.g. `loop-02`. It becomes part of the folder
     name.
   - Experiment: one of the five below (or Calibration / Other).
   - Marker side: the measured side of the printed black square, in cm.
   - Notes: lighting, path taken, anything unusual.
2. Wait for "SLAM tracking", press Start, **hold the phone still for about
   5 s** (elbows against the body, no turning), then walk the path, press
   Stop. The still part gives the IMU biases; the WP4 recording skipped it
   and had no usable still window (PROGRESS.md, WP4 device check).
3. Open the session from the notice and check: 0 frame gaps, about 10 Hz
   frames and 100 Hz IMU. Re-record if not.

Each recording is saved as `Documents/sessions/<date>_<time>_<label>/`
(layout in `docs/DESIGN.md` section 4.1) and can be exported as a zip.

## The five experiments (handout section 8)

| Experiment type in the app | Handout | What to walk |
| --- | --- | --- |
| Simple path | 1 | straight, L-shaped or rectangular path |
| Marker-loss path | 2 | a stretch where no marker is in view for a measurable time |
| Closed loop | 3 | return to the start region and look at early markers again |
| Repeat run (relocalization) | 4 | a later run in the same room, using a saved map |
| Difficult condition | 5 | poor light, fast motion, oblique views, occlusion or sparse markers; say which in Notes |

## Room survey (ground truth, `ground_truth/<room>.json`)

Needed for anchoring mode and for WP8's errors against the truth. A tape
measure (at least 5 m) and masking tape; about 30 minutes for 6–10 markers.

1. **Room frame W.** Pick a floor corner as the origin. x runs along one wall
   from it, y along the other wall, z up from the floor. Write down which
   corner and walls (this text goes into `frame`).
2. **Markers.** Tape each marker flat and upright on a wall (printed side
   out, the way it prints). For each, measure its centre:
   - x and y: distance along the floor from the two walls of the frame
     (a marker on the x wall has y = 0, on the y wall x = 0);
   - z: height of the centre above the floor.
   - `facing_deg`: the direction the marker faces, from +x toward +y: a
     marker on the y = 0 wall faces 90, on the x = 0 wall 0, on the far
     wall opposite the x = 0 wall 180, opposite the y = 0 wall 270 (or −90).
   A few millimetres is good enough (anchoring priors are 5 mm).
3. **Checkpoints.** Put 3–5 tape crosses on the floor along the paths you
   will walk, name them (A, B, …) and measure x, y of each.
4. **Enter it on the phone:** folder icon → ruler icon (**Room survey**).
   Room name, the frame sentence, the printed marker side in cm, then
   **Add marker** for each (ID, x, y, z of the centre, which wall) and
   **Add checkpoint** for each cross (name, x, y). **Save**. The screen
   refuses impossible values (duplicate IDs, negative x/y, missing height,
   side not in cm) and warns about doubtful ones (a marker on the y = 0 wall
   with y ≠ 0, fewer than 6 markers or 3 checkpoints). It writes
   `VSLAM/ground_truth/<room>.json`, the file below; it can also be written
   by hand and copied in with Finder. Optimize then offers Anchoring and
   "Evaluate against ground truth" for that room.

```json
{
  "format": "vslam-ground-truth",
  "version": 1,
  "room": "lab",
  "frame": "origin at the floor corner by the door; x along the window wall, y along the door wall; z up",
  "marker_side_m": 0.142,
  "notes": "measured with a 5 m tape, 2026-12-06",
  "markers": [
    {"id": 0, "center_m": [1.20, 0.00, 1.40], "facing_deg": 90},
    {"id": 1, "center_m": [0.00, 1.85, 1.38], "facing_deg": 0}
  ],
  "checkpoints": [
    {"name": "A", "position_m": [1.00, 1.00]},
    {"name": "B", "position_m": [2.50, 1.60]}
  ]
}
```

A marker that is not upright on a wall (on a table, rotated) can be given as
a full pose instead: `{"id": 5, "pose": {"t": [x, y, z], "q": [x, y, z, w]}}`
(the map-file convention, `docs/DESIGN.md` section 9.1).

## Marking checkpoints while recording (WP8)

The checkpoint error needs the moments the camera was over each floor
cross.

1. Copy the room's `ground_truth/<room>.json` to the phone first, so the
   checkpoint names are offered as buttons.
2. While recording, walk to a tape cross, hold the phone flat with the
   camera **pointing straight down** and the cross in the middle of the
   view, keep still about a second, then tap **Checkpoint** (under the
   recording bar) and the cross's name. "Checkpoint A marked" confirms;
   the button counts the marks.
3. Visit each cross at least once; visiting the start cross again at the
   end also gives the closed-loop drift.
4. Afterwards: Optimize → "Evaluate against ground truth": the room →
   Process → **Results**.

## Marker-loss path (WP8 measure)

Walk a stretch facing away from every marker (e.g. along the middle of
the room looking at a blank wall) for at least 5–10 s, then turn back to
the markers. Results → "Without markers" gives the longest stretch with no
accepted marker (seconds and metres walked) and how many stretches lasted
1 s or more; a checkpoint marked at the end of the stretch gives the error
accumulated there.

## Sparse vs dense markers (WP8)

On the same recording: Optimize with all markers, then again with some
chips turned off (e.g. every other marker), and once with marker
observations off (odometry only). Each run is added to the session's
`metrics.csv`; Results shows them side by side, and the sessions list's
table icon exports every session's runs as one CSV.

## Repeat run (relocalization)

1. A map of the room exists: a session processed with Build map (or
   Optimize) and **Save map** with a room name.
2. Settings row → **Relocalize against map**: that room. The line under the
   settings row then says "looking for a mapped marker".
3. Start the recording somewhere else in the room, facing another way. Hold
   still about 5 s, then walk. When a mapped marker is seen the line says
   "located after t s from ID i" with the position and heading in the map;
   "check" shows how far the tracked pose is from the pose the next marker
   gives.
4. Afterwards: session screen → Optimize → "Relocalization: <room>". The
   card shows the time to first fix (from Start and from ARKit tracking)
   and the trajectory in the map's frame.
