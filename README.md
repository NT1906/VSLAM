# VSLAM: visual–inertial SLAM with ArUco landmark anchors

A Flutter app (Android + iOS) for the IE415 course project. The goal is to
estimate the path of a phone carried through a room with ArUco markers on
the walls, build a map of the markers, and show the trajectory relative to
that map.

Development continues on the `iphone-slam` branch, iPhone only, following
`docs/SPEC.md`. Progress, checks run and open items are in
`docs/PROGRESS.md`; the design in `docs/DESIGN.md`; the handover and plan for
the remaining work in `docs/HANDOFF.md`. The technical report, slides and demo shot list are in
`docs/report/`; device results in `docs/results/`.

## Team

- Sriram Abbaraju
- Nisarg Trivedi
- Yashvi Doshi

## Status

| Area | Status |
|---|---|
| Sensor acquisition | ARKit frames (960×720 gray, 10 Hz, fixed focus) with per-frame intrinsics and pose; CoreMotion accelerometer and gyroscope at 100 Hz; all on one timestamp clock. Device checks passed (WP1). |
| Dataset save / load | **Done (WP1); used in the device experiments.** Every recording is saved to a session folder; sessions can be listed, opened, renamed, exported (zip) and deleted, and replayed through the same interface as live data. |
| Calibration, time offset | **Done (WP2).** Chessboard calibration sheet (OpenCV, k1/k2 only) with ARKit comparison; camera–IMU time offset and rotation from a rotation recording (session screen → IMU alignment). Device checks passed: RMS 0.467 px; R_ci 0.10° from Apple's axes. |
| ArUco detection | **Done (WP3); used in the device experiments.** `DICT_4X4_50` with sub-pixel corners, IPPE pose, the spec's rejection rules; live outlines, IDs and distances on the camera view; session screen → Detect markers writes `results/detections.csv`. Marker sheet `docs/markers_4x4_50_ids0-9.pdf`. Device check passed: 1.006 m at 1 m, 2.058 m at 2 m. |
| Keyframes, baselines, first map | **Done (WP4).** Device check passed 2026-12-05: 5 markers placed on two walls 91° apart, 0 tracking gaps. Session screen → Build map: keyframes (0.25 m / 15° / marker ≥ 0.3 s), baseline 1 (ARKit odometry chained), baseline 2 (IMU dead reckoning, biases from a still window), each marker placed at first sight; writes `results/traj_arkit.csv`, `traj_imu.csv`, `map.json`; Save map → `maps/<room>.json`. Tested on simulated recordings. |
| Pose-graph optimizer | **Done (WP5); used in the device experiments.** Odometry and marker-corner factors with analytic Jacobians, own Levenberg–Marquardt (Huber, gating pass, block-tridiagonal + Schur solve), gyroscope check, loop closures, mapping / anchoring / relocalization modes. Session screen → Optimize writes `results/traj_optimized.csv`, the optimized `map.json`, `optimization.json`. Simulation: mapping RMSE 20–22 cm → 3–5 cm, anchoring < 0.7 cm. WP4 recording: 6 iterations, 59 ms. |
| Anchoring, relocalization | **Done (WP6); used in the device experiments.** Room ground truth `ground_truth/<room>.json` (tape-measured frame, surveyed markers as centre + facing, floor checkpoints). Recording settings → Relocalize against map: the camera screen shows the time to first fix and the pose in the map. Optimize → Anchoring (ground truth) or Relocalization (saved map), with time to first fix in `optimization.json`. Simulation: anchoring 0.6 cm, relocalization 0.5 cm, live fix from one marker within 4.7 cm. |
| Map view, processing, diagnostics | **Done (WP7); used in the device experiments.** Session screen → Map: top-down view with the optimized, ARKit and IMU trajectories, markers with ID and facing, scale bar, pinch zoom, tap a marker for its pose and counts. Optimize opens a processing screen: mode (mapping / anchoring / relocalize), marker observations on/off, gyroscope check on/off, progress. While recording, the pose graph runs incrementally; camera screen → map icon shows the live map. Diagnostics add markers in view, detection rate and time, the live graph, the time offset and the last optimization. |
| Memory and power | **Done.** App memory, battery, thermal state and Low Power Mode sampled once a second while recording and processing; in `metrics.csv`, the results screen and diagnostics. |
| Evaluation, export | **Done (WP8); used in the device experiments.** While recording, Checkpoint marks when the camera is over a floor cross. After Optimize the run is evaluated (optionally against a room survey): checkpoint error, start–end drift and drift per metre, heading error, marker position and orientation error, loop-closure residuals, time to first fix, detection rate and time, optimization time; for the optimized, ARKit-only and IMU-only trajectories. Session screen → Results: the latest run and a table of all runs; share as CSV. Processing screen: marker subset (sparse vs dense) and the survey to evaluate against. Sessions list → table icon exports every session's metrics; ruler icon enters the tape-measured room survey. |

## What the app does now

- Opens the ARKit camera session and shows the live feed with a tracking
  badge (initialising, tracking, limited with reason, stopped).
- A settings row sets the label, experiment type, marker size and notes of
  the next recording.
- **Start / Stop** records camera frames (JPEG), ARKit poses and IMU samples
  to `Documents/sessions/<date>_<time>_<label>/` (visible in the Files app).
- The folder icon lists saved sessions; each shows its metadata, measured
  rates, frame gaps and first image, and can be renamed, exported or deleted.
- The diagnostics sheet (heart-monitor icon) shows AR support, tracking
  reason, image size and intrinsics, IMU readings, markers in view,
  detection rate and time, the live pose graph, the camera–IMU time offset,
  the last optimization and the device model.
- The settings row can name a saved map to relocalize against: the line
  under it shows the time to first fix and the pose in that map.
- While recording, the pose graph runs incrementally; the map icon shows
  the live map.
- The camera view outlines detected ArUco markers live with their ID and
  distance (green: usable for the map, orange: rejected, with the reason).
- The calibration sheet (grid icon) calibrates the camera from a printed
  chessboard; the session screen runs IMU alignment and marker detection on
  a saved session.
- The session screen's **Build map** selects keyframes, computes the
  ARKit-only and IMU-only baselines and a first marker map, and shows
  keyframe counts, the IMU rest window and biases, how far the IMU drifts
  from ARKit, and each marker's position; **Save map** stores the map under
  `Documents/maps/`.
- **Optimize** opens the processing screen (mapping, anchoring against a
  surveyed room, or relocalization against a saved map; marker observations
  and the gyroscope check on/off) and runs the pose graph; **Map** shows the
  top-down map of the result.

## Requirements

| | Android | iOS |
|---|---|---|
| OS | 7.0+ (API 24) | 15.0+ |
| AR | [ARCore-supported device](https://developers.google.com/ar/devices) with Google Play Services for AR | ARKit device (A9 or newer) |
| Sensors | Accelerometer and gyroscope | Built in |

Use a real phone. Emulators and simulators can't run AR.

## Build and run

```bash
flutter pub get
flutter run --release   # with a phone connected
```

Developed with Flutter 3.47.9 (Dart 3.13.7) and Xcode 27.2.

- **Android:** Android SDK (API 36) and JDK 17. ARCore comes from Gradle.
- **iOS:** Xcode. Open `ios/Runner.xcworkspace` once and set a development
  team.

## Project layout

```
lib/
  core/       SE(3) poses and rotations
  dataset/    sensor events, session writer / reader / replay, session store
  slam/       AR pose / frame messages and the native AR session service
  vision/     camera model, ArUco detection + pose, detections file, marker sheet
  calibration/ chessboard calibration, camera–IMU alignment
  estimation/ configuration, keyframes, baselines (ARKit, IMU dead reckoning),
              factors, LM solver, pose graph, gyro check, relocalizer
  mapping/    marker map, map files
  evaluation/ room ground truth
  models/     trajectory and track point types
  services/   IMU streaming, recording session (start / stop, saving),
              live relocalization and live mapping
  screens/    home, sessions list, session detail, processing, map (session, live)
  widgets/    AR camera view, marker overlay, map painter, status tiles, diagnostics, settings
tools/        make_board.dart (chessboard SVG), make_markers.dart (marker PDF)
android/…/ArPlugin.kt, ArPlatformView.kt   ARCore session, pose + frame streaming
ios/Runner/ArPlugin.swift                  ARKit session, frames + JPEG, CoreMotion IMU
docs/       spec, handout, design, progress, device checks, experiments
test/         unit and widget tests
```

## Tests

```bash
flutter analyze
flutter test
```

The tests cover rotations, SE(3) and the camera model, AR pose parsing,
trajectories, the recording session, the dataset format (write, read back,
replay), the session store, calibration and IMU alignment on synthetic data,
ArUco detection on markers rendered through the calibrated camera model
(ID, corners within 0.5 px, pose, rejection rules), the marker overlay,
keyframe selection on scripted paths, IMU propagation against closed forms,
map files, the WP4 pipeline end to end on a simulated room walk
(`test/support/simulator.dart`), the WP5 factor Jacobians against
numerical derivatives, the pose graph against the spec section 6 thresholds
on the simulator, ground-truth files, relocalization (live rule, time to
first fix, anchoring from a ground-truth file), the map view (data,
transform, marker tap, pinch zoom), markers on/off, the live incremental
mapper against the batch path, the live map and diagnostics, every
evaluation metric against hand-computed values, the evaluation of simulated
runs with checkpoint visits, the marker subset, the results screen and
checkpoint marking, replays of the real WP4
recording (skipped when it is absent), and
widget tests of recording and managing sessions. OpenCV runs under
`flutter test` on macOS. The native ARKit and CoreMotion code can only be tested on a
device: see `docs/DEVICE_CHECKS.md`.

## Deliverables

All work packages are done, and the five handout experiments were run on the
phone on 6 December 2026 (results in `docs/results/`).

| Handout deliverable | Where |
|---|---|
| 2. System design document | `docs/DESIGN.md` (PDF: `docs/DESIGN.pdf`) |
| 3. Working prototype | this app (build below) |
| 4. Source code and build instructions | this repository; [Build and run](#build-and-run) |
| 5. Dataset with metadata | [release v1.0](https://github.com/NT1906/VSLAM/releases/tag/v1.0): `VSLAM_dataset_complete.zip` (all 17 recordings, maps, calibration, survey) and `VSLAM_dataset_2026-12-06_loop3.zip` (representative experiment), each with a README |
| 6. Technical report | `docs/report/report.pdf` and `report.docx` |
| 7. Demonstration video | recorded separately; shot list in `docs/report/DEMO_VIDEO.md` |
| 8. Final presentation | `docs/report/slides.pptx` |
