# VSLAM on iPhone: system design

This document describes the finished system: architecture, coordinate
frames, data flow, calibration procedure and estimation method. Work
packages (WP1–WP6) are listed in `docs/SPEC.md` section 5 and
`docs/PROGRESS.md`; results are in the technical report.

## 1. Architecture

One Flutter app on the iPhone does acquisition, storage, replay, processing
and display. Native Swift code (`ios/Runner/ArPlugin.swift`)
owns the ARKit session and CoreMotion; everything after acquisition is Dart.

Processing a saved session: Detect markers (section 6) → Build map
(section 7: keyframes, two baselines, first marker map) → Optimize, on the
processing screen (section 10.2; gyro check, pose graph, optimized map,
section 8) in mapping, anchoring (section 9.4) or relocalization (section
9.3) mode → Map (section 10.1). During a recording the same keyframe and
pose-graph code runs incrementally, with a live map (section 10.3).

```
ARKit session ──► ArPlugin.swift ──► vslam/ar_pose   (ARKit pose, ~30 Hz)
  (camera,         box filter,   ──► vslam/ar_frames (960×720 gray + JPEG +
   VIO)            JPEG encode                         intrinsics + pose, 10 Hz)
CoreMotion ──────► ImuStream     ──► vslam/imu       (accel + gyro, 100 Hz)
                                         │
                       SlamService / ImuService (Dart)
                                         │
                                 LiveSensorSource ─┐
                                                   ├─► SensorSource ─► processing     
  sessions/<folder>/ ─► SessionReader ─► ReplaySource ┘
          ▲
          └── SessionRecorder ◄── LiveSensorSource   (while recording)
```

The key design rule: all processing consumes `SensorSource`
(`lib/dataset/sensor_event.dart`). `LiveSensorSource` (the phone) and
`ReplaySource` (a saved session) both implement it, so a recording can be
re-processed with exactly the code that ran live.

## 2. Frames and conventions

| Symbol | Frame | Definition |
| --- | --- | --- |
| W | room / map | z up. Mapping mode (WP4): the first keyframe's gravity-aligned frame, origin at its camera centre, x along the horizontal viewing direction (`worldFromVio`). Anchoring mode: WP6 |
| V | VIO world | ARKit world rotated to z up: `arPoseToVio` in `lib/slam/ar_pose.dart` |
| C_k | camera | OpenCV convention: x right, y down, z forward, in the landscape sensor image |
| M_i | marker i | centre origin, x right, y up, z out of the marker |
| B | device / IMU | x right, y toward the top of the screen (portrait), z out of the screen; `R_ci = appleCameraFromDevice` maps B into C |

- `Pose3` (`lib/core/se3.dart`) is `aTb`: maps points from b to a; `aTb * bTc = aTc`.
- Perturbations are on the right: `retract` applies `R ← R·Exp(δθ)`,
  `t ← t + R·δt` with `δ = [δt; δθ]`; `poseError(E) = [t; Log(R)]`. The test
  `test/se3_camera_test.dart` checks that these two are exact inverses.
- ARKit's raw pose (`camera.transform`) is world +y up, camera looking along
  −z. `arPoseToVio` turns it into `vTc`.

## 3. Acquisition (WP1)

### 3.0 Tracking state at Start

By default ARKit relocalizes after an interruption (app in the
background, phone locked) and reports "limited (Relocalizing)" until it
recognises the old scene, which on the device could take minutes: device
recording loop2 (2026-12-06) has 490 frames and not one tracked pose. The
app therefore declines relocalization (`sessionShouldAttemptRelocalization`
returns false) and restarts tracking when an interruption ends. As a second
guard, Start is refused while tracking
is limited or stopped; the app restarts world tracking
(`resetTracking`: a fresh `ARWorldTrackingConfiguration` run with
`.resetTracking`) and asks to press Start again once the badge says SLAM
tracking. "Initializing" is allowed: it becomes tracking within a second,
during the still start.

### 3.1 Camera frames

- ARKit captures `capturedImage` (typically 1920×1440, landscape, 60 Hz) with
  `isAutoFocusEnabled = false`, so the lens and therefore the intrinsics stay
  fixed for the whole run (Apple: autofocus is on by default since iOS 11.3).
- At 10 Hz, `ArPlugin.swift` takes the luma plane and box-filters it by the
  integer factor `s = max(1, width / 960)` (2 for 1920 px), giving 960×720.
- Intrinsics: `camera.intrinsics` refers to `camera.imageResolution`, the size
  of `capturedImage` (Apple documentation). An s×s average maps output pixel
  centre u to input coordinate `s·u + (s−1)/2`, so
  `f' = f/s`, `c' = (c + 0.5)/s − 0.5`. `CameraIntrinsics.scaledTo` in Dart is
  the same formula; a test checks they agree for 1920 → 960.
- Frame selection: frames arrive every 1/60 s, and 0.1 s is exactly six
  periods, so a strict `≥ 0.1 s` test skips to the seventh frame about half the
  time because of timestamp jitter (≈ 8.6 Hz). The selector allows 8 ms of
  slack (half a frame period) to get a steady 10 Hz.
- The 960×720 gray image is JPEG-encoded natively (ImageIO, quality 0.95) on
  the frame queue, so the Dart side only writes bytes. Processing decodes this
  JPEG for both live and replayed frames, so both see identical pixels.

### 3.2 IMU

`sensors_plus` 7.1.1 was checked (iOS source, `FPPStreamHandlerPlus.swift`):
its `gameInterval` is 20 ms (50 Hz), and it converts `CMLogItem.timestamp` with
its own boot-time offset, computed at a different moment from the camera's. So
on iOS the app reads CoreMotion itself (`ImuStream` in `ArPlugin.swift`):

- `CMMotionManager` accelerometer and gyroscope at 100 Hz, on one serial queue,
  sent to Dart in batches about every 50 ms (`vslam/imu`).
- Accelerometer: `−acceleration × 9.80665` m/s². CoreMotion reports the
  gravity direction (−1 g on the axis pointing up at rest); the negation gives
  the specific force, +9.81 m/s² on the up axis at rest. This matches the
  convention the Dart code already used with `sensors_plus` (which also
  negates). To be confirmed on the device in WP2.
- Gyroscope: rad/s, right-handed about the device axes, unchanged.
- Android keeps using `sensors_plus` (Android code is out of scope).

### 3.3 Timestamps and synchronisation

`ARFrame.timestamp` and `CMLogItem.timestamp` are both seconds since boot on
the same host clock. `ArPlugin` computes one offset
`bootEpoch = Date() − systemUptime` at start-up, and every frame, pose and IMU
timestamp goes through the same `epochMicros(t) = (bootEpoch + t)·10⁶`. Stored
times are integer microseconds. Because one offset is used, camera–IMU
comparisons do not depend on the wall clock. What remains is the physical
delay between the image exposure and the IMU sample stamps; WP2 estimates it
from a rotation recording.

## 4. Dataset recorder and replay (WP1)

### 4.1 Session layout

```
Documents/sessions/<yyyy-mm-dd>_<hh-mm-ss>_<label>/
  meta.json
  frames.csv        index,t_us,file,fx,fy,cx,cy,tracking_state,tx,ty,tz,qx,qy,qz,qw
  frames/000001.jpg
  arkit_poses.csv   t_us,tx,ty,tz,qx,qy,qz,qw,tracking_state
  imu.csv           t_us,sensor,x,y,z          (sensor = acc | gyro)
  resources.json    memory and power while recording
  results/          written by processing (metrics, maps, trajectories)
Documents/recording_settings.json   last used recording settings
```

`frames.csv` has seven more columns than the spec listed: each image's own
ARKit pose. The pose stream in `arkit_poses.csv` is throttled to about 30 Hz
and comes from other ARKit frames, so it cannot give the exact pose of a
saved image. Poses are stored in raw ARKit convention; `vioPose` converts.

`meta.json` holds the schema version, label, experiment type, marker
dictionary and side length, notes, device model, OS, app version and build,
requested and actual image sizes, JPEG quality, start and end time, counts
(frames, frames without image, frame gaps, poses, tracked poses, accelerometer
and gyroscope samples) and a `conventions` block describing units and frames,
so a session explains itself without the code.

### 4.2 Writing without blocking the UI

`SessionWriter` writes CSV rows to buffered `IOSink`s and each JPEG with an
asynchronous file write. Dart runs asynchronous file I/O on its I/O thread
pool, not on the UI isolate, and JPEG encoding already happened natively.
`close()` waits for every pending image write before it writes the final
`meta.json`. A frame gap is counted whenever consecutive frames are more than
1.5× the requested interval apart; it is the number to check for dropped
frames.

### 4.3 Replay

`SessionReader` loads a folder (images stay on disk until `loadJpeg` is
called). `ReplaySource` emits events in timestamp order, breaking ties by
sensor (IMU, pose, frame) and then by file order, so every replay of a session
is identical. Live sources deliver events in arrival order; estimation code
must use `tUs`, not arrival order.

### 4.4 Interface

- Main screen: settings row (label, experiment type, marker side length,
  notes; saved between runs), Start / Stop, live status tiles, diagnostics.
  After Stop a notice shows what was saved, with a button to open it.
- Sessions screen (folder icon): saved sessions, newest first.
- Session screen: first image, metadata, measured frame / pose / IMU rates and
  counts, rename, export (zip through the share sheet), delete (with
  confirmation).
- Sessions are also visible in Finder and the Files app (`UIFileSharingEnabled`).

## 5. Calibration and camera–IMU alignment (WP2)

### 5.1 Camera calibration

Board: a chessboard of 10 × 7 squares (9 × 6 inner corners), 25 mm nominal,
generated as a true-scale SVG by `dart run tools/make_board.dart` (also in
`docs/calibration_board.svg`) with a 100 mm ruler line to confirm the print
scale. A chessboard rather than ChArUco: only `calib3d` is needed, and every
view must show the whole board anyway for good coverage.

Procedure (calibration icon on the home screen, a sheet over the live view):
enter the measured square side, then capture 15–20 views at varied distance,
tilt (up to ≈ 45°) and position, so corners reach the image edges (the
coverage figure counts the cells of a 6 × 4 grid that hold a corner). For each
capture the next ARKit frame's JPEG (960 × 720 gray, the same pixels the
pipeline uses) goes through `findChessboardCorners` (adaptive threshold,
normalise, fast check) and `cornerSubPix` (11 × 11 window), in a background
isolate. Calibrate runs `calibrateCamera` with
`CALIB_USE_INTRINSIC_GUESS | CALIB_ZERO_TANGENT_DIST | CALIB_FIX_K3`, starting
from ARKit's mean intrinsics, so the result is exactly the model of
`CameraIntrinsics`: fx, fy, cx, cy, k1, k2. The RMS reprojection error, the
board, the view count and the mean ARKit intrinsics of the same images are
stored in `Documents/calibration.json`, and the sheet shows OpenCV vs ARKit
side by side. Code: `lib/calibration/camera_calibration.dart`,
`lib/widgets/calibration_panel.dart`.

### 5.2 Time offset and rotation

From a recording with rotation about each phone axis (session screen →
IMU alignment; result in `results/imu_alignment.json`):

- Camera angular velocity from consecutive tracked ARKit poses (~30 Hz),
  converted to the OpenCV camera frame:
  `ω_c(t_k+½) = Log(R_k⁻¹ R_{k+1}) / Δt`, stamped at the midpoint.
- Model: `ω_c(t) = R_ci · ω_i(t + δ)`, gyroscope linearly interpolated.
  δ > 0 means a motion shows up later in the IMU stamps than in the camera
  stamps.
- δ, coarse: minimise `mean (|ω_c(t)| − |ω_i(t + δ)|)²` on a 1 ms grid over
  ±200 ms (magnitudes do not depend on R), parabolic refinement.
- R_ci: least squares `min Σ |ω_c − R ω_i|²`, closed form by Horn's quaternion
  method (largest eigenvector of a 4 × 4 symmetric matrix, Jacobi).
- δ, fine: with R known, minimise the full vector residual on a 0.1 ms grid
  over ±5 ms, refit R; three rounds. (Magnitudes alone are biased by gyro
  noise; on synthetic data the vector refinement is what brings the error
  under 1.5 ms.)
- Only camera rates above 0.1 rad/s are used; too little motion is an error,
  not a guess. Reported: δ, R_ci, RMS residual at δ and at 0, pairs, mean
  rate.

Apple's documented axes: Core Motion device frame x right, y toward the top
of the screen (portrait), z out of the screen; ARKit camera space x along the
long axis from the front camera toward the Home-button end, y up in
landscape, z out of the screen side. With the OpenCV camera (y and z of ARKit
negated) this gives `x_cv = −y_dev, y_cv = −x_dev, z_cv = −z_dev`
(`appleCameraFromDevice`). The estimate is reported together with this
matrix and the angle between them. Sources: the `ARCamera.transform` page
states the camera axes in text (x from the front camera toward the Home
button, z out of the screen side), checked 2026-11-16. The `CMMotionManager`
page gives the device axes only as an illustration, which could not be
loaded outside Apple's viewer; device +z out of the screen is confirmed by
WP1 check 1.3 (+g on +z, screen up), and the rotation estimate checks the rest.

Tests: `test/imu_alignment_test.dart` recovers offsets of +23, −41 and
+7.5 ms (within 1.5 ms) and a rotation a few degrees from Apple's (within
0.5°) from synthetic 30 Hz orientations and noisy 100 Hz gyro;
`test/camera_calibration_test.dart` renders the board through a known
distorted camera, checks detected corners (< 0.5 px) and recovered
intrinsics.

## 6. ArUco detection and marker pose (WP3)

Code: `lib/vision/aruco_detector.dart`, `marker_observation.dart`,
`session_detection.dart`, `marker_sheet.dart`; thresholds in
`lib/estimation/config.dart`; overlay in `lib/widgets/marker_overlay.dart`.

### 6.1 Detection

Each frame's grayscale JPEG (the bytes the recorder saves, so live and
replayed runs see the same pixels) is decoded and passed to OpenCV's
`aruco::ArucoDetector` with dictionary `DICT_4X4_50` and
`cornerRefinementMethod = CORNER_REFINE_SUBPIX` (other detector parameters
are OpenCV 4.13's defaults). Corners come back in the printed marker's order
top-left, top-right, bottom-right, bottom-left, in distorted pixel
coordinates of the 960 × 720 sensor-orientation image. Each detection runs in
a background isolate.

### 6.2 Pose and the planar ambiguity

The marker frame M has its origin at the centre of the black square, x
right, y up, z out of the printed face (spec 4.3). For side s the object
points are `(−s/2, s/2, 0), (s/2, s/2, 0), (s/2, −s/2, 0), (−s/2, −s/2, 0)`,
which is also the order `SOLVEPNP_IPPE_SQUARE` requires.
`cv::solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)` returns both solutions of a
planar square: the true pose and its "flip" about the line of sight. The
rotation vector r is converted with `so3Exp(r)` (Rodrigues' formula), giving
`cTm = (R, t)`. For each solution we compute the corner reprojection RMS with
our own camera model, `√(Σ_j |π(cTm·p_j) − u_j|² / 4)`, where π includes k1,
k2; the solutions are sorted by it.

Intrinsics: the WP2 calibration (`Documents/calibration.json`, rescaled to the
frame size if it differs) when it exists, ARKit's per-frame intrinsics
otherwise (`chooseIntrinsics`). The calibration adds the radial distortion
ARKit does not report.

The printed side length s is the only scale in this problem: distance is
proportional to s. The app takes s from the recording settings ("Marker side
(cm)"), and the marker sheet asks for the *measured* printed side, so printer
scaling does not enter.

### 6.3 Rejection rules (spec 4.4)

Applied in this order; the first failing rule is recorded as the status:

| Status | Rule | Default |
| --- | --- | --- |
| `unknown_id` | ID above `maxMarkerId` (not on the printed sheet) | 9 |
| `small` | shortest image edge < `minMarkerSidePx` | 20 px |
| `no_pose` | PnP returned no solution | |
| `reproj` | best RMS > `maxReprojectionRmsPx` | 2 px |
| `angle` | angle between marker +z and the direction to the camera > `maxViewAngleDeg` | 65° |
| `ambiguous` | second RMS < `ippeAmbiguityRatio × max(best RMS, cornerSigmaPx)` | 2 × max(best, 0.5 px) |

The ID rule was added after calibration on the phone: with the calibrated
intrinsics a laptop keyboard decoded as ID 17 at about 2 m and passed every
geometric rule. Only IDs 0–9 are printed, so any other ID is a pattern in
the scene; rejecting it keeps such false landmarks out of the map.

**Resolving ambiguous detections** (`AmbiguityResolver`, live and
offline). A marker seen nearly head-on stays ambiguous in every single
image: in device recording loop3 (2026-12-06) marker 4 was ambiguous in
all 87 views and never entered the map. Two facts settle most of them:
gravity (the markers hang upright, so the true pose has the marker's +y
within 15° of world up; the flipped pose, when tilt separates them, was
about 50° off) and other views (the marker is static, so its true
orientation in the ARKit world repeats from every direction while the
flipped one turns with the viewpoint; three supporting views from
directions at least 6° apart, matching within 5°, and none for the other
pose). A resolved detection is accepted with the chosen pose first. On
loop3: 155 views resolved by gravity, 137 by other views; marker 4 went
from 0 to 77 accepted views and marker 5 from 13 to 173; for every marker
with unambiguous views as well, the resolved normals agreed with them
within about 1°. Views that neither fact settles (the first views of a
marker, or many views from one spot) stay ambiguous; they still enter the
graph as corner factors. `detections.json` records the counts
(`ambiguous_resolved`) and `rules_version`; results from older rules are
detected again before processing.

The live overlay draws an ambiguous marker green like an accepted one,
labelled with its orientation uncertainty (`angle ±n°`, half the angle
between the two poses): it is found, its position is the same under both
poses, and its corners are factors in the graph. Example: marker 0 in
device recording loss1, seen only head-on from one spot (viewing
direction varying by 9°), keeps two poses 13° apart, `angle ±7°`; no
information in those images can choose between them.

The ambiguity rule says: the flipped pose would also fit the corners to
within about twice the corner noise, so noise could swap the two. The floor
at the corner noise keeps a nearly perfect best fit from making every
alternative look much worse. Head-on views of small or distant markers are
ambiguous by nature; in the synthetic tests a 15 cm marker at 1.5 m seen 13°
off its normal gave RMS 0.04 px vs 0.86 px (ambiguous), at 30° 0.01 vs
1.8 px (accepted). Distance is nearly the same for both solutions, so the
live view still shows it for ambiguous detections. Rejected detections are
kept in the output with their status; the rules decide which detections may
*initialize* a marker (WP4/WP5). The estimator itself uses corner
reprojection factors, not the PnP pose (spec 4.4).

### 6.4 Output

Session screen → **Detect markers** runs the detector on every saved frame
and writes `results/detections.csv`, one row per detected marker per frame:
`t_us, id, status, u0, v0 … u3, v3, side_px, view_deg, rms_px, tx, ty, tz,
qx, qy, qz, qw, alt_rms_px, alt_tx … alt_qw` (poses are `cTm`, metres and a
unit quaternion; the `alt_` columns are the second IPPE solution). `t_us`
joins the row to `frames.csv`. `results/detections.json` holds the totals:
frames, frames with an accepted marker, accepted per ID, rejected per
status, mean and maximum detection time per frame, marker side and the
intrinsics used.

The live overlay on the camera view runs the same detector on the live
frames (skipping frames while one is being processed) and draws each
marker's outline (green accepted, orange rejected, red dot on the top-left
corner), its ID and distance, and the rejection reason. To place image
pixels on the portrait view it uses ARKit's
`ARFrame.displayTransform(for: .portrait, viewportSize:)`, sent with each
frame; the same mapping is implemented in Dart as a fallback (rotate 90°
clockwise, aspect-fill).

### 6.5 Marker sheet

`dart run tools/make_markers.dart` writes
`docs/markers_4x4_50_ids0-9.pdf`: one A4 page per ID 0–9, a 150 mm black
square (cells from `cv::aruco::generateImageMarker`, so the print is exactly
what the detector decodes), an ID label, a TOP mark and a 100 mm ruler line.
The PDF is written by hand (vector rectangles, Helvetica), no dependency.

## 7. Keyframes, baselines and the first map (WP4)

Session screen → **Build map** runs this whole section on a saved session
(`lib/estimation/session_baselines.dart`); it runs Detect markers first when
`results/detections.csv` does not exist yet. **Save map** then stores the
map as `Documents/maps/<room>.json`.

### 7.1 Keyframes (`lib/estimation/keyframe_selector.dart`)

`KeyframeSelector` decides frame by frame (so the live mode of WP5 can use
it unchanged). Only frames with an ARKit pose can be keyframes. The first
tracked frame is keyframe 0; after that a frame becomes a keyframe when,
relative to the **previous keyframe** (not accumulated along the path):

- the camera moved ≥ 0.25 m (`keyframeTranslationM`), or
- the relative rotation angle is ≥ 15° (`keyframeRotationDeg`), or
- the frame has a usable marker detection and ≥ 0.3 s have passed
  (`keyframeMarkerGapS`).

"Usable" means status `ok` or `ambiguous` (`keyframeMarkerStatuses`): both
have good corners, and the reprojection factor of WP5 needs corners, not a
unique PnP pose. `small`, `no_pose`, `reproj` and `angle` do not count.
Each keyframe records its reasons, the marker IDs it saw, and whether an
untracked frame lay between it and the previous keyframe
(`trackingGapBefore`; WP5 inflates that edge's noise).

Between consecutive keyframes the odometry is
`Z_k = (vTc_k)⁻¹ · vTc_k+1` (`OdometryEdge`), with step length and angle.

### 7.2 Baseline 1: ARKit only

`W` is fixed from keyframe 0: `wTv = (yawTranslation(ψ_0, t_0))⁻¹`, where
`ψ_0` is the heading of the camera's viewing axis in V (`worldFromVio`).
Then

    X_0 = wTv · vTc_0,     X_k+1 = X_k · Z_k

which equals `wTv · vTc_k`: the ARKit trajectory re-expressed in W. It is
built by chaining because that is exactly the odometry-only solution and
initial guess of the WP5 pose graph. Written to `results/traj_arkit.csv`:
`kf, frame_index, t_us, tx, ty, tz, qx, qy, qz, qw, reasons, marker_ids,
tracking_gap` (pose `wTc`, reasons and IDs joined with `|`).

### 7.3 Baseline 2: IMU dead reckoning (`lib/estimation/imu_propagator.dart`)

State `[p, v, q, b_a, b_g]`: device position and velocity in W, orientation
`q_wb`, accelerometer and gyroscope biases (device axes). Measurement model
(specific force, +g up at rest, as recorded):

    ω_m = ω + b_g + n_g
    f_m = R_wbᵀ (a + g e_z) + b_a + n_a      →   a = R_wb (f_m − b_a) − g e_z

Propagation step from t to t + Δt (boundaries at the gyroscope stamps, the
accelerometer interpolated onto them; `ω̄`, `f̄` are the means of the two
end samples):

    q ← q ⊗ Exp((ω̄ − b_g) Δt)
    a  = R_wb(t) Exp((ω̄ − b_g) Δt/2) (f̄ − b_a) − g e_z
    p ← p + v Δt + ½ a Δt²,   v ← v + a Δt

This is exact for constant angular rate and for constant world
acceleration (both tested against the closed form). Biases are constant
during the run.

Initialization: the first window of 2 s (`imuRestSeconds`), starting at or
after keyframe 0 (scanned in 0.1 s steps for up to 15 s), in which the
largest per-axis standard deviation is below 0.03 rad/s (gyroscope) and
0.15 m/s² (accelerometer). There

    b_g = mean(ω_m),     b_a = mean(f_m) − R_wbᵀ g e_z

with `R_wb = R_wc · R_ci` from ARKit's pose in the middle of the window and
`R_ci = appleCameraFromDevice` (WP2 measured 0.10° from it; time offset 0).
Any small tilt error ends up in `b_a`, which is what makes the propagation
start without a spurious acceleration. The propagation starts at the end of
the window from ARKit's pose with v = 0. If no window is still, the biases
are set to 0, the start is keyframe 0, and the screen says "NOT still".
The IMU is placed at the camera centre (lever arm of a few cm, negligible
against the drift). `results/traj_imu.csv`: `kf, t_us, pose (wTc), vx, vy,
vz, dist_to_arkit_m` for each keyframe after the start.

As the spec expects, this diverges. In the simulator with device-like noise
(σ 0.02 m/s², 0.002 rad/s per sample, 2 s rest) the distance to the truth
was 3 cm after 5 s, 21 cm after 10.6 s, 89 cm after 20 s and 5.7 m after
45 s (synthetic numbers, `test/baselines_sim_test.dart`).

### 7.4 First marker map (`lib/mapping/marker_map.dart`)

Each marker is placed once, from its first **accepted** detection in a
keyframe, with that keyframe's baseline-1 pose (spec 4.4, marker
initialization):

    wTm = wTc_k · cTm(best IPPE solution)

So the map carries all the drift ARKit had at the moment of first sight;
WP5 corrects it. Markers detected but never accepted in a keyframe are
listed as "not placed". `results/map.json` and `maps/<room>.json` use one
format (`vslam-marker-map`, version 1): method, frame description,
dictionary, marker side, source session, creation time, and per marker the
pose (`t`, `q` as x, y, z, w), first keyframe and time, distance and viewing
angle of the placing detection, accepted and keyframe observation counts.
`results/baselines.json` summarizes the run (keyframe counts and reasons,
tracking gaps, path length, rest window and biases, IMU-vs-ARKit distance
at 1, 2, 5, 10, 20, 30, 60 s and at the end, placed and unplaced IDs).

### 7.5 Simulator (`test/support/simulator.dart`)

`RoomSimulation` is the spec section 6 simulator, built now so WP5 reuses
it: a 6 × 5 m room with eight 15 cm markers on the walls; a walk around an
ellipse (2.0 × 1.4 m radii, 0.5 m/s, smooth start and stop, two laps,
≈ 21.5 m) looking outward with a slow side-to-side sweep; ARKit poses at
30 Hz and frames at 10 Hz with optional drift (1 % scale, 0.24° of heading
per metre, step noise), an initializing period and a tracking-loss interval;
IMU at 100 Hz from the true motion (finite differences, `R_ci`, biases,
noise); corners projected through the calibrated camera model with 0.5 px
noise, and the app's own IPPE solver and rejection rules. Fixed seeds.

## 8. Pose-graph optimizer (WP5)

Spec sections 4.4 and 4.5. Files: `lib/estimation/factors.dart`,
`lm_solver.dart`, `gyro_check.dart`, `pose_graph.dart`,
`session_optimizer.dart`; all thresholds in `SlamConfig`.

### 8.1 Variables and perturbation

Variables: keyframe poses `X_k = wTc_k` and marker poses `L_i = wTm_i`
(SE(3), `Pose3`). Updates use the right perturbation of `Pose3.retract`,
`δ = [δt; δθ]`:

```
X ⊞ δ = (R · Exp(δθ), t + R · δt)
poseError(E) = [t_E; Log R_E]
```

### 8.2 Factors (`lib/estimation/factors.dart`)

**Odometry** (6-vector) between consecutive keyframes, with ARKit's relative
pose `Z_k = vTc_k⁻¹ · vTc_k+1`:

```
r = poseError(Z_k⁻¹ · X_k⁻¹ · X_k+1)
σ_t = 0.002 m + 0.02 · step,   σ_r = 0.3°
```

Both σ are multiplied by 10 for an edge across a tracking gap
(`trackingGapInflation`) or flagged by the gyro check (`gyroCheckInflation`).
Jacobians with `E = Z⁻¹A⁻¹B` (rotation part `R_E`, `J_r⁻¹ = J_r⁻¹(Log R_E)`):

```
∂r/∂δ_B = [[R_E, 0], [0, J_r⁻¹]]
∂r/∂δ_A = [[−R_Zᵀ, R_Zᵀ [t_B]×], [0, −J_r⁻¹ R_Bᵀ]]     (t_B, R_B of A⁻¹B)
```

**Marker** (8-vector): the four corners `p_j` of `markerObjectPoints(side)`
projected through the keyframe's intrinsics with distortion
(`chooseIntrinsics`, so the WP2 calibration):

```
c_j = X_k⁻¹ · L_i · p_j,   r = [π(c_j) − u_kij]_{j=1..4},   σ = 0.5 px at 960 px
∂c/∂δ_k = [−I, [c]×],   ∂c/∂δ_i = [R_kᵀR_i, −R_kᵀR_i [p]×]
```

times the projection Jacobian (with k1, k2). Only detections whose status is
in `keyframeMarkerStatuses` (`ok`, `ambiguous`) at keyframe times are used;
the PnP pose only initializes. In relocalization mode `L_i` is fixed and the
factor has only the pose block.

**Prior** (6-vector) `poseError(P⁻¹ X)`: anchoring mode puts one on every
surveyed marker (5 mm, 0.5°).

Every Jacobian is checked against central differences at random states in
`test/factors_test.dart` (relative error < 1e-6).

### 8.3 Robust cost and gating

Marker factors use Huber on the whitened 8-vector norm `s` (δ = 1.345,
weight `min(1, δ/s)`, iteratively reweighted at each linearization). After
the first convergence a gating pass removes observations with
`s > max(5.1, 3 × median s)` and the problem is solved again. 5.1 is the
99 % quantile of a χ distribution with 8 degrees of freedom. Gated
observations are listed in `optimization.json`.

### 8.4 Solver (`lib/estimation/lm_solver.dart`)

Levenberg–Marquardt on the manifold. Normal equations `(H + λ D) δ = −g`
with Marquardt damping `D = diag(H)` (floored at 1e-9). Odometry links only
consecutive keyframes, so the pose block `H_pp` is block-tridiagonal (6×6
blocks). The solver eliminates the poses: block Thomas elimination solves
`H_pp [a | B] = [−g_p | H_pm]` in O(n) for all right-hand sides at once,
then the small dense marker system (Schur complement)

```
(H_mm − H_mp B) δ_m = −g_m − H_mp a,     δ_p = a − B δ_m
```

is solved by Cholesky (6 × markers unknowns). Building `H` throws if a
factor links two non-consecutive poses, so the structure is checked, not
assumed. Cost per iteration grows linearly with the number of keyframes.

λ starts at 1e-4, × 10 on a rejected step (at most 12 tries), ÷ 10 on an
accepted one. Stop when the cost decrease is below 1e-6 × cost (Ceres'
default function tolerance) or after 100 iterations.

Gauge: mapping mode fixes `X_0` (W is the first keyframe's gravity-aligned
frame, section 7); anchoring and relocalization fix W through the markers.

### 8.5 Modes and initialization (`lib/estimation/pose_graph.dart`)

| Mode | Fixed | Marker factors | Start |
| --- | --- | --- | --- |
| mapping | `X_0` | free `L_i` | incremental mapper (below) |
| anchoring | nothing | free `L_i` + priors from the survey | first fix |
| relocalization | all `L_i` (saved map) | pose only | first fix |

**First fix** (anchoring, relocalization): the first keyframe with an
accepted detection of a known marker gives `wTv` by the rule of section 9.2;
the odometry chain is carried into W from it (`wTc_k = wTv · vTc_k`).

**Incremental mapper** (`IncrementalMapper`, mapping mode). Starting the batch
solve from ARKit's chained odometry fails on a drifting walk: after a lap
the drift (tens of cm, a few degrees) puts a re-seen marker hundreds of
pixels from its first-sight position and LM settles in a local minimum
(simulation: 60 cm RMSE, 1,500 px residuals). The mapper instead adds
keyframes in time order: propagate the last estimate with odometry; place a
new marker at first sight; when a placed marker is seen again after
≥ 8 s (`loopMinGapS`), log a loop closure (predicted vs stored marker
position), re-place the keyframe from that marker's PnP pose and re-solve
everything so far. Detections of not-yet-placed markers wait until the
marker is placed. Its result is the batch start; the same class is the
incremental (live) mode of spec WP5, run during a recording by
`LiveMapper` (section 10.3).

The loop closes at the first **accepted** detection of a return, however
many ambiguous views came first (`LoopTracker`). The first version
counted ambiguous views as "seen", which restarted the 8 s clock: in the
device recording loop1 (2026-12-06) markers 1 and 2 came back after 30 s,
were ambiguous for 2.7 s, then accepted, and no loop closure was found.
With the fix the same recording closes two loops (residuals 3.4 cm and
1.2 cm: ARKit's drift after a 12.7 m lap).

### 8.6 Gyro check (`lib/estimation/gyro_check.dart`)

For each odometry edge, the gyroscope is integrated between the two
keyframe times (sample and hold, bias from the IMU rest window or zero),
rotated into camera axes (`R_ci · R · R_ciᵀ`, `R_ci = appleCameraFromDevice`)
and compared with ARKit's relative rotation. The edge is flagged when the
angle between them exceeds `1° + 0.3°/s × Δt`; a flagged edge's σ is
multiplied by 10. On the simulator a 4° ARKit jump gives 4.08°; every other
edge stays ≤ 0.15°.

### 8.7 Session step (`lib/estimation/session_optimizer.dart`)

Session screen → **Optimize** runs Build map if needed, then the gyro check
and the pose graph (mapping mode) in an isolate, and writes:

- `results/traj_optimized.csv`: `kf,t_us,tx,ty,tz,qx,qy,qz,qw,shift_from_arkit_m`;
- `results/map.json`: the optimized map (`method: pose_graph_mapping`); the
  first-sight map is kept as `results/map_first_sight.json`;
- `results/optimization.json`: iterations, costs, time, gated observations,
  loop closures, gyro check, shift from ARKit, the configuration.

Save map then saves the optimized map.

## 9. Anchoring and relocalization (WP6)

Files: `lib/evaluation/ground_truth.dart`, `lib/estimation/relocalizer.dart`,
`lib/services/live_relocalization.dart`; the modes themselves are in the
pose graph (section 8.5).

### 9.1 Ground truth of a room

`ground_truth/<room>.json` (in the app's Documents folder; format
`vslam-ground-truth` v1, written by hand from a tape-measure survey, how in
`docs/EXPERIMENTS.md`). W is the room frame: origin at a floor corner, x and
y along two walls, z up. Each marker is either

- on a wall: `center_m` [x, y, z] and `facing_deg`, the heading of its
  outward normal from +x toward +y. The pose follows spec 4.3: z = normal
  `(cos f, sin f, 0)`, y = up, x = y × z. A marker taped upright on a wall is
  fully described by these four numbers; or
- anything else: a full `pose` {t, q} as in map files.

`checkpoints`: named floor points `position_m` [x, y] (z = 0) or [x, y, z],
for WP8's checkpoint error. `GroundTruthStore` lists, loads and saves the
files. Tested by reproducing every simulated wall marker exactly from centre
and facing.

### 9.2 Fix from one detection

From an accepted detection of a known marker in a frame with ARKit pose
`vTc`:

```
wTc  = wTm · (cTm)⁻¹
R_wv = yaw part of R_wc · R_vcᵀ          (projectToYaw)
t_wv = t_wc − R_wv · t_vc
```

Only yaw is kept because W and V are both gravity aligned and ARKit's
gravity is better than one PnP tilt. The translation is set so the camera
stays at the position the marker gives: dropping the tilt then rotates about
the camera. (Projecting `wTc · vTc⁻¹` as a whole rotates about V's origin,
which can be metres from the camera: in the simulation that put the first
fix 8.9 cm off instead of 4.7 cm.) When a frame shows several known markers,
the closest is used. The batch first fix (section 8.5) uses the same
function.

### 9.3 Relocalization

**Live** (`Relocalizer`, `LiveRelocalization`): the recording settings name
a saved map (`maps/<room>.json`, stored as `map_room` in the session's
settings). The live marker overlay passes each detected frame on; before the
fix nothing is shown; at the first accepted detection of a mapped marker the
fix is made, then `wTc = wTv · vTc` follows ARKit. A line under the
recording bar shows "looking for a mapped marker", then "located after
t s from ID i", the position and heading in W, and a check: the distance
between the tracked pose and the pose from the latest detection of a mapped
marker (it does not move the fix). Time to first fix counts from Start (from
choosing the map when not recording).

**Batch** (session screen → Optimize → Relocalization: <room>): markers held
fixed at the map's poses, keyframe poses optimized (section 8). Time to first
fix is computed by replaying every saved frame with its detections through
the same `Relocalizer` (`firstFixTiming`), from the first frame (Start) and
from the first frame ARKit tracked; written to `optimization.json`
(`first_fix`) and shown on the card. The live value can be a frame or two
later, because the overlay skips frames while it is busy.

### 9.4 Anchoring

Session screen → Optimize → Anchoring: <room>: marker poses start at the
ground-truth file's values with priors of 5 mm and 0.5° (section 8.2), so W
is the tape-measured room frame and the results can be compared with the
checkpoints directly. The saved `map.json` says which file W came from.

In both modes the "vs ARKit" row compares with ARKit's trajectory carried
into W by the first fix (`wTv · vTc_k`).

## 10. Map view, processing and diagnostics (WP7)

### 10.1 Map view (`lib/mapping/map_view_data.dart`, `lib/widgets/map_painter.dart`, `lib/screens/map_screen.dart`)

Top-down view of W: x to the right, y up the screen, z ignored. Drawn:

- trajectories, one per layer, each switchable: **Optimized** (solid,
  primary colour), **ARKit only** (dashed, grey), **IMU only** (dashed;
  hidden at first because dead reckoning diverges to tens of metres and
  would shrink everything else), **Live** (during a recording); start dot,
  end square; the chip shows each path's length;
- markers: a bar along the face, a tick toward the facing direction (the
  heading of the marker's z axis) and the ID; a square for a marker lying
  flat;
- the live camera (dot and viewing direction), the W origin, a scale bar
  (1, 2 or 5 × 10ⁿ, at most 30 % of the width) and W's axes.

Pinch to zoom about the fingers, drag to pan, double-tap or "Fit all" to fit
everything visible; tap a marker (24 px) for its position, facing, normal
elevation and observation counts. Turning a layer on refits the view.

Data (`loadSessionMap`): `traj_optimized.csv` and the optimized `map.json`
when Optimize has run, else the Build map results; `traj_arkit.csv` and
`traj_imu.csv` (in the mapping frame W0 of the baselines) are carried into
the run's W with `w_T_mapping_w` from `optimization.json` (identity in
mapping mode, `wTv · (w0Tv)⁻¹` from the first fix otherwise). The notes under
the map give the mode, iterations, final cost and where W comes from.

### 10.2 Processing screen (`lib/screens/process_screen.dart`)

Session screen → Optimize opens it:

- mode: Mapping, Anchoring (with a ground-truth file from
  `ground_truth/`), Relocalize (with a saved map from `maps/`; preselected
  when the recording relocalized against that map); a mode without files is
  disabled and the screen says what it needs;
- **Marker observations** on/off: off runs the pose graph without marker
  factors (`optimizePoseGraph(useMarkers: false)`): mapping mode then equals
  ARKit odometry, anchoring and relocalization use one detection for the
  first fix and odometry after it. For comparison; `map.json` then gets the
  first-sight map (mapping) or the known markers (other modes), so the map
  file always matches the trajectory's frame;
- **Gyroscope check** on/off;
- progress: the current stage (marker detection with a progress bar,
  gyroscope check and pose graph, writing results) and the elapsed time.

The result goes back to the session screen's card; **Map** opens 10.1.

### 10.3 Live incremental mapping (`lib/estimation/live_mapper.dart`, `lib/services/live_mapping.dart`)

While recording, every frame the marker overlay detected goes through the
same `KeyframeSelector` as Build map; each keyframe goes to an
`IncrementalMapper` (section 8.5) with the calibrated intrinsics. Between
re-optimizations the newest keyframe is placed by ARKit odometry from the
previous estimate; the current camera pose is the last keyframe's estimate
moved by ARKit's motion since. Fed the frames of a saved session, it gives
the same keyframes and poses as the batch incremental pass (to 1e-9 m,
`test/live_mapping_test.dart`). Differences from batch: no gyroscope check
(the live path keeps no IMU samples between keyframes), and only frames the
overlay detected on are offered (it skips frames while busy).

Re-optimizations run on the UI isolate. In the simulation (149 keyframes,
8 markers) the longest took 49 ms on the Mac; the phone's time is a device
check.

Camera screen → map icon opens the **Live map**: the incremental estimate
and ARKit's keyframe poses in the recording's mapping frame, or, when a map
was chosen for relocalization (section 9.3), that map's markers and the
relocalized track in its frame. It refits as it grows until the person
zooms or pans.

### 10.4 Diagnostics

Camera screen → heart icon. Besides the camera and IMU rows: markers in the
latest detected frame (accepted IDs; rejected IDs with the reason),
detection rate on live frames and time per frame, the live graph (keyframes,
markers, loop closures, last re-optimization: time, iterations, final cost),
the camera–IMU time offset from the latest IMU alignment of any session,
and the latest Optimize of any session (time, iterations, final cost, mode).

## 11. Evaluation and export (WP8)

### 11.1 Checkpoint visits (`checkpoints.csv`)

While recording, the **Checkpoint** button (under the recording bar) asks
which floor checkpoint the camera is over (names from the ground-truth
files, or typed) and appends `t_us,name` to the session's
`checkpoints.csv`, with `t_us` the latest camera frame on the sensor clock.
The person holds the phone pointing straight down with the tape cross in
the middle of the view, so the camera's horizontal position is the
checkpoint; errors are measured in x, y only (the camera is above the
floor).

### 11.2 Pose at any time (`poseAt`, `lib/evaluation/metrics.dart`)

Trajectories are known at keyframes. The pose at time t is the latest
keyframe k at or before t (the first one before the first keyframe), moved
by ARKit's relative motion from k to the frame nearest t:
`wTc(t) = X_k · (vTc_k)⁻¹ · vTc(t)`. The same is used for all three
trajectories, so they are compared at the same instants.

### 11.3 Into the ground-truth frame

Anchoring runs are already in the room frame. Mapping and relocalization
runs are put into it by the yaw-and-translation fit of the run's markers to
the surveyed ones (both frames are gravity aligned):
`yaw = atan2(Σ e'ₓt'ᵧ − e'ᵧt'ₓ, Σ e'ₓt'ₓ + e'ᵧt'ᵧ)`, `t = c_t − R(yaw)·c_e`
(primes: minus centroids). With at least two common markers. Because the
fit uses those markers, the marker errors of such a run show the map's
shape error, not where it was placed. The ARKit and IMU baselines go
through the run's `w_T_mapping_w` first, then the same fit.

### 11.4 Metrics (`lib/evaluation/session_metrics.dart`)

Per trajectory (optimized, ARKit only, IMU only):
- path length; start–end gap (3-D and horizontal) and drift per metre =
  gap / optimized path length (meaningful when the walk ends where it
  started, the closed-loop experiment);
- checkpoint error: horizontal distance at every marked visit (RMS, mean,
  median, max);
- heading error: |heading of the optical axis − reference| at keyframes
  that see a surveyed marker, the reference being the survey pose · PnP
  (`wTm · cTm⁻¹`); skipped when the camera points nearly straight up or down.

Per run: marker-loss stretches (`markerGaps`: from one frame with an
accepted marker to the next, or the recording's ends; at least 1 s;
duration and ARKit distance walked); rejected detections; marker position
and orientation error against the survey;
loop-closure count and residuals; time to first fix (from the first frame
and from ARKit tracking) and the shift at the fix; detection rate (frames
with an accepted marker / frames with an image) and detection time per
frame (`detections.json`); optimization time, iterations, final cost,
gated observations.

Files: `results/metrics.json` (the latest run, in full) and
`results/metrics.csv` (`run,session,label,metric,trajectory,value,unit,n`,
one block appended per run, so runs with other settings can be compared).
The run label (`OptimizationRun.label`) says the settings, e.g.
`mapping · markers 0+2+4 · gyro off` (no commas: it is a CSV field).

### 11.5 Room survey screen (`lib/screens/survey_screen.dart`)

Sessions list → ruler icon. Markers are entered as centre + wall (the four
walls of a rectangular room give facing 0°, 90°, 180°, 270°), checkpoints
as x, y; decimal commas accepted. `checkSurvey` blocks impossible values
and warns about doubtful ones; saving writes `ground_truth/<room>.json`.

### 11.6 Marker subset, results screen, export

Processing screen: chips of the accepted marker IDs (tap to leave one out;
at least one stays) → `markerIds`, which filters the detections before
keyframes, baselines and the graph (sparse vs dense on one recording), and
"Evaluate against ground truth" (None, or a survey; follows the anchoring
survey). The session screen's **Results** shows the latest run per
trajectory and a table of all runs of the session; its share button sends
`metrics.csv` and `metrics.json`. The sessions list's table icon shares
every session's rows in one `all_metrics.csv`.

### 11.7 Memory and power (`lib/services/resource_monitor.dart`)

`ResourceMonitor` samples the native `resources` call once a second:
app memory (`phys_footprint`), battery level (1 % steps), charging,
thermal state and Low Power Mode. A recording writes the summary to
`resources.json`; a processing run measures itself. Peak and mean memory,
battery used (and per hour for runs of 60 s or more) and the highest
thermal state go into `metrics.csv` and the diagnostics panel.

## 12. Implemented, configured, reused

| Component | Status | Notes |
| --- | --- | --- |
| ARKit world tracking (VIO) | reused, configured | gravity alignment, autofocus off; used only as odometry |
| CoreMotion IMU at 100 Hz | configured | read directly in Swift; units and sign documented above |
| Frame reduction, intrinsics rescaling, JPEG | implemented (Swift) | box filter, ImageIO encoder |
| Timestamp unification | implemented | one boot-epoch offset for all streams |
| Dataset format, writer, reader, replay | implemented (Dart) | `lib/dataset/` |
| Sessions list, detail, export | implemented (Dart) | export uses `archive` (zip) and `share_plus` |
| File locations | reused | `path_provider` |
| Chessboard detection, calibration | reused (OpenCV via `dartcv4` 2.3.1), configured | flags in 5.1 |
| Board generator | implemented | `tools/make_board.dart` |
| Time offset and camera–IMU rotation | implemented (Dart) | `lib/calibration/imu_alignment.dart` |
| ArUco detection, sub-pixel corners, IPPE PnP | reused (OpenCV via `dartcv4`), configured | `DICT_4X4_50`, `CORNER_REFINE_SUBPIX`, `SOLVEPNP_IPPE_SQUARE` |
| Rejection rules, reprojection RMS, detections file | implemented (Dart) | `lib/vision/`, thresholds in `lib/estimation/config.dart` |
| Live marker overlay | implemented (Dart), ARKit `displayTransform` reused | `lib/widgets/marker_overlay.dart` |
| Marker sheet generator | implemented | `tools/make_markers.dart`, hand-written PDF |
| Keyframe selection, odometry edges | implemented (Dart) | `lib/estimation/keyframe_selector.dart`, thresholds in `SlamConfig` |
| Baseline 1 (ARKit chained odometry) | implemented (Dart) | `lib/estimation/baselines.dart` |
| Baseline 2 (IMU dead reckoning, rest biases) | implemented (Dart) | `lib/estimation/imu_propagator.dart` |
| First marker map, map files | implemented (Dart) | `lib/mapping/marker_map.dart` |
| Odometry, marker and prior factors, analytic Jacobians | implemented (Dart) | `lib/estimation/factors.dart`, checked against central differences |
| Levenberg–Marquardt, Huber, block-tridiagonal + Schur solve | implemented (Dart) | `lib/estimation/lm_solver.dart`; no solver library (none in Dart) |
| Pose graph, modes, gating, incremental mapper, loop closures | implemented (Dart) | `lib/estimation/pose_graph.dart`, thresholds in `SlamConfig` |
| Gyro check | implemented (Dart) | `lib/estimation/gyro_check.dart` |
| Evaluation metrics, checkpoint visits, results screen, CSV export | implemented (Dart) | `lib/evaluation/metrics.dart`, `lib/evaluation/session_metrics.dart`, `lib/screens/results_screen.dart` |
| Optimize step, result files | implemented (Dart) | `lib/estimation/session_optimizer.dart`, `Isolate.run` |
| Ground-truth file, store | implemented (Dart) | `lib/evaluation/ground_truth.dart`, format in `EXPERIMENTS.md` |
| Relocalization fix, live relocalization, time to first fix | implemented (Dart) | `lib/estimation/relocalizer.dart`, `lib/services/live_relocalization.dart` |
| Top-down map view, pinch zoom, marker details | implemented (Dart) | `lib/widgets/map_painter.dart` (CustomPainter, gestures), `lib/screens/map_screen.dart` |
| Processing screen, markers on/off | implemented (Dart) | `lib/screens/process_screen.dart` |
| Live incremental mapping, live map | implemented (Dart) | `lib/estimation/live_mapper.dart`, `lib/services/live_mapping.dart` |
| Extended diagnostics | implemented (Dart) | `lib/widgets/diagnostics_panel.dart`, `lib/services/latest_results.dart` |
| Room simulator for tests | implemented (Dart, tests) | `test/support/simulator.dart`, uses OpenCV's IPPE through the app |
