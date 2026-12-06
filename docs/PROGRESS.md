# Progress

Read with `docs/SPEC.md`. A new session continues from these two files
(and `docs/HANDOFF.md`, written for the teammate taking over).

Branch: `iphone-slam` (local, not pushed). Toolchain: Flutter 3.47.9 / Dart
3.13.7 (`~/development/flutter`), the version the repo was created with.

## Starting state (commit `df030f6`, 2026-11-11)

- `flutter analyze`: no issues. `flutter test`: 15 tests pass.
- `flutter build ios`: could not run at first, Xcode was not installed on
  this Mac (only the Command Line Tools). Xcode 27.2 (27B52) was then
  installed and selected; the first build check is under WP1 below.
- Spec vs code, found when reading the code:
  - `docs/SPEC.md` and `docs/IE415_handout.pdf` were not in the repo; added
    on this branch.
  - Camera and IMU did not share one clock offset: `ArPlugin.swift` and
    `sensors_plus` each computed `Date() − systemUptime` at different moments.
  - `sensors_plus` `gameInterval` gives 50 Hz, not the ~100 Hz the spec wants.
  - ARKit poses are throttled to 30 Hz in `ArPlugin.swift` (kept).
  - Frames were skipped while the previous one was converting, and the 0.1 s
    selection skipped to the 7th ARKit frame about half the time (≈ 8.6 Hz).

## Section 9 checks (by reading source / documentation)

| Item | Result |
| --- | --- |
| `sensors_plus` 7.1.1 timestamps | `CMLogItem.timestamp` + its own boot offset (not wall clock at receive) |
| `sensors_plus` rate | `gameInterval` = 20 ms → 50 Hz |
| Accelerometer convention | `sensors_plus` reports `−acceleration × 9.81`: +9.81 on the up axis at rest. Kept (with 9.80665) in our own CoreMotion reader. Device confirmation: check 1.3 |
| ARKit autofocus | `ARWorldTrackingConfiguration.isAutoFocusEnabled` (iOS 11.3+), default on; set to false |
| ARKit image / intrinsics | `camera.intrinsics` is for `camera.imageResolution`, the size of `capturedImage` (Apple docs). Actual size per device: check 1.1 |
| `dartcv4` 2.3.1 (for WP3) | modules `calib3d`, `objdetect`, `aruco` are opt-in under `hooks: user_defines: dartcv4: include_modules:`; ChArUco detector and board are bound; `SOLVEPNP_IPPE_SQUARE`, `solvePnP`, `calibrateCamera`, `findChessboardCorners` bound; iOS build uses CMake with the Xcode generator (CMake not installed yet) |
| Package versions | path_provider 2.1.6, share_plus 13.3.1, archive 4.6.0 all accept Dart 3.13 / Flutter 3.47 |

## Work packages

### WP1 dataset recorder and replay: done, device checks passed

Done:
- Swift: 960×720 frames (integer box filter, intrinsics rescaled), native
  grayscale JPEG (quality 0.95), autofocus off, 10 Hz frame selection fixed,
  CoreMotion accelerometer + gyroscope at 100 Hz on the same timestamp offset
  as the frames (`vslam/imu`), `deviceInfo` method.
- Dart: `lib/dataset/` (event types and `SensorSource`, writer, reader,
  replay, live source, recorder, store), recording settings, sessions list and
  detail screens (open, rename, export as zip through the share sheet,
  delete).
- Docs: `DESIGN.md` (acquisition and dataset sections), `DEVICE_CHECKS.md`
  (WP1), `EXPERIMENTS.md` (recording part).

Checks:
- `flutter analyze`: no issues.
- `flutter test`: 35 tests pass (15 existing + 20 new: SE(3) and camera
  model, dataset round trip of every field, replay order and counts, rates,
  frame-gap counting, recorder, live controller to disk, store
  list/rename/zip/delete/settings, two widget tests of record → list →
  detail → rename → delete).
- `flutter build ios --debug --no-codesign`: passes (Xcode 27.2, iOS SDK
  27.2, 2026-11-11), no compiler warnings or errors from our Swift code. The
  Swift changes (CoreMotion stream, JPEG encoder, autofocus setting) compile.
- Device checks (iPhone 15, `iPhone15,4`, iOS 26.2.1, release build, 2026-11-12):
  - First short session `2026-11-12_08-48-35_run` (9.50 s, hand-held), from
    the session screen: image 960×720 from 1920×1440, JPEG q 0.95;
    intrinsics fx 722.0 fy 722.0 cx 481.4 cy 361.6; 95 frames at 10.0 Hz,
    0 gaps, 0 without image; 286 ARKit poses, all tracked, 30.0 Hz;
    accelerometer and gyroscope 952 each at 100.5 Hz; frames span 9.40 s,
    IMU 9.47 s, IMU starts 0.02 s after the first frame. Live frame-rate tile
    showed 10.1 Hz.
  - 1.1: passes on these numbers (size, rate, device row).
  - 1.2: passes (label `wp1-static`, Calibration / alignment, 15.0 cm, kept
    after force-quit).
  - 1.3 (`2026-11-12_09-01-42_wp1-static`, phone flat, screen up, top end over
    the table edge): 60.37 s; 604 frames at 10.0 Hz, 0 gaps, 0 without image;
    1811 poses, all tracked, 30.0 Hz; accelerometer 6062 and gyroscope 6061
    at 100.5 Hz; frames span 60.32 s, IMU 60.33 s, IMU starts 0.03 s after the
    first frame. From the exported `imu.csv`: acc mean (0.285, 0.165, 9.851)
    m/s², std ≈ 0.007 on each axis, so +g on +z with the screen up: the
    specific-force sign is confirmed. The 0.33 m/s² in x/y is ≈ 1.9° of tilt
    or bias. Gyro means within 0.002 rad/s, std 0.0009, all samples within
    ±0.022 rad/s. Zip contents as expected (604 JPEGs, 960×720, empty
    `results/`). Passes.
  - Finding: the intrinsics are **not** constant within a session even with
    autofocus off and the phone still. In the static run fx = fy ranged
    721.334–721.439 (57 distinct values), cx 477.538–477.616, cy
    361.473–361.553, i.e. about 0.1 px. Between sessions fx was 722.0 (first
    run) and 721.4. Check 1.4's expectation "fx identical on every row" was
    wrong; it now asks for the range. Per-frame intrinsics are stored, so
    nothing is lost; whether to use ARKit's per-frame values or one
    calibrated set is decided in WP2.
  - 1.4 (`2026-11-12_09-05-51_wp1-walk`, hand-held walk with a near/far
    look): 60.44 s; 604 frames at 10.0 Hz, 0 gaps, 0 without image; 1812
    poses, all tracked, 30.0 Hz; accelerometer and gyroscope 6067 each at
    100.5 Hz; IMU starts 0.01 s before the first frame; ARKit path length
    5.73 m. First frame sharp. From the exported `frames.csv`: every frame
    tracked; fx = fy 721.270–721.635 (spread 0.37 px), cx spread 0.33 px,
    cy spread 0.41 px: no refocusing. Passes.
  - 1.5: export by AirDrop works for both sessions; unzipped walk folder has
    `meta.json`, `frames.csv`, `arkit_poses.csv`, `imu.csv`, 604 gray
    960×720 JPEGs in `frames/` and an empty `results/`. Finder: phone →
    Files shows VSLAM with the `sessions` folder. Rename: `wp1-walk` →
    `2026-11-12_09-05-51_wp1-walk-renamed` (date-time prefix kept). Delete:
    the accidental 5-frame session `2026-11-12_09-00-47_wp1-static` asked
    for confirmation and left the list. (Its absence in the Files app was
    not checked separately.) Passes.
  - WP1 device checks 1.1–1.5: **all pass** (2026-11-12). Kept zips:
    `2026-11-12_09-01-42_wp1-static.zip`, `2026-11-12_09-05-51_wp1-walk.zip`
    (exported before the rename; outside git). Not found on the Mac on 2026-11-19
    (Downloads, Desktop, Documents, Spotlight); the sessions themselves are
    on the phone unless deleted there.
  - Fixed after this run: the session screen printed a negative "before"
    time when the IMU started after the first frame; it now says before or
    after.

Bugs the widget tests caught and fixed: rename dialog disposed its text
controller during the closing animation; the sessions list called `setState`
with a closure returning a Future.

### WP2 calibration, IMU timing and alignment: done, device checks passed

Done:
- `dartcv4` 2.3.1 added (CMake 4 via Homebrew). Modules in `pubspec.yaml`:
  imgproc, imgcodecs, calib3d, features2d, flann, objdetect, aruco.
  `include_modules` **replaces** the default list (`hook_helpers/
  user_defines.dart`), so imgproc and imgcodecs must be listed; without them
  `imdecode`/`imencode` are missing at run time (the first test run showed
  this; the iOS build still passed). Signatures used (`findChessboardCorners`,
  `cornerSubPix`, `calibrateCamera`, `imdecode`, `Mat.fromList` needs
  doubles) were read in the package source.
- Board: chessboard 9 × 6 inner corners, 25 mm, `tools/make_board.dart` →
  `docs/calibration_board.svg` (true scale, 100 mm ruler). Pulled forward from
  WP3; WP3 adds the markers.
- Calibration sheet (grid icon on the home screen, `lib/widgets/
  calibration_panel.dart`): 15–20 views, coverage, OpenCV with
  `USE_INTRINSIC_GUESS | ZERO_TANGENT_DIST | FIX_K3`, RMS, OpenCV vs ARKit
  table, saved to `Documents/calibration.json`.
- Time offset and camera–IMU rotation (`lib/calibration/imu_alignment.dart`,
  session screen → IMU alignment → `results/imu_alignment.json`), compared
  with Apple's axes. Method in `DESIGN.md` 5.2.
- Docs: `DESIGN.md` section 5 and table, README status, `DEVICE_CHECKS.md` WP2
  (step by step).

Checks (2026-11-16):
- `flutter analyze`: no issues. `flutter test`: 47 pass (35 before + 12 new),
  run twice. `flutter build ios --debug --no-codesign`: passes.
- OpenCV loads under `flutter test` on macOS, so detection and calibration
  are tested on the Mac, not only on the device.
- Synthetic calibration (board rendered through fx 721.4, cx 477.6, cy 361.5,
  k1 0.08, k2 −0.15; 10 views, JPEG q 95): every corner within 0.5 px;
  result RMS 0.101 px, fx = fy 722.7 (+0.18 %), cx 477.6, cy 361.6, k1 0.079,
  k2 −0.147.
- Synthetic alignment: offsets +23, −41, +7.5, +15 ms recovered within 1.5 ms,
  rotation within 0.5°. The first version used only rate magnitudes and was
  off by 1.7–2.5 ms; the test motion also had abrupt axis switches. Fixed by
  a vector-residual refinement and a smooth test motion (thresholds unchanged).
- Test fixes that were test errors, not code changes: one rendered view put
  part of the board outside the image (u −28…744, v 133…827), moved from 0.30
  to 0.38 m.
- Seen once, not reproduced in two further full runs: `dataset_test` "a
  second session started in the same second" failed in tearDown with
  "Directory not empty" while OpenCV was compiling in parallel. WP1 test,
  unchanged; watch for it.
- Apple axes: `ARCamera.transform` text read 2026-11-16 (x from the front
  camera toward the Home button, z out of the screen side). Core Motion's
  axes are only an image on the `CMMotionManager` page that would not load;
  device +z out of the screen is confirmed by check 1.3.

Device checks (iPhone 15, release build, 2026-11-16):
- 2.0: `flutter run --release` installs; grid icon present, "SLAM tracking".
  First attempt failed with "No supported devices" (phone not connected /
  unavailable in `devicectl`); fine after reconnecting.
- Found on the device and fixed: the number pad covered the whole sheet
  (no Done key, field hidden), the size went back to 25.0 mm after closing
  the sheet (3 views captured at 25.0 were undone), a tap on the camera view
  closed the sheet. Commits `58875e7`, `71f1331`, `a0fa3a6`.
- 2.1: printed with the printer scaling the page: 10 squares = 206 mm, square
  20.6 mm (≈ 82 % of the nominal 25 mm). Used as printed; the square size
  does not enter fx, fy, cx, cy, k1, k2. Ruler line not reported.
- 2.2: 18 views (3 head-on, 4 tilted, 4 corners, 4 edges, 3 rolled), all 54
  corners each, coverage 92 %, square 20.6 mm. Close views were blurred
  (fixed focus since WP1), so no view closer than ≈ 35 cm.
  Result: **RMS 0.467 px**; OpenCV fx 716.5, fy 714.8, cx 473.0, cy 357.4,
  k1 0.0715, k2 −0.1411; ARKit mean fx = fy 721.3, cx 478.5, cy 360.7;
  differences −4.8, −6.5, −5.4, −3.2 px (fx −0.67 %, fy −0.90 %).
  Passes (RMS < 0.5, focal within 1–2 %, principal point within a few px);
  RMS is near the limit, a stiffer board would likely lower it.
- 2.3 first run (`2026-11-16_14-26-21_wp2-rotation`): 27.46 s; 275 frames at
  10.0 Hz, 0 gaps; 822 poses, all tracked, 30.0 Hz; acc and gyro 2756 each at
  100.5 Hz. IMU alignment: R_ci rows (−0.001 −1.000 0.001 / −1.000 0.001
  0.001 / −0.001 −0.001 −1.000), **0.10° from Apple's axes**; offset 0.3 ms;
  residual 0.007 rad/s RMS, **also 0.007 at zero offset**; 498 pairs; mean
  rate 0.20 rad/s.
  Reading: the rotation confirms `appleCameraFromDevice` on the device
  (including the Core Motion axes that could not be read from Apple's
  illustration). The offset is not resolved by this run: the motion was
  slow (0.20 rad/s mean, expected > 1 rad/s), and the residual does not
  change with the offset; it says only that there is no large offset.
  Caveat for the report: ARKit's orientation is itself fused with this
  gyroscope through Apple's factory camera–IMU calibration, so the
  agreement checks our conventions and the shared clock rather than giving
  an independent extrinsic calibration.
- 2.3 second run: skipped (user's time). Not needed downstream: the gyro
  check compares rotations between keyframes ≥ 0.25 s apart, where an offset
  of a few ms is negligible. The estimator uses offset 0 with R_ci =
  `appleCameraFromDevice` (or the measured R_ci, 0.10° apart).
- WP2 device checks: **done** (2026-11-16): 2.0, 2.1, 2.2 pass; 2.3 passes for
  the rotation, the offset is bounded only ("no large offset").

### WP3 ArUco detection and pose: done, device check passed

Done:
- `lib/vision/aruco_detector.dart`: OpenCV `ArucoDetector`, `DICT_4X4_50`,
  `CORNER_REFINE_SUBPIX`; `solvePnPGeneric` with `SOLVEPNP_IPPE_SQUARE`
  (both solutions); runs in a background isolate. Behind a `MarkerDetector`
  interface so UI tests can use a fake.
- `lib/vision/marker_observation.dart`: object points (spec 4.3), reprojection
  RMS with our camera model, the four rejection rules of spec 4.4 plus "no
  pose", `detections.csv` row format and parser.
- `lib/estimation/config.dart`: `SlamConfig` with the detection thresholds
  (20 px, 65°, 2 px, ambiguity 2 × max(best, 0.5 px), corner σ 0.5 px).
  Later packages add their parameters here.
- `lib/vision/session_detection.dart`: intrinsics choice, detection over every
  frame of a saved session → `results/detections.csv` + `detections.json`;
  session screen → **Detect markers**.
- `lib/widgets/marker_overlay.dart`: live outlines, IDs, distances and
  rejection reasons on the camera view; status line with marker side,
  intrinsics source, count and detection time. Pixel → view mapping from
  ARKit's `displayTransform(for: .portrait, viewportSize:)`, now sent by
  `ArPlugin.swift` with each frame (`disp`), with a Dart fallback.
- `lib/vision/marker_sheet.dart`, `tools/make_markers.dart` →
  `docs/markers_4x4_50_ids0-9.pdf` (A4, one ID per page, 150 mm, TOP mark,
  100 mm ruler, instructions to measure the printed side and enter it).
- Docs: `DESIGN.md` section 6 and table (now section 7), README status,
  `DEVICE_CHECKS.md` WP3.

API checks (read in the source before use): dartcv4 2.3.1 `ArucoDetector.create`,
`detectMarkers` → `(VecVecPoint2f, VecI32, VecVecPoint2f)`,
`ArucoDetectorParameters.cornerRefinementMethod` setter (the enum is not
bound: SUBPIX = 1 read in OpenCV 4.13's `aruco_detector.hpp` in the build
tree), `arucoGenerateImageMarker`, `solvePnPGeneric` (C wrapper passes
`reprojectionError` through; we compute RMS ourselves anyway),
`Mat.fromList` with `CV_64FC3` / `CV_64FC2`. OpenCV's own
`solvePnPGeneric` docs give the IPPE_SQUARE point order, which matches spec
4.3.

Checks (2026-11-16):
- `flutter analyze`: no issues.
- `flutter test`: 72 pass (47 before + 25 new).
- `flutter build ios --debug --no-codesign`: passes (Swift `displayTransform`
  change compiles). Two `flutter build ios --release --no-codesign` in a row
  also pass: the link hook wrote the keep-list (137 symbols) and the new
  build phase removed it, so the second build linked normally.
- Detector on rendered markers (calibrated K: fx 716.5, k1 0.0715, k2 −0.1411;
  4 × 4 supersampled ray casting, JPEG q 95): every corner within 0.5 px,
  distance within 1 %, rotation within 2° at 0.4–1.5 m, turned 30–45°, rolled
  up to 170°, near the image corner; also with ARKit K; two markers in one
  image; head-on at 2.5 m → `ambiguous`; 18 px at 6 m → `small`; 72° →
  `angle`. Thresholds were set before the first run and not changed.
- One test failed on its first run and was a test error: the "two markers"
  scene in the session test put marker 8 off-centre (≈ 17°) and turned it
  −30° toward the camera, so it was seen at 13° and correctly called
  ambiguous (RMS 0.04 vs 0.86 px). The scene was changed to turn it away
  (seen at ≈ 47°).
- Rendered-data observation worth knowing for the experiments: head-on views
  are ambiguous already at 1.5 m (13°: alternative RMS 0.86 px), while 30°
  gives a clear winner (1.8 px). Markers should be seen at an angle at least
  sometimes to initialize them; distance is valid either way.

Found and worked around: dartcv4 2.3.1 link-hook bug.
- On AOT builds (`flutter run --release`, `flutter build ios --release`) its
  link hook writes `.dart_tool/hooks_runner/shared/dartcv4/dartcv_keep.txt`,
  a list of symbols the next native build must export. With `aruco` enabled
  it adds the finalizer symbols of *every* module in `contrib.g.dart`
  (freetype, quality, img_hash, ximgproc, xobjdetect), which are not built.
  Every later native build then fails to link ("Undefined symbols
  _cv_freetype_FreeType2_close …"). It hit the first macOS test build of
  WP3 (the file was left by a WP2 release build at 13:35).
- Fix: an Xcode build phase "Clear dartcv4 keep-list" (after Flutter's
  build script) deletes the file, and it was deleted once by hand. Without
  it the library exports everything, which was the behaviour before any
  release build (`treeshake` is off).
- If `flutter test` ever fails with those undefined symbols again, delete
  that file and rerun.
- Also seen: running `dart run tools/make_markers.dart` and `flutter test` at
  the same time makes both fail (they share the OpenCV build folder). Run
  them one after the other.

Device check (iPhone 15, release build, 2026-11-16), user's screenshots:
- 3.0: installs; status line "ArUco 4X4_50 · side 15.0 cm · calibrated K",
  so `Documents/calibration.json` is found and used. Detection 8–11 ms per
  frame on the phone.
- 3.1: page 1 (ID 0) printed at 100 % this time (not 82 %): one cell 25 mm,
  black square 150 mm (6 cells). Ruler line not reported. Side left at the
  default 15.0 cm. Taped on a white sheet on the wall.
- Live overlay: outline on the black square's edges, red dot on the top-left
  corner (next to "ID 0"), ID 0 read correctly; green (accepted) at 1 m,
  orange "ambiguous" at 2 m roughly head-on, as expected (DESIGN 6.3).
- 3.2, distance measured with the tape from the marker centre to the lens:
  **1.006 m at 1.00 m (+0.6 %)**, **2.058 m at 2.00 m (+2.9 %)**. Both within
  3 %; the 2 m result is near the limit (hand-held, tape-to-lens placement
  of about ±1–2 cm is ±0.5–1 % there).
- Discarded attempts: 0.538 m with the page hand-held and curling (distance
  not measured), and 0.928 m with the phone below and to the side of the
  marker over the bed (how 1 m was measured is unknown; it was not the
  straight line to the marker centre). Not used.
- Seen, not a WP3 issue: ARKit showed "Relocalizing" / limited with 0 of 76
  poses tracked during the 1 m and 2 m screenshots (plain wall). Marker
  detection does not use ARKit's pose; recordings for WP4 need "SLAM
  tracking", i.e. a textured scene and a slow start.
- WP3 device check: **passes** (2026-11-16).

### WP4 keyframes, baselines, first map: done, device check passed

Done:
- `lib/estimation/keyframe_selector.dart`: `KeyframeSelector` (per frame,
  usable live), reasons first / move / turn / marker, tracking-gap flag;
  `OdometryEdge` `Z_k = vTc_k⁻¹ · vTc_k+1`.
- `lib/estimation/imu_propagator.dart`: state `[p, v, q, b_a, b_g]`,
  strapdown step (exact for constant ω and constant world acceleration),
  rest-window search and bias estimation.
- `lib/estimation/baselines.dart`: W from the first keyframe
  (`worldFromVio`), baseline 1 by chaining odometry, baseline 2
  (`runImuBaseline`), IMU-vs-ARKit distance at fixed horizons.
- `lib/mapping/marker_map.dart`: first-sight map `wTm = wTc_k · cTm`,
  `MarkerMap` JSON (format `vslam-marker-map` v1), `MapStore`
  (`maps/<room>.json`). (Spec 8 lists `marker_map` and `map_store` as two
  files; they are one small file here.)
- `lib/estimation/session_baselines.dart`: the session step, writes
  `results/traj_arkit.csv`, `traj_imu.csv`, `map.json`, `baselines.json`;
  runs detection first when `detections.csv` is missing.
- Session screen: **Build map** (result card) and **Save map** (room name
  dialog). The rename dialog became a general text dialog.
- `SlamConfig`: keyframe 0.25 m / 15° / 0.3 s, usable statuses
  {ok, ambiguous}, g 9.80665, rest window 2 s searched over 15 s, still if
  σ_gyro < 0.03 rad/s and σ_acc < 0.15 m/s².
- `test/support/simulator.dart`: `RoomSimulation` (spec 6 simulator, for
  WP5 too). Named `RoomSimulation` because Flutter's material library
  exports a `Simulation` class.
- Docs: `DESIGN.md` section 7 (method and equations) and table (now 8),
  README status, `DEVICE_CHECKS.md` WP4.

Checks (2026-11-16):
- `flutter analyze`: no issues.
- `flutter test`: 96 pass (72 before + 24 new), run twice (before and after
  the release build).
- `flutter build ios --debug --no-codesign` and
  `flutter build ios --release --no-codesign`: pass; the keep-list file was
  gone after the release build (build phase works).
- Simulator results (synthetic, seeds fixed), two laps ≈ 21.5 m, 135
  keyframes:
  - Perfect odometry, noise-free IMU with biases: baseline 1 equals the truth
    to 1e-9 m through the files; rest window found at the first keyframe,
    biases recovered (b_a within 1e-6, b_g within 1e-9); IMU dead reckoning
    within 0.17 cm of the truth over the whole walk (this checks R_ci, the
    gravity sign and the specific-force convention end to end); all 8
    markers placed, position error mean 0.99 cm, max 2.30 cm, normal
    error mean 2.0°, max 5.1° (thresholds 2 cm / 5 cm / 5° / 10°, set before
    the run).
  - Drifting odometry (1 % scale, 0.24°/m): chained odometry equals
    `wTv · vTc_k`; endpoint 17.1 cm off the truth; all 8 markers placed.
  - Device-like IMU noise (σ 0.02 m/s², 0.002 rad/s): distance to truth
    0.2 cm at 1 s, 3.3 cm at 5.2 s, 21 cm at 10.6 s, 89 cm at 20.5 s,
    2.2 m at 30 s, 5.7 m at 45 s.
- Test errors fixed (code unchanged): the map round-trip test first
  required byte-identical re-saved JSON, but quaternion → matrix →
  quaternion changes the last digit (1e-16), so it now compares poses
  (1e-12); the widget test tapped before a scroll settled and needed to
  scroll a lazily built button into view.

Device check (`DEVICE_CHECKS.md` WP4), in progress:
- 4.0: release build installed over Wi-Fi (`flutter run --release
  --no-resident`); the user reported the status line shows "calibrated K"
  (in text, no screenshot).
- 4.1–4.4 (markers 1–4 printed and taped, ~90 s recording, Build map, Save
  map, export): not done yet. Handed over to a teammate; see
  `docs/HANDOFF.md`.
- 2026-11-19: the plan was for the teammate to continue on his own iPhone.
  2026-12-05: WP4 was finished on the **original** iPhone 15 instead
  (`iPhone15,4`, iOS 26.2.1; its `calibration.json` from 2026-11-16 still
  on the phone), so the "new phone" checks of `HANDOFF.md` section 4 were
  not needed.

Device check, 2026-12-05 (the user did the physical steps; Build map, Save
map and the export were done on the Mac from the session copied off the
phone with `xcrun devicectl device copy from`):
- 4.0: release build installed (after trusting the developer certificate
  in Settings → General → VPN & Device Management); status line "ArUco
  4X4_50 · side 14.2 cm · calibrated K".
- 4.1: markers IDs 0–4 reprinted together; the printer scaled them: black
  square measured 14.1–14.2 cm (one cell ≈ 2.36 cm, ≈ 94 %), so ID 0 from
  WP3 (15.0 cm) was replaced by one from the same print. Side entered as
  14.15; the session stores 0.142 m (the field rounds to 1 mm; 0.4 % at most
  in distances). ID 0–ID 1 tape distance: **not measured** (no tape measure
  available). Markers 0, 1 on one wall; 2, 3, 4 on the next.
- 4.2: session `2026-12-05_12-25-58_wp4-room`: 32.6 s, 326 frames at
  10.0 Hz, 0 gaps; 977 ARKit poses, **all tracked**; accelerometer and
  gyroscope 3273 each. ARKit path 1.89 m, start to end 0.38 m (the user
  mostly turned in place). A 2.7 s false start `2026-12-05_12-25-42_wp4-room`
  (27 frames, ARKit never tracked) is on the phone; not used.
- 4.3 Build map (run on the Mac by `test/device_wp4_test.dart`, the same
  `processSessionBaselines` the session screen calls, with the phone's
  calibration): 107 keyframes (first 1, marker 106, move 0, turn 0), 0
  tracking gaps. **All five markers placed**, nothing unplaced; keyframe
  observations 16 / 26 / 29 / 40 / 47. Map geometry: ID 0–1 1.198 m, 1–2
  0.520 m, 2–3 0.475 m, 3–4 0.427 m; heights z −0.040…+0.033 m (spread
  7.3 cm, all at chest height as taped); every normal within 1.3° of
  horizontal; normals of 0, 1 within 2.2°, of 2, 3, 4 within 5.2°, and the
  two walls 91.1° apart (a room corner).
- **Bug found and fixed (IMU rest window).** The first Build map accepted
  a "still" window 13.2 s in (gyro σ 0.029 < 0.03) and estimated
  b_g = (0.001, −0.090, −0.005) rad/s, 40× the bias seen at rest in check
  1.3. ARKit shows the phone turned 9.5° in that window (0.084 rad/s): a
  slow steady turn has a small σ but a non-zero mean, and the mean was
  taken as bias. Fix: `SlamConfig.imuRestMaxGyroMean = 0.05` rad/s (limit
  on the mean rate's norm, set before the re-run), used by
  `findRestWindow` and `estimateRestBiases`; new unit test with a steady
  0.09 rad/s turn. With it this recording has **no still window** (the
  user started walking at once), so baseline 2 starts at the first
  keyframe with zero biases. IMU vs ARKit: 8 cm at 1.2 s, 16 cm at 2.1 s,
  1.39 m at 5.3 s, 5.97 m at 10.1 s, 28 m at 20 s, 86 m at 32.3 s
  (diverges, as expected). The gyro bias matters for WP5's gyro check;
  future recordings should start with ~5 s held still (EXPERIMENTS.md).
- 4.4: `results/map.json` copied to the phone as `Documents/maps/lab.json`
  (the file Save map → `lab` writes).
- Recording and results kept outside git at
  `~/Documents/IE415/recordings/` on this Mac (with the phone's
  `calibration.json`); also still on the phone.
- Real-data regression test `test/device_wp4_test.dart` (spec 6): replays
  that session through Build map; skips with a message when the folder is
  absent; path override `VSLAM_WP4_SESSION`.
- Checks: `flutter analyze` no issues; `flutter test` 98 pass (96 + the
  steady-turn unit test + the device test).
- WP4 device check: **passes** (2026-12-05), except the tape-measured ID 0–1
  distance (no tape measure; needed later for WP6 ground truth anyway).

### WP5 pose-graph optimizer: done in code, real-data run passed

Done (method and equations: `DESIGN.md` section 8):
- `lib/estimation/factors.dart`: odometry, marker (four corners, with the
  calibrated distortion) and prior factors with analytic Jacobians.
- `lib/estimation/lm_solver.dart`: Levenberg–Marquardt on the manifold,
  Huber (IRLS), poses eliminated by block Thomas elimination (the pose block
  is block-tridiagonal) and a Schur complement on the marker block. No
  solver library: none exists for Dart.
- `lib/estimation/gyro_check.dart`: gyroscope vs ARKit rotation per edge.
- `lib/estimation/pose_graph.dart`: mapping, anchoring and relocalization
  modes; first fix; gating pass; `IncrementalMapper` (loop closures,
  incremental mode) used as the mapping-mode start.
- `lib/estimation/session_optimizer.dart`: the Optimize step; writes
  `results/traj_optimized.csv`, the optimized `map.json` (first-sight map
  kept as `map_first_sight.json`) and `optimization.json`.
- Session screen: **Optimize** button and result card (pose graph, solve,
  gated, loop closures, gyro check, shift vs ARKit, markers). Save map saves
  the optimized map when there is one.
- `SlamConfig`: odometry σ 0.002 m + 0.02 × step and 0.3°, ×10 across a
  tracking gap or a flagged edge; Huber 1.345; gate max(5.1, 3 × median);
  gyro check 1° + 0.3°/s × Δt; anchoring priors 5 mm / 0.5°; loop closure
  after ≥ 8 s; at most 100 LM iterations.
- Simulator additions (backwards compatible): `SimConfig.reference` (the
  spec 4.5 scenario, below), ARKit jump injection, start phase, ellipse
  radii, `copyWith` (second run with another start and heading).
- Tests: `test/factors_test.dart` (every Jacobian against central
  differences, relative error < 1e-6), `test/pose_graph_sim_test.dart`
  (spec 6), `test/optimize_ui_test.dart` (Optimize button end to end), and a
  WP5 case in `test/device_wp4_test.dart` (real data).

Simulation results (spec 6, thresholds fixed in advance; reference scenario:
2.55 × 1.85 m ellipse, two laps ≈ 28 m, 149 keyframes, 8 markers, 1 % scale
and 0.33°/m yaw drift):

| Test | Threshold | Result |
| --- | --- | --- |
| Mapping, 5 seeds: RMSE | ≥ 60 % lower than odometry | 19.5–22.0 cm → 3.2–5.4 cm (73–85 % lower) |
| Mapping: endpoint | ≥ 75 % lower | 37–43 cm → 0.2–0.7 cm |
| Mapping: iterations | < 50 | final solve 5–8; incremental 8–9 re-solves, 47–54 iterations in all; 77–149 ms on the Mac |
| Anchoring, 3 seeds | RMSE < 3 cm | 0.49–0.66 cm (11–30 iterations) |
| Relocalization (other start and heading, saved map) | RMSE < 3 cm | 0.52 cm, first fix at keyframe 0 |
| Marker loss (no detections for keyframes 56–78) | continuous, error drops on return | live estimate 4.9 cm → 10.8 cm at the end of the loss → 4.2 cm after; batch ≤ 3.3 cm throughout |
| Gyro check (4° ARKit jump) | jump flagged, error lower | only the jump edge flagged (4.08°; others ≤ 0.15°); RMSE 2.98 vs 3.05 cm |
| Outliers (one corner +30 px in 6 detections) | anchoring moves < 1 cm; mapping ≥ 50 % better; gating helps | anchoring 0.11 cm; mapping 2.03 vs 8.34 cm; shift 0.56 cm gated (6 gated) vs 0.88 cm ungated |

These match the spec 4.5 table (mapping 3–8 cm vs 20–32 cm odometry,
anchoring 1–2 cm or better).

Problems found and how they were settled:
- **Test scenario too easy.** `SimConfig.drifting` (21.5 m, 0.24°/m) gives
  8–17 cm odometry error, below the spec 4.5 range, and one seed improved
  only 53 %. Added `SimConfig.reference` with drift in the spec's range
  (20–22 cm); the thresholds were not changed.
- **Local minimum from the drifted start.** Starting the batch solve from
  ARKit's chained odometry ended at 60 cm RMSE with 1,500 px residuals
  (re-seen markers too far from their first-sight position). A warm start
  did not help and was removed. Fix: build the start incrementally
  (`IncrementalMapper`: re-place the keyframe from the re-seen marker at
  each loop closure and re-solve), which is also the spec's incremental mode.
- **Slow convergence tail.** With relative tolerance 1e-10 a solve took 91
  iterations, all but a few reweighting Huber by tiny amounts. Tolerance
  set to 1e-6 × cost (Ceres' default function tolerance): 5–8 iterations.
- **Marker loss measured live.** In the batch result the loss stretch is
  corrected afterwards by later markers, so "error drops when markers
  return" is visible only in the live (incremental) estimate; the test
  replays the session through `IncrementalMapper` and checks that.
- **Outlier test changed keyframes.** Corrupting corners changed detection
  statuses and so the keyframes; the corrupted detections keep their
  original status, so both runs have the same keyframes.

Real data (2026-12-05, the WP4 recording `2026-12-05_12-25-58_wp4-room`
with the phone's calibration, run on the Mac by `test/device_wp4_test.dart`,
the same `processSessionOptimization` the Optimize button calls):
- 107 keyframes, 5 markers, 158 marker factors. Converged in 6 iterations,
  59 ms; cost 3,778 → 211 over ≈ 1,900 residual dimensions (below what the
  noise model expects, so the σ are conservative for this walk). Nothing
  gated.
- Gyro check: 0 of 106 edges flagged, largest difference 0.22° (bias zero,
  since the recording has no still window). This also confirms `R_ci` and
  the gyro timing on real data.
- Loop closures: none. The 32.6 s walk sees each marker in one stretch
  (mostly turning in place), never again after 8 s.
- The optimized trajectory is 1.3 cm from ARKit on average, 2.4 cm at most.
  Markers moved 0.02 / 0.70 / 1.57 / 2.20 / 4.22 cm (IDs 0–4, more for
  markers seen later); distances 0–1 1.198 → 1.202 m, 1–2 0.520 → 0.528,
  2–3 0.475 → 0.485, 3–4 0.427 → 0.446; height spread 7.3 → 7.0 cm.
- Not shown by this recording: loop closures and the gyro flag on real
  data. The WP6 experiments (laps around the room) will.

Checks (2026-12-05):
- `flutter analyze`: no issues.
- `flutter test`: 112 pass (98 after WP4 + 14 new: factors, simulation,
  Optimize widget, real-data replay).
- `flutter build ios --debug --no-codesign` and `--release --no-codesign`:
  pass.

Not done in WP5:
- The incremental mapper is not yet run during a live recording; the
  live map view is WP7, and it will call `IncrementalMapper.add` per
  keyframe.
- Timing on the phone: one solve is 59 ms on the Mac for the real
  recording, far below the 5 s limit in `HANDOFF.md`; see
  `DEVICE_CHECKS.md` WP5 for the one-button check.

### WP6 anchoring and relocalization: done in code, device check pending

Done (method: `DESIGN.md` section 9):
- `lib/evaluation/ground_truth.dart`: `ground_truth/<room>.json` (format
  `vslam-ground-truth` v1): room frame description, markers as wall centre +
  facing or as full poses, floor checkpoints; `GroundTruthStore`. Survey
  procedure and an example file in `EXPERIMENTS.md`.
- `lib/estimation/relocalizer.dart`: `fixFromDetections` (closest accepted
  known marker; yaw-only, rotating about the camera) and `Relocalizer` (fix,
  then ARKit tracking, time to first fix, check against later detections).
  The batch first fix of WP5 now uses the same function.
- `lib/services/live_relocalization.dart`: live relocalization on the camera
  screen against the map chosen in the recording settings (new setting
  "Relocalize against map", saved with the session as `map_room`); restarts
  at every Start; status line under the settings row.
- Optimize asks for the mode when ground-truth files or saved maps exist:
  Mapping, Anchoring: <room>, Relocalization: <room> (the map used while
  recording is listed first). Anchoring and relocalization results include
  the time to first fix (from Start and from ARKit tracking, by replaying
  every saved frame through the live `Relocalizer`), the source of the known
  markers, and the "vs ARKit" shift measured in W through the first fix.
  The optimized map's `frame` says which file W came from.
- Tests: `test/relocalization_test.dart` (ground-truth file, fix rule, live
  relocalizer on the simulated second run, time to first fix, anchoring from
  a ground-truth file through the whole Optimize step),
  `test/relocalization_ui_test.dart` (Optimize → Anchoring; choosing a map
  in the settings and the live status line).

Simulation results (thresholds set before the run):
- Ground truth: every simulated wall marker is reproduced from centre and
  facing to 1e-12 m / 1e-9°.
- Live relocalizer on the second run (another start, ARKit frame turned
  −71°): fix 0.50 s after the first frame, from ID 3 at 1.94 m; camera
  4.72 cm and 0.76° from the truth at the fix (threshold 5 cm, 2°); nothing
  shown before the fix.
- Time to first fix in Optimize equals the first frame with an accepted
  mapped marker (0.50 s after Start, 0.00 s after tracking in this run).
- Anchoring from a ground-truth file written as centre + facing: RMSE
  0.57 cm (spec: < 3 cm). Batch relocalization unchanged: 0.52 cm.

Problem found: **first fix rotated about the wrong point.** The first live
fix was 8.85 cm off (threshold 5 cm). Dropping roll and pitch of
`wTc · vTc⁻¹` rotates about V's origin, 2.2 m from the camera in that run,
so a 1–2° PnP tilt moved the camera by several cm. Fixed by keeping the
camera at the position the marker gives (`t_wv = t_wc − R_wv · t_vc`):
4.72 cm, the remaining error being the single PnP pose at 1.9 m. The
threshold was not changed. The batch first fix had the same flaw; it only
seeds the optimizer, so the batch results changed only slightly (anchoring
0.49–0.66 → 0.38–0.57 cm on the three seeds; relocalization 0.52 cm).

Checks (2026-12-05):
- `flutter analyze`: no issues.
- `flutter test`: 121 pass (112 after WP5 + 9 new).
- `flutter build ios --debug --no-codesign` and `--release --no-codesign`:
  pass.

Device check (`DEVICE_CHECKS.md` WP6): not run yet.
- 6.1 Repeat run against the saved map `lab`: needs only the phone and the
  markers still where they were for WP4.
- 6.2 Anchoring: needs a tape-measured survey of the room (no tape measure
  was available for WP4). The phone's Measure app is ARKit itself, so it
  cannot serve as ground truth for an ARKit-based system.

### WP7 map view and interface: done in code, device check pending

Done (method: `DESIGN.md` section 10):
- Map view: `lib/mapping/map_view_data.dart` (layers, markers, bounds,
  `loadSessionMap` from the result files, scale-bar lengths),
  `lib/widgets/map_painter.dart` (top-down painter, pinch zoom, pan,
  double-tap to fit, marker hit test), `lib/screens/map_screen.dart`
  (layer chips, notes, marker sheet; session map and live map). Session
  screen → **Map**.
- `optimization.json` gains `w_T_mapping_w` (so the baselines can be drawn
  in an anchoring or relocalization W) and `use_markers`.
- Processing screen `lib/screens/process_screen.dart`, opened by Optimize
  (replaces WP6's mode dialog): mode and room, marker observations on/off
  (`optimizePoseGraph(useMarkers:)`), gyroscope check on/off, stage and
  progress.
- Live incremental mapping: `lib/estimation/live_mapper.dart` (keyframes +
  `IncrementalMapper` frame by frame), `lib/services/live_mapping.dart`
  (feeds it and live relocalization from the overlay's detections while
  recording; live map data; latest detection for diagnostics). Camera
  screen → map icon → Live map. This also completes the spec's WP5
  "incremental mode during a live recording", deferred in WP5.
- Diagnostics: markers in view, detection rate and time, live graph (last
  re-optimization time, iterations, final cost), time offset (latest IMU
  alignment) and the last Optimize (`lib/services/latest_results.dart`).
- Tests: `test/map_view_test.dart` (scale bar, transform, facing, session
  map after mapping and relocalization, markers off, map screen: chips,
  marker tap, pinch, refit), `test/live_mapping_test.dart` (live mapper vs
  batch, live map and diagnostics while recording); the Optimize widget
  tests go through the processing screen.

Results (simulation, thresholds set before the run):
- Live mapper fed the frames of the reference walk (seed 1): the same 149
  keyframes and the same poses as the batch incremental pass (to 1e-9 m),
  8 loop closures, 8 re-optimizations, the longest 49 ms on the Mac. RMSE
  4.02 cm against ARKit odometry's 21.60 cm; the current pose at the end
  1.31 cm from the truth.
- Markers off: mapping mode equals ARKit odometry (1e-9 m), no marker
  factors, `map.json` is the first-sight map; anchoring keeps the surveyed
  markers.
- Relocalization map: the ARKit layer, carried into W by `w_T_mapping_w`,
  is exactly `shift_from_arkit_m` away from the optimized layer at every
  keyframe (1e-6 m), which checks the frame change.

Test fixes (code unchanged): a single tap on the map is reported after the
double-tap window, so the test waits for it; Flutter's scale gesture starts
after its slop, so a 4× finger spread zooms about 2× and the test checks
direction; the IMU layer test assumed a larger extent, but the default
simulated IMU is noise-free, so it now checks the refit itself.

Checks (2026-12-05):
- `flutter analyze`: no issues.
- `flutter test`: 130 pass (121 after WP6 + 9 new).
- `flutter build ios --debug --no-codesign` and `--release --no-codesign`:
  pass.

Device check (`DEVICE_CHECKS.md` WP7): not run yet. It can be done during
the WP6 repeat run or the experiments (live map smoothness and the
re-optimization time on the phone; map screen on a real session).

### WP8 evaluation and export: done in code, device check pending

Done (method: `DESIGN.md` section 11):
- Checkpoint visits: **Checkpoint** button while recording →
  `checkpoints.csv` (`t_us,name`, latest frame time); read into
  `SessionData.checkpoints`.
- `lib/evaluation/metrics.dart`: error stats, pose at any time from
  keyframes + ARKit motion, yaw-and-translation alignment, endpoint drift,
  heading and rotation errors.
- `lib/evaluation/session_metrics.dart`: `evaluateRun` (per trajectory:
  path length, start–end gap, drift per metre, checkpoint and heading
  errors; per run: marker errors, loop residuals, first fix, detection,
  optimization), `metrics.json` and appended `metrics.csv`, CSV reading,
  run comparison and the all-sessions CSV.
- Marker subset: `markerIds` through baselines and Optimize; run label
  (`mapping · markers 0+2 · gyro off`) in `optimization.json` and the CSV.
- Processing screen: marker chips and "Evaluate against ground truth";
  evaluation runs after Optimize. Session screen → **Results**
  (`lib/screens/results_screen.dart`, share CSV/JSON); sessions list →
  export all metrics.
- Tests: `test/evaluation_test.dart` (each metric against hand-computed
  values, simulated evaluation with six checkpoint visits, marker subset,
  CSV, results screen, checkpoint button); the anchoring widget test now
  also checks the metrics file and the Results button; the real WP4
  recording is evaluated without ground truth.

Results (simulation, reference walk seed 1, six checkpoint visits):
- Checkpoint RMS: mapping 1.87 cm, anchoring 0.65 cm, ARKit only 21.76 cm.
- Heading error mean 0.78° (ARKit only 5.00°); marker error mean 1.90 cm
  and 0.32° after the yaw-and-translation fit; start–end drift 0.03 % of
  the path (ARKit only 1.41 %).

Real WP4 recording (no survey): optimized path 1.92 m, start–end gap
38.2 cm (the walk did not end where it began, so this is not drift);
detection rate 83.4 %; optimization 55 ms; no loop closures. IMU only
diverges (86 m), as expected for dead reckoning.

Checks (2026-12-05):
- `flutter analyze`: no issues.
- `flutter test`: 141 pass (130 after WP7 + 11 new).
- `flutter build ios --debug --no-codesign` and `--release --no-codesign`:
  pass.

Requirement review against the handout (2026-12-06) added:
- Room survey screen (sessions list → ruler icon) so the survey is typed
  on the phone with checks, instead of a hand-written JSON file.
- Marker-loss measure for experiment 2: stretches without an accepted
  marker (duration, distance walked), plus rejected-detection count; on
  the Results screen and in the CSV.
- In-app help describes the whole workflow (calibrate, survey, record,
  checkpoints, Optimize, Map, Results).
- Tests: 144 pass (gap and survey checks by hand, survey screen).

Device check (`DEVICE_CHECKS.md` WP8): not run yet; done with the
experiments, since it needs the surveyed room.

## Decisions

- IMU on iOS read directly from CoreMotion in `ArPlugin.swift`
  (spec section 9 fallback): `sensors_plus` gives 50 Hz and a separate clock
  offset. Android still uses `sensors_plus`.
- Accelerometer stored as specific force (+g up at rest), the convention the
  existing Dart code and test fixtures already used.
- Images saved as 8-bit grayscale JPEG (the pipeline only uses luma), encoded
  natively so Dart only writes bytes.
- `frames.csv` gets each image's own ARKit pose (7 extra columns): the pose
  stream is throttled and comes from other frames.
- Replay order: timestamp, then IMU < pose < frame, then file order.
- Start still starts immediately (existing behaviour and test); settings are
  edited beforehand on the settings row and kept in
  `Documents/recording_settings.json`.
- Export zips with no recompression (`store`), since images are already JPEG,
  on a background isolate, into the temporary directory.

- WP2: chessboard rather than ChArUco (ChArUco is bound, but only `calib3d`
  is needed and every view should show the whole board anyway).
- WP2: calibration starts from ARKit's mean intrinsics
  (`CALIB_USE_INTRINSIC_GUESS`); the comparison with ARKit is reported, not
  used to constrain the result.
- WP2: time offset model `ω_c(t) = R_ci ω_i(t + δ)`; δ > 0 means IMU stamps
  lag. The ARKit pose stream (30 Hz) is used, not the 10 Hz frames.
- WP3: estimator intrinsics are the WP2 calibration (`Documents/
  calibration.json`, `CalibrationResult.load`), rescaled to the frame size;
  ARKit's per-frame intrinsics when there is no calibration or the aspect
  ratio differs. Reason: the calibration has the radial distortion ARKit does
  not report (≈ 1.5 px at the image corners) and a measured RMS; ARKit's
  per-frame values move only ≈ 0.1–0.4 px within a run. This settles the
  open item from WP2.
- WP3: the saved `detections.csv` comes from a pass over every saved frame
  (session screen → Detect markers), not from the live overlay, which skips
  frames while busy. Both decode the same JPEG bytes, so results are the same
  per frame; the file is complete and reproducible.
- WP3: ambiguity rule made concrete as "second RMS < 2 × max(best RMS,
  0.5 px)" (spec says only "similar"); detections that fail a rule are kept
  in the file with their status, since the rules apply to initialization
  and the marker factor uses corners.
- WP3: marker sheet as PDF (one A4 page per ID) rather than SVG, so ten pages
  print in one go; the printed side is measured and entered, so printer
  scaling does not matter.

- WP4: W in mapping mode has x along the first keyframe's horizontal
  viewing direction (spec only says "gravity-aligned frame").
- WP4: a detection makes a keyframe when its status is `ok` or `ambiguous`
  (corners usable); only `ok` places a marker, and only in a keyframe, so
  every placed marker has a keyframe for WP5's factors.
- WP4: the IMU baseline starts at the end of the first still window after
  the first keyframe (not at keyframe 0), from ARKit's pose with v = 0, so a
  recording where the person moves before holding still still works.
- WP4: trajectories are written at keyframes (what WP5 optimizes and WP8
  compares); the IMU one from its start onward.

- WP5: own LM solver in Dart (no solver library exists for Dart; calling
  Ceres or GTSAM through FFI would mean building them for iOS). The sparse
  structure (block-tridiagonal poses, few markers) keeps it linear in the
  number of keyframes.
- WP5: mapping mode starts from the incremental mapper, not from ARKit's
  chained odometry (local minimum, see WP5 problems).
- WP5: the gyro check uses the rest-window bias, or zero when there is no
  still window; with zero bias the threshold (1° + 0.3°/s × Δt) still
  leaves a margin over a typical bias (0.005 rad/s ≈ 0.3°/s).
- WP5: Optimize replaces `results/map.json` and keeps the first-sight map
  as `map_first_sight.json`, so WP7 and Save map read one file.

- WP6: wall markers are surveyed as centre + facing (four tape
  measurements), since a full pose cannot be measured with a tape; a marker
  not upright on a wall can still be given as a full pose.
- WP6: live relocalization does not move its fix after later detections;
  it shows the disagreement as "check". Refining belongs to the pose graph
  (batch now, live with WP7's incremental mode).
- WP7: re-optimizations of the live graph run on the UI isolate (they took
  at most 49 ms in the simulation); moving the stateful mapper to a
  long-lived isolate is the fix if the phone shows stutter.
- WP7: the live path has no gyroscope check (no IMU samples kept between
  keyframes); the batch Optimize is the result of record.
- WP7: the map is top-down only (x, y); heights are in the marker sheet.
- WP8: checkpoint errors are horizontal only (the camera is held above the
  floor cross); drift per metre divides by the optimized path length so all
  trajectories of a run share one distance.
- WP8: mapping and relocalization runs are put into the survey frame by a
  yaw-and-translation fit on the markers (gravity is shared), so their
  marker errors are shape errors; anchoring needs no fit.
- WP6: time to first fix is reported both from Start and from the first
  ARKit-tracked frame, since relocalization cannot happen before ARKit
  tracks; the recorded value is the batch one (every frame), the live one
  is shown on screen.

## Open questions

- Answered: iPhone 15 (`iPhone15,4`), ARKit image 1920×1440 → 960×720.

## Next

Handover: `docs/HANDOFF.md` describes the state and the plan for WP4's
device check and WP5–WP8.

All work packages are done in code.

Device experiments 2026-12-06 done (results and their reading:
`docs/results/RESULTS_2026-12-06.md`): camera calibration (RMS 0.397 px),
the five experiments (simple path, closed loop with all / sparse / no
markers, marker loss, repeat run relocalized against a saved map,
difficult condition: fast walking), WP6 offline relocalization, WP8
metrics and CSV. Ground truth without a tape survey: start and end in a
fixed resting spot, and the saved map's origin. Fixes from these runs:
marker IDs above 9 rejected; loop closures no longer hidden by ambiguous
first views; Start refused while ARKit tracking is limited and no ARKit
relocalization after interruptions; ambiguous detections resolved by
gravity and other views (152 tests).

Anchoring on the phone (anchor1): 4 markers tape measured, mapped marker
positions within 1.1 cm of the tape, anchored within 1.0 cm.

Not run on the phone: the live map screen (WP7) and live relocalization
during a recording.
