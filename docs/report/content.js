// Technical report: the single source for report.pdf and report.docx.
// Inline markup: **bold**, *italic*, `code`, _{subscript}, ^{superscript}.
// Build: node docs/report/build.js (see docs/report/README.md).

const meta = {
  title: 'Visual–Inertial SLAM with Fiducial Landmark Anchors on an iPhone',
  subtitle: 'IE415: Control of Autonomous Systems — Technical Report',
  authors: ['Sriram Abbaraju', 'Nisarg Trivedi', 'Yashvi Doshi'],
  date: '6 December 2026',
};

const blocks = [
  ['h1', 'Abstract'],
  ['p', 'We built an iPhone app that records camera images and inertial measurements while a person walks through a room with ten ArUco markers on the walls, and estimates the phone\'s trajectory together with a map of the markers. ARKit\'s visual–inertial odometry supplies relative motion between keyframes; marker corners are added as reprojection factors in a pose graph that we implemented ourselves (analytic Jacobians, Levenberg–Marquardt with a Huber loss, a block-tridiagonal Schur-complement solver). The same graph runs in three modes, which cover all four roles the handout names for the markers: *mapping* (markers are unknown landmarks, re-sightings close loops), *anchoring* (tape-measured markers fix the room frame) and *relocalization* (a saved map places a later run). Everything runs on the phone, live during a recording and offline on saved sessions, with a map view, diagnostics, a results screen and CSV export.'],
  ['p', 'On the device (iPhone 15), the camera calibration reached 0.397 px RMS, and ARKit alone drifted only 1.3–2.3 cm over 12–16 m walks in one room. That is at the resolution of our resting-spot reference, so on closed walks the marker factors could not be shown to improve the end point (1.96 vs 2.30 cm on the closed loop). The markers matter where the trajectory must be placed in a fixed frame: a repeat run relocalized against the saved map ended 3.0 cm from its true end with all marker observations versus 16.3 cm with one marker fix followed by odometry, and the camera alone placed four markers within 1.1 cm (mean 0.92 cm) of a tape survey. IMU-only dead reckoning, the second baseline, diverged to tens of metres within 30 s.'],

  ['h1', '1. Problem and approach'],
  ['p', 'A person carries a phone through a room in which ArUco markers (dictionary DICT_4X4_50, IDs 0–9, printed side 14.2 cm) are fixed to the walls. The system must estimate the phone\'s continuous trajectory, estimate or use the marker poses in one frame, show the trajectory against the map and report its accuracy. The markers must support the estimator, not replace it: the trajectory has to continue when no marker is in view.'],
  ['p', 'We chose the handout\'s Architecture A (mobile system), with everything on the phone. ARKit\'s world tracking is used as a visual–inertial odometry front end: it fuses the camera and the IMU into a metric, gravity-aligned pose at 60 Hz. As the handout requires, we do not take ARKit\'s trajectory as the answer. We use only its *relative* motion between keyframes as odometry measurements with our own noise model, and estimate the trajectory and the marker poses in a factor graph of our own. The markers enter that graph as corner reprojection factors. Table 10 (appendix A) lists what we implemented, configured and reused.'],
  ['ul', [
    '**Landmarks** (mapping mode): marker poses are unknowns, initialized at first sight and refined jointly with the trajectory.',
    '**Loop-closure identifiers**: a marker seen again after at least 8 s adds a constraint between the current keyframe and the keyframes that first saw it; the incremental mapper re-solves at each such closure.',
    '**Anchors** (anchoring mode): tape-measured marker poses enter as priors, so the trajectory is estimated in the room frame.',
    '**Relocalization references** (relocalization mode): the markers of a saved map are held fixed, and a later run is placed in that map from its first marker sighting onward.',
  ]],

  ['h1', '2. System architecture'],
  ['fig', { src: 'figures/architecture.png', width: 0.98, caption: 'Figure 1. Data flow. Grey: native Swift on the phone (acquisition); blue: Dart (processing, user interface); orange: the estimator. All processing consumes one `SensorSource` interface, implemented both by the live sensors and by the replay of a saved session, so a recording is re-processed with exactly the code that ran live.' }],
  ['p', 'The app is written in Flutter (Dart 3.13). Native Swift code (`ios/Runner/ArPlugin.swift`) owns the ARKit session and CoreMotion, reduces and encodes the images, and puts every stream on one clock. Everything after acquisition is Dart: recording and replay (`lib/dataset/`), calibration (`lib/calibration/`), marker detection (`lib/vision/`), keyframes, baselines and the pose graph (`lib/estimation/`), maps (`lib/mapping/`), evaluation (`lib/evaluation/`) and the screens. OpenCV (through the `dartcv4` binding) is used for chessboard detection, camera calibration, ArUco detection and the IPPE PnP solver; the optimizer, factors and every estimator are our code, as Dart has no solver library.'],
  ['p', 'Processing a session runs: detect markers (section 5) → keyframes and baselines (section 6.2) → gyro check and pose graph (sections 6.3–6.7) → map view and metrics (sections 7 and 9). During a recording, the same keyframe selector and the same incremental pose-graph class run live on the frames the marker overlay has detected, and the live map shows the result.'],

  ['h2', '2.1 Coordinate frames'],
  ['table', {
    head: ['Symbol', 'Frame', 'Definition'],
    widths: [0.12, 0.2, 0.68],
    rows: [
      ['W', 'room / map', 'z up. Mapping: the first keyframe\'s gravity-aligned frame, origin at its camera centre, x along its horizontal viewing direction. Anchoring: the tape-measured room frame. Relocalization: the saved map\'s frame.'],
      ['V', 'VIO world', 'ARKit\'s world (y up), rotated to z up.'],
      ['C_{k}', 'camera at keyframe k', 'OpenCV convention: x right, y down, z forward, in the landscape sensor image.'],
      ['M_{i}', 'marker i', 'origin at the centre of the black square, x right, y up, z out of the printed face.'],
      ['B', 'device / IMU', 'x right, y toward the top of the screen, z out of the screen. R_{ci} maps B into C.'],
    ],
    caption: 'Table 1. Frames. A pose ^{a}T_{b} maps points from frame b to frame a, so ^{a}T_{b} ^{b}T_{c} = ^{a}T_{c}.',
  }],
  ['p', 'Poses are elements of SE(3) with the right perturbation X ⊞ δ = (R Exp(δθ), t + R δt), δ = [δt; δθ] ∈ ℝ^{6}, and the error of a pose E is e(E) = [t_{E}; Log R_{E}]. A unit test checks that the two are exact inverses.'],

  ['h1', '3. Acquisition, synchronization and the dataset'],
  ['ul', [
    '**Camera.** ARKit captures 1920×1440 images at 60 Hz with autofocus switched off, so the intrinsics stay fixed for the whole run. At 10 Hz the plugin takes the luma plane, box-filters it by 2×2 to 960×720 and JPEG-encodes it (quality 0.95). The intrinsics are rescaled with the exact box-filter formula f\' = f/s, c\' = (c + 0.5)/s − 0.5. The frame selector allows 8 ms of slack so timestamp jitter does not drop the rate to 8.6 Hz.',
    '**IMU.** CoreMotion accelerometer and gyroscope at 100 Hz, read directly in Swift. The common Flutter plugin was checked and rejected: it runs at 50 Hz and stamps samples with its own boot-time offset, computed at a different moment from the camera\'s. Accelerations are stored as specific force in m/s² (+9.81 on the up axis at rest).',
    '**One clock.** ARKit frame times and CoreMotion sample times are both seconds since boot on the same host clock. One offset (wall time − uptime), computed once, converts every frame, pose and IMU stamp to integer microseconds, so camera–IMU comparisons do not depend on the wall clock.',
    '**Dataset.** Each recording is a folder: `meta.json` (device, OS, app version, image size, marker dictionary and side, counts, units and frame conventions), `frames.csv` (time, intrinsics, tracking state and the ARKit pose of each saved image), `frames/*.jpg`, `arkit_poses.csv` (about 30 Hz), `imu.csv`, `checkpoints.csv` and `results/`. Files are written asynchronously so the user interface does not stall; dropped frames are counted as frame gaps. Replay emits events in timestamp order with a fixed tie-break, so every replay is identical.',
  ]],
  ['p', 'On the device: 10.0 Hz frames, 100.5–101.2 Hz gyroscope, no frame gaps in the experiment recordings, and ARKit tracking on every frame of every recording used below (loop2, where ARKit stayed in "relocalizing" after an interruption, is the exception and led to the start guard in section 7).'],

  ['h1', '4. Calibration'],
  ['h2', '4.1 Camera intrinsics'],
  ['p', 'Model: pinhole with two radial terms, u = f_{x} x_{d} + c_{x}, x_{d} = x (1 + k_{1} r^{2} + k_{2} r^{4}), the same model the reprojection factors use. In the app\'s calibration sheet the user captures views of a chessboard; each view goes through OpenCV\'s `findChessboardCorners` and `cornerSubPix`, and `calibrateCamera` runs with tangential distortion and k_{3} fixed to zero, starting from ARKit\'s intrinsics. As no printer was available, the board (9 × 6 inner corners) was shown full-screen on a MacBook screen, which is flat and rigid; its square side, 18.7 mm, was measured with a tape over ten squares.'],
  ['table', {
    head: ['', 'OpenCV (ours)', 'ARKit', 'Difference'],
    widths: [0.25, 0.25, 0.25, 0.25],
    rows: [
      ['f_{x}, f_{y} (px)', '726.2, 726.7', '721.8, 721.8', '0.6 %, 0.7 %'],
      ['c_{x}, c_{y} (px)', '480.6, 360.5', '480.5, 360.4', '0.1, 0.1'],
      ['k_{1}, k_{2}', '0.0953, −0.1970', 'not reported', ''],
      ['RMS reprojection error', '0.397 px', '', 'target < 0.5 px'],
    ],
    caption: 'Table 2. Calibration at 960×720, 18 views, 83 % image coverage. The calibration adds the radial distortion ARKit does not report (about 1.5 px at the image corners).',
  }],
  ['h2', '4.2 Camera–IMU rotation and time offset'],
  ['p', 'From a recording in which the phone is rotated about each axis, the camera\'s angular velocity is computed from consecutive ARKit poses, ω_{c}(t_{k+½}) = Log(R_{k}^{T} R_{k+1}) / Δt, and fitted to the gyroscope with the model'],
  ['eq', 'ω_{c}(t) = R_{ci} ω_{i}(t + δ)'],
  ['p', 'The offset δ is found first from the magnitudes (which do not depend on R_{ci}) on a 1 ms grid over ±200 ms, then R_{ci} by Horn\'s closed-form quaternion method, then δ again on a 0.1 ms grid with the full vector residual, three rounds. On synthetic data, offsets of +23, −41 and +7.5 ms are recovered within 1.5 ms. On the device, R_{ci} came out **0.10°** from the rotation implied by Apple\'s documented axes. The offset estimate was 0.3 ms, but the residual was the same at zero offset, so the recording only shows that there is no large offset. The estimator uses δ = 0 and Apple\'s R_{ci}; a few milliseconds are negligible for the gyro check, which compares rotations between keyframes at least 0.25 s apart.'],

  ['h1', '5. Marker detection and pose'],
  ['p', 'Each 960×720 frame (the same JPEG bytes the recorder saves) goes through OpenCV\'s ArUco detector with sub-pixel corner refinement. For marker side s, the object points are (∓s/2, ±s/2, 0) in the order the printed marker defines, and `solvePnPGeneric` with `SOLVEPNP_IPPE_SQUARE` returns both poses of the planar square: the true pose and its "flip" about the line of sight. For each, we compute the corner reprojection RMS with our own camera model (including k_{1}, k_{2}) and sort by it. The printed side length is the only source of scale in a marker measurement; the app asks for the measured side. Check on the device: a marker at 1 m and 2 m read 1.006 m and 2.058 m.'],
  ['table', {
    head: ['Status', 'Rule (first failing rule wins)', 'Threshold'],
    widths: [0.18, 0.6, 0.22],
    rows: [
      ['unknown_id', 'ID not on the printed sheet', '> 9'],
      ['small', 'shortest image edge', '< 20 px'],
      ['no_pose', 'PnP found no solution', ''],
      ['reproj', 'best corner RMS', '> 2 px'],
      ['angle', 'angle between marker normal and the direction to the camera', '> 65°'],
      ['ambiguous', 'second solution\'s RMS < 2 × max(best RMS, 0.5 px)', ''],
    ],
    caption: 'Table 3. Rejection rules. "unknown_id" was added on the device after a laptop keyboard decoded as ID 17 at 2 m and passed every geometric rule.',
  }],
  ['p', '**Resolving the planar ambiguity.** A marker seen nearly head-on is ambiguous in every single image: on the closed-loop recording, marker 4 was ambiguous in all 87 of its views and so never entered the map. We resolve such views with information a single image does not have:'],
  ['ul', [
    '**Gravity.** The markers hang upright, so the true pose has the marker\'s +y axis within 15° of world up. When one solution satisfies this and the other is tilted by more than 35°, the upright one is taken.',
    '**Other views.** The marker is static, so its true orientation in the ARKit world is the same from every viewpoint, while the flipped solution mirrors the normal about the line of sight and turns with the viewpoint. A solution is taken when at least three earlier views from directions at least 6° apart agree with it within 5° and none agrees with the other.',
  ]],
  ['p', 'On the closed loop, 155 views were resolved by gravity and 137 by other views; marker 4 went from 0 to 77 accepted views and marker 5 from 13 to 173. For every marker that also had unambiguous views, the resolved normals agreed with them within about 1°. Ambiguous views that remain are not discarded: their corners are still factors in the graph, which does not use the PnP pose except to initialize.'],

  ['h1', '6. State estimation'],
  ['h2', '6.1 State and measurements'],
  ['p', 'The handout\'s state is x_{k} = [p_{k}, v_{k}, q_{k}, b_{a,k}, b_{ω,k}]^{T}. ARKit estimates this state internally with its own visual–inertial filter; we do not re-estimate velocity and biases in the graph. Our graph state is the set of keyframe poses X_{k} = ^{W}T_{C_{k}} ∈ SE(3) and marker poses L_{i} = ^{W}T_{M_{i}} ∈ SE(3). The full inertial state appears in our IMU-only baseline (section 6.2), which estimates the biases from a still window and propagates p, v and q.'],
  ['p', '**Keyframes.** A tracked frame becomes a keyframe when, relative to the previous keyframe, the camera moved ≥ 0.25 m, or rotated ≥ 15°, or the frame has a usable marker detection and ≥ 0.3 s have passed. Between consecutive keyframes the odometry measurement is ARKit\'s relative pose'],
  ['eq', 'Z_{k} = (^{V}T_{C_{k}})^{−1} ^{V}T_{C_{k+1}}'],
  ['p', '**Marker initialization.** A new marker is placed from the first accepted detection, using the relations of the handout:'],
  ['eq', '^{W}T_{M_{i}} = ^{W}T_{C_{k}} ^{C_{k}}T_{M_{i}}'],
  ['eq', '^{W}T_{C_{k}} = ^{W}T_{M_{i}} (^{C_{k}}T_{M_{i}})^{−1}'],
  ['p', 'The second is the first fix of anchoring and relocalization. Because W and V are both gravity aligned and ARKit\'s gravity is better than one PnP tilt, only the yaw of ^{W}T_{V} is kept, and the translation is set so the camera stays where the marker puts it: R_{WV} = yaw(R_{WC} R_{VC}^{T}), t_{WV} = t_{WC} − R_{WV} t_{VC}. (Projecting the whole transform instead rotates about V\'s origin, metres away; in simulation that moved the first fix from 4.7 cm to 8.9 cm error.)'],

  ['h2', '6.2 Baselines'],
  ['ul', [
    '**Baseline 1: ARKit only (visual–inertial, no markers).** X_{0} = ^{W}T_{V} ^{V}T_{C_{0}}, X_{k+1} = X_{k} Z_{k}. This is exactly the graph\'s solution without marker factors and is its initial guess.',
    '**Baseline 2: IMU-only dead reckoning.** Measurement model ω_{m} = ω + b_{g} + n_{g}, f_{m} = R_{WB}^{T}(a + g e_{z}) + b_{a} + n_{a}. Biases come from the first still 2 s window (gyro σ < 0.03 rad/s, accelerometer σ < 0.15 m/s²): b_{g} = mean ω_{m}, b_{a} = mean f_{m} − R_{WB}^{T} g e_{z}, with R_{WB} = R_{WC} R_{ci} from ARKit. Propagation between gyro stamps: q ← q ⊗ Exp((ω̄ − b_{g})Δt), a = R_{WB} Exp((ω̄ − b_{g})Δt/2)(f̄ − b_{a}) − g e_{z}, p ← p + vΔt + ½aΔt², v ← v + aΔt, exact for constant rate and constant acceleration (tested against the closed form).',
  ]],

  ['h2', '6.3 Factor graph'],
  ['p', 'The estimate minimizes the cost of the handout, with an added prior term for anchoring:'],
  ['eq', 'min_{{X_{k}, L_{i}}}  Σ_{k} ‖r_{odo}(X_{k}, X_{k+1})‖²_{Σ_{k}} + Σ_{(k,i,j)} ρ(‖r_{marker}(X_{k}, L_{i}, u_{kij})‖²_{Λ}) + Σ_{i} ‖r_{prior}(L_{i})‖²_{P_{i}}'],
  ['ul', [
    '**Odometry** (6-vector): r_{odo} = e(Z_{k}^{−1} X_{k}^{−1} X_{k+1}), with σ_{t} = 0.002 m + 0.02 × step length and σ_{r} = 0.3°; both × 10 for an edge across a tracking gap or flagged by the gyro check.',
    '**Marker corners** (8-vector): the four corners p_{j} of the marker, transformed c_{j} = X_{k}^{−1} L_{i} p_{j} and projected with the calibrated model π (with k_{1}, k_{2}): r_{marker} = [π(c_{j}) − u_{kij}]_{j=1..4}, σ = 0.5 px. Detections that are accepted or still ambiguous at keyframe times are used. In relocalization L_{i} is fixed.',
    '**Prior** (6-vector, anchoring): r_{prior} = e(P_{i}^{−1} L_{i}) on each surveyed marker, σ = 5 mm and 0.5°.',
  ]],
  ['p', 'All Jacobians are analytic. For the corner factor, ∂c/∂δ_{k} = [−I, [c]_{×}] and ∂c/∂δ_{i} = [R_{k}^{T}R_{i}, −R_{k}^{T}R_{i}[p]_{×}], times the projection Jacobian including distortion; for the odometry factor with E = Z^{−1}A^{−1}B, ∂r/∂δ_{B} = diag(R_{E}, J_{r}^{−1}) and ∂r/∂δ_{A} = [[−R_{Z}^{T}, R_{Z}^{T}[t_{B}]_{×}], [0, −J_{r}^{−1}R_{B}^{T}]], where t_{B}, R_{B} belong to A^{−1}B. Every Jacobian is checked against central differences at random states (relative error < 10^{−6}).'],

  ['h2', '6.4 Robust cost and gating'],
  ['p', 'Corner factors use the Huber loss on the whitened 8-vector norm s (δ = 1.345, weight min(1, δ/s)), reweighted at each linearization. After the first convergence, observations with s > max(5.1, 3 × median s) are removed and the problem is solved again; 5.1 is the 99 % quantile of a χ distribution with 8 degrees of freedom. On the device, the corner residual RMS after optimization is about 0.3 px, consistent with σ = 0.5 px.'],

  ['h2', '6.5 Solver'],
  ['p', 'Levenberg–Marquardt on the manifold: (H + λ diag H) δ = −g, λ from 10^{−4}, × 10 on a rejected step, ÷ 10 on an accepted one; stop when the cost decrease is below 10^{−6} × cost. Odometry links only consecutive keyframes, so the pose block H_{pp} is block-tridiagonal with 6×6 blocks. Block Thomas elimination solves H_{pp}[a | B] = [−g_{p} | H_{pm}] in O(n), then the small dense marker system'],
  ['eq', '(H_{mm} − H_{mp} B) δ_{m} = −g_{m} − H_{mp} a,      δ_{p} = a − B δ_{m}'],
  ['p', 'is solved by Cholesky. The cost per iteration grows linearly with the number of keyframes. The gauge is fixed by X_{0} in mapping and by the markers in the other modes.'],

  ['h2', '6.6 Incremental mapping and loop closure'],
  ['p', 'A batch solve started from ARKit\'s chained odometry failed in simulation on a drifting walk: after a lap, a re-seen marker sat hundreds of pixels from its first-sight position and LM settled in a local minimum (60 cm RMSE). The incremental mapper instead adds keyframes in time order: propagate the last estimate with odometry; place a new marker at first sight; when a placed marker is accepted again after ≥ 8 s, record a loop closure (predicted vs stored marker position, the loop-closure residual), re-place the keyframe from that marker and re-solve everything so far. Its result starts the final batch solve. The same class runs live during a recording.'],
  ['p', 'A loop closes at the first *accepted* detection of a returning marker, however many ambiguous views came first. The first version counted ambiguous views as "seen", which restarted the 8 s clock; on the first device loop (loop1), markers 1 and 2 returned after 30 s but were ambiguous for 2.7 s, and no loop closure was found. With the fix the same recording closes two loops.'],

  ['h2', '6.7 Gyro consistency check'],
  ['p', 'For each odometry edge, the gyroscope is integrated between the two keyframe times, rotated into the camera frame with R_{ci} and compared with ARKit\'s relative rotation. An edge whose difference exceeds 1° + 0.3°/s × Δt gets 10× its odometry σ. This is where our IMU stream enters the estimate: it guards against ARKit jumps. In simulation a 4° ARKit jump read 4.08°, and every other edge stayed ≤ 0.15°.'],

  ['h2', '6.8 Validation in simulation'],
  ['p', 'Before the device experiments, every part was tested on a simulator (6 × 5 m room, eight 15 cm markers, a 28 m two-lap walk, ARKit drift of 1 % scale and 0.33°/m yaw, 0.5 px corner noise, the app\'s own IPPE and rejection rules), with thresholds fixed in advance: mapping RMSE 19.5–22.0 cm (odometry) → 3.2–5.4 cm over five seeds; anchoring 0.38–0.57 cm; relocalization 0.52 cm; one corner moved by 30 px in six detections changed the anchored result by 0.11 cm. 152 automated tests pass.'],

  ['h1', '7. User-facing application'],
  ['ul', [
    '**Camera screen**: live camera with a tracking badge; settings row (label, experiment type, marker side, notes, saved map to relocalize against); Start/Stop; markers outlined live (green: usable, with ID and distance; ambiguous ones with their angle uncertainty; orange: rejected, with the reason); Checkpoint button; live map. Start is refused while ARKit tracking is limited, and tracking is restarted, because an interrupted session left ARKit "relocalizing" for minutes (loop2).',
    '**Diagnostics** (heart icon): AR support, tracking state and reason, image size and intrinsics, IMU readings and rates, markers in view, detection rate and time, the live graph (keyframes, markers, loop closures, last re-optimization time), camera–IMU offset, last optimization; app memory, battery level, charging and thermal state, and the last recording\'s memory and battery use.',
    '**Calibration sheet**: capture views, coverage, calibrate, OpenCV vs ARKit table.',
    '**Sessions**: list, metadata and measured rates, rename, export as zip, delete; Detect markers, Build map, IMU alignment, Optimize, Map, Results.',
    '**Processing screen**: mode (mapping, anchoring with a survey, relocalization with a saved map), marker observations on/off (the baseline), gyro check on/off, marker subset (sparse vs dense), evaluate against a survey; progress and elapsed time.',
    '**Map view**: top-down trajectories (optimized, ARKit only, IMU only, live) over the markers with their facing; pinch zoom; tap a marker for its pose and observation counts.',
    '**Results and survey**: per-run metrics and a table of all runs, CSV export of all sessions; room survey entry with plausibility checks.',
  ]],

  ['h1', '8. Experiments'],
  ['h2', '8.1 Setup'],
  ['p', 'iPhone 15 (iOS 26.2.1), app 0.5.0. One room; ten markers (IDs 0–9, side 14.2 cm) taped upright on the walls at 1.2–1.6 m centre height, on several walls. All recordings were made on 6 December 2026, processed on the phone, and reproduced on a Mac by replaying the saved sessions through the same code (identical results). The phone was held upright at walking height, camera facing the walls.'],
  ['h2', '8.2 Ground truth'],
  ['p', 'Two references, as allowed by section 9 of the handout ("another clearly justified reference method"):'],
  ['ol', [
    '**Return to a fixed resting spot.** From loop3 on, every recording starts and ends with the phone standing in the same taped spot, upright against a heavy object. The true start–end displacement is zero, so the estimated gap between the first and last pose is the end-point error. Putting the phone back is repeatable to about 1–2 cm, which bounds what this reference can resolve. The saved map "lab" was built from loop3, whose first keyframe is the resting spot, so for a later run the map origin is the true end point.',
    '**Tape-measured markers.** After the five experiments, the markers were rearranged and markers 0–3 were measured from a floor corner (x along one wall, y along the other, z up; centre positions to about 0.5 cm). This survey is used for the anchoring experiment and for the accuracy of the mapped marker positions.',
  ]],
  ['h2', '8.3 Experiments run'],
  ['table', {
    head: ['Handout experiment', 'Session', 'What was done'],
    widths: [0.22, 0.14, 0.64],
    rows: [
      ['1. Simple path', 'simple1', 'L-shaped path out and back, 6.3 m, from and to the resting spot.'],
      ['2. Marker loss', 'loss1', 'Loop of 12.8 m with a stretch facing away from all markers: 9.0 s and 1.6 m without any marker.'],
      ['3. Closed loop', 'loop3', 'Once around the room, 15.9 m, re-observing the first markers; resting spot at both ends.'],
      ['4. Repeat run', 'repeat1', 'Started elsewhere, facing another wall; relocalized against the map "lab" saved from loop3; ended in the resting spot.'],
      ['5. Difficult conditions', 'hard1; loop3 sparse', 'Fast walking (about twice normal pace), 12.5 m. Sparse markers: loop3 processed with only markers 0, 2, 4, 6, 8.'],
      ['Anchoring', 'anchor1', '22 s simple path past the four surveyed markers, processed in mapping and anchoring mode.'],
    ],
    caption: 'Table 4. Experiments. Each was processed with marker observations on and off, so every result has its baseline on the same data.',
  }],

  ['h1', '9. Results'],
  ['h2', '9.1 Closed loop, marker loss, fast walking, simple path'],
  ['table', {
    head: ['Session', 'Run', 'Path (m)', 'End error, with markers (cm)', 'End error, ARKit only (cm)', 'Drift per metre, with / ARKit only', 'Loop closures', 'Frames with a marker', 'Solve on phone (ms)'],
    widths: [0.09, 0.14, 0.08, 0.12, 0.12, 0.13, 0.09, 0.11, 0.12],
    rows: [
      ['loop3', 'all markers', '15.92', '**1.96**', '2.30', '0.12 / 0.14 %', '4', '81.7 %', '225'],
      ['loop3', 'sparse (5 markers)', '15.09', '1.95', '2.30', '0.13 / 0.15 %', '2', '81.7 %', '60'],
      ['loss1', 'all markers', '12.78', '2.24', '1.81', '0.17 / 0.14 %', '4', '59.6 %', '160'],
      ['hard1', 'all markers', '12.49', '2.39', '1.26', '0.19 / 0.10 %', '3', '76.2 %', '76'],
      ['simple1', 'all markers', '6.26', '4.09', '3.95', '0.65 / 0.63 %', '2', '90.0 %', '57'],
    ],
    caption: 'Table 5. End-point error against the resting spot (start–end gap), and the same gap per metre walked. ARKit only = the same graph with marker factors off. Path lengths differ slightly between runs because the trajectory differs.',
  }],
  ['fig', { src: 'figures/loop3_map.png', width: 0.8, caption: 'Figure 2. Closed loop (loop3): optimized trajectory, ARKit-only trajectory and the ten mapped markers (bar along the face, tick toward the facing direction). Orange circles: keyframes where a loop closed. The optimized path departs from ARKit by 6.0 cm on average and 13.3 cm at most.' }],
  ['p', 'On loop3, 547 frames gave 181 keyframes and 235 marker observations at keyframes, all ten markers mapped; 8 observations were gated; LM converged in 11 iterations. The four loop-closure residuals, ARKit\'s drift relative to each marker\'s first sighting, were 1.0–11.6 cm (mean 5.7 cm). Marker detection took 8–11 ms per frame on the phone.'],
  ['fig', { src: 'figures/loss1_gap.png', width: 0.78, caption: 'Figure 3. Marker-loss path (loss1). In orange, the 9.0 s stretch with no marker in view; the trajectory continues through it on ARKit odometry, and markers re-enter afterwards.' }],
  ['fig', { src: 'figures/gaps.png', width: 0.9, caption: 'Figure 4. End-point error with and without marker factors. For repeat1 the comparison is all marker observations against one marker fix followed by odometry (section 9.2).' }],

  ['h2', '9.2 Repeat run: relocalization in a saved map'],
  ['table', {
    head: ['repeat1, relocalized against map "lab"', 'Distance of the end pose from the true end (3-D)', 'Horizontal'],
    widths: [0.44, 0.34, 0.22],
    rows: [
      ['**All marker observations**', '**3.0 cm**', '1.9 cm'],
      ['One marker fixes the start, then ARKit odometry', '16.3 cm', '10.6 cm'],
    ],
    caption: 'Table 6. Repeat run. Time to the first fix: 0.0 s (marker 1, at 1.30 m, was in the first frame).',
  }],
  ['fig', { src: 'figures/repeat1_reloc.png', width: 0.8, caption: 'Figure 5. Repeat run in the frame of the saved map. Both runs start at the same first fix (dot); with all marker observations the end (cross) lands on the map origin, the true end point.' }],
  ['p', 'This run used the offline relocalization of the processing screen; live relocalization was available but not switched on during this recording.'],

  ['h2', '9.3 Anchoring and marker accuracy against the tape survey'],
  ['table', {
    head: ['anchor1', 'Marker position error, mean / max', 'Marker orientation error, mean / max', 'Camera heading error, mean'],
    widths: [0.34, 0.22, 0.22, 0.22],
    rows: [
      ['Mapping (markers unknown; yaw and translation fitted on the 4 markers)', '**0.92 / 1.09 cm**', '2.9° / 4.7°', '1.53° (ARKit 1.42°)'],
      ['Anchoring (markers start at the survey, 5 mm / 0.5° priors)', '**0.63 / 1.00 cm**', '2.2° / 3.2°', '1.13° (ARKit 1.06°)'],
    ],
    caption: 'Table 7. Anchoring experiment. The heading reference is the surveyed marker pose combined with the PnP pose of each keyframe that sees it.',
  }],
  ['fig', { src: 'figures/anchor1_markers.png', width: 0.95, caption: 'Figure 6. Marker centres relative to the tape survey, in the plane of each marker\'s wall (axes in cm).' }],
  ['p', 'The mapping run is the independent check: knowing only the printed marker size, the camera places the four markers within 1.1 cm of the tape. It also caught a survey mistake: the first survey had marker 1 at 0.85 m along the wall, the map put it 57 cm further, a re-measure gave 1.40 m (the map said 1.42 m), and the corrected survey is the one used.'],

  ['h2', '9.4 IMU-only baseline'],
  ['fig', { src: 'figures/imu_drift.png', width: 0.8, caption: 'Figure 7. IMU dead reckoning, distance from the ARKit trajectory (logarithmic). loss1 had a still window at the start (biases estimated); loop3 had none, so its biases were zero.' }],
  ['p', 'Double integration of the phone\'s accelerometer is 1–2 m off after 5 s and reaches 30 m (loss1, biases estimated) to 420 m (loop3, no still window) — the cubic growth of an uncorrected gyro bias acting through gravity. Inertial sensing on its own cannot carry the trajectory; it is useful fused with vision (as inside ARKit) and, in our graph, as a check on ARKit\'s rotations.'],

  ['h2', '9.5 Failure rates under difficult conditions'],
  ['table', {
    head: ['Recording', 'Condition', 'Frames without an ARKit pose', 'Detections refused', 'Frames without an accepted marker', 'Loop closures', 'Outcome'],
    widths: [0.11, 0.2, 0.12, 0.11, 0.13, 0.1, 0.23],
    rows: [
      ['loop3', 'normal walk (reference)', '0 %', '16.3 %', '18.3 %', '4', 'mapped, 1.96 cm end error'],
      ['loop3 sparse', 'markers 0, 2, 4, 6, 8 only', '0 %', '16.3 %', '18.3 %', '2', 'mapped, 1.95 cm'],
      ['hard1', 'fast walking (about 2× pace)', '0 %', '14.4 %', '23.8 %', '3', 'mapped, 2.39 cm'],
      ['loss1', 'no marker for 9.0 s', '0 %', '18.5 %', '40.4 %', '4', 'mapped, 2.24 cm'],
      ['loop1', 'many head-on (ambiguous) views', '0 %', '51.1 %', '42.9 %', '2', 'no loop closure before the fix of section 6.6'],
      ['loop2', 'ARKit interrupted before Start', '100 %', '—', '—', '—', '**failed**: no pose; app now refuses to start'],
    ],
    caption: 'Table 8. Failure rates. Refused: share of all detections of printed IDs that the rules of Table 3 refused (most are ambiguous head-on views, which still enter the graph as corners). Frames without an accepted marker include stretches facing away from the walls.',
  }],
  ['p', 'One recording in eight failed outright (loop2, 12.5 %), and it failed before acquisition, not in the estimator: ARKit was still relocalizing after an interruption and never returned a pose. The app now refuses to start in that state. Every other recording kept ARKit tracking on every frame, and every Optimize run converged. Fast walking did not raise the refusal rate (14.4 % against 16.3 % on the normal walk) and cost only one loop closure; what raises it is head-on viewing (loop1, 51 %), which the ambiguity resolution of section 5 then recovers.'],

  ['h2', '9.6 Memory and power on the phone'],
  ['p', 'The app samples its own memory footprint (`phys_footprint`, the figure iOS counts against an app and Xcode shows), the battery level, charging and the thermal state once a second while recording and while processing, and stores the summary with each session (`resources.json`) and each run (Results screen, `metrics.csv`). A measurement walk on battery (30.8 s, 308 frames, all tracked, 3 loop closures):'],
  ['table', {
    head: ['Phase', 'Duration', 'Memory, peak / mean', 'Battery', 'Thermal state, worst'],
    widths: [0.22, 0.14, 0.24, 0.22, 0.18],
    rows: [
      ['Recording (ARKit, detection, live graph, writing images)', '30.8 s', '483 / 471 MB', '35 % → 35 %', 'fair'],
      ['Optimize (detection, keyframes, pose graph)', '1.7 s', '510 / 502 MB', '35 % → 35 %', 'fair'],
    ],
    caption: 'Table 9. Resource use on the iPhone 15 (6 GB). The optimization itself took 81 ms (6 iterations); detection took 4.3 ms per frame.',
  }],
  ['p', 'Memory stays near 0.5 GB, most of it ARKit\'s session and the camera buffers; processing a session adds about 30 MB. iOS reports the battery level in 1 % steps, and the level did not change during the walk, so the energy use is below 1 % of the battery per 31 s; a longer walk is needed to put a number on it. The thermal state stayed "fair" (one step above nominal), as it does whenever ARKit is running.'],

  ['h1', '10. Discussion'],
  ['p', '**What the markers change.** A visual–inertial estimator observes roll, pitch and metric scale (from gravity and the accelerometer), but not absolute position and yaw: these four directions are unobservable, and their error grows with distance. A marker with a known pose makes all four observable at once, from a single detection. That is why the markers matter most where the run must be placed in a fixed frame: in the repeat run, one sighting followed by odometry ends 16.3 cm off, and continuing to use every sighting keeps it at 3.0 cm. In mapping mode the markers are unknown, so they cannot fix the absolute frame; they constrain the *relative* drift between two visits to the same marker. The loop-closure residuals (1–12 cm on loop3) measure exactly that drift, and the graph distributes it over the loop. Marker scale (the printed side) is a second, independent source of scale; on the anchoring run the camera-only map matched the tape to about 1 cm over 1.4 m, so the two scales agree.'],
  ['p', '**Why the closed-loop numbers do not separate.** ARKit\'s drift over 12–16 m in one well-textured room was 1.3–2.3 cm, at the resolution of the resting-spot reference (1–2 cm). The marker factors moved the trajectory by 6 cm on average (13 cm at most) on loop3, and the end error was 0.3 cm better there and 0.1–1.1 cm worse on loss1, hard1 and simple1. Those differences are within the reference\'s resolution, so we do not claim an improvement on closed walks. What the numbers do show is that the optimized end error is steady (1.96–2.39 cm on the resting-spot loops) while ARKit\'s varies more (1.26–2.30 cm). The simulation, where ARKit-like drift was 20–22 cm, shows what the factors do when there is drift to remove (3–5 cm).'],
  ['p', '**Difficult conditions.** Fast walking left tracking intact; 76 % of frames still had an accepted marker, and 58 detections were rejected (blur, too small, ambiguous). Half the markers gave the same end error with half the loop closures. Marker loss for 9 s was bridged by odometry with no visible effect on the end error.'],
  ['p', '**Where it fails or could fail.** (i) Head-on views of a marker are ambiguous; gravity and other views resolve most, but a marker seen from one spot only (marker 0 in loss1, ±7°) stays ambiguous and contributes position but not orientation. (ii) The gravity rule assumes markers hang upright; for other mountings it simply does nothing. (iii) Patterns in the scene can decode as marker IDs (the keyboard as ID 17); only IDs on the printed sheet are accepted. (iv) If ARKit\'s tracking is limited at the start, ARKit\'s own relocalization can stall for minutes; the app now refuses to start and resets tracking. (v) Odometry noise is a hand-set model, not ARKit\'s covariance, which ARKit does not report.'],

  ['h1', '11. Limitations'],
  ['ul', [
    'The resting-spot reference (1–2 cm) is too coarse to resolve ARKit\'s drift in one room; checkpoint errors along the path against tape crosses on the floor, or motion capture, would be needed to compare the trajectories in the middle of a walk.',
    'Only four markers were surveyed, after they were moved, and the anchoring path was short (3.7 m) and did not return to its start.',
    'The live map and live relocalization run on the phone, but the device experiments used the offline relocalization of the processing screen; their on-device timing was not measured in a recording.',
    'The IMU is fused inside ARKit, not in our graph: our graph uses it for the gyro check and the dead-reckoning baseline. A tightly coupled estimator (IMU preintegration factors with velocity and bias states) would make the handout\'s full state x_{k} part of our optimization.',
    'The camera–IMU time offset is bounded ("no large offset") rather than measured precisely.',
    'Power was measured only through the battery level (1 % steps) and the thermal state; over a 31 s walk the level did not move, so the energy per minute is bounded, not measured. iOS gives apps no power reading; Xcode\'s energy gauge or a longer walk would give one.',
    'One phone, one room, one day; the difficult condition tested was fast walking (and sparse markers), not poor lighting or occlusion.',
  ]],

  ['h1', '12. Conclusions'],
  ['p', 'We built a complete, usable visual–inertial SLAM system on an iPhone: synchronized acquisition with a replayable dataset format, camera and camera–IMU calibration, ArUco detection with explicit handling of the planar pose ambiguity, our own pose-graph optimizer with marker-corner factors, and three modes that use the markers as landmarks, loop-closure identifiers, anchors and relocalization references. The evaluation shows a strong visual–inertial front end in a small room (2 cm over 16 m); the markers bring the trajectory into a fixed frame to about 3 cm on a separate run and map their own positions to about 1 cm against tape. The next steps are a ground truth fine enough to compare drift mid-walk, larger spaces where odometry drift is larger than the reference, and IMU preintegration factors in the graph.'],

  ['h1', 'Appendix A. Implemented, configured, reused'],
  ['table', {
    head: ['Component', 'Status'],
    widths: [0.58, 0.42],
    rows: [
      ['ARKit world tracking (visual–inertial odometry)', 'reused; configured (gravity alignment, fixed focus); used only as relative odometry'],
      ['CoreMotion accelerometer and gyroscope at 100 Hz', 'configured, read directly in Swift'],
      ['Frame reduction, intrinsics rescaling, JPEG, one clock', 'implemented (Swift)'],
      ['Dataset format, recorder, reader, replay, export', 'implemented'],
      ['Chessboard detection and camera calibration', 'reused (OpenCV), configured'],
      ['Camera–IMU rotation and time offset', 'implemented'],
      ['ArUco detection, sub-pixel corners, IPPE PnP', 'reused (OpenCV), configured'],
      ['Rejection rules, reprojection RMS, ambiguity resolver', 'implemented'],
      ['Keyframes; ARKit-only and IMU dead-reckoning baselines', 'implemented'],
      ['Factors with analytic Jacobians; Levenberg–Marquardt, Huber, gating, block-tridiagonal Schur solver', 'implemented (no solver library)'],
      ['Incremental mapper, loop closures, mapping / anchoring / relocalization modes, gyro check', 'implemented'],
      ['Map view, live map, processing, diagnostics, results, survey screens', 'implemented'],
      ['Evaluation metrics and CSV export', 'implemented'],
    ],
    caption: 'Table 10. Origin of each component.',
  }],
  ['h1', 'Appendix B. Reproduction'],
  ['ul', [
    'Source: github.com/NT1906/VSLAM (branch main). Build with Flutter 3.47 and Xcode: `flutter pub get`, then `flutter run --release` with the phone connected. Checks: `flutter analyze` (no issues), `flutter test` (152 tests).',
    'Design document: `docs/DESIGN.md`; device check procedures: `docs/DEVICE_CHECKS.md`, `docs/EXPERIMENT_DAY.md`; results: `docs/results/RESULTS_2026-12-06.md` with `all_metrics_2026-12-06.csv`, the calibration, the saved map and the survey.',
    'Dataset: the closed-loop recording loop3 (and the other sessions) with metadata, as described in section 3; any session folder can be copied into the app\'s Documents/sessions and processed again.',
  ]],
];

module.exports = { meta, blocks };
