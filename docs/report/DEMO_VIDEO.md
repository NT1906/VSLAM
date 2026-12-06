# Demo video: shot list

Goal: one concise recording (3–4 minutes) of the complete workflow, as the
handout asks. Record the phone screen with iOS Screen Recording (Control
Centre → record button); optionally a second camera (a friend's phone)
filming the walk for shot 3. No editing needed beyond trimming; add the
captions below as on-screen text if your editor has titles, otherwise say
them as voice-over.

Before you start: app installed with the latest build (do **not** use
`flutter install`), markers on the walls, phone charged, Do Not Disturb on.

| # | Length | Screen | What to do | Caption / voice-over |
| --- | --- | --- | --- | --- |
| 1 | 10 s | Home screen (camera) | Hold the phone toward a wall with 2–3 markers. | "Visual–inertial SLAM with ArUco markers, entirely on an iPhone." |
| 2 | 15 s | Home → heart icon (diagnostics) | Scroll slowly: tracking state, image size, intrinsics, IMU rates, markers in view, detection time. Close. | "Camera at 10 Hz and IMU at 100 Hz on one clock; live diagnostics." |
| 3 | 40 s | Home screen | Settings row: label `demo`, experiment Closed loop. Stand in the resting spot. Start, hold still 5 s, walk once around the room facing the markers, come back to the resting spot, Stop. While walking, open the map icon for ~10 s (live map growing), then close it. | "Markers are detected live: green with ID and distance. The pose graph runs while we walk." |
| 4 | 10 s | Notice after Stop → open the session | Show the session screen: frames, rates, frame gaps 0, first image. | "Every recording is saved as a replayable dataset." |
| 5 | 25 s | Session → Optimize | Mode Mapping, markers on, gyro check on → Process. Wait on the progress screen. | "Detect markers, keyframes, gyro check, then our own Levenberg–Marquardt pose graph." |
| 6 | 25 s | Session → Map | Show the optimized trajectory with the markers; toggle ARKit only on; pinch to zoom; tap one marker to show its pose and counts. | "The trajectory against the marker map; loop closures pull the path back onto the markers." |
| 7 | 20 s | Session → Results | Show end-point gap, loop closures, detection rate, solve time; scroll the table of runs. | "Quantitative results for every run, exported as CSV." |
| 8 | 20 s | Optimize again with Marker observations **off** → Results | Show the baseline row next to the first run. | "The same recording without marker factors: the ARKit-only baseline." |
| 9 | 25 s | Session → Save map → `demo`. Home → settings → Relocalize against map: `demo`. | Start from another spot facing another wall; wait for "located after t s from ID i"; walk a few steps; Stop. | "A later run relocalizes in the saved map from its first marker sighting." |
| 10 | 15 s | Sessions → table icon | Share sheet with `all_metrics.csv` (cancel). Optionally show the report's results figure. | "All experiments, metrics and the dataset are in the repository and the report." |

Total: about 3.5 minutes.

Tips:
- Walk slowly and keep the phone upright; markers in view most of the time.
- If the badge shows "Limited", the app refuses Start and resets tracking:
  wait until it says SLAM tracking, then press Start again.
- After shot 9, set Relocalize back to None.
