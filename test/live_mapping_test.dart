// WP7: the live (incremental) pose graph on the simulated room, the live
// map screen and the extended diagnostics.

import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:provider/provider.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/calibration/session_alignment.dart';
import 'package:vslam/dataset/session_files.dart';
import 'package:vslam/dataset/session_reader.dart';
import 'package:vslam/dataset/session_store.dart';
import 'package:vslam/estimation/live_mapper.dart';
import 'package:vslam/estimation/pose_graph.dart';
import 'package:vslam/estimation/session_baselines.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/main.dart';
import 'package:vslam/services/live_mapping.dart';
import 'package:vslam/slam/ar_frame.dart';
import 'package:vslam/slam/ar_pose.dart' show ArTrackingState;
import 'package:vslam/slam/slam_service.dart';
import 'package:vslam/vision/aruco_detector.dart';
import 'package:vslam/vision/camera_model.dart';
import 'package:vslam/vision/marker_observation.dart';
import 'package:vslam/vision/session_detection.dart';

import 'pose_graph_sim_test.dart' show SimRun, cm, simCalibration;
import 'relocalization_test.dart' show obs;
import 'session_test.dart' show FakeImu;
import 'sessions_ui_test.dart' show act, waitFor;
import 'support/simulator.dart';

ArFrame frameAt(int tUs, double x) => ArFrame(
      time: DateTime.fromMicrosecondsSinceEpoch(tUs),
      received: DateTime.fromMicrosecondsSinceEpoch(tUs),
      width: 960,
      height: 720,
      gray: Uint8List(0),
      intrinsics: const CameraIntrinsics(fx: 725, fy: 725, cx: 480, cy: 360, width: 960, height: 720),
      state: ArTrackingState.tracking,
      translation: Vector3(x, 1.4, -0.3),
      rotation: Quaternion.identity(),
    );

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();
  late Directory tmp;
  setUp(() {
    tmp = Directory.systemTemp.createTempSync('vslam_wp7_live_');
    TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger.setMockMethodCallHandler(
      const MethodChannel('vslam/ar'),
      (call) async => call.method == 'checkAvailability' ? 'unsupported' : null,
    );
  });
  tearDown(() {
    TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger.setMockMethodCallHandler(const MethodChannel('vslam/ar'), null);
    tmp.deleteSync(recursive: true);
  });

  test('live mapper: same keyframes and incremental poses as the batch path; beats ARKit odometry', () async {
    final sim = RoomSimulation(SimConfig.reference(seed: 1));
    final dir = await sim.writeSession(tmp, label: 'live');
    final data = await SessionReader.read(dir);
    final detections = await readDetections(dir);
    final byTime = <int, List<MarkerObservation>>{};
    for (final (t, m) in detections) {
      (byTime[t] ??= []).add(m);
    }

    // Live: frame by frame, as the camera screen feeds it.
    final live = LiveMapper(markerSideM: data.meta.settings.markerSideM, calibration: simCalibration);
    var maxSolveMs = 0.0;
    for (final f in data.frames) {
      live.update(f.event.tUs, f.event.vioPose, f.event.intrinsics, byTime[f.event.tUs] ?? const []);
      final s = live.mapper?.lastSolve;
      if (s != null) maxSolveMs = math.max(maxSolveMs, s.elapsedMs);
    }

    // Batch: the incremental pass that mapping mode starts from.
    final baselines = computeBaselines(data, detections);
    final input = graphInputFor(data, baselines, detections, calibration: simCalibration);
    final batch = IncrementalMapper(x0: baselines.arkit.first, markerSideM: input.markerSideM);
    for (final kf in input.keyframes) {
      batch.add(kf,
          edge: kf.index == 0 ? null : input.edges[kf.index - 1],
          detections: input.detections[kf.index]!,
          intrinsics: input.intrinsics[kf.index]);
    }

    expect([for (final k in live.keyframes) k.tUs], [for (final k in baselines.keyframes) k.tUs]);
    final inc = live.mapper!;
    expect(inc.poses, hasLength(batch.poses.length));
    for (var k = 0; k < batch.poses.length; k++) {
      expect((inc.poses[k].translation - batch.poses[k].translation).length, lessThan(1e-9), reason: 'keyframe $k');
    }
    expect(inc.loopClosures.length, batch.loopClosures.length);
    expect(inc.loopClosures, isNotEmpty);

    // Against the truth, in the mapping frame.
    final wTroom = sim.roomInW(baselines.wTv);
    final truth = {for (final f in sim.frames) f.tUs: f.truth};
    final liveErr = [for (final (k, kf) in live.keyframes.indexed) (inc.poses[k].translation - (wTroom * truth[kf.tUs]!).translation).length];
    final arkitErr = [for (final (k, kf) in live.keyframes.indexed) (live.arkit[k].translation - (wTroom * truth[kf.tUs]!).translation).length];
    final current = live.current!;
    final endErr = (current.translation - (wTroom * sim.frames.last.truth).translation).length;
    // ignore: avoid_print
    print('live mapper: ${live.keyframes.length} keyframes, ${inc.solves} re-optimizations (longest ${maxSolveMs.toStringAsFixed(0)} ms), '
        'loop closures ${inc.loopClosures.length}; RMSE live ${cm(SimRun.rmse(liveErr))} vs ARKit ${cm(SimRun.rmse(arkitErr))}; '
        'current pose at the end ${cm(endErr)} from the truth');
    expect(SimRun.rmse(liveErr), lessThan(SimRun.rmse(arkitErr)));
  }, timeout: const Timeout(Duration(minutes: 5)));

  testWidgets('live map while recording, and the extended diagnostics', (tester) async {
    final store = SessionStore(root: tmp, tempDir: tmp);
    // A processed session with an IMU alignment and an Optimize summary.
    await tester.runAsync(() async {
      final results = Directory('${store.sessionsDir.path}/2026-12-05_10-00-00_old/${SessionFiles.results}')..createSync(recursive: true);
      File('${results.path}/$imuAlignmentFile').writeAsStringSync(jsonEncode({'offset_us': -2300}));
      File('${results.path}/$optimizationSummaryFile')
          .writeAsStringSync(jsonEncode({'mode': 'mapping', 'iterations': 6, 'final_cost': 210.6, 'elapsed_ms': 58.8}));
    });
    final imu = FakeImu();
    await act(tester, () => tester.pumpWidget(VslamApp(imu: imu.service(), slam: SlamService(), store: store)));
    final live = Provider.of<LiveMapping>(tester.element(find.text('Start')), listen: false);

    await act(tester, () async {
      await tester.tap(find.text('Start'));
      await tester.pump();
    });
    const t0 = 1796453758000000;
    for (var i = 0; i < 12; i++) {
      // 0.1 m per frame: a keyframe every third frame; marker 3 in view.
      live.onDetections(frameAt(t0 + i * 100000, 0.1 * i), FrameDetections([obs(3, 1.5)], 12));
    }
    await tester.pump();
    expect(live.mapper!.keyframes.length, greaterThanOrEqualTo(4));

    await act(tester, () => tester.tap(find.byTooltip('Live map')));
    await waitFor(tester, find.textContaining('keyframes ·'));
    expect(find.textContaining('keyframes · 1 marker · 0 loop closures'), findsOneWidget);
    expect(find.textContaining('Live · '), findsOneWidget); // layer chip
    await act(tester, () async => Navigator.of(tester.element(find.textContaining('keyframes ·'))).pop());
    await tester.pumpAndSettle();

    await act(tester, () => tester.tap(find.byTooltip('Diagnostics')));
    await waitFor(tester, find.text('Markers in view'));
    expect(find.text('accepted 3'), findsOneWidget);
    expect(find.textContaining('ms per frame'), findsOneWidget);
    expect(find.textContaining('keyframes, 1 marker, 0 loop closures'), findsOneWidget);
    expect(find.text('-2.3 ms, from 2026-12-05_10-00-00_old'), findsOneWidget);
    expect(find.text('59 ms, 6 iterations, final cost 210.6 (mapping, 2026-12-05_10-00-00_old)'), findsOneWidget);

    await act(tester, () async {
      Navigator.of(tester.element(find.text('Markers in view'))).pop();
      await tester.pump();
    });
    await act(tester, () => tester.tap(find.text('Stop')));
    await waitFor(tester, find.textContaining('Saved '));
  });
}
