import 'dart:io';

import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:provider/provider.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/dataset/session_files.dart';
import 'package:vslam/dataset/session_store.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/evaluation/ground_truth.dart';
import 'package:vslam/evaluation/session_metrics.dart' show readLatestMetricsSync;
import 'package:vslam/main.dart';
import 'package:vslam/mapping/marker_map.dart';
import 'package:vslam/screens/session_detail_screen.dart';
import 'package:vslam/services/live_relocalization.dart';
import 'package:vslam/estimation/session_baselines.dart' show mapFile;
import 'package:vslam/slam/ar_frame.dart';
import 'package:vslam/slam/ar_pose.dart' show ArTrackingState;
import 'package:vslam/slam/slam_service.dart';
import 'package:vslam/vision/aruco_detector.dart';
import 'package:vslam/vision/camera_model.dart';

import 'baselines_ui_test.dart' show CountingDetector;
import 'relocalization_test.dart' show obs, surveyOf;
import 'session_test.dart' show FakeImu;
import 'sessions_ui_test.dart' show act, waitFor;
import 'support/simulator.dart';

ArFrame trackedFrame(int tUs) => ArFrame(
      time: DateTime.fromMicrosecondsSinceEpoch(tUs),
      received: DateTime.fromMicrosecondsSinceEpoch(tUs),
      width: 960,
      height: 720,
      gray: Uint8List(0),
      intrinsics: const CameraIntrinsics(fx: 725, fy: 725, cx: 480, cy: 360, width: 960, height: 720),
      state: ArTrackingState.tracking,
      translation: Vector3(0.2, 1.4, -0.3),
      rotation: Quaternion.identity(),
    );

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();
  late Directory tmp;
  setUp(() {
    tmp = Directory.systemTemp.createTempSync('vslam_wp6_ui_');
    TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger.setMockMethodCallHandler(
      const MethodChannel('vslam/ar'),
      (call) async => call.method == 'checkAvailability' ? 'unsupported' : null,
    );
  });
  tearDown(() {
    TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger.setMockMethodCallHandler(const MethodChannel('vslam/ar'), null);
    tmp.deleteSync(recursive: true);
  });

  testWidgets('session screen: the processing screen offers anchoring from a ground-truth file; the result shows the first fix', (tester) async {
    final store = SessionStore(root: tmp, tempDir: tmp);
    final sim = RoomSimulation(const SimConfig(laps: 1));
    final dir = (await tester.runAsync(() async {
      await GroundTruthStore(tmp).save(surveyOf(sim));
      return sim.writeSession(store.ensureSessionsDir(), label: 'room walk');
    }))!;
    await act(
      tester,
      () => tester.pumpWidget(MaterialApp(home: SessionDetailScreen(store: store, directory: dir, detector: CountingDetector()))),
    );
    await waitFor(tester, find.text('Optimize'));
    await tester.ensureVisible(find.text('Optimize'));
    await tester.pumpAndSettle();
    await act(tester, () => tester.tap(find.text('Optimize')));
    await waitFor(tester, find.text('Process'));
    await tester.tap(find.text('Anchoring'));
    await tester.pumpAndSettle();
    expect(find.widgetWithText(DropdownButtonFormField<String>, 'sim-room'), findsOneWidget);
    // WP8: the same survey is chosen for the evaluation.
    expect(find.widgetWithText(DropdownButtonFormField<String?>, 'sim-room'), findsOneWidget);
    await tester.scrollUntilVisible(find.text('Process'), 200, scrollable: find.byType(Scrollable).first);
    await tester.pumpAndSettle();
    await act(tester, () => tester.tap(find.text('Process')));

    final summary = File('${dir.path}/${SessionFiles.results}/$optimizationSummaryFile');
    for (var i = 0; i < 300 && !summary.existsSync(); i++) {
      await tester.runAsync(() => Future<void>.delayed(const Duration(milliseconds: 100)));
      await tester.pump(const Duration(milliseconds: 50));
    }
    await waitFor(tester, find.text('Keyframes'));
    await tester.scrollUntilVisible(find.text('First fix'), 200, scrollable: find.byType(Scrollable).first);
    await tester.pumpAndSettle();
    expect(find.textContaining('anchoring:'), findsOneWidget);
    expect(find.text('ground_truth/sim-room.json'), findsOneWidget);
    expect(find.textContaining('s after Start'), findsOneWidget);
    final map = (await tester.runAsync(() => MarkerMap.load(File('${dir.path}/${SessionFiles.results}/$mapFile'))))!;
    expect(map.method, 'pose_graph_anchoring');
    expect(map.frame, startsWith('W = room frame of ground_truth/sim-room.json'));
    // WP8: evaluated against the survey; a Results button appears.
    final metrics = readLatestMetricsSync(dir)!;
    expect(metrics['ground_truth'], 'sim room');
    expect(metrics['alignment'], startsWith('none needed'));
    await tester.scrollUntilVisible(find.text('Results'), -200, scrollable: find.byType(Scrollable).first);
    expect(find.text('Results'), findsOneWidget);
  });

  testWidgets('camera screen: choosing a saved map shows live relocalization; a mapped marker fixes the pose', (tester) async {
    final store = SessionStore(root: tmp, tempDir: tmp);
    final known = {3: GroundTruthMarker.onWall(3, Vector3(2, 0, 1.4), 90).wTm};
    await tester.runAsync(
      () => MapStore(tmp).save(
        'lab',
        MarkerMap(
          markers: [for (final e in known.entries) MapMarker(id: e.key, wTm: e.value)],
          markerSideM: 0.15,
          method: 'test',
          frame: 'test frame',
        ),
      ),
    );
    final imu = FakeImu();
    await act(tester, () => tester.pumpWidget(VslamApp(imu: imu.service(), slam: SlamService(), store: store)));
    expect(find.textContaining('Map lab'), findsNothing);

    await tester.tap(find.byIcon(Icons.tune));
    await tester.pumpAndSettle();
    await tester.tap(find.widgetWithText(DropdownButtonFormField<String>, 'None'));
    await tester.pumpAndSettle();
    await tester.tap(find.text('lab').last);
    await tester.pumpAndSettle();
    await act(tester, () => tester.tap(find.text('Save settings')));
    await waitFor(tester, find.textContaining('looking for a mapped marker (IDs 3)'));

    final reloc = Provider.of<LiveRelocalization>(tester.element(find.text('Start')), listen: false);
    const t0 = 1796453758000000;
    reloc.onDetections(trackedFrame(t0), const FrameDetections([], 1));
    reloc.onDetections(trackedFrame(t0 + 1500000), FrameDetections([obs(3, 1.5, yaw: 0)], 1));
    await tester.pump();
    expect(find.textContaining('located after 1.5 s from ID 3'), findsOneWidget);
    // The fix keeps the camera where the detection puts it:
    // t_wc = t_wm − R_wm · t_cm (cTm has no rotation here) = (2, −1.5, 1.4).
    final p = reloc.relocalizer!.wTc!;
    expect((p.translation - Vector3(2, -1.5, 1.4)).length, lessThan(1e-9));
    expect((await tester.runAsync(() => store.loadSettings()))!.mapRoom, 'lab');
  });
}
