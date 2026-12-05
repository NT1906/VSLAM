import 'dart:convert';
import 'dart:io';

import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:vslam/dataset/session_files.dart';
import 'package:vslam/dataset/session_store.dart';
import 'package:vslam/estimation/pose_graph.dart';
import 'package:vslam/estimation/session_baselines.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/mapping/marker_map.dart';
import 'package:vslam/screens/session_detail_screen.dart';

import 'baselines_ui_test.dart' show CountingDetector;
import 'sessions_ui_test.dart' show act, waitFor;
import 'support/simulator.dart';

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();
  late Directory tmp;
  setUp(() => tmp = Directory.systemTemp.createTempSync('vslam_wp5_ui_'));
  tearDown(() => tmp.deleteSync(recursive: true));

  testWidgets('session screen: Optimize runs the pose graph and writes its results', (tester) async {
    final store = SessionStore(root: tmp, tempDir: tmp);
    final dir = (await tester.runAsync(
      () => RoomSimulation(const SimConfig(laps: 1)).writeSession(store.ensureSessionsDir(), label: 'room walk'),
    ))!;
    await act(
      tester,
      () => tester.pumpWidget(MaterialApp(home: SessionDetailScreen(store: store, directory: dir, detector: CountingDetector()))),
    );
    await waitFor(tester, find.text('Optimize'));
    await tester.ensureVisible(find.text('Optimize'));
    await tester.pumpAndSettle();
    await act(tester, () => tester.tap(find.text('Optimize')));
    await waitFor(tester, find.text('Process'));
    // Mapping is the only mode without a ground-truth file or saved map.
    expect(tester.widget<SegmentedButton<SlamMode>>(find.byType(SegmentedButton<SlamMode>)).selected, {SlamMode.mapping});
    await act(tester, () => tester.tap(find.text('Process')));
    // The solve runs in another isolate; give it real time.
    final summaryFile = File('${dir.path}/${SessionFiles.results}/$optimizationSummaryFile');
    for (var i = 0; i < 300 && !summaryFile.existsSync(); i++) {
      await tester.runAsync(() => Future<void>.delayed(const Duration(milliseconds: 100)));
      await tester.pump(const Duration(milliseconds: 50));
    }
    await waitFor(tester, find.text('Keyframes'));
    // The result cards push the optimization card below the lazily built
    // part of the list.
    await tester.scrollUntilVisible(find.text('Pose graph'), 200, scrollable: find.byType(Scrollable).first);
    await tester.pumpAndSettle();
    expect(find.textContaining('mapping:'), findsOneWidget);
    expect(find.text('Gyro check'), findsOneWidget);

    final results = '${dir.path}/${SessionFiles.results}';
    for (final f in [trajOptimizedFile, optimizationSummaryFile, mapFirstSightFile, mapFile]) {
      expect(File('$results/$f').existsSync(), isTrue, reason: f);
    }
    final summary = jsonDecode(File('$results/$optimizationSummaryFile').readAsStringSync()) as Map<String, dynamic>;
    expect(summary['mode'], 'mapping');
    final map = (await tester.runAsync(() => MarkerMap.load(File('$results/$mapFile'))))!;
    expect(map.method, 'pose_graph_mapping');
  });
}
