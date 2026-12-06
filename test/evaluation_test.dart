// WP8: the evaluation metrics (hand-checked values), the evaluation of
// simulated runs against a survey with checkpoint visits, the marker
// subset, the metrics files, the results screen and checkpoint marking.

import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/services/resource_monitor.dart';
import 'package:vslam/core/se3.dart';
import 'package:vslam/dataset/session_files.dart';
import 'package:vslam/dataset/session_reader.dart';
import 'package:vslam/dataset/session_store.dart';
import 'package:vslam/estimation/pose_graph.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/evaluation/ground_truth.dart';
import 'package:vslam/evaluation/metrics.dart';
import 'package:vslam/evaluation/session_metrics.dart';
import 'package:vslam/main.dart';
import 'package:vslam/screens/results_screen.dart';
import 'package:vslam/screens/survey_screen.dart';
import 'package:vslam/slam/slam_service.dart';

import 'live_mapping_test.dart' show frameAt;
import 'pose_graph_sim_test.dart' show cm, simCalibration;
import 'relocalization_test.dart' show surveyOf;
import 'session_test.dart' show FakeImu;
import 'sessions_ui_test.dart' show act, waitFor;
import 'support/simulator.dart';

const deg = math.pi / 180;

Pose3 at(double x, [double y = 0, double z = 0]) => Pose3(Matrix3.identity(), Vector3(x, y, z));

/// The simulated room walk with six checkpoint visits: the survey gets a
/// checkpoint under the true camera position at six frame times (spread
/// over the walk), and the session a `checkpoints.csv` marking them.
Future<(Directory, GroundTruth)> simWithCheckpoints(Directory root, RoomSimulation sim, {String label = 'sim'}) async {
  final dir = await sim.writeSession(root, label: label);
  final tracked = [for (final f in sim.frames) if (f.vTc != null) f];
  final visits = [for (var i = 1; i <= 6; i++) tracked[(tracked.length - 1) * i ~/ 7]];
  final csv = StringBuffer()..writeln(SessionFiles.checkpointsHeader);
  final checkpoints = <Checkpoint>[];
  for (final (i, f) in visits.indexed) {
    csv.writeln('${f.tUs},P$i');
    final p = f.truth.translation;
    checkpoints.add(Checkpoint('P$i', Vector3(p.x, p.y, 0)));
  }
  File('${dir.path}/${SessionFiles.checkpoints}').writeAsStringSync(csv.toString());
  final s = surveyOf(sim);
  final gt = GroundTruth(room: s.room, frame: s.frame, markers: s.markers, checkpoints: checkpoints, markerSideM: s.markerSideM);
  return (dir, gt);
}

Future<OptimizationRun> optimize(Directory dir, RoomSimulation sim,
        {SlamMode mode = SlamMode.mapping, GroundTruth? gt, Set<int>? markerIds, bool useMarkers = true, int minute = 0}) async =>
    processSessionOptimization(
      await SessionReader.read(dir),
      calibration: simCalibration,
      mode: mode,
      knownMarkers: mode == SlamMode.anchoring ? gt!.markerPoses : null,
      knownSource: mode == SlamMode.anchoring ? 'ground_truth/sim.json' : null,
      knownFrame: mode == SlamMode.anchoring ? 'W = sim room' : null,
      markerIds: markerIds,
      useMarkers: useMarkers,
      created: DateTime(2026, 12, 5, 12, minute),
    );

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();
  late Directory tmp;
  setUp(() => tmp = Directory.systemTemp.createTempSync('vslam_wp8_'));
  tearDown(() => tmp.deleteSync(recursive: true));

  group('metrics, hand-checked', () {
    test('error stats', () {
      final s = ErrorStats.of([3, 1, 2, 4])!;
      expect(s.n, 4);
      expect(s.mean, 2.5);
      expect(s.rms, closeTo(math.sqrt(30 / 4), 1e-12));
      expect(s.median, 2.5);
      expect(s.max, 4);
      expect(ErrorStats.of([5, 1, 3])!.median, 3);
      expect(ErrorStats.of([]), isNull);
    });

    test('pose at a time: keyframe pose moved by ARKit motion since that keyframe', () {
      final times = [0, 10];
      final poses = [at(10), at(20)];
      final vtc = [at(0), at(1)];
      final frames = [(0, at(0)), (5, at(0.5)), (10, at(1)), (12, at(1.2))];
      Vector3 p(int t) => poseAt(t, keyframeTimes: times, poses: poses, keyframeVTc: vtc, frames: frames)!.translation;
      expect(p(5).x, closeTo(10.5, 1e-12));
      expect(p(10).x, closeTo(20, 1e-12));
      expect(p(12).x, closeTo(20.2, 1e-12));
      expect(p(-3).x, closeTo(10, 1e-12), reason: 'before the first keyframe: the first one');
      expect(p(6).x, closeTo(10.5, 1e-12), reason: 'nearest frame is t = 5');
      // A keyframe without a pose (IMU gap) falls back to the one before.
      expect(poseAt(12, keyframeTimes: times, poses: [at(10), null], keyframeVTc: vtc, frames: frames)!.translation.x,
          closeTo(11.2, 1e-12));
    });

    test('yaw + translation alignment recovers a known transform; z is translation only', () {
      final est = [Vector3(0, 0, 1), Vector3(2, 0, 1.5), Vector3(2, 3, 0.5), Vector3(-1, 1, 1)];
      final truthT = Pose3(rotZ(37 * deg), Vector3(4, -2, 0.3));
      final truth = [for (final e in est) truthT.transform(e)];
      final t = alignYawTranslation(est, truth)!;
      expect(rotationAngle(t.rotation.transposed() * truthT.rotation), lessThan(1e-12));
      expect((t.translation - truthT.translation).length, lessThan(1e-12));
      expect(alignYawTranslation([Vector3.zero()], [Vector3.zero()]), isNull);
    });

    test('endpoint drift: 0.5 m gap over 11.5 m walked', () {
      final pts = [Vector3(0, 0, 0), Vector3(3, 0, 0), Vector3(3, 4, 0), Vector3(0.3, 0.4, 0)];
      final d = EndpointDrift.of(pts)!;
      expect(d.gapM, closeTo(0.5, 1e-12));
      expect(d.distanceM, closeTo(3 + 4 + 4.5, 1e-12));
      expect(d.perMetre, closeTo(0.5 / 11.5, 1e-12));
      final up = EndpointDrift.of([Vector3.zero(), Vector3(0.3, 0.4, 1.2)], distanceM: 10)!;
      expect(up.gapM, closeTo(1.3, 1e-12));
      expect(up.horizontalGapM, closeTo(0.5, 1e-12));
      expect(up.perMetre, closeTo(0.13, 1e-12));
    });

    test('heading and rotation errors', () {
      // Camera looking along +x (optical axis z = +x, y down).
      final lookX = Matrix3.columns(Vector3(0, -1, 0), Vector3(0, 0, -1), Vector3(1, 0, 0));
      expect(cameraHeading(Pose3(lookX, Vector3.zero()))!, closeTo(0, 1e-12));
      expect(cameraHeading(Pose3(rotZ(90 * deg) * lookX, Vector3.zero()))! / deg, closeTo(90, 1e-9));
      final down = Matrix3.columns(Vector3(1, 0, 0), Vector3(0, -1, 0), Vector3(0, 0, -1));
      expect(cameraHeading(Pose3(down, Vector3.zero())), isNull, reason: 'pointing at the floor');
      expect(headingDifference(170 * deg, -170 * deg) / deg, closeTo(-20, 1e-9));
      expect(rotationErrorDeg(rotZ(0.1), rotZ(0.3)), closeTo(0.2 / deg, 1e-9));
    });

    test('marker gaps: stretches without an accepted marker, with the distance walked', () {
      // Frames every 0.5 s along x, 0.1 m apart; markers at 0, 1.0 and 3.0 s.
      final frames = [for (var i = 0; i <= 8; i++) (i * 500000, Vector3(0.1 * i, 0, 0))];
      final gaps = markerGaps(frames, {0, 1000000, 3000000});
      // 0→1 s, 1→3 s and 3→4 s (the end); 1 s counts. Longest first.
      expect([for (final g in gaps) g.durationS], [closeTo(2, 1e-12), closeTo(1, 1e-12), closeTo(1, 1e-12)]);
      expect(gaps.first.distanceM, closeTo(0.4, 1e-12));
      expect(gaps.first.startUs, 1000000);
      expect(markerGaps(frames, {0, 1000000, 3000000}, minS: 1.5), hasLength(1));
      expect(markerGaps(frames, {for (final f in frames) f.$1}), isEmpty);
      final none = markerGaps(frames, {});
      expect(none.single.durationS, closeTo(4, 1e-12));
      expect(none.single.distanceM, closeTo(0.8, 1e-12));
    });

    test('survey check: blocks bad input, warns on doubtful input', () {
      GroundTruthMarker wall(int id, double x, double y, double z, double f) => GroundTruthMarker.onWall(id, Vector3(x, y, z), f);
      final good = GroundTruth(
        room: 'lab',
        frame: 'f',
        markers: [for (var i = 0; i < 6; i++) wall(i, 0.5 + i, 0, 1.4, 90)],
        checkpoints: [Checkpoint('A', Vector3(1, 1, 0)), Checkpoint('B', Vector3(2, 1, 0)), Checkpoint('C', Vector3(3, 1, 0))],
        markerSideM: 0.142,
      );
      final ok = checkSurvey(good);
      expect(ok.errors, isEmpty);
      expect(ok.warnings, isEmpty);
      final bad = checkSurvey(GroundTruth(
        room: ' ',
        frame: 'f',
        markers: [wall(3, 1, 0, 1.4, 90), wall(3, 2, 0, 0, 90), wall(60, -1, 0.4, 1.4, 90)],
        checkpoints: [Checkpoint('A', Vector3.zero())],
        markerSideM: 14.2,
      ));
      expect(bad.errors.join('\n'), allOf(contains('name'), contains('listed twice'), contains('0–9'), contains('height'),
          contains('not negative'), contains('Marker side')));
      expect(bad.warnings.join('\n'), allOf(contains('6–10'), contains('y = 0.4 m'), contains('checkpoint')));
      expect(parseMeasure('1,25'), 1.25);
      expect(parseMeasure(' 0.5 '), 0.5);
      expect(parseMeasure('abc'), isNull);
    });

    test('metrics CSV: parse, group by run, combine sessions', () {
      const text = '$metricsCsvHeader\n'
          'r1,s,mapping,checkpoint_error_rms,optimized,0.03,m,6\n'
          'r1,s,mapping,checkpoint_error_rms,arkit,0.2,m,6\n'
          'r2,s,mapping · markers off,drift_per_metre,optimized,1.5,%,1\n'
          'garbage line\n';
      final rows = parseMetricsCsv(text);
      expect(rows, hasLength(3));
      final runs = compareRuns(rows);
      expect(runs.map((r) => r.label), ['mapping', 'mapping · markers off']);
      expect(runs.first['checkpoint_error_rms/arkit'], 0.2);
      expect(runs.first['checkpoint_error_rms/optimized'], 0.03);
      expect(runs.last['drift_per_metre/optimized'], 1.5);

      for (final name in ['a', 'b']) {
        final d = Directory('${tmp.path}/sessions/$name/${SessionFiles.results}')..createSync(recursive: true);
        File('${d.path}/$metricsCsvFile').writeAsStringSync(text);
      }
      final all = combinedMetricsCsv(Directory('${tmp.path}/sessions'));
      expect(all.split('\n').where((l) => l == metricsCsvHeader), hasLength(1));
      expect(parseMetricsCsv(all), hasLength(6));
    });
  });

  test('simulated walk: checkpoint, heading and marker errors; optimized beats ARKit; anchoring needs no fit', () async {
    final sim = RoomSimulation(SimConfig.reference(seed: 1));
    final (dir, gt) = await simWithCheckpoints(tmp, sim);
    final data = await SessionReader.read(dir);
    expect(data.checkpoints.map((c) => c.$2), ['P0', 'P1', 'P2', 'P3', 'P4', 'P5']);

    final mapping = await optimize(dir, sim);
    final m = await evaluateAndWrite(data, mapping, gt: gt, created: DateTime(2026, 12, 5, 12));
    expect(m.alignment, startsWith('yaw + translation fitted on ${sim.markers.length} markers'));
    final opt = m.trajectory('optimized')!;
    final ark = m.trajectory('arkit')!;
    expect(opt.checkpoints, hasLength(6));
    expect(opt.headingErrorsDeg, isNotEmpty);
    expect(m.markerErrors, hasLength(sim.markers.length));

    final anchoring = await optimize(dir, sim, mode: SlamMode.anchoring, gt: gt, minute: 1);
    final a = await evaluateAndWrite(data, anchoring, gt: gt, created: DateTime(2026, 12, 5, 12, 1));
    expect(a.alignment, startsWith('none needed'));
    final aOpt = a.trajectory('optimized')!;

    // ignore: avoid_print
    print('WP8 sim: checkpoint RMS mapping ${cm(opt.checkpointStats!.rms)} vs ARKit ${cm(ark.checkpointStats!.rms)}, '
        'anchoring ${cm(aOpt.checkpointStats!.rms)}; heading mean ${opt.headingStats!.mean.toStringAsFixed(2)}° '
        'vs ARKit ${ark.headingStats!.mean.toStringAsFixed(2)}°; marker error mean ${cm(m.markerPositionStats!.mean)}, '
        '${m.markerOrientationStats!.mean.toStringAsFixed(2)}°; drift optimized '
        '${(opt.endpoint!.perMetre * 100).toStringAsFixed(2)} % vs ARKit ${(ark.endpoint!.perMetre * 100).toStringAsFixed(2)} %');
    expect(opt.checkpointStats!.rms, lessThan(ark.checkpointStats!.rms));
    expect(opt.checkpointStats!.rms, lessThan(0.05));
    expect(aOpt.checkpointStats!.rms, lessThan(0.05));
    expect(m.markerPositionStats!.mean, lessThan(0.03));
    expect(m.markerOrientationStats!.mean, lessThan(2));
    expect(opt.headingStats!.mean, lessThan(2));

    // Both runs are in the CSV; the JSON is the latest.
    final runs = compareRuns(readMetricsCsvSync(dir));
    expect(runs.map((r) => r.label), [mapping.label, anchoring.label]);
    expect(runs.first['checkpoint_error_rms/optimized'], closeTo(opt.checkpointStats!.rms, 1e-9));
    expect(readLatestMetricsSync(dir)!['mode'], 'anchoring');
    // The simulated walk loses the markers for a while (marker-loss metric).
    expect(m.markerGaps, isNotEmpty);
    expect(m.markerGaps.first.distanceM, greaterThan(0));
  }, timeout: const Timeout(Duration(minutes: 5)));

  test('marker subset: only the chosen markers are factors; label and files say so', () async {
    final sim = RoomSimulation(const SimConfig(laps: 1));
    final dir = await sim.writeSession(tmp, label: 'subset');
    final ids = [for (final m in sim.markers) m.id]..sort();
    final keep = ids.take(2).toSet();
    final run = await optimize(dir, sim, markerIds: keep);
    expect(run.result.markers.keys.toSet(), keep);
    expect(run.label, contains('markers ${keep.join('+')}'));
    expect(run.label, isNot(contains(',')));
    // Memory and battery: the recording's from resources.json, the
    // processing run's passed in.
    await writeRecordingResources(
      dir,
      SessionFiles.resources,
      ResourceSummary.of(const [
        ResourceSample(tS: 0, memoryMb: 180, battery: 0.9),
        ResourceSample(tS: 120, memoryMb: 220, battery: 0.89, thermal: 1),
      ])!,
    );
    final processing = ResourceSummary.of(const [
      ResourceSample(tS: 0, memoryMb: 300, battery: 0.89),
      ResourceSample(tS: 2, memoryMb: 340, battery: 0.89),
    ]);
    final m = await evaluateAndWrite(await SessionReader.read(dir), run, processing: processing);
    expect(m.groundTruth, isNull);
    expect(m.trajectory('optimized')!.checkpoints, isEmpty);
    expect(m.trackingLostRate, isNotNull);
    expect(m.trackingLostRate, inInclusiveRange(0, 100));
    final rows = readMetricsCsvSync(dir);
    expect(rows.map((r) => r.metric), containsAll(['path_length', 'endpoint_gap', 'drift_per_metre', 'optimization_time']));
    expect(rows.map((r) => r.metric), contains('tracking_lost_rate'));
    expect(rows.map((r) => r.metric), isNot(contains('checkpoint_error_rms')));
    double v(String metric, String phase) => rows.firstWhere((r) => r.metric == metric && r.trajectory == phase).value;
    expect(v('memory_peak', 'recording'), 220);
    expect(v('battery_used', 'recording'), closeTo(1, 1e-9));
    expect(v('battery_per_hour', 'recording'), closeTo(30, 1e-6));
    expect(v('thermal_state_max', 'recording'), 1);
    expect(v('memory_peak', 'processing'), 340);
    expect(rows.where((r) => r.metric == 'battery_per_hour' && r.trajectory == 'processing'), isEmpty);
    final json = readLatestMetricsSync(dir)!;
    expect((json['resources_recording'] as Map)['memory_peak_mb'], 220);
    expect((json['resources_processing'] as Map)['memory_peak_mb'], 340);
  }, timeout: const Timeout(Duration(minutes: 5)));

  testWidgets('results screen: latest run per trajectory and the comparison of runs', (tester) async {
    final sim = RoomSimulation(const SimConfig(laps: 1));
    final dir = (await tester.runAsync(() async {
      final (dir, gt) = await simWithCheckpoints(tmp, sim);
      final data = await SessionReader.read(dir);
      await evaluateAndWrite(data, await optimize(dir, sim, useMarkers: false), gt: gt, created: DateTime(2026, 12, 5, 12));
      await evaluateAndWrite(data, await optimize(dir, sim, minute: 1), gt: gt, created: DateTime(2026, 12, 5, 12, 1));
      return dir;
    }))!;
    await act(tester, () => tester.pumpWidget(MaterialApp(home: ResultsScreen(session: dir, title: 'room walk'))));
    expect(find.text('Latest run'), findsOneWidget);
    expect(find.textContaining('Ground truth sim room: yaw + translation fitted'), findsOneWidget);
    expect(find.text('Optimized'), findsOneWidget);
    expect(find.text('ARKit only'), findsOneWidget);
    expect(find.text('IMU only'), findsOneWidget);
    expect(find.textContaining('Without markers'), findsOneWidget);
    await tester.scrollUntilVisible(find.text('mapping · markers off'), 200, scrollable: find.byType(Scrollable).first);
    expect(find.text('All runs of this session (2)'), findsOneWidget);
    expect(find.text('mapping · markers off'), findsOneWidget);
    expect(find.byTooltip('Share metrics'), findsOneWidget);

    await act(tester, () => tester.pumpWidget(MaterialApp(home: ResultsScreen(key: const ValueKey('empty'), session: tmp, title: 'empty'))));
    expect(find.textContaining('No results yet'), findsOneWidget);
  });

  testWidgets('checkpoint button while recording writes checkpoints.csv at the latest frame time', (tester) async {
    TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger.setMockMethodCallHandler(
      const MethodChannel('vslam/ar'),
      (call) async => call.method == 'checkAvailability' ? 'unsupported' : null,
    );
    addTearDown(() => TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger
        .setMockMethodCallHandler(const MethodChannel('vslam/ar'), null));
    final store = SessionStore(root: tmp, tempDir: tmp);
    await tester.runAsync(() => GroundTruthStore(tmp).save(GroundTruth(
          room: 'lab',
          frame: 'f',
          markers: const [],
          checkpoints: [Checkpoint('A', Vector3(1, 1, 0)), Checkpoint('B', Vector3(2, 1, 0))],
          markerSideM: 0.15,
        )));
    final slam = SlamService();
    await act(tester, () => tester.pumpWidget(VslamApp(imu: FakeImu().service(), slam: slam, store: store)));
    expect(find.textContaining('Checkpoint'), findsNothing, reason: 'only while recording');
    await act(tester, () async {
      await tester.tap(find.text('Start'));
      await tester.pump();
    });
    const t = 1796453758000000;
    slam.handleFrame(frameAt(t, 0));
    await tester.pump();

    await act(tester, () => tester.tap(find.text('Checkpoint')));
    await waitFor(tester, find.text('Over which checkpoint?'));
    await act(tester, () => tester.tap(find.widgetWithText(ActionChip, 'B')));
    await waitFor(tester, find.text('Checkpoint B marked'));
    expect(find.text('Checkpoint (1)'), findsOneWidget);

    await act(tester, () => tester.tap(find.text('Stop')));
    await waitFor(tester, find.textContaining('Saved '));
    final session = store.sessionsDir.listSync().whereType<Directory>().single;
    expect(File('${session.path}/${SessionFiles.checkpoints}').readAsStringSync(), '${SessionFiles.checkpointsHeader}\n$t,B\n');
    final data = (await tester.runAsync(() => SessionReader.read(session)))!;
    expect(data.checkpoints, [(t, 'B')]);
  });

  testWidgets('room survey screen: enter markers and checkpoints, save, reload', (tester) async {
    await act(tester, () => tester.pumpWidget(MaterialApp(home: SurveyScreen(root: tmp))));
    await tester.enterText(find.widgetWithText(TextField, 'Printed marker side (black square), cm'), '14,2');

    Future<void> addMarker(int id, String x, String y, String z) async {
      await tester.tap(find.text('Add marker'));
      await tester.pumpAndSettle();
      await tester.enterText(find.widgetWithText(TextField, 'Marker ID (printed under it)'), '$id');
      await tester.enterText(find.widgetWithText(TextField, 'x of centre (m)'), x);
      await tester.enterText(find.widgetWithText(TextField, 'y of centre (m)'), y);
      await tester.enterText(find.widgetWithText(TextField, 'z: centre height above floor (m)'), z);
      await tester.tap(find.text('OK'));
      await tester.pumpAndSettle();
    }

    await addMarker(4, '1.2', '0', '1.40');
    await addMarker(1, '2.5', '0', '1.38');
    expect(find.text('Markers (2)'), findsOneWidget);
    expect(find.text('x 1.20  y 0.00  z 1.40 m · faces 90°'), findsOneWidget);

    await tester.ensureVisible(find.text('Add checkpoint'));
    await tester.pumpAndSettle();
    await tester.tap(find.text('Add checkpoint'));
    await tester.pumpAndSettle();
    await tester.enterText(find.widgetWithText(TextField, 'x of the tape cross (m)'), '1');
    await tester.enterText(find.widgetWithText(TextField, 'y of the tape cross (m)'), '1.5');
    await tester.tap(find.text('OK'));
    await tester.pumpAndSettle();
    expect(find.text('Checkpoint A'), findsOneWidget);

    await act(tester, () => tester.tap(find.text('Save')));
    final gt = GroundTruth.loadSync(GroundTruthStore(tmp).fileFor('lab'));
    expect(gt.markers.map((m) => m.id), [1, 4]);
    expect(gt.markerSideM, closeTo(0.142, 1e-12));
    expect(gt.markers.last.wTm.translation.z, closeTo(1.4, 1e-12));
    expect(gt.checkpoints.single.position.y, closeTo(1.5, 1e-12));
    await tester.scrollUntilVisible(find.textContaining('Saved ground_truth/lab.json'), 200,
        scrollable: find.byType(Scrollable).first);
    expect(find.textContaining('6–10 markers'), findsOneWidget, reason: 'warning, not an error');

    // Reopened: the saved survey is loaded.
    await act(tester, () => tester.pumpWidget(MaterialApp(home: SurveyScreen(key: const ValueKey(2), root: tmp))));
    expect(find.text('Markers (2)'), findsOneWidget);
    await tester.scrollUntilVisible(find.text('Checkpoint A'), 200, scrollable: find.byType(Scrollable).first);
    expect(find.text('Checkpoint A'), findsOneWidget);
  });
}
