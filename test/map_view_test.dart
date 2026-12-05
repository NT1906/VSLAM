// WP7: map data from the result files, the map transform and scale bar,
// "markers off", and the map screen (layers, marker tap, pinch zoom).

import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/gestures.dart';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/core/se3.dart';
import 'package:vslam/dataset/session_files.dart';
import 'package:vslam/dataset/session_reader.dart';
import 'package:vslam/estimation/pose_graph.dart';
import 'package:vslam/estimation/session_baselines.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/evaluation/ground_truth.dart';
import 'package:vslam/mapping/map_view_data.dart';
import 'package:vslam/mapping/marker_map.dart';
import 'package:vslam/screens/map_screen.dart';
import 'package:vslam/widgets/map_painter.dart';

import 'pose_graph_sim_test.dart' show simCalibration;
import 'relocalization_test.dart' show secondRun;
import 'sessions_ui_test.dart' show act, waitFor;
import 'support/simulator.dart';

Future<(Directory, OptimizationRun)> processSim(
  Directory tmp,
  RoomSimulation sim, {
  SlamMode mode = SlamMode.mapping,
  bool useMarkers = true,
}) async {
  final dir = await sim.writeSession(tmp, label: 'sim${tmp.listSync().length}');
  final run = await processSessionOptimization(
    await SessionReader.read(dir),
    calibration: simCalibration,
    mode: mode,
    knownMarkers: mode == SlamMode.mapping ? null : {for (final m in sim.markers) m.id: m.wTm},
    knownSource: mode == SlamMode.mapping ? null : 'sim',
    knownFrame: mode == SlamMode.mapping ? null : 'W = sim room',
    useMarkers: useMarkers,
    created: DateTime(2026, 12, 5),
  );
  return (dir, run);
}

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();
  late Directory tmp;
  setUp(() => tmp = Directory.systemTemp.createTempSync('vslam_wp7_'));
  tearDown(() => tmp.deleteSync(recursive: true));

  test('scale bar: 1-2-5 lengths and labels', () {
    expect(niceScaleLength(1.3), 1);
    expect(niceScaleLength(2.7), 2);
    expect(niceScaleLength(7.9), 5);
    expect(niceScaleLength(0.031), 0.02);
    expect(niceScaleLength(50), 50);
    expect(niceScaleLength(0), 0);
    expect(scaleLabel(2), '2 m');
    expect(scaleLabel(0.5), '50 cm');
    expect(scaleLabel(0.005), '5 mm');
  });

  test('map transform: x right, y up; fit puts the bounds inside the view; round trip', () {
    const size = Size(400, 300);
    final t = MapTransform.fit(Vector2(-1, 0), Vector2(3, 2), size, marginPx: 20);
    expect(t.scale, closeTo(math.min(360 / 4, 260 / 2), 1e-9));
    final a = t.toScreen(Vector3(-1, 0, 5));
    final b = t.toScreen(Vector3(3, 2, 0));
    expect(b.dx, greaterThan(a.dx));
    expect(b.dy, lessThan(a.dy), reason: 'y up the screen');
    for (final o in [a, b]) {
      expect(o.dx, inInclusiveRange(20 - 1e-9, 380 + 1e-9));
      expect(o.dy, inInclusiveRange(20 - 1e-9, 280 + 1e-9));
    }
    final w = t.toWorld(const Offset(123, 45));
    final back = t.toScreen(Vector3(w.x, w.y, 0));
    expect((back - const Offset(123, 45)).distance, lessThan(1e-9));
  });

  test('marker facing and normal elevation', () {
    final wall = MapMarkerInfo(id: 1, wTm: GroundTruthMarker.onWall(1, Vector3(1, 0, 1.4), 90).wTm);
    expect(wall.facing! * 180 / math.pi, closeTo(90, 1e-9));
    expect(wall.normalElevationDeg, closeTo(0, 1e-9));
    final flat = MapMarkerInfo(id: 2, wTm: Pose3.identity()); // z up: lying on a table
    expect(flat.facing, isNull);
    expect(flat.normalElevationDeg, closeTo(90, 1e-9));
  });

  test('session map after mapping Optimize: optimized, ARKit and IMU layers, the optimized markers', () async {
    final (dir, run) = await processSim(tmp, RoomSimulation(const SimConfig(laps: 1)));
    final d = await loadSessionMap(dir);
    expect(d.layers.map((l) => l.kind), [MapLayerKind.optimized, MapLayerKind.arkit, MapLayerKind.imu]);
    final opt = d.layer(MapLayerKind.optimized)!.points;
    expect(opt, hasLength(run.result.poses.length));
    for (final (k, p) in run.result.poses.indexed) {
      expect((opt[k] - p.translation).length, lessThan(1e-9));
    }
    expect(d.markers.map((m) => m.id), run.result.markers.keys.toList()..sort());
    expect(d.notes.first, startsWith('mapping · '));
    final b = d.bounds({MapLayerKind.optimized})!;
    for (final p in opt) {
      expect(p.x, inInclusiveRange(b.$1.x, b.$2.x));
    }
  });

  test('session map after relocalization: the ARKit baseline is carried into the map frame through the first fix', () async {
    final (dir, run) = await processSim(tmp, RoomSimulation(secondRun), mode: SlamMode.relocalization);
    final d = await loadSessionMap(dir);
    final opt = d.layer(MapLayerKind.optimized)!.points;
    final arkit = d.layer(MapLayerKind.arkit)!.points;
    final shift = run.shiftFromArkit;
    for (var k = 0; k < opt.length; k++) {
      expect((opt[k] - arkit[k]).length, closeTo(shift[k], 1e-6), reason: 'keyframe $k');
    }
    expect(d.frame, 'W = sim room');
    expect(d.notes, contains('known markers: sim'));
  });

  test('markers off: mapping returns ARKit odometry and keeps the first-sight map; anchoring keeps the surveyed markers', () async {
    final sim = RoomSimulation(const SimConfig(laps: 1));
    final (dir, run) = await processSim(tmp, sim, useMarkers: false);
    expect(run.result.markerFactors, 0);
    expect(run.result.loopClosures, isEmpty);
    for (final (k, p) in run.result.poses.indexed) {
      expect((p.translation - run.baselines.arkit[k].translation).length, lessThan(1e-9));
    }
    final map = await MarkerMap.load(File('${dir.path}/${SessionFiles.results}/$mapFile'));
    expect(map.method, 'first_sight_arkit');
    expect(run.toJson()['use_markers'], isFalse);

    final (dir2, run2) = await processSim(tmp, sim, mode: SlamMode.anchoring, useMarkers: false);
    expect(run2.result.markerFactors, 0);
    final map2 = await MarkerMap.load(File('${dir2.path}/${SessionFiles.results}/$mapFile'));
    expect(map2.ids, [for (final m in sim.markers) m.id]);
    for (final m in sim.markers) {
      expect((map2[m.id]!.wTm.translation - m.wTm.translation).length, lessThan(1e-9));
    }
  });

  testWidgets('map screen: layer chips, tap a marker for its pose and counts, pinch to zoom', (tester) async {
    final (dir, run) = (await tester.runAsync(() => processSim(tmp, RoomSimulation(const SimConfig(laps: 1)))))!;
    await act(tester, () => tester.pumpWidget(MaterialApp(home: MapScreen(session: dir, title: 'room walk'))));
    await waitFor(tester, find.byType(MapView));
    expect(find.textContaining('Optimized · '), findsOneWidget);
    expect(find.textContaining('ARKit only · '), findsOneWidget);
    expect(find.textContaining('IMU only · '), findsOneWidget);

    final state = tester.state<MapViewState>(find.byType(MapView));
    final origin = tester.getTopLeft(find.byType(MapView));
    final id = run.result.markers.keys.first;
    final at = state.transform!.toScreen(run.result.markers[id]!.translation);
    await tester.tapAt(origin + at);
    // A single tap is confirmed once the double-tap window has passed.
    await tester.pump(kDoubleTapTimeout + const Duration(milliseconds: 50));
    await tester.pumpAndSettle();
    expect(find.text('Marker ID $id'), findsOneWidget);
    expect(find.textContaining('accepted detections'), findsOneWidget);
    expect(find.textContaining('observations (marker factors)'), findsOneWidget);
    Navigator.of(tester.element(find.text('Marker ID $id'))).pop();
    await tester.pumpAndSettle();

    // Pinch out (two fingers moving apart together) zooms in; pinch in
    // zooms back out.
    Future<void> pinch(double from, double to) async {
      final c = tester.getCenter(find.byType(MapView));
      final g1 = await tester.startGesture(c - Offset(from, 0));
      final g2 = await tester.startGesture(c + Offset(from, 0));
      for (var i = 1; i <= 10; i++) {
        final d = from + (to - from) * i / 10;
        await g1.moveTo(c - Offset(d, 0));
        await g2.moveTo(c + Offset(d, 0));
        await tester.pump();
      }
      await g1.up();
      await g2.up();
      await tester.pump(kDoubleTapTimeout + const Duration(milliseconds: 50));
    }

    final before = state.transform!.scale;
    await pinch(20, 80);
    final zoomed = state.transform!.scale;
    // Flutter's scale gesture starts once the fingers have moved past its
    // slop, so the zoom is the span ratio from there (about 2× for this 4×
    // finger spread).
    expect(zoomed, greaterThan(before * 1.5));
    await pinch(80, 20);
    expect(state.transform!.scale, lessThan(zoomed / 1.5));

    // The IMU layer starts hidden; showing it refits the view to everything
    // visible (here the simulated IMU is noise-free, so the extent barely
    // changes; the point is the refit after the person zoomed).
    await tester.tap(find.textContaining('IMU only · '));
    await tester.pump();
    final data = (await tester.runAsync(() => loadSessionMap(dir)))!;
    final b = data.bounds({MapLayerKind.optimized, MapLayerKind.arkit, MapLayerKind.live, MapLayerKind.imu})!;
    final fit = MapTransform.fit(b.$1, b.$2, tester.getSize(find.byType(MapView)));
    expect(state.transform!.scale, closeTo(fit.scale, 1e-9));
  });
}
