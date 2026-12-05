import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

import '../core/se3.dart';
import '../dataset/session_files.dart';
import '../estimation/session_baselines.dart';
import '../estimation/session_optimizer.dart';
import 'marker_map.dart';

/// What a trajectory on the map is.
enum MapLayerKind {
  /// The pose-graph result (WP5).
  optimized('Optimized'),

  /// Baseline 1, ARKit odometry only.
  arkit('ARKit only'),

  /// Baseline 2, IMU dead reckoning (diverges within seconds).
  imu('IMU only'),

  /// The live estimate during a recording.
  live('Live');

  const MapLayerKind(this.label);

  final String label;
}

/// One trajectory: camera positions in W, in time order.
class MapLayer {
  const MapLayer(this.kind, this.points);

  final MapLayerKind kind;
  final List<Vector3> points;

  /// Path length, metres (3-D).
  double get lengthM {
    var d = 0.0;
    for (var i = 1; i < points.length; i++) {
      d += (points[i] - points[i - 1]).length;
    }
    return d;
  }
}

/// A marker on the map: pose in W and how often it was seen.
class MapMarkerInfo {
  const MapMarkerInfo({required this.id, required this.wTm, this.acceptedObservations, this.keyframeObservations});

  final int id;
  final Pose3 wTm;
  final int? acceptedObservations;
  final int? keyframeObservations;

  /// Heading of the marker's outward normal (its z axis) in W, radians from
  /// +x toward +y; null when the marker lies nearly flat.
  double? get facing => headingOfAxis(wTm.rotation, Vector3(0, 0, 1));

  /// Angle of the normal above the horizontal, degrees (0 for a wall
  /// marker).
  double get normalElevationDeg {
    final n = wTm.rotation.getColumn(2);
    return math.asin(n.z.clamp(-1.0, 1.0)) * 180 / math.pi;
  }
}

/// Everything the top-down map view draws (spec WP7).
class MapViewData {
  const MapViewData({
    required this.title,
    required this.frame,
    required this.layers,
    required this.markers,
    this.markerSideM,
    this.notes = const [],
    this.current,
  });

  final String title;

  /// What W is, in words.
  final String frame;
  final List<MapLayer> layers;
  final List<MapMarkerInfo> markers;
  final double? markerSideM;

  /// Short lines under the map (mode, iterations, ...).
  final List<String> notes;

  /// Live view: the current camera pose `wTc`.
  final Pose3? current;

  MapLayer? layer(MapLayerKind k) {
    for (final l in layers) {
      if (l.kind == k) return l;
    }
    return null;
  }

  MapMarkerInfo? marker(int id) {
    for (final m in markers) {
      if (m.id == id) return m;
    }
    return null;
  }

  /// Bounds (x, y) of the markers and the visible layers, at least
  /// [minSizeM] wide and tall; null when there is nothing to draw.
  (Vector2, Vector2)? bounds(Set<MapLayerKind> visible, {double minSizeM = 1}) {
    final pts = <Vector3>[
      for (final m in markers) m.wTm.translation,
      for (final l in layers)
        if (visible.contains(l.kind)) ...l.points,
      if (current != null) current!.translation,
    ];
    if (pts.isEmpty) return null;
    var lo = Vector2(pts.first.x, pts.first.y);
    var hi = lo.clone();
    for (final p in pts) {
      lo = Vector2(math.min(lo.x, p.x), math.min(lo.y, p.y));
      hi = Vector2(math.max(hi.x, p.x), math.max(hi.y, p.y));
    }
    final c = (lo + hi) / 2;
    final half = Vector2(math.max(hi.x - lo.x, minSizeM) / 2, math.max(hi.y - lo.y, minSizeM) / 2);
    return (c - half, c + half);
  }
}

/// The map of a processed session, from its result files: the optimized
/// trajectory and map when Optimize has run, else the Build map results.
/// Baselines are carried into the optimized run's W (`w_T_mapping_w` in
/// `optimization.json`). Throws when Build map has not run.
Future<MapViewData> loadSessionMap(Directory session, {String? title}) async {
  final dir = '${session.path}/${SessionFiles.results}';
  final arkitFile = File('$dir/$trajArkitFile');
  if (!await arkitFile.exists()) throw StateError('No results yet: run Build map or Optimize first.');
  final optFile = File('$dir/$optimizationSummaryFile');
  final trajOptFile = File('$dir/$trajOptimizedFile');
  Map<String, dynamic>? opt;
  if (await optFile.exists() && await trajOptFile.exists()) {
    opt = jsonDecode(await optFile.readAsString()) as Map<String, dynamic>;
  }
  final wTw0 = switch (opt?['w_T_mapping_w']) {
    final Map<String, dynamic> j => Pose3.fromJson(j),
    _ => Pose3.identity(),
  };
  List<Vector3> positions(List<TrajectoryRow> rows, [Pose3? t]) => [
        for (final r in rows) t == null ? r.wTc.translation : t.transform(r.wTc.translation),
      ];

  final layers = <MapLayer>[];
  if (opt != null) layers.add(MapLayer(MapLayerKind.optimized, positions(await readTrajectory(trajOptFile))));
  layers.add(MapLayer(MapLayerKind.arkit, positions(await readTrajectory(arkitFile), wTw0)));
  final imuFile = File('$dir/$trajImuFile');
  if (await imuFile.exists()) {
    final rows = await readTrajectory(imuFile);
    if (rows.isNotEmpty) layers.add(MapLayer(MapLayerKind.imu, positions(rows, wTw0)));
  }

  final map = await MarkerMap.load(File('$dir/$mapFile'));
  final notes = <String>[];
  if (opt != null) {
    final solve = opt['solve'] as Map<String, dynamic>?;
    notes.add('${opt['mode']} · ${opt['iterations']} iterations · final cost '
        '${(opt['final_cost'] as num).toStringAsFixed(1)}${solve?['converged'] == false ? ' (not converged)' : ''}');
    if (opt['known_markers'] case final String src) notes.add('known markers: $src');
  } else {
    notes.add('Build map only (first-sight map, no optimization)');
  }
  return MapViewData(
    title: title ?? session.uri.pathSegments.where((s) => s.isNotEmpty).last,
    frame: map.frame,
    layers: layers,
    markers: [
      for (final m in map.markers)
        MapMarkerInfo(
          id: m.id,
          wTm: m.wTm,
          acceptedObservations: m.acceptedObservations,
          keyframeObservations: m.keyframeObservations,
        ),
    ],
    markerSideM: map.markerSideM,
    notes: notes,
  );
}

/// A "nice" scale-bar length (1, 2 or 5 × 10ⁿ metres) no longer than
/// [maxM].
double niceScaleLength(double maxM) {
  if (maxM <= 0 || !maxM.isFinite) return 0;
  final p = math.pow(10, (math.log(maxM) / math.ln10).floor()).toDouble();
  for (final f in const [5.0, 2.0, 1.0]) {
    if (f * p <= maxM * (1 + 1e-9)) return f * p;
  }
  return p;
}

/// Text for a scale-bar length.
String scaleLabel(double m) => m >= 1
    ? '${m.toStringAsFixed(m == m.roundToDouble() ? 0 : 1)} m'
    : m >= 0.01
        ? '${(m * 100).toStringAsFixed(0)} cm'
        : '${(m * 1000).toStringAsFixed(0)} mm';
