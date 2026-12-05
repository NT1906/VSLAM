import 'dart:convert';
import 'dart:io';
import 'dart:isolate';

import 'package:vector_math/vector_math_64.dart';

import '../calibration/camera_calibration.dart';
import '../calibration/imu_alignment.dart';
import '../core/se3.dart';
import '../dataset/sensor_event.dart';
import '../dataset/session_files.dart';
import '../dataset/session_reader.dart';
import '../mapping/marker_map.dart';
import '../vision/aruco_detector.dart';
import '../vision/marker_observation.dart';
import '../vision/session_detection.dart';
import 'config.dart';
import 'gyro_check.dart';
import 'imu_propagator.dart';
import 'pose_graph.dart';
import 'relocalizer.dart';
import 'session_baselines.dart';

/// `results/traj_optimized.csv`: the pose-graph trajectory at every keyframe.
const trajOptimizedFile = 'traj_optimized.csv';

/// `results/optimization.json`: summary of the WP5 run.
const optimizationSummaryFile = 'optimization.json';

/// `results/map_first_sight.json`: the WP4 map, kept when Optimize replaces
/// `map.json` with the optimized one.
const mapFirstSightFile = 'map_first_sight.json';

/// Header of `traj_optimized.csv`.
const trajOptimizedHeader = 'kf,t_us,tx,ty,tz,qx,qy,qz,qw,shift_from_arkit_m';

/// Time to first fix of a session against known marker poses (spec WP6):
/// the session's frames replayed through the live [Relocalizer], so the
/// rule is the one used on the camera screen, but on every saved frame.
class FirstFixTiming {
  const FirstFixTiming({
    required this.fixTUs,
    required this.markerId,
    required this.distanceM,
    required this.fromFirstFrameS,
    required this.fromFirstTrackedS,
    required this.framesChecked,
  });

  final int fixTUs;
  final int markerId;
  final double distanceM;

  /// Seconds from the first frame of the recording (Start).
  final double fromFirstFrameS;

  /// Seconds from the first frame ARKit tracked (relocalization cannot
  /// start before that).
  final double fromFirstTrackedS;

  /// Frames replayed up to and including the fix.
  final int framesChecked;

  Map<String, dynamic> toJson() => {
        'fix_t_us': fixTUs,
        'marker_id': markerId,
        'distance_m': distanceM,
        'from_first_frame_s': fromFirstFrameS,
        'from_first_tracked_s': fromFirstTrackedS,
        'frames_checked': framesChecked,
      };
}

/// Replays [data]'s frames with their [detections] through a [Relocalizer]
/// on [known]; null when no known marker is ever accepted.
FirstFixTiming? firstFixTiming(SessionData data, List<(int, MarkerObservation)> detections, Map<int, Pose3> known) {
  if (data.frames.isEmpty) return null;
  final byTime = <int, List<MarkerObservation>>{};
  for (final (t, m) in detections) {
    (byTime[t] ??= []).add(m);
  }
  final reloc = Relocalizer(known);
  int? firstTracked;
  for (final (i, f) in data.frames.indexed) {
    final e = f.event;
    final vTc = e.vioPose;
    if (vTc != null) firstTracked ??= e.tUs;
    reloc.update(e.tUs, vTc, byTime[e.tUs] ?? const []);
    final fix = reloc.fix;
    if (fix != null) {
      return FirstFixTiming(
        fixTUs: e.tUs,
        markerId: fix.markerId,
        distanceM: fix.distanceM,
        fromFirstFrameS: reloc.timeToFixS!,
        fromFirstTrackedS: (e.tUs - firstTracked!) / 1e6,
        framesChecked: i + 1,
      );
    }
  }
  return null;
}

/// One optimization of a session (the session screen's Optimize step).
class OptimizationRun {
  const OptimizationRun({
    required this.baselines,
    required this.result,
    required this.gyroChecks,
    required this.gyroBiasSource,
    required this.config,
    this.knownSource,
    this.knownFrame,
    this.firstFix,
    this.useMarkers = true,
    this.markerIds,
    this.gyroCheckOn = true,
  });

  final BaselineRun baselines;
  final GraphResult result;
  final List<GyroCheck> gyroChecks;
  final String gyroBiasSource;
  final SlamConfig config;

  /// Anchoring / relocalization: where the known marker poses came from
  /// (`ground_truth/<room>.json`, `maps/<room>.json`) and what their W is.
  final String? knownSource;
  final String? knownFrame;

  /// Anchoring / relocalization: time to first fix.
  final FirstFixTiming? firstFix;

  /// False when the run used no marker factors (processing screen switch).
  final bool useMarkers;

  /// The marker IDs the run used, or null for all (WP8 marker subset).
  final Set<int>? markerIds;
  final bool gyroCheckOn;

  /// Short description of the run's settings, e.g.
  /// `mapping · markers 0+2+4 · gyro off` (no commas: it is a CSV field).
  String get label => [
        result.mode.code,
        if (!useMarkers) 'markers off' else if (markerIds != null) 'markers ${(markerIds!.toList()..sort()).join('+')}',
        if (!gyroCheckOn) 'gyro off',
      ].join(' · ');

  /// `w T w0`: from the mapping frame W0 of the baselines (`traj_arkit.csv`,
  /// `traj_imu.csv`, the first-sight map) to this run's W. Identity in
  /// mapping mode; `wTv · (w0Tv)⁻¹` from the first fix otherwise.
  Pose3 get wFromMappingW {
    final wTv = result.firstFixWTv;
    return wTv == null ? Pose3.identity() : wTv * baselines.wTv.inverse();
  }

  List<GyroCheck> get flagged => [for (final g in gyroChecks) if (g.flagged) g];

  /// Distance between the optimized and the ARKit-only position at each
  /// keyframe. Mapping mode: both in the same W. Other modes: ARKit's
  /// trajectory carried into W by the first fix (`wTv · vTc_k`).
  List<double> get shiftFromArkit {
    final wTv = result.firstFixWTv;
    return [
      for (final (k, p) in result.poses.indexed)
        (p.translation - (wTv == null ? baselines.arkit[k] : wTv * baselines.keyframes[k].vTc).translation).length,
    ];
  }

  MarkerMap map(DateTime created) => MarkerMap(
        markers: [
          for (final id in result.markers.keys.toList()..sort())
            MapMarker(
              id: id,
              wTm: result.markers[id]!,
              acceptedObservations: baselines.map[id]?.acceptedObservations ?? 0,
              keyframeObservations: baselines.map[id]?.keyframeObservations ?? 0,
            ),
        ],
        markerSideM: baselines.map.markerSideM,
        method: 'pose_graph_${result.mode.code}',
        frame: knownFrame ?? baselines.map.frame,
        sourceSession: baselines.sessionName,
        created: created,
      );

  Map<String, dynamic> toJson() {
    final shift = shiftFromArkit;
    return {
      'session': baselines.sessionName,
      'mode': result.mode.code,
      'use_markers': useMarkers,
      'marker_ids': ?(markerIds == null ? null : (markerIds!.toList()..sort())),
      'gyro_check_on': gyroCheckOn,
      'label': label,
      'keyframes': result.poses.length,
      'markers': result.markers.keys.toList()..sort(),
      'marker_factors': result.markerFactors,
      'known_markers': ?knownSource,
      'first_fix_keyframe': ?result.firstFixKeyframe,
      'first_fix': ?firstFix?.toJson(),
      'w_T_mapping_w': wFromMappingW.toJson(),
      'incremental': {
        'solves': result.incrementalSolves,
        'iterations': result.incrementalIterations,
        'elapsed_ms': result.incrementalMs,
      },
      'solve': result.first.toJson(),
      'solve_after_gating': ?result.second?.toJson(),
      'iterations': result.iterations,
      'final_cost': result.finalCost,
      'elapsed_ms': result.elapsedMs,
      'gated': [for (final g in result.gated) g.toJson()],
      'loop_closures': [for (final l in result.loopClosures) l.toJson()],
      'gyro_check': {
        'bias_source': gyroBiasSource,
        'edges': gyroChecks.length,
        'flagged': [for (final g in flagged) g.toJson()],
        'max_difference_deg': gyroChecks.isEmpty ? null : gyroChecks.map((g) => g.differenceDeg).reduce((a, b) => a > b ? a : b),
      },
      'shift_from_arkit_m': {
        'mean': shift.isEmpty ? 0 : shift.reduce((a, b) => a + b) / shift.length,
        'max': shift.isEmpty ? 0 : shift.reduce((a, b) => a > b ? a : b),
        'end': shift.isEmpty ? 0 : shift.last,
      },
      'config': {
        'odometry_sigma_t': '${config.odometrySigmaT0M} m + ${config.odometrySigmaTPerM} × step',
        'odometry_sigma_r_deg': config.odometrySigmaRDeg,
        'corner_sigma_px': config.cornerSigmaPx,
        'huber_delta': config.huberDelta,
        'gyro_check': '${config.gyroCheckMinDeg}° + ${config.gyroCheckDegPerS}°/s × Δt, inflation ${config.gyroCheckInflation}',
        'gate': 'max(${config.gateMinWhitened}, ${config.gateMedianFactor} × median)',
      },
    };
  }
}

/// The gyroscope samples of a session.
ImuSeries gyroSeries(SessionData data) {
  final t = <int>[];
  final v = <Vector3>[];
  for (final e in data.imu) {
    if (e.sensor == ImuSensor.gyroscope) {
      t.add(e.tUs);
      v.add(e.value);
    }
  }
  return ImuSeries(t, v);
}

/// The graph input of a session from its WP4 run and detections.
GraphInput graphInputFor(
  SessionData data,
  BaselineRun run,
  List<(int, MarkerObservation)> detections, {
  CalibrationResult? calibration,
  Set<int> flaggedEdges = const {},
}) {
  final byTime = <int, List<MarkerObservation>>{};
  for (final (t, m) in detections) {
    (byTime[t] ??= []).add(m);
  }
  return GraphInput(
    keyframes: run.keyframes,
    edges: run.edges,
    detections: {for (final kf in run.keyframes) kf.index: byTime[kf.tUs] ?? const []},
    intrinsics: [for (final kf in run.keyframes) chooseIntrinsics(data.frames[kf.frameIndex].event.intrinsics, calibration).$1],
    markerSideM: data.meta.settings.markerSideM,
    flaggedEdges: flaggedEdges,
  );
}

/// The Optimize step: runs Build map first if needed (detection, keyframes,
/// baselines), then the gyroscope check and the pose graph, and writes
/// `traj_optimized.csv`, the optimized `map.json` (the first-sight map is
/// kept as `map_first_sight.json`) and `optimization.json`.
///
/// [knownMarkers]: anchoring mode, the surveyed marker poses; relocalization
/// mode, a saved map. Not used in mapping mode.
Future<OptimizationRun> processSessionOptimization(
  SessionData data, {
  CalibrationResult? calibration,
  SlamMode mode = SlamMode.mapping,
  Map<int, Pose3>? knownMarkers,
  String? knownSource,
  String? knownFrame,
  bool useMarkers = true,
  Set<int>? markerIds,
  MarkerDetector detector = const ArucoMarkerDetector(),
  SlamConfig config = const SlamConfig(),
  Matrix3? rCI,
  bool gyroCheck = true,
  void Function(double fraction)? onProgress,
  void Function(String stage)? onStage,
  DateTime? created,
}) async {
  onStage?.call('Marker detection, keyframes, baselines');
  final baselines = await processSessionBaselines(
    data,
    calibration: calibration,
    detector: detector,
    config: config,
    markerIds: markerIds,
    onProgress: onProgress,
  );
  onStage?.call('Gyroscope check and pose graph');
  final detections = onlyMarkers(await readDetections(data.directory), markerIds);
  final run = optimizeBaselineRun(
    data,
    baselines,
    detections,
    calibration: calibration,
    mode: mode,
    knownMarkers: knownMarkers,
    knownSource: knownSource,
    knownFrame: knownFrame,
    useMarkers: useMarkers,
    markerIds: markerIds,
    config: config,
    rCI: rCI,
    gyroCheck: gyroCheck,
  );
  final result = await Isolate.run(run);
  onStage?.call('Writing results');
  await writeOptimizationResults(data.directory, result, created: created ?? DateTime.now());
  return result;
}

/// Prepares the optimization of [baselines] as a closure that can run in
/// another isolate (it captures only plain data, not the session files).
OptimizationRun Function() optimizeBaselineRun(
  SessionData data,
  BaselineRun baselines,
  List<(int, MarkerObservation)> detections, {
  CalibrationResult? calibration,
  SlamMode mode = SlamMode.mapping,
  Map<int, Pose3>? knownMarkers,
  String? knownSource,
  String? knownFrame,
  bool useMarkers = true,
  Set<int>? markerIds,
  SlamConfig config = const SlamConfig(),
  Matrix3? rCI,
  bool gyroCheck = true,
  bool gating = true,
}) {
  final gyro = gyroSeries(data);
  final imu = baselines.imu;
  final biasFromRest = imu != null && imu.restFound;
  final bias = biasFromRest ? imu.rest.bg : Vector3.zero();
  final checks = gyroCheck && !gyro.isEmpty
      ? runGyroCheck(
          keyframes: baselines.keyframes,
          edges: baselines.edges,
          gyro: gyro,
          rCI: rCI ?? appleCameraFromDevice,
          gyroBias: bias,
          config: config,
        )
      : <GyroCheck>[];
  final input = graphInputFor(
    data,
    baselines,
    detections,
    calibration: calibration,
    flaggedEdges: {for (final c in checks) if (c.flagged) c.edge},
  );
  final initialMarkers = switch (mode) {
    SlamMode.mapping => {for (final m in baselines.map.markers) m.id: m.wTm},
    _ => knownMarkers ?? (throw ArgumentError('${mode.code} mode needs known marker poses')),
  };
  final timing = mode == SlamMode.mapping ? null : firstFixTiming(data, detections, initialMarkers);
  final source = gyro.isEmpty || !gyroCheck
      ? 'not run'
      : (biasFromRest ? 'rest window' : 'zero (no still window found)');
  return () => OptimizationRun(
        baselines: baselines,
        result: optimizePoseGraph(input: input, mode: mode, initialPoses: baselines.arkit, initialMarkers: initialMarkers, config: config, gating: gating, useMarkers: useMarkers),
        gyroChecks: checks,
        gyroBiasSource: source,
        config: config,
        knownSource: knownSource,
        knownFrame: knownFrame,
        firstFix: timing,
        useMarkers: useMarkers,
        markerIds: markerIds,
        gyroCheckOn: gyroCheck,
      );
}

List<Object> _pose(Pose3 p) {
  final q = p.quaternion;
  return [p.translation.x, p.translation.y, p.translation.z, q.x, q.y, q.z, q.w];
}

Future<void> writeOptimizationResults(Directory session, OptimizationRun run, {required DateTime created}) async {
  final dir = Directory('${session.path}/${SessionFiles.results}');
  await dir.create(recursive: true);
  final shift = run.shiftFromArkit;
  final csv = StringBuffer()..writeln(trajOptimizedHeader);
  for (final kf in run.baselines.keyframes) {
    csv.writeln([kf.index, kf.tUs, ..._pose(run.result.poses[kf.index]), shift[kf.index]].join(','));
  }
  await File('${dir.path}/$trajOptimizedFile').writeAsString(csv.toString());
  await run.baselines.map.save(File('${dir.path}/$mapFirstSightFile'));
  // Mapping without marker factors estimates no markers: map.json gets the
  // first-sight map, which is in the same frame as the trajectory.
  final map = run.useMarkers || run.result.mode != SlamMode.mapping ? run.map(created) : run.baselines.map;
  await map.save(File('${dir.path}/$mapFile'));
  await File('${dir.path}/$optimizationSummaryFile').writeAsString(const JsonEncoder.withIndent('  ').convert(run.toJson()));
}
