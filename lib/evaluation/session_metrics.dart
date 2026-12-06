import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

import '../core/se3.dart';
import '../dataset/session_files.dart';
import '../dataset/session_reader.dart';
import '../estimation/pose_graph.dart';
import '../estimation/session_baselines.dart' show onlyMarkers;
import '../estimation/session_optimizer.dart';
import '../services/resource_monitor.dart';
import '../vision/marker_observation.dart';
import '../vision/session_detection.dart';
import 'ground_truth.dart';
import 'metrics.dart';

/// `results/metrics.json`: the evaluation of the latest Optimize run.
const metricsFile = 'metrics.json';

/// `results/metrics.csv`: one block of rows per Optimize run, appended, so
/// runs with different settings (mode, marker subset, markers off) can be
/// compared.
const metricsCsvFile = 'metrics.csv';

const metricsCsvHeader = 'run,session,label,metric,trajectory,value,unit,n';

/// A checkpoint visit and the error of one trajectory there.
class CheckpointError {
  const CheckpointError(this.name, this.tUs, this.estimated, this.truth);

  final String name;
  final int tUs;

  /// Estimated camera position (ground-truth frame) and the checkpoint.
  final Vector3 estimated;
  final Vector3 truth;

  double get errorM => horizontalDistance(estimated, truth);

  Map<String, dynamic> toJson() => {
        'name': name,
        't_us': tUs,
        'estimated_xy': [estimated.x, estimated.y],
        'truth_xy': [truth.x, truth.y],
        'error_m': errorM,
      };
}

/// The metrics of one trajectory of a run.
class TrajectoryMetrics {
  const TrajectoryMetrics({
    required this.name,
    required this.lengthM,
    required this.endpoint,
    required this.checkpoints,
    required this.headingErrorsDeg,
  });

  /// `optimized`, `arkit` or `imu`.
  final String name;
  final double lengthM;
  final EndpointDrift? endpoint;
  final List<CheckpointError> checkpoints;

  /// |heading − reference| at keyframes that see a surveyed marker,
  /// degrees.
  final List<double> headingErrorsDeg;

  ErrorStats? get checkpointStats => ErrorStats.of(checkpoints.map((c) => c.errorM));
  ErrorStats? get headingStats => ErrorStats.of(headingErrorsDeg);

  Map<String, dynamic> toJson() => {
        'name': name,
        'length_m': lengthM,
        'endpoint': endpoint?.toJson(),
        'checkpoints': [for (final c in checkpoints) c.toJson()],
        'checkpoint_error_m': checkpointStats?.toJson(),
        'heading_error_deg': headingStats?.toJson(),
      };
}

/// Error of one estimated marker against the survey.
class MarkerError {
  const MarkerError(this.id, this.positionM, this.orientationDeg);

  final int id;
  final double positionM;
  final double orientationDeg;

  Map<String, dynamic> toJson() => {'id': id, 'position_m': positionM, 'orientation_deg': orientationDeg};
}

/// The evaluation of one Optimize run of a session (spec WP8).
class RunMetrics {
  const RunMetrics({
    required this.run,
    required this.session,
    required this.label,
    required this.mode,
    required this.groundTruth,
    required this.alignment,
    required this.trajectories,
    required this.markerErrors,
    required this.loopResidualsM,
    required this.firstFix,
    required this.shiftAtFixM,
    required this.detection,
    required this.optimizationMs,
    required this.iterations,
    required this.finalCost,
    required this.gated,
    required this.checkpointVisits,
    this.markerGaps = const [],
    this.framesTracked,
    this.frameCount,
    this.recordingResources,
    this.processingResources,
  });

  /// Saved frames with an ARKit pose, and all saved frames.
  final int? framesTracked;
  final int? frameCount;

  /// Memory and battery use while recording (`resources.json`) and while
  /// this run was processed; null when not measured (older recordings,
  /// the Mac replay).
  final ResourceSummary? recordingResources;
  final ResourceSummary? processingResources;

  /// Frames without an ARKit pose, % (tracking failure).
  double? get trackingLostRate {
    final n = frameCount, t = framesTracked;
    return n == null || t == null || n == 0 ? null : (n - t) / n * 100;
  }

  /// Detections of printed IDs refused by the rules (blur, size, angle,
  /// ambiguous, unknown ID) as a share of all detections, %.
  double? get detectionRejectionRate {
    final rej = rejectedDetections;
    final acc = detection?['accepted_by_id'];
    if (rej == null || acc is! Map) return null;
    final a = acc.values.fold<int>(0, (s, v) => s + (v as num).toInt());
    return a + rej == 0 ? null : rej / (a + rej) * 100;
  }

  /// Run id: when it was evaluated (ISO 8601).
  final String run;
  final String session;

  /// The run's settings ([OptimizationRun.label]).
  final String label;
  final SlamMode mode;

  /// Ground-truth room evaluated against, or null.
  final String? groundTruth;

  /// How the run's W was put into the ground-truth frame.
  final String alignment;
  final List<TrajectoryMetrics> trajectories;
  final List<MarkerError> markerErrors;
  final List<double> loopResidualsM;
  final FirstFixTiming? firstFix;

  /// Relocalization / anchoring: distance between the ARKit pose carried by
  /// the first fix and the optimized pose at the fix keyframe.
  final double? shiftAtFixM;

  /// `detections.json` of the session (rate and time per frame).
  final Map<String, dynamic>? detection;
  final double optimizationMs;
  final int iterations;
  final double finalCost;
  final int gated;
  final int checkpointVisits;

  /// Stretches of at least 1 s with no accepted marker, longest first.
  final List<MarkerGap> markerGaps;

  TrajectoryMetrics? trajectory(String name) {
    for (final t in trajectories) {
      if (t.name == name) return t;
    }
    return null;
  }

  ErrorStats? get markerPositionStats => ErrorStats.of(markerErrors.map((m) => m.positionM));
  ErrorStats? get markerOrientationStats => ErrorStats.of(markerErrors.map((m) => m.orientationDeg));
  ErrorStats? get loopStats => ErrorStats.of(loopResidualsM);

  /// Detections rejected by the rules (all reasons), from `detections.json`.
  int? get rejectedDetections {
    final r = detection?['rejected_by_reason'];
    return r is Map ? r.values.fold<int>(0, (s, v) => s + (v as num).toInt()) : null;
  }

  double? get detectionRate {
    final d = detection;
    final img = (d?['frames_with_image'] as num?)?.toDouble();
    final acc = (d?['frames_with_accepted_marker'] as num?)?.toDouble();
    return img == null || acc == null || img == 0 ? null : acc / img;
  }

  Map<String, dynamic> toJson() => {
        'run': run,
        'session': session,
        'label': label,
        'mode': mode.code,
        'ground_truth': groundTruth,
        'alignment': alignment,
        'checkpoint_visits': checkpointVisits,
        'marker_gaps': [for (final g in markerGaps) g.toJson()],
        'detections_rejected': rejectedDetections,
        'trajectories': [for (final t in trajectories) t.toJson()],
        'markers': [for (final m in markerErrors) m.toJson()],
        'marker_position_error_m': markerPositionStats?.toJson(),
        'marker_orientation_error_deg': markerOrientationStats?.toJson(),
        'loop_closure_residual_m': loopStats?.toJson(),
        'first_fix': firstFix?.toJson(),
        'shift_at_fix_m': shiftAtFixM,
        'detection_rate': detectionRate,
        'detect_ms_mean': detection?['detect_ms_mean'],
        'detect_ms_max': detection?['detect_ms_max'],
        'optimization_ms': optimizationMs,
        'iterations': iterations,
        'final_cost': finalCost,
        'gated': gated,
        'frames': frameCount,
        'frames_tracked': framesTracked,
        'tracking_lost_rate_pct': trackingLostRate,
        'detection_rejection_rate_pct': detectionRejectionRate,
        'resources_recording': recordingResources?.toJson(),
        'resources_processing': processingResources?.toJson(),
      };

  /// Rows of `metrics.csv` (`metricsCsvHeader`); a metric without a value
  /// (no ground truth, no loop) is left out.
  List<List<Object>> csvRows() {
    final rows = <List<Object>>[];
    void add(String metric, String traj, num? value, String unit, [int n = 1]) {
      if (value == null || !value.isFinite) return;
      rows.add([run, session.replaceAll(',', ';'), label.replaceAll(',', ';'), metric, traj, value, unit, n]);
    }

    for (final t in trajectories) {
      add('path_length', t.name, t.lengthM, 'm');
      final e = t.endpoint;
      if (e != null) {
        add('endpoint_gap', t.name, e.gapM, 'm');
        add('endpoint_gap_horizontal', t.name, e.horizontalGapM, 'm');
        add('drift_per_metre', t.name, e.perMetre * 100, '%');
      }
      final c = t.checkpointStats;
      if (c != null) {
        add('checkpoint_error_rms', t.name, c.rms, 'm', c.n);
        add('checkpoint_error_max', t.name, c.max, 'm', c.n);
      }
      final h = t.headingStats;
      if (h != null) {
        add('heading_error_mean', t.name, h.mean, 'deg', h.n);
        add('heading_error_max', t.name, h.max, 'deg', h.n);
      }
    }
    final mp = markerPositionStats;
    if (mp != null) {
      add('marker_position_error_mean', 'optimized', mp.mean, 'm', mp.n);
      add('marker_position_error_max', 'optimized', mp.max, 'm', mp.n);
    }
    final mo = markerOrientationStats;
    if (mo != null) {
      add('marker_orientation_error_mean', 'optimized', mo.mean, 'deg', mo.n);
      add('marker_orientation_error_max', 'optimized', mo.max, 'deg', mo.n);
    }
    add('loop_closures', 'optimized', loopResidualsM.length, 'count');
    final l = loopStats;
    if (l != null) {
      add('loop_closure_residual_mean', 'optimized', l.mean, 'm', l.n);
      add('loop_closure_residual_max', 'optimized', l.max, 'm', l.n);
    }
    final f = firstFix;
    if (f != null) {
      add('time_to_first_fix', 'optimized', f.fromFirstFrameS, 's');
      add('time_to_first_fix_after_tracking', 'optimized', f.fromFirstTrackedS, 's');
    }
    add('shift_at_first_fix', 'arkit', shiftAtFixM, 'm');
    if (markerGaps.isNotEmpty) {
      add('marker_gap_longest', 'frames', markerGaps.first.durationS, 's');
      add('marker_gap_longest_distance', 'frames', markerGaps.first.distanceM, 'm');
      add('marker_gaps_over_1s', 'frames', markerGaps.length, 'count');
    }
    add('detections_rejected', 'frames', rejectedDetections, 'count');
    add('detection_rate', 'frames', detectionRate == null ? null : detectionRate! * 100, '%');
    add('detect_ms_mean', 'frames', detection?['detect_ms_mean'] as num?, 'ms');
    add('detect_ms_max', 'frames', detection?['detect_ms_max'] as num?, 'ms');
    add('optimization_time', 'optimized', optimizationMs, 'ms');
    add('iterations', 'optimized', iterations, 'count');
    add('final_cost', 'optimized', finalCost, '');
    add('gated', 'optimized', gated, 'count');
    add('tracking_lost_rate', 'frames', trackingLostRate, '%');
    add('detection_rejection_rate', 'frames', detectionRejectionRate, '%');
    void usage(String phase, ResourceSummary? u) {
      if (u == null) return;
      add('memory_peak', phase, u.peakMemoryMb, 'MB', u.samples);
      add('memory_mean', phase, u.meanMemoryMb, 'MB', u.samples);
      add('duration', phase, u.durationS, 's');
      add('battery_used', phase, u.batteryUsedPct, '%');
      add('battery_per_hour', phase, u.batteryPctPerHour, '%/h');
      add('thermal_state_max', phase, u.thermalMax, '0-3');
    }

    usage('recording', recordingResources);
    usage('processing', processingResources);
    return rows;
  }
}

/// Evaluates an Optimize run (spec WP8).
///
/// Without ground truth: path lengths, start–end gaps and drift per metre
/// (meaningful for walks that end where they started), loop-closure
/// residuals, time to first fix, detection rate and time, optimization time.
///
/// With ground truth [gt]: the run's W is put into the room frame (anchoring:
/// it already is; otherwise the yaw-and-translation fit of the run's markers
/// to the surveyed ones, [alignYawTranslation]), then: checkpoint errors
/// (horizontal) at the times marked while recording, heading errors at
/// keyframes that see a surveyed marker (reference: survey pose · PnP), and
/// marker position and orientation errors. With the alignment fitted on the
/// same markers, marker errors show the map's shape error, not its
/// placement.
RunMetrics evaluateRun(
  SessionData data,
  OptimizationRun run,
  List<(int, MarkerObservation)> detections, {
  GroundTruth? gt,
  Map<String, dynamic>? detectionSummary,
  DateTime? created,
  ResourceSummary? recordingResources,
  ResourceSummary? processingResources,
}) {
  final b = run.baselines;
  final r = run.result;
  final w = run.wFromMappingW;
  final kfTimes = [for (final k in b.keyframes) k.tUs];
  final kfVTc = [for (final k in b.keyframes) k.vTc];
  final frames = [
    for (final f in data.frames)
      if (f.event.vioPose case final p?) (f.event.tUs, p),
  ];
  final tracks = <String, List<Pose3?>>{
    'optimized': r.poses,
    'arkit': [for (final p in b.arkit) w * p],
    if (b.imu != null) 'imu': [for (final p in b.imu!.cameraPoses) p == null ? null : w * p],
  };
  final distance = pathLengthOf([for (final p in r.poses) p.translation]);

  // Ground-truth frame.
  Pose3? toGt;
  var alignment = 'no ground truth';
  if (gt != null) {
    final survey = gt.markerPoses;
    if (r.mode == SlamMode.anchoring) {
      toGt = Pose3.identity();
      alignment = 'none needed (anchoring: W is the room frame)';
    } else {
      final ids = [for (final id in r.markers.keys) if (survey.containsKey(id)) id]..sort();
      toGt = alignYawTranslation([for (final id in ids) r.markers[id]!.translation], [for (final id in ids) survey[id]!.translation]);
      alignment = toGt == null
          ? 'not possible: fewer than 2 markers both estimated and surveyed'
          : 'yaw + translation fitted on ${ids.length} markers (${ids.join(', ')})';
    }
  }

  final byKfTime = <int, List<MarkerObservation>>{};
  for (final (t, m) in detections) {
    (byKfTime[t] ??= []).add(m);
  }

  final trajectories = <TrajectoryMetrics>[];
  for (final MapEntry(key: name, value: poses) in tracks.entries) {
    final pts = [for (final p in poses) if (p != null) p.translation];
    final cps = <CheckpointError>[];
    final heads = <double>[];
    final t = toGt;
    if (t != null && gt != null) {
      final named = {for (final c in gt.checkpoints) c.name: c.position};
      for (final (tUs, cpName) in data.checkpoints) {
        final truth = named[cpName];
        if (truth == null) continue;
        final p = poseAt(tUs, keyframeTimes: kfTimes, poses: poses, keyframeVTc: kfVTc, frames: frames);
        if (p == null) continue;
        cps.add(CheckpointError(cpName, tUs, t.transform(p.translation), truth));
      }
      final survey = gt.markerPoses;
      for (final (k, kf) in b.keyframes.indexed) {
        final p = poses[k];
        if (p == null) continue;
        for (final m in byKfTime[kf.tUs] ?? const <MarkerObservation>[]) {
          final s = survey[m.id];
          if (!m.accepted || s == null) continue;
          final ref = cameraHeading(s * m.cTm!.inverse());
          final est = cameraHeading(t * p);
          if (ref == null || est == null) continue;
          heads.add(headingDifference(est, ref).abs() * 180 / math.pi);
        }
      }
    }
    trajectories.add(TrajectoryMetrics(
      name: name,
      lengthM: pathLengthOf(pts),
      endpoint: EndpointDrift.of(pts, distanceM: distance),
      checkpoints: cps,
      headingErrorsDeg: heads,
    ));
  }

  final markerErrors = <MarkerError>[];
  if (toGt != null && gt != null) {
    final survey = gt.markerPoses;
    for (final id in r.markers.keys.toList()..sort()) {
      final s = survey[id];
      if (s == null) continue;
      final est = toGt * r.markers[id]!;
      markerErrors.add(MarkerError(id, (est.translation - s.translation).length, rotationErrorDeg(est.rotation, s.rotation)));
    }
  }

  final fixK = r.firstFixKeyframe;
  return RunMetrics(
    run: (created ?? DateTime.now()).toIso8601String(),
    session: b.sessionName,
    label: run.label,
    mode: r.mode,
    groundTruth: gt?.room,
    alignment: alignment,
    trajectories: trajectories,
    markerErrors: markerErrors,
    loopResidualsM: [for (final l in r.loopClosures) l.residualM],
    firstFix: run.firstFix,
    shiftAtFixM: fixK == null ? null : run.shiftFromArkit[fixK],
    detection: detectionSummary,
    optimizationMs: r.elapsedMs,
    iterations: r.iterations,
    finalCost: r.finalCost,
    gated: r.gated.length,
    checkpointVisits: data.checkpoints.length,
    markerGaps: markerGaps(
      [for (final (t, p) in frames) (t, p.translation)],
      {for (final (t, m) in detections) if (m.accepted) t},
    ),
    framesTracked: frames.length,
    frameCount: data.frames.length,
    recordingResources: recordingResources,
    processingResources: processingResources,
  );
}

/// Writes `results/metrics.json` and appends to `results/metrics.csv`.
Future<void> writeMetrics(Directory session, RunMetrics m) async {
  final dir = Directory('${session.path}/${SessionFiles.results}');
  await dir.create(recursive: true);
  await File('${dir.path}/$metricsFile').writeAsString(const JsonEncoder.withIndent('  ').convert(m.toJson()));
  final csv = File('${dir.path}/$metricsCsvFile');
  final out = StringBuffer();
  if (!await csv.exists()) out.writeln(metricsCsvHeader);
  for (final row in m.csvRows()) {
    out.writeln(row.join(','));
  }
  await csv.writeAsString(out.toString(), mode: FileMode.append, flush: true);
}

/// `results/detections.json` of a session, or null.
Future<Map<String, dynamic>?> readDetectionSummary(Directory session) async {
  final f = File('${session.path}/${SessionFiles.results}/$detectionsSummaryFile');
  if (!await f.exists()) return null;
  return jsonDecode(await f.readAsString()) as Map<String, dynamic>;
}

/// Evaluates [run] of the session [data] (against [gt] when given) and
/// writes the metrics files; the processing screen calls this after
/// Optimize.
///
/// [processing] is the memory and battery use measured while [run] was
/// computed; the recording's own is read from the session's
/// `resources.json`.
Future<RunMetrics> evaluateAndWrite(
  SessionData data,
  OptimizationRun run, {
  GroundTruth? gt,
  DateTime? created,
  ResourceSummary? processing,
}) async {
  final detections = onlyMarkers(await readDetections(data.directory), null);
  final m = evaluateRun(
    data,
    run,
    detections,
    gt: gt,
    detectionSummary: await readDetectionSummary(data.directory),
    created: created,
    recordingResources: readRecordingResourcesSync(data.directory, SessionFiles.resources),
    processingResources: processing,
  );
  await writeMetrics(data.directory, m);
  return m;
}

/// One row of `metrics.csv`.
class MetricRow {
  const MetricRow(this.run, this.session, this.label, this.metric, this.trajectory, this.value, this.unit, this.n);

  final String run;
  final String session;
  final String label;
  final String metric;
  final String trajectory;
  final double value;
  final String unit;
  final int n;
}

/// Rows of a `metrics.csv` text (header lines and malformed lines skipped).
List<MetricRow> parseMetricsCsv(String text) => [
      for (final line in const LineSplitter().convert(text))
        if (line.split(',') case [final run, final session, final label, final metric, final traj, final v, final unit, final n]
            when line != metricsCsvHeader && double.tryParse(v) != null)
          MetricRow(run, session, label, metric, traj, double.parse(v), unit, int.tryParse(n) ?? 1),
    ];

/// `results/metrics.csv` of a session; empty when it has none.
List<MetricRow> readMetricsCsvSync(Directory session) {
  final f = File('${session.path}/${SessionFiles.results}/$metricsCsvFile');
  return f.existsSync() ? parseMetricsCsv(f.readAsStringSync()) : const [];
}

/// `results/metrics.json` of a session (the latest run), or null.
Map<String, dynamic>? readLatestMetricsSync(Directory session) {
  final f = File('${session.path}/${SessionFiles.results}/$metricsFile');
  return f.existsSync() ? jsonDecode(f.readAsStringSync()) as Map<String, dynamic> : null;
}

/// The `metrics.csv` rows of every session under [sessionsDir] in one CSV
/// text (one header), for comparing experiments in a spreadsheet.
String combinedMetricsCsv(Directory sessionsDir) {
  final out = StringBuffer()..writeln(metricsCsvHeader);
  if (!sessionsDir.existsSync()) return out.toString();
  final dirs = sessionsDir.listSync().whereType<Directory>().toList()..sort((a, b) => a.path.compareTo(b.path));
  for (final d in dirs) {
    final f = File('${d.path}/${SessionFiles.results}/$metricsCsvFile');
    if (!f.existsSync()) continue;
    for (final line in f.readAsLinesSync()) {
      if (line.isNotEmpty && line != metricsCsvHeader) out.writeln(line);
    }
  }
  return out.toString();
}

/// One run's metrics, keyed `metric/trajectory`.
class RunComparison {
  RunComparison(this.run, this.session, this.label);

  final String run;
  final String session;
  final String label;
  final Map<String, double> values = {};

  double? operator [](String key) => values[key];
}

/// Groups [rows] by run (in file order).
List<RunComparison> compareRuns(List<MetricRow> rows) {
  final byRun = <String, RunComparison>{};
  for (final r in rows) {
    final c = byRun.putIfAbsent('${r.session}|${r.run}', () => RunComparison(r.run, r.session, r.label));
    c.values['${r.metric}/${r.trajectory}'] = r.value;
  }
  return byRun.values.toList();
}
