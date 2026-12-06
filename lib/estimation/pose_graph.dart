import 'dart:math' as math;

import '../core/se3.dart';
import '../vision/camera_model.dart';
import '../vision/marker_observation.dart';
import 'config.dart';
import 'factors.dart';
import 'keyframe_selector.dart';
import 'lm_solver.dart';
import 'relocalizer.dart';

/// How the map frame W and the marker poses are fixed (spec 4.4, gauge).
enum SlamMode {
  /// Markers unknown and estimated; W is the first keyframe's frame, so the
  /// first pose is held fixed.
  mapping('mapping'),

  /// Surveyed marker poses known: tight priors on them; W is the room frame.
  anchoring('anchoring'),

  /// A saved map: its marker poses are held fixed; W is the map's frame.
  relocalization('relocalization');

  const SlamMode(this.code);
  final String code;
}

/// Everything the pose graph is built from.
class GraphInput {
  const GraphInput({
    required this.keyframes,
    required this.edges,
    required this.detections,
    required this.intrinsics,
    required this.markerSideM,
    this.flaggedEdges = const {},
  });

  final List<Keyframe> keyframes;
  final List<OdometryEdge> edges;

  /// Detections per keyframe index (any status; filtered here).
  final Map<int, List<MarkerObservation>> detections;

  /// Camera intrinsics per keyframe index (calibrated, with k1, k2).
  final List<CameraIntrinsics> intrinsics;
  final double markerSideM;

  /// Edges the gyroscope check flagged (their noise is inflated).
  final Set<int> flaggedEdges;
}

/// A re-observation of a marker after a long gap (spec 4.4 loop closure),
/// logged before optimizing: where the odometry-only estimate puts the
/// marker now (`X_k · cTm`, PnP) versus where it was stored.
class LoopClosure {
  const LoopClosure({required this.markerId, required this.keyframe, required this.gapS, required this.residualM});

  final int markerId;
  final int keyframe;
  final double gapS;
  final double residualM;

  Map<String, dynamic> toJson() => {'marker': markerId, 'keyframe': keyframe, 'gap_s': gapS, 'residual_m': residualM};
}

/// A marker observation dropped by the gating pass.
class GatedObservation {
  const GatedObservation(this.keyframe, this.markerId, this.whitenedNorm);

  final int keyframe;
  final int markerId;
  final double whitenedNorm;

  Map<String, dynamic> toJson() => {'keyframe': keyframe, 'marker': markerId, 'whitened_norm': whitenedNorm};
}

class GraphResult {
  const GraphResult({
    required this.mode,
    required this.poses,
    required this.markers,
    required this.incrementalSolves,
    required this.incrementalIterations,
    required this.incrementalMs,
    required this.first,
    required this.second,
    required this.gated,
    required this.loopClosures,
    required this.markerFactors,
    required this.firstFixKeyframe,
    this.firstFixWTv,
  });

  final SlamMode mode;

  /// Optimized `wTc_k` per keyframe and `wTm_i` per marker.
  final List<Pose3> poses;
  final Map<int, Pose3> markers;

  /// Mapping mode: re-optimizations of the incremental pass (one per loop
  /// closure), their LM iterations and time.
  final int incrementalSolves;
  final int incrementalIterations;
  final double incrementalMs;

  /// The final solve from the starting values, and the one after gating
  /// (null when nothing was gated).
  final LmResult first;
  final LmResult? second;
  final List<GatedObservation> gated;
  final List<LoopClosure> loopClosures;
  final int markerFactors;

  /// Anchoring / relocalization: keyframe of the first marker fix (W is
  /// tied to the room from there).
  final int? firstFixKeyframe;

  /// The first fix `wTv` (ARKit's frame V in W), which carries the ARKit
  /// trajectory into W for comparison.
  final Pose3? firstFixWTv;

  int get iterations => first.iterations + (second?.iterations ?? 0);
  double get finalCost => (second ?? first).finalCost;
  double get elapsedMs => incrementalMs + first.elapsedMs + (second?.elapsedMs ?? 0);
}

/// The odometry factor of edge [e], with the noise of [SlamConfig],
/// inflated after a tracking gap and when the gyroscope check [flagged] it.
OdometryFactor odometryFactor(OdometryEdge e, {bool flagged = false, SlamConfig config = const SlamConfig()}) {
  var inflate = 1.0;
  if (e.trackingGap) inflate *= config.trackingGapInflation;
  if (flagged) inflate *= config.gyroCheckInflation;
  return OdometryFactor(
    from: e.from,
    to: e.to,
    z: e.z,
    sigmaT: (config.odometrySigmaT0M + config.odometrySigmaTPerM * e.stepM) * inflate,
    sigmaR: config.odometrySigmaRDeg * math.pi / 180 * inflate,
  );
}

/// Odometry factors for every edge of [input].
List<OdometryFactor> odometryFactors(GraphInput input, SlamConfig config) => [
      for (final (i, e) in input.edges.indexed) odometryFactor(e, flagged: input.flaggedEdges.contains(i), config: config),
    ];

/// Marker factor of a usable detection [m] in keyframe [k].
MarkerFactor markerFactor(int k, MarkerObservation m, CameraIntrinsics intrinsics, double sideM, SlamConfig config,
        {Pose3? fixedPose}) =>
    MarkerFactor(
      keyframe: k,
      markerId: m.id,
      corners: m.corners,
      sideM: sideM,
      intrinsics: intrinsics,
      sigmaPx: config.cornerSigmaPx * intrinsics.width / 960,
      markerFixed: fixedPose != null,
      fixedPose: fixedPose,
    );

/// The usable detections per keyframe (statuses of
/// [SlamConfig.keyframeMarkerStatuses]; corners are what the factor uses).
Iterable<(int, MarkerObservation)> usableDetections(GraphInput input, SlamConfig config) sync* {
  for (final kf in input.keyframes) {
    for (final m in input.detections[kf.index] ?? const <MarkerObservation>[]) {
      if (config.keyframeMarkerStatuses.contains(m.statusCode)) yield (kf.index, m);
    }
  }
}

/// Initial `wTv` from the first keyframe with an accepted detection of a
/// marker in [known] ([fixFromDetections], the rule live relocalization
/// uses). Null when no known marker is ever accepted.
(Pose3, int)? firstFix(GraphInput input, Map<int, Pose3> known) {
  for (final kf in input.keyframes) {
    final f = fixFromDetections(kf.vTc, input.detections[kf.index] ?? const <MarkerObservation>[], known);
    if (f != null) return (f.wTv, kf.index);
  }
  return null;
}

/// Loop closures over the initial (odometry-only) poses [poses] and stored
/// markers [markers]: the first accepted detection of a stored marker in a
/// re-sighting that began after at least [SlamConfig.loopMinGapS] unseen
/// (see [LoopTracker]).
List<LoopClosure> findLoopClosures(GraphInput input, List<Pose3> poses, Map<int, Pose3> markers, SlamConfig config) {
  final tracker = LoopTracker(config);
  final out = <LoopClosure>[];
  for (final kf in input.keyframes) {
    final usable = [
      for (final m in input.detections[kf.index] ?? const <MarkerObservation>[])
        if (config.keyframeMarkerStatuses.contains(m.statusCode)) m,
    ];
    for (final (m, gap) in tracker.offer(kf.tUs, usable, markers.containsKey)) {
      final stored = markers[m.id]!;
      final predicted = poses[kf.index] * m.cTm!;
      out.add(LoopClosure(
        markerId: m.id,
        keyframe: kf.index,
        gapS: gap,
        residualM: (predicted.translation - stored.translation).length,
      ));
    }
  }
  return out;
}

/// Finds loop closures in a stream of keyframe detections.
///
/// A marker unseen for at least [SlamConfig.loopMinGapS] starts a
/// re-sighting. The loop closes at the first **accepted** detection of that
/// re-sighting, however many ambiguous ones came first: coming back to a
/// marker, the first views are often oblique or head-on and ambiguous, and
/// counting those as "seen" restarted the gap clock, so the accepted
/// detection a few seconds later no longer looked like a return (device
/// recording loop1, 2026-12-06: markers 1 and 2 seen again after 30 s,
/// ambiguous for 2.7 s, then accepted, and no loop closure).
class LoopTracker {
  LoopTracker(this.config);

  final SlamConfig config;
  final Map<int, int> _lastSeenUs = {};
  final Map<int, double> _open = {};

  /// Updates the tracker with the usable detections of one keyframe at
  /// [tUs]; returns the detections that close a loop, each with the gap
  /// in seconds. [stored] says whether a marker is already placed.
  List<(MarkerObservation, double)> offer(int tUs, List<MarkerObservation> usable, bool Function(int id) stored) {
    final out = <(MarkerObservation, double)>[];
    for (final m in usable) {
      final prev = _lastSeenUs[m.id];
      if (prev != null && (tUs - prev) / 1e6 >= config.loopMinGapS && stored(m.id)) {
        _open[m.id] = (tUs - prev) / 1e6;
      }
      final gap = _open[m.id];
      if (gap != null && m.accepted && stored(m.id)) {
        out.add((m, gap));
        _open.remove(m.id);
      }
    }
    for (final m in usable) {
      _lastSeenUs[m.id] = tUs;
    }
    return out;
  }
}

/// Incremental mode (spec WP5), mapping: keyframes are added one at a time.
///
/// - A new keyframe's pose is the latest estimate propagated with the
///   odometry, `X_k = X_k−1 · Z_k−1`.
/// - A marker seen for the first time (accepted detection) is placed at
///   `X_k · cTm`. Usable detections of a marker not yet placed wait until it
///   is, then become factors too.
/// - A marker seen again after at least [SlamConfig.loopMinGapS] is a loop
///   closure: its predicted-versus-stored position is logged first; then
///   the keyframe is re-placed from the closest such marker,
///   `X_k = L_i · (cTm)⁻¹`, and the whole graph so far is re-optimized.
///
/// Placing the keyframe from the marker before solving keeps every
/// residual the solver sees within the camera's view. Starting the solve
/// from the drifted odometry instead puts the loop-closing corners hundreds
/// of pixels off, past where the radial model stays monotonic, and LM
/// then settles in a wrong minimum (reference walk, seed 1: 60 cm RMSE).
///
/// The same class serves a live recording (one keyframe at a time) and
/// the batch run, where it gives the starting values of the final solve.
class IncrementalMapper {
  IncrementalMapper({required this.x0, required this.markerSideM, this.config = const SlamConfig()});

  /// Pose of the first keyframe (fixed: it defines W).
  final Pose3 x0;
  final double markerSideM;
  final SlamConfig config;

  final List<Pose3> poses = [];
  final Map<int, Pose3> markers = {};
  final List<LoopClosure> loopClosures = [];
  final List<Factor> _factors = [];
  final Map<int, List<MarkerFactor Function()>> _pending = {};
  late final LoopTracker _loops = LoopTracker(config);

  /// Re-optimizations so far, their LM iterations and time.
  int solves = 0;
  int iterations = 0;
  double solveMs = 0;

  /// The latest re-optimization (live diagnostics).
  LmResult? lastSolve;

  List<Factor> get factors => List.unmodifiable(_factors);

  /// Adds the next keyframe. [edge] links it to the previous one (null for
  /// the first); [flagged] when the gyroscope check flagged that edge.
  /// Returns true when the graph was re-optimized.
  bool add(
    Keyframe kf, {
    OdometryEdge? edge,
    bool flagged = false,
    List<MarkerObservation> detections = const [],
    required CameraIntrinsics intrinsics,
  }) {
    if (kf.index != poses.length) throw StateError('Keyframes must be added in order');
    var x = edge == null ? x0 : poses.last * edge.z;
    if (edge != null) _factors.add(odometryFactor(edge, flagged: flagged, config: config));
    final usable = [for (final m in detections) if (config.keyframeMarkerStatuses.contains(m.statusCode)) m];

    MarkerObservation? reset;
    for (final (m, gap) in _loops.offer(kf.tUs, usable, markers.containsKey)) {
      final stored = markers[m.id]!;
      loopClosures.add(LoopClosure(
        markerId: m.id,
        keyframe: kf.index,
        gapS: gap,
        residualM: ((x * m.cTm!).translation - stored.translation).length,
      ));
      if (reset == null || m.distanceM! < reset.distanceM!) reset = m;
    }
    if (reset != null) x = markers[reset.id]! * reset.cTm!.inverse();
    poses.add(x);

    final k = kf.index;
    for (final m in usable) {
      MarkerFactor make() => markerFactor(k, m, intrinsics, markerSideM, config);
      if (!markers.containsKey(m.id)) {
        if (!m.accepted) {
          (_pending[m.id] ??= []).add(make);
          continue;
        }
        markers[m.id] = x * m.cTm!;
        for (final p in _pending.remove(m.id) ?? const <MarkerFactor Function()>[]) {
          _factors.add(p());
        }
      }
      _factors.add(make());
    }
    if (reset == null) return false;
    _solve();
    return true;
  }

  void _solve() {
    final problem = SolverProblem(
      values: GraphValues(poses, markers),
      factors: _factors,
      fixedPoses: const {0},
      markerVariables: markers.keys.toList()..sort(),
    );
    final r = solveLm(problem, LmOptions(maxIterations: config.lmMaxIterations, huberDelta: config.huberDelta));
    poses.setAll(0, problem.values.poses);
    markers.addAll(problem.values.markers);
    solves++;
    iterations += r.iterations;
    solveMs += r.elapsedMs;
    lastSolve = r;
  }
}

/// Builds and solves the pose graph (spec 4.4, 4.5).
///
/// [initialPoses]: mapping mode, baseline 1 (`wTv · vTc_k`), of which only
/// the first is used: the starting values come from an [IncrementalMapper]
/// pass. The other modes compute their own from the first fix.
/// [initialMarkers]: mapping, not used (the incremental pass places the
/// markers); anchoring, the survey
/// (used as priors and starting values); relocalization, the saved map
/// (held fixed). Markers seen but not in it are added at first sight from
/// the initial poses in mapping and anchoring mode, and ignored in
/// relocalization mode.
///
/// After the first convergence a gating pass drops marker observations
/// whose whitened residual is far above the rest and solves again.
///
/// [useMarkers] false (the processing screen's "markers off"): no marker
/// factors. Mapping mode then returns the ARKit-only chain; anchoring and
/// relocalization still use one detection for the first fix, then odometry
/// only. Shows what the marker factors contribute.
GraphResult optimizePoseGraph({
  required GraphInput input,
  required SlamMode mode,
  required List<Pose3> initialPoses,
  required Map<int, Pose3> initialMarkers,
  SlamConfig config = const SlamConfig(),
  bool gating = true,
  bool useMarkers = true,
  void Function(int iteration, double cost, double lambda)? onIteration,
}) {
  var poses = [for (final p in initialPoses) p.clone()];
  int? fixKeyframe;
  Pose3? fixWTv;
  IncrementalMapper? incremental;
  if (mode == SlamMode.mapping && useMarkers) {
    incremental = IncrementalMapper(x0: poses.first, markerSideM: input.markerSideM, config: config);
    for (final kf in input.keyframes) {
      final e = kf.index == 0 ? null : input.edges[kf.index - 1];
      incremental.add(
        kf,
        edge: e,
        flagged: input.flaggedEdges.contains(kf.index - 1),
        detections: input.detections[kf.index] ?? const [],
        intrinsics: input.intrinsics[kf.index],
      );
    }
    poses = incremental.poses;
  }
  if (mode != SlamMode.mapping) {
    final fix = firstFix(input, initialMarkers);
    if (fix == null) {
      throw StateError('No accepted detection of a marker in the map: nothing ties the run to W.');
    }
    final (wTv, k) = fix;
    fixKeyframe = k;
    fixWTv = wTv;
    poses = [for (final kf in input.keyframes) wTv * kf.vTc];
  }

  // Marker variables and their starting values.
  final markers = <int, Pose3>{
    if (incremental != null) ...incremental.markers,
    if (mode == SlamMode.anchoring)
      for (final e in initialMarkers.entries) e.key: e.value.clone(),
  };
  if (mode != SlamMode.relocalization && useMarkers) {
    for (final (k, m) in usableDetections(input, config)) {
      if (m.accepted && !markers.containsKey(m.id)) markers[m.id] = poses[k] * m.cTm!;
    }
  }
  final loops = switch (mode) {
    SlamMode.mapping => incremental?.loopClosures ?? <LoopClosure>[],
    SlamMode.anchoring => useMarkers ? findLoopClosures(input, poses, markers, config) : <LoopClosure>[],
    SlamMode.relocalization => <LoopClosure>[],
  };

  final factors = <Factor>[...odometryFactors(input, config)];
  final markerFactors = <MarkerFactor>[];
  final observed = <int>{};
  for (final (k, m) in useMarkers ? usableDetections(input, config) : const <(int, MarkerObservation)>[]) {
    final fixed = mode == SlamMode.relocalization;
    if (fixed ? !initialMarkers.containsKey(m.id) : !markers.containsKey(m.id)) continue;
    final f = markerFactor(k, m, input.intrinsics[k], input.markerSideM, config, fixedPose: fixed ? initialMarkers[m.id] : null);
    markerFactors.add(f);
    observed.add(m.id);
  }
  factors.addAll(markerFactors);
  // Unobserved markers (only in the survey / an unused first sight) stay out.
  markers.removeWhere((id, _) => !observed.contains(id));
  if (mode == SlamMode.anchoring) {
    for (final e in initialMarkers.entries) {
      if (!markers.containsKey(e.key)) continue;
      factors.add(PriorFactor(
        key: VarKey.marker(e.key),
        prior: e.value,
        sigmaT: config.anchorSigmaM,
        sigmaR: config.anchorSigmaDeg * math.pi / 180,
      ));
    }
  }

  final problem = SolverProblem(
    values: GraphValues(poses, markers),
    factors: factors,
    fixedPoses: mode == SlamMode.mapping ? {0} : const {},
    markerVariables: mode == SlamMode.relocalization ? const [] : (markers.keys.toList()..sort()),
  );
  final options = LmOptions(maxIterations: config.lmMaxIterations, huberDelta: config.huberDelta);
  final first = solveLm(problem, options, onIteration);

  LmResult? second;
  final gated = <GatedObservation>[];
  if (gating && markerFactors.isNotEmpty) {
    final norms = <(MarkerFactor, double)>[
      for (final f in markerFactors)
        if (f.residual(problem.values) case final r?) (f, math.sqrt(r.fold(0.0, (s, x) => s + x * x))),
    ];
    final sorted = [for (final (_, n) in norms) n]..sort();
    final median = sorted.isEmpty ? 0.0 : sorted[sorted.length ~/ 2];
    final limit = math.max(config.gateMinWhitened, config.gateMedianFactor * median);
    for (final (f, n) in norms) {
      if (n > limit) {
        f.active = false;
        gated.add(GatedObservation(f.keyframe, f.markerId, n));
      }
    }
    if (gated.isNotEmpty) second = solveLm(problem, options, onIteration);
  }

  return GraphResult(
    mode: mode,
    incrementalSolves: incremental?.solves ?? 0,
    incrementalIterations: incremental?.iterations ?? 0,
    incrementalMs: incremental?.solveMs ?? 0,
    poses: problem.values.poses,
    // Relocalization, and anchoring without marker factors: the known
    // poses, unchanged.
    markers: mode == SlamMode.relocalization || (mode == SlamMode.anchoring && !useMarkers)
        ? Map.of(initialMarkers)
        : problem.values.markers,
    first: first,
    second: second,
    gated: gated,
    loopClosures: loops,
    markerFactors: markerFactors.length,
    firstFixKeyframe: fixKeyframe,
    firstFixWTv: fixWTv,
  );
}
