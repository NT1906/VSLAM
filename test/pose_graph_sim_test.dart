// Synthetic end-to-end tests of the pose graph (spec section 6), on the
// simulated room of `support/simulator.dart` (6 × 5 m, eight 15 cm markers,
// two laps ≈ 21.5 m, drift of spec 4.5). Every threshold below is the
// spec's and was fixed before the first run.

import 'dart:io';
import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/calibration/board.dart';
import 'package:vslam/calibration/camera_calibration.dart';
import 'package:vslam/core/se3.dart';
import 'package:vslam/dataset/session_reader.dart';
import 'package:vslam/estimation/pose_graph.dart';
import 'package:vslam/estimation/session_baselines.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/vision/marker_observation.dart';
import 'package:vslam/vision/session_detection.dart';

import 'support/simulator.dart';

/// The simulated camera's calibration (corners were generated with k1, k2).
final simCalibration = CalibrationResult(
  intrinsics: simIntrinsics,
  rms: 0.1,
  views: 10,
  board: CalibrationBoard.standard,
  arkitMean: simIntrinsics,
  created: DateTime(2026, 12, 5),
);

class SimRun {
  SimRun(this.sim, this.run, this.truth, this.dir);

  final RoomSimulation sim;
  final Directory dir;
  final OptimizationRun run;

  /// True `wTc` per keyframe in the run's W.
  final List<Pose3> truth;

  List<double> errors(List<Pose3> poses, [int from = 0]) => [
        for (var k = from; k < poses.length; k++) (poses[k].translation - truth[k].translation).length,
      ];

  static double rmse(List<double> e) => math.sqrt(e.fold(0.0, (s, x) => s + x * x) / e.length);

  double get optimizedRmse => rmse(errors(run.result.poses));
  double get baselineRmse => rmse(errors(run.baselines.arkit));
  double get optimizedEnd => errors(run.result.poses).last;
  double get baselineEnd => errors(run.baselines.arkit).last;
}

/// Simulates, writes the session, runs Build map and the optimizer exactly
/// as the app does (except in this isolate). [edit] may change the
/// detections first (outliers, marker loss).
Future<SimRun> runSim(
  Directory tmp,
  SimConfig config, {
  SlamMode mode = SlamMode.mapping,
  bool gyroCheck = true,
  bool gating = true,
  List<(int, MarkerObservation)> Function(List<(int, MarkerObservation)>)? edit,
  RoomSimulation? reuse,
}) async {
  final sim = reuse ?? RoomSimulation(config);
  final dir = await sim.writeSession(tmp, label: 'sim${tmp.listSync().length}');
  final data = await SessionReader.read(dir);
  var detections = await readDetections(dir);
  if (edit != null) detections = edit(detections);
  final baselines = computeBaselines(data, detections, created: DateTime(2026, 12, 5));
  final known = {for (final m in sim.markers) m.id: m.wTm};
  final run = optimizeBaselineRun(
    data,
    baselines,
    detections,
    calibration: simCalibration,
    mode: mode,
    knownMarkers: mode == SlamMode.mapping ? null : known,
    gyroCheck: gyroCheck,
    gating: gating,
  )();
  // Truth in W: mapping mode's W is built from ARKit's first pose; the
  // other modes use the room frame itself.
  final wTroom = mode == SlamMode.mapping ? sim.roomInW(baselines.wTv) : Pose3.identity();
  final byTime = {for (final f in sim.frames) f.tUs: f.truth};
  final truth = [for (final kf in baselines.keyframes) wTroom * byTime[kf.tUs]!];
  return SimRun(sim, run, truth, dir);
}

String cm(double m) => '${(m * 100).toStringAsFixed(2)} cm';

void main() {
  late Directory tmp;
  setUp(() => tmp = Directory.systemTemp.createTempSync('vslam_wp5_'));
  tearDown(() => tmp.deleteSync(recursive: true));

  test('mapping mode: RMSE ≥ 60 % and endpoint ≥ 75 % lower than odometry, < 50 iterations, on five seeds', () async {
    for (final seed in [1, 2, 3, 4, 5]) {
      final r = await runSim(tmp, SimConfig.reference(seed: seed));
      final res = r.run.result;
      // ignore: avoid_print
      print('seed $seed: keyframes ${res.poses.length}, markers ${res.markers.length}, factors ${res.markerFactors}, '
          'RMSE ${cm(r.baselineRmse)} → ${cm(r.optimizedRmse)}, end ${cm(r.baselineEnd)} → ${cm(r.optimizedEnd)}, '
          'incremental ${res.incrementalSolves} solves/${res.incrementalIterations} it, final ${res.first.iterations}+${res.second?.iterations ?? 0} it, gated ${res.gated.length}, '
          'loops ${res.loopClosures.length}, ${res.elapsedMs.toStringAsFixed(0)} ms');
      expect(r.optimizedRmse, lessThan(0.4 * r.baselineRmse), reason: 'seed $seed RMSE');
      expect(r.optimizedEnd, lessThan(0.25 * r.baselineEnd), reason: 'seed $seed endpoint');
      expect(res.first.iterations, lessThan(50), reason: 'seed $seed iterations');
      expect(res.first.converged, isTrue);
      expect(res.markers.length, 8);
      expect(res.loopClosures, isNotEmpty, reason: 'second lap re-sees the markers');
    }
  }, timeout: const Timeout(Duration(minutes: 10)));

  test('anchoring mode (surveyed markers): RMSE under 3 cm', () async {
    for (final seed in [1, 2, 3]) {
      final r = await runSim(tmp, SimConfig.reference(seed: seed), mode: SlamMode.anchoring);
      // ignore: avoid_print
      print('anchoring seed $seed: RMSE ${cm(r.optimizedRmse)}, iterations ${r.run.result.iterations}');
      expect(r.optimizedRmse, lessThan(0.03), reason: 'seed $seed');
    }
  }, timeout: const Timeout(Duration(minutes: 10)));

  test('relocalization: a second run with another start and heading, against the saved map, RMSE under 3 cm from the first fix', () async {
    final config = SimConfig.drifting(seed: 11).copyWith(startPhase: 2.4, vYawDeg: -71, vOffset: (-0.8, 2.0, -0.05));
    final r = await runSim(tmp, config, mode: SlamMode.relocalization);
    final fix = r.run.result.firstFixKeyframe!;
    final rmse = SimRun.rmse(r.errors(r.run.result.poses, fix));
    // ignore: avoid_print
    print('relocalization: first fix at keyframe $fix, RMSE ${cm(rmse)}, iterations ${r.run.result.iterations}');
    expect(rmse, lessThan(0.03));
  }, timeout: const Timeout(Duration(minutes: 5)));

  test('marker loss: no detections for a 20-keyframe stretch; trajectory continuous, error drops when markers return', () async {
    // Remove every detection for 12 s in the middle of the walk. Without
    // marker keyframes the stretch still gets one keyframe per 0.25 m of
    // motion: 12 s at 0.5 m/s ≈ 24 keyframes (checked below).
    final t0 = RoomSimulation.usAt(20);
    final t1 = RoomSimulation.usAt(32);
    final r = await runSim(
      tmp,
      SimConfig.drifting(seed: 2),
      edit: (d) => [for (final e in d) if (e.$1 < t0 || e.$1 > t1) e],
    );
    final kf = r.run.baselines.keyframes;
    final lost = [for (final k in kf) if (k.tUs >= t0 && k.tUs <= t1) k.index];
    expect(lost.length, greaterThanOrEqualTo(20), reason: 'the stretch still has ≥ 20 keyframes (from motion)');
    for (final k in lost) {
      expect(k == lost.first || kf[k].markerIds.isEmpty, isTrue);
    }
    final poses = r.run.result.poses;
    // Continuous: each optimized step within 3 cm of the odometry step.
    for (final e in r.run.baselines.edges) {
      final step = (poses[e.to].translation - poses[e.from].translation).length;
      expect((step - e.stepM).abs(), lessThan(0.03), reason: 'edge ${e.from}');
    }
    // "Error drops when markers return" is about the live estimate: the
    // batch solve uses markers on both sides of the gap. Replay the
    // keyframes through the incremental mapper and keep each pose as it was
    // when its keyframe was added.
    final data = await SessionReader.read(r.dir);
    final detections = [for (final e in await readDetections(r.dir)) if (e.$1 < t0 || e.$1 > t1) e];
    final input = graphInputFor(data, r.run.baselines, detections, calibration: simCalibration);
    final mapper = IncrementalMapper(x0: r.run.baselines.arkit.first, markerSideM: input.markerSideM);
    final live = <Pose3>[];
    for (final k in kf) {
      mapper.add(k,
          edge: k.index == 0 ? null : input.edges[k.index - 1],
          detections: input.detections[k.index]!,
          intrinsics: input.intrinsics[k.index]);
      live.add(mapper.poses.last.clone());
    }
    final err = r.errors(live);
    final atEndOfLoss = err[lost.last];
    final firstBack = lost.last + 1;
    final afterReturn = err.sublist(firstBack, firstBack + 10).reduce(math.min);
    final batchErr = r.errors(poses);
    // ignore: avoid_print
    print('marker loss: keyframes ${lost.first}–${lost.last}; live error at start of loss ${cm(err[lost.first])}, '
        'at end ${cm(atEndOfLoss)}, min over 10 keyframes after return ${cm(afterReturn)}; '
        'batch error max during loss ${cm(lost.map((k) => batchErr[k]).reduce(math.max))}');
    expect(atEndOfLoss, greaterThan(err[lost.first]), reason: 'live error grows without markers');
    expect(afterReturn, lessThan(atEndOfLoss));
  }, timeout: const Timeout(Duration(minutes: 5)));

  test('gyroscope check: an injected ARKit jump is flagged, and the error is lower with the check', () async {
    const jump = SimConfig(
      seed: 3,
      scaleError: 0.01,
      yawBiasDegPerM: 0.24,
      stepNoiseM: 2e-4,
      stepNoiseYawDeg: 0.01,
      gyroNoise: 0.002,
      jumpAtS: 25,
      jumpYawDeg: 4,
      jumpM: (0.10, -0.06, 0),
    );
    final sim = RoomSimulation(jump);
    final withCheck = await runSim(tmp, jump, reuse: sim);
    final without = await runSim(tmp, jump, reuse: sim, gyroCheck: false);
    final flagged = withCheck.run.flagged;
    final jumpUs = RoomSimulation.usAt(25);
    final kfs = withCheck.run.baselines.keyframes;
    final jumpEdge = [for (final e in withCheck.run.baselines.edges) if (kfs[e.from].tUs < jumpUs && kfs[e.to].tUs >= jumpUs) e.from].single;
    // ignore: avoid_print
    print('gyro check: flagged edges ${[for (final g in flagged) '${g.edge} (${g.differenceDeg.toStringAsFixed(2)}°)']}, jump edge $jumpEdge, '
        'max other difference ${withCheck.run.gyroChecks.where((g) => g.edge != jumpEdge).map((g) => g.differenceDeg).reduce(math.max).toStringAsFixed(3)}°; '
        'RMSE with ${cm(withCheck.optimizedRmse)}, without ${cm(without.optimizedRmse)}, odometry ${cm(withCheck.baselineRmse)}');
    expect(flagged.map((g) => g.edge), contains(jumpEdge));
    expect(flagged.length, 1, reason: 'no false alarms');
    expect(withCheck.optimizedRmse, lessThan(without.optimizedRmse));
  }, timeout: const Timeout(Duration(minutes: 5)));

  test('outliers: one corner moved 30 px in 6 keyframe detections; anchoring moves < 1 cm, mapping ≥ 50 % better, gating helps mapping', () async {
    final config = SimConfig.drifting(seed: 4);
    final sim = RoomSimulation(config);
    final clean = await runSim(tmp, config, reuse: sim);
    // Six usable detections in keyframes, spread over the run.
    final kfTimes = {for (final kf in clean.run.baselines.keyframes) kf.tUs};
    List<(int, MarkerObservation)> corrupt(List<(int, MarkerObservation)> d) {
      final candidates = [
        for (final (i, e) in d.indexed)
          if (kfTimes.contains(e.$1) && e.$2.statusCode == 'ok') i,
      ];
      final pick = {for (var j = 0; j < 6; j++) candidates[(j * 2 + 1) * candidates.length ~/ 12]};
      return [
        for (final (i, e) in d.indexed)
          if (pick.contains(i))
            // Same status as before (an outlier that got through the
            // detection rules), so the keyframes stay the same.
            (e.$1, MarkerObservation(
              id: e.$2.id,
              corners: [e.$2.corners[0] + Vector2(30, 0), ...e.$2.corners.skip(1)],
              solutions: e.$2.solutions,
              sidePx: e.$2.sidePx,
              viewAngleDeg: e.$2.viewAngleDeg,
              rejection: e.$2.rejection,
            ))
          else
            e,
      ];
    }

    double meanShift(SimRun a, SimRun b) {
      final n = math.min(a.run.result.poses.length, b.run.result.poses.length);
      var s = 0.0;
      for (var k = 0; k < n; k++) {
        s += (a.run.result.poses[k].translation - b.run.result.poses[k].translation).length;
      }
      return s / n;
    }

    final anchorClean = await runSim(tmp, config, reuse: sim, mode: SlamMode.anchoring);
    final anchorBad = await runSim(tmp, config, reuse: sim, mode: SlamMode.anchoring, edit: corrupt);
    final mapBad = await runSim(tmp, config, reuse: sim, edit: corrupt);
    final mapBadNoGate = await runSim(tmp, config, reuse: sim, edit: corrupt, gating: false);
    final anchorShift = meanShift(anchorClean, anchorBad);
    final gatedShift = meanShift(clean, mapBad);
    final ungatedShift = meanShift(clean, mapBadNoGate);
    // ignore: avoid_print
    print('outliers: anchoring shift ${cm(anchorShift)}; mapping shift gated ${cm(gatedShift)} '
        '(${mapBad.run.result.gated.length} gated), ungated ${cm(ungatedShift)}; '
        'mapping RMSE ${cm(mapBad.optimizedRmse)} vs odometry ${cm(mapBad.baselineRmse)}');
    expect(clean.run.baselines.keyframes.length, mapBad.run.baselines.keyframes.length, reason: 'same keyframes');
    expect(anchorShift, lessThan(0.01));
    expect(mapBad.optimizedRmse, lessThan(0.5 * mapBad.baselineRmse));
    expect(gatedShift, lessThan(ungatedShift));
  }, timeout: const Timeout(Duration(minutes: 10)));
}
