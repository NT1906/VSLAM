// WP6: ground-truth files, the relocalizer (live rule), time to first fix
// and anchoring from a ground-truth file, on the simulated room. Thresholds
// were fixed before the first run.

import 'dart:io';
import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/core/se3.dart';
import 'package:vslam/dataset/session_reader.dart';
import 'package:vslam/estimation/config.dart';
import 'package:vslam/estimation/pose_graph.dart';
import 'package:vslam/estimation/relocalizer.dart';
import 'package:vslam/estimation/session_baselines.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/evaluation/ground_truth.dart';
import 'package:vslam/vision/marker_observation.dart';
import 'package:vslam/vision/session_detection.dart';

import 'pose_graph_sim_test.dart' show SimRun, cm, simCalibration;
import 'support/simulator.dart';

/// The relocalization run of `pose_graph_sim_test.dart`: another start
/// point on the walk, and ARKit's frame turned −71° and moved.
final secondRun = SimConfig.drifting(seed: 11).copyWith(startPhase: 2.4, vYawDeg: -71, vOffset: (-0.8, 2.0, -0.05));

double angleDeg(Matrix3 a, Matrix3 b) => rotationAngle(a.transposed() * b) * 180 / math.pi;

GroundTruth surveyOf(RoomSimulation sim) {
  final markers = <GroundTruthMarker>[];
  for (final m in sim.markers) {
    final n = m.wTm.rotation.getColumn(2);
    markers.add(GroundTruthMarker.onWall(m.id, m.wTm.translation, math.atan2(n.y, n.x) * 180 / math.pi));
  }
  return GroundTruth(
    room: 'sim room',
    frame: 'origin at the south-west floor corner, x along the south wall, y along the west wall, z up',
    markers: markers,
    checkpoints: [Checkpoint('A', Vector3(1, 1, 0)), Checkpoint('B', Vector3(4.5, 2.25, 0))],
    markerSideM: 0.15,
  );
}

/// A detection whose single PnP solution puts the marker [distanceM]
/// straight ahead, turned by [yaw] about the camera's optical axis.
MarkerObservation obs(int id, double distanceM, {double yaw = 0.1, bool accepted = true}) => MarkerObservation(
      id: id,
      corners: [Vector2.zero(), Vector2(1, 0), Vector2(1, 1), Vector2(0, 1)],
      solutions: [PnpSolution(Pose3(rotZ(yaw), Vector3(0, 0, distanceM)), 0.2)],
      sidePx: 60,
      viewAngleDeg: 10,
      rejection: accepted ? null : MarkerRejection.tooSmall,
    );

void main() {
  late Directory tmp;
  setUp(() => tmp = Directory.systemTemp.createTempSync('vslam_wp6_'));
  tearDown(() => tmp.deleteSync(recursive: true));

  group('ground truth file', () {
    test('a wall marker from centre and facing has the axes of spec 4.3', () {
      final m = GroundTruthMarker.onWall(3, Vector3(2, 0, 1.4), 90); // on the y = 0 wall, facing +y
      final r = m.wTm.rotation;
      expect((r.getColumn(2) - Vector3(0, 1, 0)).length, lessThan(1e-12), reason: 'z = outward normal');
      expect((r.getColumn(1) - Vector3(0, 0, 1)).length, lessThan(1e-12), reason: 'y = up');
      expect((r.getColumn(0) - Vector3(-1, 0, 0)).length, lessThan(1e-12), reason: 'x to the right seen from the front');
      expect(r.determinant(), closeTo(1, 1e-12));
    });

    test('reproduces every simulated wall marker exactly', () {
      final sim = RoomSimulation(const SimConfig(laps: 1));
      final gt = surveyOf(sim);
      for (final m in sim.markers) {
        final g = gt.markerPoses[m.id]!;
        expect((g.translation - m.wTm.translation).length, lessThan(1e-12));
        expect(angleDeg(g.rotation, m.wTm.rotation), lessThan(1e-9), reason: 'marker ${m.id}');
      }
    });

    test('JSON round trip, store, and errors', () async {
      final sim = RoomSimulation(const SimConfig(laps: 1));
      final flat = GroundTruthMarker(id: 9, wTm: Pose3(rotZ(0.3), Vector3(3, 2, 0.75)));
      final gt = surveyOf(sim);
      final withFlat = GroundTruth(room: gt.room, frame: gt.frame, markers: [...gt.markers, flat], checkpoints: gt.checkpoints);
      final store = GroundTruthStore(tmp);
      final file = await store.save(withFlat);
      expect(file.path, endsWith('ground_truth/sim-room.json'));
      expect(await store.list(), ['sim-room']);
      final back = await store.load('sim room');
      expect(back.markers.map((m) => m.id), [0, 1, 2, 3, 4, 5, 6, 7, 9]);
      for (final m in withFlat.markers) {
        final b = back.markerPoses[m.id]!;
        expect((b.translation - m.wTm.translation).length, lessThan(1e-12));
        expect(angleDeg(b.rotation, m.wTm.rotation), lessThan(1e-6));
      }
      expect(back.checkpoints.map((c) => c.name), ['A', 'B']);
      expect(back.frame, gt.frame);

      // Hand-written file: 2-D checkpoint, wall marker.
      final hand = GroundTruth.fromJson({
        'format': 'vslam-ground-truth',
        'version': 1,
        'room': 'lab',
        'frame': 'corner',
        'markers': [
          {'id': 0, 'center_m': [1.2, 0, 1.4], 'facing_deg': 90},
        ],
        'checkpoints': [
          {'name': 'door', 'position_m': [0.5, 2]},
        ],
      });
      expect(hand.checkpoints.single.position, Vector3(0.5, 2, 0));
      expect(hand.markers.single.facingDeg, 90);

      Map<String, dynamic> withMarkers(List<Object> m) => {'format': 'vslam-ground-truth', 'version': 1, 'markers': m};
      expect(() => GroundTruth.fromJson({'format': 'vslam-marker-map', 'version': 1}), throwsFormatException);
      expect(() => GroundTruth.fromJson(withMarkers([{'id': 1, 'center_m': [1, 2, 3]}])), throwsFormatException);
      expect(
        () => GroundTruth.fromJson(withMarkers([
          {'id': 1, 'center_m': [1, 2, 3], 'facing_deg': 0},
          {'id': 1, 'center_m': [1, 2, 3], 'facing_deg': 0},
        ])),
        throwsFormatException,
      );
    });
  });

  group('relocalizer', () {
    test('uses the closest accepted detection of a mapped marker; ignores others', () {
      final known = {1: Pose3(rotZ(0.5), Vector3(1, 2, 1.4)), 2: Pose3(rotZ(-1), Vector3(-1, 0, 1.2))};
      final vTc = Pose3(rotZ(0.2), Vector3(0.3, 0.1, 1.5));
      expect(fixFromDetections(vTc, [obs(7, 0.5), obs(1, 0.4, accepted: false)], known), isNull);
      final near = obs(2, 1.1);
      final f = fixFromDetections(vTc, [obs(1, 2.0), near, obs(7, 0.3)], known)!;
      expect(f.markerId, 2);
      expect(f.distanceM, closeTo(1.1, 1e-12));
      final cTm = near.cTm!;
      // The camera lands where the marker says (here cTm has no tilt, so
      // the yaw projection changes nothing).
      final wTc = f.wTv * vTc;
      final expected = known[2]! * cTm.inverse();
      expect((wTc.translation - expected.translation).length, lessThan(1e-9));
    });

    test('second simulated run: nothing before the fix, fix at the first accepted mapped marker, pose within 5 cm and 2°', () {
      final sim = RoomSimulation(secondRun);
      final map = {for (final m in sim.markers) m.id: m.wTm};
      final reloc = Relocalizer(map);
      final firstAccepted = sim.frames.firstWhere((f) => f.vTc != null && f.observations.any((o) => o.accepted)).tUs;
      double? fixErr;
      double? fixRotErr;
      var untrackedAfterStart = 0;
      for (final f in sim.frames) {
        final p = reloc.update(f.tUs, f.vTc, f.observations);
        if (f.tUs < firstAccepted) {
          expect(p, isNull);
        } else if (f.vTc == null) {
          untrackedAfterStart++;
          expect(p, isNull);
        } else {
          expect(p, isNotNull);
          if (f.tUs == firstAccepted) {
            fixErr = (p!.translation - f.truth.translation).length;
            fixRotErr = angleDeg(p.rotation, f.truth.rotation);
          }
        }
      }
      expect(reloc.fixUs, firstAccepted);
      final t = reloc.timeToFixS!;
      // ignore: avoid_print
      print('relocalizer: fix after ${t.toStringAsFixed(2)} s from ID ${reloc.fix!.markerId} at '
          '${reloc.fix!.distanceM.toStringAsFixed(2)} m; error at fix ${cm(fixErr!)}, ${fixRotErr!.toStringAsFixed(2)}°; '
          'last check ID ${reloc.lastCheckId} ${cm(reloc.lastCheckM!)}; untracked frames after the fix $untrackedAfterStart');
      expect(t, (firstAccepted - sim.frames.first.tUs) / 1e6);
      expect(fixErr, lessThan(0.05));
      expect(fixRotErr, lessThan(2));
      expect(reloc.lastCheckM, isNotNull);
    });

    test('relocalization Optimize: time to first fix in the results, from Start and from tracking', () async {
      final sim = RoomSimulation(secondRun);
      final dir = await sim.writeSession(tmp, label: 'repeat');
      final data = await SessionReader.read(dir);
      final detections = await readDetections(dir);
      final baselines = computeBaselines(data, detections, created: DateTime(2026, 12, 5));
      final known = {for (final m in sim.markers) m.id: m.wTm};
      final run = optimizeBaselineRun(
        data,
        baselines,
        detections,
        calibration: simCalibration,
        mode: SlamMode.relocalization,
        knownMarkers: known,
        knownSource: 'maps/sim.json',
        knownFrame: 'W = sim room',
      )();
      final f = run.firstFix!;
      final firstAccepted = sim.frames.firstWhere((x) => x.vTc != null && x.observations.any((o) => o.accepted));
      final firstTracked = sim.frames.firstWhere((x) => x.vTc != null);
      expect(f.fixTUs, firstAccepted.tUs);
      expect(f.fromFirstFrameS, closeTo((firstAccepted.tUs - sim.frames.first.tUs) / 1e6, 1e-9));
      expect(f.fromFirstTrackedS, closeTo((firstAccepted.tUs - firstTracked.tUs) / 1e6, 1e-9));
      expect(f.fromFirstTrackedS, lessThan(f.fromFirstFrameS), reason: 'the sim starts with ARKit initializing');
      final j = run.toJson();
      expect(j['known_markers'], 'maps/sim.json');
      expect((j['first_fix'] as Map)['marker_id'], f.markerId);
      expect(run.map(DateTime(2026, 12, 5)).frame, 'W = sim room');
      // Shift from ARKit is measured in W via the fix: small, not the
      // metres between two unrelated frames.
      final shift = run.shiftFromArkit;
      expect(shift.reduce(math.max), lessThan(0.5));
      // ignore: avoid_print
      print('relocalization Optimize: first fix ${f.fromFirstFrameS.toStringAsFixed(2)} s after Start '
          '(${f.fromFirstTrackedS.toStringAsFixed(2)} s after tracking), ID ${f.markerId}; '
          'shift from ARKit max ${cm(shift.reduce(math.max))}');
    });
  });

  test('anchoring from a ground-truth file written as centre + facing: RMSE under 3 cm', () async {
    final sim = RoomSimulation(SimConfig.reference(seed: 1));
    await GroundTruthStore(tmp).save(surveyOf(sim));
    final gt = await GroundTruthStore(tmp).load('sim room');
    final dir = await sim.writeSession(Directory('${tmp.path}/sessions')..createSync(), label: 'anchor');
    final data = await SessionReader.read(dir);
    final run = await processSessionOptimization(
      data,
      calibration: simCalibration,
      mode: SlamMode.anchoring,
      knownMarkers: gt.markerPoses,
      knownSource: 'ground_truth/sim-room.json',
      knownFrame: 'W = ${gt.frame}',
      created: DateTime(2026, 12, 5),
    );
    final byTime = {for (final f in sim.frames) f.tUs: f.truth};
    final err = [
      for (final (k, kf) in run.baselines.keyframes.indexed) (run.result.poses[k].translation - byTime[kf.tUs]!.translation).length,
    ];
    final rmse = SimRun.rmse(err);
    // ignore: avoid_print
    print('anchoring from ground_truth file: RMSE ${cm(rmse)}, first fix ${run.firstFix!.fromFirstFrameS.toStringAsFixed(2)} s');
    expect(rmse, lessThan(0.03));
    expect(run.result.mode, SlamMode.anchoring);
    expect(run.firstFix, isNotNull);
  }, timeout: const Timeout(Duration(minutes: 5)));

  group('loop closure tracker', () {
    MarkerObservation amb(int id) => MarkerObservation(
          id: id,
          corners: [Vector2.zero(), Vector2(1, 0), Vector2(1, 1), Vector2(0, 1)],
          solutions: [PnpSolution(Pose3(rotZ(0.1), Vector3(0, 0, 1)), 0.2)],
          sidePx: 60,
          viewAngleDeg: 10,
          rejection: MarkerRejection.ambiguous,
        );
    int s(double t) => (t * 1e6).round();

    test('ambiguous first views of a returning marker do not hide the loop (device loop1)', () {
      // Device recording 2026-12-06 loop1: marker 1 accepted 3–8.8 s, then
      // ambiguous 38.8–40.9 s and accepted from 41.2 s. The loop closes at
      // 41.2 s with the 30 s gap, not at the first ambiguous view.
      final t = LoopTracker(const SlamConfig());
      bool stored(int id) => true;
      expect(t.offer(s(3), [obs(1, 1)], stored), isEmpty);
      expect(t.offer(s(8.8), [obs(1, 1)], stored), isEmpty);
      for (final x in [38.8, 39.1, 40.9]) {
        expect(t.offer(s(x), [amb(1)], stored), isEmpty);
      }
      final loop = t.offer(s(41.2), [obs(1, 1)], stored);
      expect(loop, hasLength(1));
      expect(loop.single.$2, closeTo(30.0, 1e-9));
      expect(t.offer(s(41.5), [obs(1, 1)], stored), isEmpty, reason: 'one closure per return');
      // Away again for 10 s: a second loop.
      expect(t.offer(s(51.5), [obs(1, 1)], stored), hasLength(1));
    });

    test('no loop for short gaps or markers not yet placed', () {
      final t = LoopTracker(const SlamConfig());
      expect(t.offer(s(0), [obs(2, 1)], (_) => true), isEmpty);
      expect(t.offer(s(7.9), [obs(2, 1)], (_) => true), isEmpty);
      expect(t.offer(s(0), [amb(3)], (_) => false), isEmpty);
      expect(t.offer(s(20), [obs(3, 1)], (_) => false), isEmpty, reason: 'first placement, not a return');
    });
  });
}
