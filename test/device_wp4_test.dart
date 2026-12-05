// Real-data regression test for WP4 (spec section 6): replays the WP4
// device recording through the same Build map step the session screen
// runs (detection, keyframes, both baselines, first-sight map).
//
// The recording is kept outside git (docs/PROGRESS.md says where). Set
// VSLAM_WP4_SESSION to its folder; by default the test looks in
// ~/Documents/IE415/recordings. It needs that folder's calibration.json
// (copied from the phone's Documents folder) next to the session folder.
// When the folder is absent the test is skipped with a message.

import 'dart:convert';
import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:vslam/calibration/camera_calibration.dart';
import 'package:vslam/dataset/session_reader.dart';
import 'package:vslam/estimation/session_baselines.dart';
import 'package:vslam/estimation/session_optimizer.dart';
import 'package:vslam/evaluation/session_metrics.dart';
import 'package:vslam/vision/session_detection.dart';

String _defaultSession() =>
    '${Platform.environment['HOME']}/Documents/IE415/recordings/2026-12-05_12-25-58_wp4-room';

void main() {
  final path = Platform.environment['VSLAM_WP4_SESSION'] ?? _defaultSession();
  final dir = Directory(path);
  final skip = dir.existsSync() ? false : 'WP4 device recording not found at $path (kept outside git)';

  test('WP4 device recording: Build map on real data', () async {
    final calFile = File('${dir.parent.path}/calibration.json');
    final calibration = calFile.existsSync()
        ? CalibrationResult.fromJson(jsonDecode(calFile.readAsStringSync()) as Map<String, dynamic>)
        : null;
    expect(calibration, isNotNull, reason: 'calibration.json from the phone must sit next to the session');

    final data = await SessionReader.read(dir);
    final run = await processSessionBaselines(data, calibration: calibration);

    // Summary for docs/PROGRESS.md (same numbers as the session screen card).
    final j = run.toJson();
    // ignore: avoid_print
    print(const JsonEncoder.withIndent('  ').convert(j));
    for (final m in run.map.markers) {
      // ignore: avoid_print
      print('marker ${m.id}: ${m.toJson()}');
    }

    // Sanity checks fixed before the first run (HANDOFF.md section 5).
    expect(run.keyframes, isNotEmpty);
    expect(run.imu, isNotNull);
    // This recording has no 2 s still window: the first pass with the
    // std-only rule accepted 13.2 s in, where ARKit shows a steady 9.5°
    // turn (0.084 rad/s) that became a 0.09 rad/s "gyro bias". With the
    // mean-rate limit (SlamConfig.imuRestMaxGyroMean) no window qualifies,
    // so baseline 2 starts at the first keyframe with zero biases. The
    // expectation "rest found" from HANDOFF.md was set before the recording
    // existed; it is a property of the recording, not of the code.
    expect(run.imu!.restFound, isFalse, reason: 'no still window in this recording (see PROGRESS.md WP4)');
    expect(run.imu!.rest.bg.length, 0);
    expect(run.map.ids, containsAll([0, 1, 2, 3, 4]), reason: 'markers 0-4 all placed');
    expect(run.unplacedIds, isEmpty);
  }, skip: skip, timeout: const Timeout(Duration(minutes: 5)));

  test('WP5 on the WP4 recording: Optimize (mapping mode) on real data', () async {
    final calibration = CalibrationResult.fromJson(
      jsonDecode(File('${dir.parent.path}/calibration.json').readAsStringSync()) as Map<String, dynamic>,
    );
    final data = await SessionReader.read(dir);
    final run = await processSessionOptimization(data, calibration: calibration);
    final j = run.toJson();
    // ignore: avoid_print
    print(const JsonEncoder.withIndent('  ').convert(j));
    for (final id in run.result.markers.keys.toList()..sort()) {
      final before = run.baselines.map[id]!.wTm.translation;
      final after = run.result.markers[id]!.translation;
      // ignore: avoid_print
      print('marker $id moved ${((after - before).length * 100).toStringAsFixed(2)} cm');
    }
    expect(run.result.poses, hasLength(run.baselines.keyframes.length));
    expect(run.result.markers.keys, containsAll([0, 1, 2, 3, 4]));
  }, skip: skip, timeout: const Timeout(Duration(minutes: 5)));

  test('WP8 on the WP4 recording: metrics without ground truth', () async {
    final calibration = CalibrationResult.fromJson(
      jsonDecode(File('${dir.parent.path}/calibration.json').readAsStringSync()) as Map<String, dynamic>,
    );
    final data = await SessionReader.read(dir);
    final run = await processSessionOptimization(data, calibration: calibration);
    // In memory only: the recording folder keeps no metrics files from tests.
    final m = evaluateRun(data, run, await readDetections(dir), detectionSummary: await readDetectionSummary(dir));
    for (final t in m.trajectories) {
      final e = t.endpoint!;
      // ignore: avoid_print
      print('${t.name}: path ${t.lengthM.toStringAsFixed(2)} m, start-end gap ${(e.gapM * 100).toStringAsFixed(1)} cm '
          '(${(e.perMetre * 100).toStringAsFixed(2)} % of ${e.distanceM.toStringAsFixed(2)} m)');
    }
    // ignore: avoid_print
    print('detection rate ${((m.detectionRate ?? 0) * 100).toStringAsFixed(1)} %, optimization ${m.optimizationMs.toStringAsFixed(0)} ms, '
        '${m.loopResidualsM.length} loop closures');
    expect(m.trajectories.map((t) => t.name), containsAll(['optimized', 'arkit']));
    expect(m.csvRows(), isNotEmpty);
  }, skip: skip, timeout: const Timeout(Duration(minutes: 5)));
}
