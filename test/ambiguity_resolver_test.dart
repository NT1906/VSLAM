import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/core/se3.dart';
import 'package:vslam/vision/ambiguity_resolver.dart';
import 'package:vslam/vision/marker_observation.dart';

/// OpenCV camera looking horizontally along world +y (world z up).
final Matrix3 _vRc = Matrix3.columns(Vector3(1, 0, 0), Vector3(0, 0, -1), Vector3(0, 1, 0));

/// An upright wall marker facing the camera (+z out of the face toward −y,
/// +y up), turned by [yawDeg] about the vertical.
Matrix3 _wall(double yawDeg) =>
    rotZ(yawDeg * math.pi / 180).multiplied(Matrix3.columns(Vector3(1, 0, 0), Vector3(0, 0, 1), Vector3(0, -1, 0)));

final Pose3 _camera = Pose3(_vRc, Vector3.zero());

MarkerObservation _obs(int id, List<Matrix3> worldRotations, Vector3 tCam, {bool ambiguous = true}) {
  final sols = [
    for (var i = 0; i < worldRotations.length; i++)
      PnpSolution(Pose3(_vRc.transposed().multiplied(worldRotations[i]), tCam.clone()), 0.2 + 0.1 * i),
  ];
  return MarkerObservation(
    id: id,
    corners: [Vector2.zero(), Vector2(60, 0), Vector2(60, 60), Vector2(0, 60)],
    solutions: sols,
    sidePx: 60,
    viewAngleDeg: MarkerObservation.viewAngleOf(sols.first.cTm),
    rejection: ambiguous ? MarkerRejection.ambiguous : null,
  );
}

void main() {
  test('gravity: the upright pose is taken over one tilted 50°', () {
    final r = AmbiguityResolver();
    final upright = _wall(0);
    final tilted = Matrix3.rotationX(50 * math.pi / 180).multiplied(upright);
    // Best fit is the tilted one: the resolver swaps them.
    final out = r.resolve(_camera, [_obs(4, [tilted, upright], Vector3(0, 0, 2))]).single;
    expect(out.accepted, isTrue);
    expect(rotationAngle(_vRc.multiplied(out.cTm!.rotation).transposed().multiplied(upright)), lessThan(1e-9));
    expect(r.resolvedByGravity, 1);
  });

  test('other views: a 16° yaw flip (both upright) is settled by three earlier views from other directions', () {
    final r = AmbiguityResolver();
    final truth = _wall(10);
    final flipped = _wall(-6);
    final head = _obs(4, [flipped, truth], Vector3(0, 0, 2));
    // No history yet: stays ambiguous, as a single image must.
    expect(r.resolve(_camera, [head]).single.accepted, isFalse);
    // Views from directions 15°, 30° and 45° to the side, each ambiguous
    // too: the true orientation repeats, the flipped one turns with them.
    for (final (x, flipDeg) in [(0.54, -30.0), (1.15, -50.0), (2.0, -80.0)]) {
      r.resolve(_camera, [_obs(4, [_wall(flipDeg), truth], Vector3(x, 0, 2))]);
    }
    final out = r.resolve(_camera, [head]).single;
    expect(out.accepted, isTrue);
    expect(rotationAngle(_vRc.multiplied(out.cTm!.rotation).transposed().multiplied(truth)) * 180 / math.pi,
        lessThan(1e-6));
    expect(out.statusCode, 'ok');
    expect(r.resolvedByViews, greaterThanOrEqualTo(1));
  });

  test('views from the same direction do not count, and lost tracking clears the history', () {
    final r = AmbiguityResolver();
    final truth = _wall(10);
    final flipped = _wall(-6);
    for (var i = 0; i < 5; i++) {
      expect(r.resolve(_camera, [_obs(4, [flipped, truth], Vector3(0, 0, 2))]).single.accepted, isFalse);
    }
    for (final x in [0.54, 1.15, 2.0]) {
      r.resolve(_camera, [_obs(4, [truth], Vector3(x, 0, 2), ambiguous: false)]);
    }
    expect(r.resolve(null, [_obs(4, [flipped, truth], Vector3(0, 0, 2))]).single.accepted, isFalse);
    expect(r.resolve(_camera, [_obs(4, [flipped, truth], Vector3(0, 0, 2))]).single.accepted, isFalse,
        reason: 'history cleared when ARKit was not tracking');
  });

  test('two poses within 5° are not told apart: the better fit is kept', () {
    final r = AmbiguityResolver();
    final out = r.resolve(_camera, [_obs(1, [_wall(2), _wall(-1)], Vector3(0, 0, 2))]).single;
    expect(out.accepted, isTrue);
    expect(out.best!.rmsPx, 0.2);
  });
}
