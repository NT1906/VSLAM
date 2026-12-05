import 'dart:math' as math;
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:vector_math/vector_math_64.dart';
import 'package:vslam/core/se3.dart';
import 'package:vslam/estimation/factors.dart';
import 'package:vslam/vision/camera_model.dart';
import 'package:vslam/vision/marker_observation.dart';

import 'support/simulator.dart';

/// Spec 6: every factor's analytic Jacobian against central differences at
/// random states, relative error under 1e-6.
void main() {
  final rng = math.Random(7);
  double u(double a) => (rng.nextDouble() * 2 - 1) * a;
  Vector3 v3(double a) => Vector3(u(a), u(a), u(a));
  Pose3 randomPose({double t = 2, double r = 2.5}) => Pose3(so3Exp(v3(r)), v3(t));

  /// Max over entries of |analytic − numeric| / max(1, max |numeric|).
  double jacobianError(Factor f, GraphValues v) {
    final lin = f.linearize(v)!;
    var worst = 0.0;
    for (final key in f.keys) {
      final analytic = lin.jacobians[key]!;
      final numeric = Float64List(f.dim * 6);
      const h = 1e-6;
      for (var c = 0; c < 6; c++) {
        final d = List<double>.filled(6, 0)..[c] = h;
        final vp = v.clone()..[key] = v[key].retract(d);
        d[c] = -h;
        final vm = v.clone()..[key] = v[key].retract(d);
        final rp = f.residual(vp)!;
        final rm = f.residual(vm)!;
        for (var r = 0; r < f.dim; r++) {
          numeric[r * 6 + c] = (rp[r] - rm[r]) / (2 * h);
        }
      }
      final scale = math.max(1.0, numeric.map((x) => x.abs()).reduce(math.max));
      for (var i = 0; i < numeric.length; i++) {
        worst = math.max(worst, (analytic[i] - numeric[i]).abs() / scale);
      }
    }
    return worst;
  }

  test('right Jacobian inverse: Log(Exp(φ)Exp(δ)) ≈ φ + Jr⁻¹(φ)δ', () {
    for (var i = 0; i < 20; i++) {
      final phi = v3(1.5);
      final d = v3(1e-6);
      final lhs = so3Log(so3Exp(phi).multiplied(so3Exp(d)));
      final rhs = phi + rightJacobianInverse(phi).transformed(d);
      expect((lhs - rhs).length, lessThan(1e-11));
    }
    // Small-angle branch.
    final tiny = Vector3(1e-7, -2e-7, 3e-8);
    final d = Vector3(1e-6, 0, -1e-6);
    expect((so3Log(so3Exp(tiny).multiplied(so3Exp(d))) - (tiny + rightJacobianInverse(tiny).transformed(d))).length,
        lessThan(1e-12));
  });

  test('odometry factor Jacobians match central differences', () {
    for (var i = 0; i < 25; i++) {
      final xi = randomPose();
      final z = randomPose(t: 0.4, r: 0.4);
      // Near the measurement and far from it (large residual rotations).
      final xj = i.isEven ? xi * z * randomPose(t: 0.05, r: 0.05) : randomPose();
      final f = OdometryFactor(from: 0, to: 1, z: z, sigmaT: 0.007, sigmaR: 0.005);
      final err = jacobianError(f, GraphValues([xi, xj], {}));
      expect(err, lessThan(1e-6), reason: 'case $i');
    }
  });

  test('prior factor Jacobian matches central differences', () {
    for (var i = 0; i < 25; i++) {
      final p = randomPose();
      final l = i.isEven ? p * randomPose(t: 0.02, r: 0.02) : randomPose();
      final f = PriorFactor(key: const VarKey.marker(3), prior: p, sigmaT: 0.005, sigmaR: 0.01);
      expect(jacobianError(f, GraphValues([], {3: l})), lessThan(1e-6), reason: 'case $i');
    }
  });

  test('projection Jacobian matches central differences (with k1, k2)', () {
    const k = simIntrinsics;
    for (var i = 0; i < 25; i++) {
      final c = Vector3(u(0.6), u(0.45), 0.5 + rng.nextDouble() * 2);
      final j = projectionJacobian(k, c);
      const h = 1e-7;
      for (var a = 0; a < 3; a++) {
        final d = Vector3.zero()..[a] = h;
        final num = (k.project(c + d)! - k.project(c - d)!) / (2 * h);
        expect((j[a] - num.x).abs() / math.max(1, num.x.abs()), lessThan(1e-6));
        expect((j[3 + a] - num.y).abs() / math.max(1, num.y.abs()), lessThan(1e-6));
      }
    }
  });

  test('marker factor Jacobians match central differences (pose and marker)', () {
    const k = simIntrinsics;
    const side = 0.15;
    var cases = 0;
    while (cases < 25) {
      // A camera looking at a marker 0.5–2.5 m away from a random angle.
      final x = randomPose();
      final cTm = Pose3(so3Exp(Vector3(u(0.8), u(0.8), u(3)) + Vector3(math.pi, 0, 0)), Vector3(u(0.4), u(0.3), 0.5 + rng.nextDouble() * 2));
      final l = x * cTm;
      final px = [for (final p in markerObjectPoints(side)) k.project(cTm.transform(p))];
      if (px.any((p) => p == null)) continue;
      // Measured corners a few pixels off the projection.
      final corners = [for (final p in px) p! + Vector2(u(3), u(3))];
      final f = MarkerFactor(keyframe: 0, markerId: 4, corners: corners, sideM: side, intrinsics: k, sigmaPx: 0.5);
      expect(jacobianError(f, GraphValues([x], {4: l})), lessThan(1e-6), reason: 'case $cases');
      final fixed = MarkerFactor(
        keyframe: 0, markerId: 4, corners: corners, sideM: side, intrinsics: k, sigmaPx: 0.5,
        markerFixed: true, fixedPose: l,
      );
      expect(fixed.keys, [const VarKey.pose(0)]);
      expect(jacobianError(fixed, GraphValues([x], {})), lessThan(1e-6));
      cases++;
    }
  });

  test('marker factor residual is the whitened pixel error of each corner', () {
    const k = CameraIntrinsics(fx: 700, fy: 700, cx: 480, cy: 360, width: 960, height: 720);
    final l = Pose3(so3Exp(Vector3(math.pi, 0, 0)), Vector3(0, 0, 1)); // facing the camera, 1 m ahead
    final truth = [for (final p in markerObjectPoints(0.2)) k.project(l.transform(p))!];
    final shifted = [truth[0] + Vector2(1, 0), ...truth.skip(1)];
    final f = MarkerFactor(keyframe: 0, markerId: 0, corners: shifted, sideM: 0.2, intrinsics: k, sigmaPx: 0.5);
    final r = f.residual(GraphValues([Pose3.identity()], {0: l}))!;
    expect(r[0], closeTo(-2, 1e-9)); // (projection − measured) / σ = −1 / 0.5
    for (var i = 1; i < 8; i++) {
      expect(r[i].abs(), lessThan(1e-9));
    }
  });
}
