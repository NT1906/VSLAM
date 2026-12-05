import 'dart:math' as math;
import 'dart:typed_data';

import 'package:vector_math/vector_math_64.dart';

import '../core/se3.dart';
import '../vision/camera_model.dart';
import '../vision/marker_observation.dart';

/// Factors of the pose graph (spec 4.4) with analytic Jacobians.
///
/// Every variable is a [Pose3] perturbed on the right with [Pose3.retract]:
/// `R ← R·Exp(δθ)`, `t ← t + R·δt`, `δ = [δt; δθ]`. Each factor returns its
/// residual already *whitened* (divided by its standard deviation), so the
/// solver minimises `½ Σ ρ(|r|²)` with unit noise, and the Jacobian of that
/// whitened residual with respect to each δ (row-major, `dim × 6`).
///
/// The Jacobians are derived by first-order expansion; each is checked
/// against central differences in `test/factors_test.dart`.

/// A variable of the graph: keyframe pose `X_k = wTc_k` or marker pose
/// `L_i = wTm_i`.
class VarKey {
  const VarKey.pose(this.index) : isMarker = false;
  const VarKey.marker(this.index) : isMarker = true;

  final bool isMarker;

  /// Keyframe index or marker ID.
  final int index;

  @override
  bool operator ==(Object other) => other is VarKey && other.isMarker == isMarker && other.index == index;

  @override
  int get hashCode => Object.hash(isMarker, index);

  @override
  String toString() => isMarker ? 'L$index' : 'X$index';
}

/// Current estimate of every variable.
class GraphValues {
  GraphValues(this.poses, this.markers);

  final List<Pose3> poses;
  final Map<int, Pose3> markers;

  Pose3 operator [](VarKey k) => k.isMarker ? markers[k.index]! : poses[k.index];

  void operator []=(VarKey k, Pose3 p) {
    if (k.isMarker) {
      markers[k.index] = p;
    } else {
      poses[k.index] = p;
    }
  }

  GraphValues clone() => GraphValues([for (final p in poses) p.clone()], {for (final e in markers.entries) e.key: e.value.clone()});
}

/// Whitened residual and the Jacobian block of each variable.
class Linearization {
  Linearization(this.residual, this.jacobians);

  final Float64List residual;
  final Map<VarKey, Float64List> jacobians;
}

abstract class Factor {
  /// Residual length.
  int get dim;

  List<VarKey> get keys;

  /// Huber-weighted (marker observations) or plain least squares.
  bool get robust => false;

  /// Whitened residual only. Null when the factor cannot be evaluated at
  /// [v] (a marker corner behind the camera); the factor is then left out.
  Float64List? residual(GraphValues v);

  /// Whitened residual and Jacobians, or null as for [residual].
  Linearization? linearize(GraphValues v);
}

// ---- Small 3 × 3 helpers ------------------------------------------------

/// `[w]×`, the cross-product matrix: `[w]× v = w × v`.
Matrix3 skew(Vector3 w) => Matrix3(0, w.z, -w.y, -w.z, 0, w.x, w.y, -w.x, 0); // column-major

/// Inverse of the right Jacobian of SO(3):
/// `Log(Exp(φ)·Exp(δ)) ≈ φ + Jr⁻¹(φ)·δ`.
///
///     Jr⁻¹(φ) = I + ½[φ]× + (1/θ² − (1 + cos θ)/(2θ sin θ))·[φ]×²,  θ = |φ|
Matrix3 rightJacobianInverse(Vector3 phi) {
  final theta = phi.length;
  final k = skew(phi);
  final k2 = k.multiplied(k);
  final c = theta < 1e-5 ? 1 / 12 + theta * theta / 720 : 1 / (theta * theta) - (1 + math.cos(theta)) / (2 * theta * math.sin(theta));
  return Matrix3.identity()
    ..add(k.scaled(0.5))
    ..add(k2.scaled(c));
}

/// Writes 3 × 3 [m] scaled by [s] into the row-major `rows × 6` block [j]
/// at ([r0], [c0]).
void _put(Float64List j, int r0, int c0, Matrix3 m, [double s = 1]) {
  for (var r = 0; r < 3; r++) {
    for (var c = 0; c < 3; c++) {
      j[(r0 + r) * 6 + c0 + c] = m.entry(r, c) * s;
    }
  }
}

/// Scales row r of the `rows × 6` block [j] by [w]`[r]`.
void _scaleRows(Float64List j, List<double> w) {
  for (var r = 0; r < w.length; r++) {
    for (var c = 0; c < 6; c++) {
      j[r * 6 + c] *= w[r];
    }
  }
}

// ---- Odometry -----------------------------------------------------------

/// Relative motion between keyframes [from] and [to] measured by ARKit,
/// `Z = vTc_k⁻¹ · vTc_k+1`:
///
///     r = poseError(Z⁻¹ · X_k⁻¹ · X_k+1) / σ        (6 numbers: [t; Log R])
///
/// With `E = Z⁻¹ X_k⁻¹ X_k+1`, `φ = Log R_E`, `B = X_k⁻¹ X_k+1`:
///
///     ∂r/∂δ_k+1 = [ R_E   0        ]     ∂r/∂δ_k = [ −R_Zᵀ   R_Zᵀ [t_B]×    ]
///                 [ 0     Jr⁻¹(φ)  ]                [ 0       −Jr⁻¹(φ) R_Bᵀ ]
class OdometryFactor extends Factor {
  OdometryFactor({required this.from, required this.to, required this.z, required this.sigmaT, required this.sigmaR})
      : _zInv = z.inverse();

  final int from;
  final int to;
  final Pose3 z;
  final Pose3 _zInv;

  /// Standard deviations: translation (m) and rotation (rad), per axis.
  final double sigmaT;
  final double sigmaR;

  @override
  int get dim => 6;

  @override
  List<VarKey> get keys => [VarKey.pose(from), VarKey.pose(to)];

  List<double> get _w => [1 / sigmaT, 1 / sigmaT, 1 / sigmaT, 1 / sigmaR, 1 / sigmaR, 1 / sigmaR];

  @override
  Float64List residual(GraphValues v) {
    final e = _zInv * v.poses[from].inverse() * v.poses[to];
    final r = poseError(e);
    final w = _w;
    return Float64List.fromList([for (var i = 0; i < 6; i++) r[i] * w[i]]);
  }

  @override
  Linearization linearize(GraphValues v) {
    final b = v.poses[from].inverse() * v.poses[to];
    final e = _zInv * b;
    final phi = so3Log(e.rotation);
    final jrInv = rightJacobianInverse(phi);
    final rzT = _zInv.rotation; // R_Z⁻¹ = R_Zᵀ
    final jTo = Float64List(36);
    _put(jTo, 0, 0, e.rotation);
    _put(jTo, 3, 3, jrInv);
    final jFrom = Float64List(36);
    _put(jFrom, 0, 0, rzT, -1);
    _put(jFrom, 0, 3, rzT.multiplied(skew(b.translation)));
    _put(jFrom, 3, 3, jrInv.multiplied(b.rotation.transposed()), -1);
    final w = _w;
    _scaleRows(jTo, w);
    _scaleRows(jFrom, w);
    final r = poseError(e);
    return Linearization(
      Float64List.fromList([for (var i = 0; i < 6; i++) r[i] * w[i]]),
      {VarKey.pose(from): jFrom, VarKey.pose(to): jTo},
    );
  }
}

// ---- Prior ----------------------------------------------------------------

/// A prior on one variable (anchoring mode: a surveyed marker pose):
///
///     r = poseError(P⁻¹ · L) / σ,   ∂r/∂δ = [ R_E  0 ; 0  Jr⁻¹(φ) ] / σ
class PriorFactor extends Factor {
  PriorFactor({required this.key, required this.prior, required this.sigmaT, required this.sigmaR}) : _pInv = prior.inverse();

  final VarKey key;
  final Pose3 prior;
  final Pose3 _pInv;
  final double sigmaT;
  final double sigmaR;

  @override
  int get dim => 6;

  @override
  List<VarKey> get keys => [key];

  List<double> get _w => [1 / sigmaT, 1 / sigmaT, 1 / sigmaT, 1 / sigmaR, 1 / sigmaR, 1 / sigmaR];

  @override
  Float64List residual(GraphValues v) {
    final r = poseError(_pInv * v[key]);
    final w = _w;
    return Float64List.fromList([for (var i = 0; i < 6; i++) r[i] * w[i]]);
  }

  @override
  Linearization linearize(GraphValues v) {
    final e = _pInv * v[key];
    final phi = so3Log(e.rotation);
    final j = Float64List(36);
    _put(j, 0, 0, e.rotation);
    _put(j, 3, 3, rightJacobianInverse(phi));
    final w = _w;
    _scaleRows(j, w);
    final r = poseError(e);
    return Linearization(Float64List.fromList([for (var i = 0; i < 6; i++) r[i] * w[i]]), {key: j});
  }
}

// ---- Marker corners --------------------------------------------------------

/// The four detected corners `u_kij` of marker [markerId] in keyframe
/// [keyframe] (spec 4.4):
///
///     r_j = (project(X_k⁻¹ · L_i · p_j) − u_kij) / σ_px,   j = 0..3   (8 numbers)
///
/// With `c = R_kᵀ (R_i p + t_i − t_k)` the corner in the camera:
///
///     ∂c/∂δ_k = [ −I   [c]× ]          ∂c/∂δ_i = [ R_kᵀ R_i   −R_kᵀ R_i [p]× ]
///
/// and `∂u/∂c` of the pinhole + k1, k2 model ([projectionJacobian]). When
/// [markerFixed] is set (relocalization), L_i is a constant and only the
/// pose Jacobian is returned.
class MarkerFactor extends Factor {
  MarkerFactor({
    required this.keyframe,
    required this.markerId,
    required this.corners,
    required this.sideM,
    required this.intrinsics,
    required this.sigmaPx,
    this.markerFixed = false,
    this.fixedPose,
  }) : objectPoints = markerObjectPoints(sideM);

  final int keyframe;
  final int markerId;
  final List<Vector2> corners;
  final double sideM;
  final List<Vector3> objectPoints;
  final CameraIntrinsics intrinsics;
  final double sigmaPx;

  /// Relocalization: the marker pose is [fixedPose], not a variable.
  final bool markerFixed;
  final Pose3? fixedPose;

  /// Set false by the gating pass to drop this observation.
  bool active = true;

  @override
  int get dim => 8;

  @override
  bool get robust => true;

  @override
  List<VarKey> get keys => [VarKey.pose(keyframe), if (!markerFixed) VarKey.marker(markerId)];

  Pose3 _marker(GraphValues v) => markerFixed ? fixedPose! : v.markers[markerId]!;

  @override
  Float64List? residual(GraphValues v) {
    final cTm = v.poses[keyframe].inverse() * _marker(v);
    final r = Float64List(8);
    for (var j = 0; j < 4; j++) {
      final c = cTm.transform(objectPoints[j]);
      if (c.z < 1e-3) return null;
      final u = intrinsics.project(c)!;
      r[2 * j] = (u.x - corners[j].x) / sigmaPx;
      r[2 * j + 1] = (u.y - corners[j].y) / sigmaPx;
    }
    return r;
  }

  @override
  Linearization? linearize(GraphValues v) {
    final x = v.poses[keyframe];
    final l = _marker(v);
    final rkT = x.rotation.transposed();
    final rkTri = rkT.multiplied(l.rotation);
    final cTm = x.inverse() * l;
    final r = Float64List(8);
    final jPose = Float64List(48);
    final jMarker = Float64List(48);
    for (var j = 0; j < 4; j++) {
      final p = objectPoints[j];
      final c = cTm.transform(p);
      if (c.z < 1e-3) return null;
      final u = intrinsics.project(c)!;
      r[2 * j] = (u.x - corners[j].x) / sigmaPx;
      r[2 * j + 1] = (u.y - corners[j].y) / sigmaPx;
      final duc = projectionJacobian(intrinsics, c); // 2 × 3, row-major
      // dc/dδ_k = [−I, [c]×];  dc/dδ_i = [R_kᵀR_i, −R_kᵀR_i[p]×].
      final dcPose = [Matrix3.identity()..scale(-1.0), skew(c)];
      final dcMarker = [rkTri, rkTri.multiplied(skew(p))..scale(-1.0)];
      for (var row = 0; row < 2; row++) {
        for (var blk = 0; blk < 2; blk++) {
          for (var col = 0; col < 3; col++) {
            var sp = 0.0;
            var sm = 0.0;
            for (var m = 0; m < 3; m++) {
              sp += duc[row * 3 + m] * dcPose[blk].entry(m, col);
              sm += duc[row * 3 + m] * dcMarker[blk].entry(m, col);
            }
            jPose[(2 * j + row) * 6 + blk * 3 + col] = sp / sigmaPx;
            jMarker[(2 * j + row) * 6 + blk * 3 + col] = sm / sigmaPx;
          }
        }
      }
    }
    return Linearization(r, {
      VarKey.pose(keyframe): jPose,
      if (!markerFixed) VarKey.marker(markerId): jMarker,
    });
  }
}

/// `∂(u, v)/∂(x, y, z)` of [CameraIntrinsics.project] at camera point [c],
/// as a row-major 2 × 3 list.
///
///     x' = x/z, y' = y/z, r² = x'² + y'², d = 1 + k1 r² + k2 r⁴, d' = k1 + 2 k2 r²
///     ∂u/∂x' = fx (d + 2 x'² d'),  ∂u/∂y' = 2 fx x' y' d'
///     ∂v/∂x' = 2 fy x' y' d',      ∂v/∂y' = fy (d + 2 y'² d')
///     ∂x'/∂c = (1/z, 0, −x'/z),    ∂y'/∂c = (0, 1/z, −y'/z)
List<double> projectionJacobian(CameraIntrinsics k, Vector3 c) {
  final iz = 1 / c.z;
  final x = c.x * iz;
  final y = c.y * iz;
  final r2 = x * x + y * y;
  final d = 1 + k.k1 * r2 + k.k2 * r2 * r2;
  final dd = k.k1 + 2 * k.k2 * r2;
  final uX = k.fx * (d + 2 * x * x * dd);
  final uY = 2 * k.fx * x * y * dd;
  final vX = 2 * k.fy * x * y * dd;
  final vY = k.fy * (d + 2 * y * y * dd);
  return [
    uX * iz, uY * iz, -(uX * x + uY * y) * iz, //
    vX * iz, vY * iz, -(vX * x + vY * y) * iz,
  ];
}
