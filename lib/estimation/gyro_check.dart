import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

import '../core/se3.dart';
import 'config.dart';
import 'imu_propagator.dart';
import 'keyframe_selector.dart';

/// Outcome of the gyroscope check on one odometry edge (spec 4.4).
class GyroCheck {
  const GyroCheck({
    required this.edge,
    required this.dtS,
    required this.gyroDeg,
    required this.arkitDeg,
    required this.differenceDeg,
    required this.thresholdDeg,
  });

  /// Index of the edge (keyframe `edge` → `edge + 1`).
  final int edge;
  final double dtS;

  /// Rotation angle between the two keyframes from the gyroscope and from
  /// ARKit, degrees.
  final double gyroDeg;
  final double arkitDeg;

  /// Angle of `R_gyro⁻¹ · R_arkit`, degrees: how far the two disagree.
  final double differenceDeg;
  final double thresholdDeg;

  bool get flagged => differenceDeg > thresholdDeg;

  Map<String, dynamic> toJson() => {
        'edge': edge,
        'dt_s': dtS,
        'gyro_deg': gyroDeg,
        'arkit_deg': arkitDeg,
        'difference_deg': differenceDeg,
        'threshold_deg': thresholdDeg,
        'flagged': flagged,
      };
}

/// Device rotation from [t0Us] to [t1Us] by integrating the gyroscope
/// (sample-and-hold, each sample's rate held until the next sample):
/// `R = Π Exp((ω_i − b_g)·Δt_i)`, in device axes.
Matrix3 integrateGyro(ImuSeries gyro, int t0Us, int t1Us, Vector3 bias) {
  var r = Matrix3.identity();
  if (gyro.isEmpty || t1Us <= t0Us) return r;
  var i = math.max(0, gyro.indexAtOrBefore(t0Us));
  while (i < gyro.length && gyro.tUs[i] < t1Us) {
    final start = math.max(gyro.tUs[i], t0Us);
    final end = i + 1 < gyro.length ? math.min(gyro.tUs[i + 1], t1Us) : t1Us;
    if (end > start) {
      r = r.multiplied(so3Exp((gyro.values[i] - bias) * ((end - start) / 1e6)));
    }
    i++;
  }
  return r;
}

/// The gyroscope consistency check of spec 4.4, one result per edge.
///
/// ARKit fuses this same gyroscope, so between keyframes the two rotations
/// agree to a fraction of a degree, except when ARKit corrects itself
/// internally (relocalizes): the pose then jumps while the gyroscope
/// records no such rotation. The gyroscope rotation is brought into camera
/// axes with the camera–IMU rotation `R_ci` (WP2), time offset 0:
///
///     R_gyro,cam = R_ci · R_gyro,dev · R_ciᵀ
///
/// and compared with the rotation of the odometry measurement `Z_k`. An
/// edge is flagged when the difference exceeds
/// `gyroCheckMinDeg + gyroCheckDegPerS · Δt` (the second term allows for an
/// uncorrected gyro bias over long gaps).
List<GyroCheck> runGyroCheck({
  required List<Keyframe> keyframes,
  required List<OdometryEdge> edges,
  required ImuSeries gyro,
  required Matrix3 rCI,
  Vector3? gyroBias,
  SlamConfig config = const SlamConfig(),
}) {
  final bias = gyroBias ?? Vector3.zero();
  final out = <GyroCheck>[];
  for (final (i, e) in edges.indexed) {
    final t0 = keyframes[e.from].tUs;
    final t1 = keyframes[e.to].tUs;
    final dev = integrateGyro(gyro, t0, t1, bias);
    final cam = rCI.multiplied(dev).multiplied(rCI.transposed());
    final diff = rotationAngle(cam.transposed().multiplied(e.z.rotation));
    final dt = (t1 - t0) / 1e6;
    out.add(GyroCheck(
      edge: i,
      dtS: dt,
      gyroDeg: rotationAngle(cam) * 180 / math.pi,
      arkitDeg: e.rotationDeg,
      differenceDeg: diff * 180 / math.pi,
      thresholdDeg: config.gyroCheckMinDeg + config.gyroCheckDegPerS * dt,
    ));
  }
  return out;
}
