import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

import '../core/rotation.dart';
import '../core/se3.dart';

/// Mean, RMS, median and maximum of some non-negative errors.
class ErrorStats {
  const ErrorStats({required this.n, required this.mean, required this.rms, required this.median, required this.max});

  /// Stats of [values]; null when empty.
  static ErrorStats? of(Iterable<double> values) {
    final v = values.toList()..sort();
    if (v.isEmpty) return null;
    final mean = v.reduce((a, b) => a + b) / v.length;
    final rms = math.sqrt(v.fold(0.0, (s, x) => s + x * x) / v.length);
    final median = v.length.isOdd ? v[v.length ~/ 2] : (v[v.length ~/ 2 - 1] + v[v.length ~/ 2]) / 2;
    return ErrorStats(n: v.length, mean: mean, rms: rms, median: median, max: v.last);
  }

  final int n;
  final double mean;
  final double rms;
  final double median;
  final double max;

  Map<String, dynamic> toJson() => {'n': n, 'mean': mean, 'rms': rms, 'median': median, 'max': max};
}

/// A trajectory known at keyframes, with ARKit's per-frame poses to fill
/// in between: the pose at time t is the latest keyframe at or before t
/// (the first one before it) moved by ARKit's relative motion from that
/// keyframe to the frame nearest t:
///
///     wTc(t) = X_k · (vTc_k)⁻¹ · vTc(t)
///
/// [keyframeTimes] and [poses] are parallel (time order); [keyframeVTc] the
/// keyframes' ARKit poses; [frames] (time, vTc) of every tracked frame in
/// time order.
Pose3? poseAt(
  int tUs, {
  required List<int> keyframeTimes,
  required List<Pose3?> poses,
  required List<Pose3> keyframeVTc,
  required List<(int, Pose3)> frames,
}) {
  if (keyframeTimes.isEmpty || frames.isEmpty) return null;
  var k = 0;
  for (var i = 0; i < keyframeTimes.length; i++) {
    if (keyframeTimes[i] <= tUs && poses[i] != null) k = i;
  }
  final x = poses[k];
  if (x == null) return null;
  var best = frames.first;
  for (final f in frames) {
    if ((f.$1 - tUs).abs() < (best.$1 - tUs).abs()) best = f;
  }
  return x * (keyframeVTc[k].inverse() * best.$2);
}

/// The yaw-and-translation transform `T` (W_est → W_truth) that best maps
/// [estimated] points onto [truth] points in the least-squares sense, with
/// z handled as translation only (both frames are gravity aligned):
///
///     yaw = atan2(Σ (e'ₓ t'ᵧ − e'ᵧ t'ₓ), Σ (e'ₓ t'ₓ + e'ᵧ t'ᵧ)),
///     t   = c_t − R(yaw) · c_e
///
/// with e', t' the points minus their centroids c_e, c_t. Needs at least
/// two points; null otherwise.
Pose3? alignYawTranslation(List<Vector3> estimated, List<Vector3> truth) {
  if (estimated.length != truth.length) throw ArgumentError('point lists differ in length');
  if (estimated.length < 2) return null;
  final ce = estimated.fold(Vector3.zero(), (s, p) => s + p) / estimated.length.toDouble();
  final ct = truth.fold(Vector3.zero(), (s, p) => s + p) / truth.length.toDouble();
  var sin = 0.0, cos = 0.0;
  for (var i = 0; i < estimated.length; i++) {
    final e = estimated[i] - ce;
    final t = truth[i] - ct;
    sin += e.x * t.y - e.y * t.x;
    cos += e.x * t.x + e.y * t.y;
  }
  final yaw = math.atan2(sin, cos);
  final r = rotZ(yaw);
  return Pose3(r, ct - r.transformed(ce));
}

/// Horizontal (x, y) distance; checkpoints are floor points and the camera
/// is held above them.
double horizontalDistance(Vector3 a, Vector3 b) => math.sqrt(math.pow(a.x - b.x, 2) + math.pow(a.y - b.y, 2));

/// Path length through [points], metres.
double pathLengthOf(List<Vector3> points) {
  var d = 0.0;
  for (var i = 1; i < points.length; i++) {
    d += (points[i] - points[i - 1]).length;
  }
  return d;
}

/// Start-to-end gap of a trajectory: for a walk that returns to where it
/// started (closed loop), the drift accumulated over the walk.
class EndpointDrift {
  const EndpointDrift({required this.gapM, required this.horizontalGapM, required this.distanceM});

  /// From the first to the last position; [distanceM] is the distance
  /// travelled it is divided by.
  static EndpointDrift? of(List<Vector3> points, {double? distanceM}) {
    if (points.length < 2) return null;
    return EndpointDrift(
      gapM: (points.last - points.first).length,
      horizontalGapM: horizontalDistance(points.last, points.first),
      distanceM: distanceM ?? pathLengthOf(points),
    );
  }

  final double gapM;
  final double horizontalGapM;
  final double distanceM;

  /// Drift per metre travelled, as a fraction (0.01 = 1 %).
  double get perMetre => distanceM <= 0 ? double.nan : gapM / distanceM;

  Map<String, dynamic> toJson() =>
      {'gap_m': gapM, 'horizontal_gap_m': horizontalGapM, 'distance_m': distanceM, 'per_metre': perMetre};
}

/// Heading of the camera's optical axis (z) in W, radians; null when it
/// points nearly straight up or down.
double? cameraHeading(Pose3 wTc) => headingOfAxis(wTc.rotation, Vector3(0, 0, 1));

/// Signed difference of two headings, wrapped to (−π, π].
double headingDifference(double a, double b) => wrapAngle(a - b);

/// Angle between two rotations, degrees.
double rotationErrorDeg(Matrix3 a, Matrix3 b) => rotationAngle(a.transposed() * b) * 180 / math.pi;

/// A stretch of a recording with no accepted marker in view (the handout's
/// marker-loss path): from the last frame with a marker to the next one (or
/// the start / end of the recording).
class MarkerGap {
  const MarkerGap({required this.startUs, required this.endUs, required this.distanceM});

  final int startUs;
  final int endUs;

  /// Distance walked meanwhile (ARKit positions), metres.
  final double distanceM;

  double get durationS => (endUs - startUs) / 1e6;

  Map<String, dynamic> toJson() => {'start_us': startUs, 'end_us': endUs, 'duration_s': durationS, 'distance_m': distanceM};
}

/// The stretches without an accepted marker, at least [minS] seconds long,
/// longest first. [frames] are (time, position) of every tracked frame in
/// time order; [markerTimes] the frame times with an accepted marker.
List<MarkerGap> markerGaps(List<(int, Vector3)> frames, Set<int> markerTimes, {double minS = 1.0}) {
  final gaps = <MarkerGap>[];
  if (frames.isEmpty) return gaps;
  var start = 0;
  for (var i = 0; i <= frames.length; i++) {
    final end = i == frames.length;
    if (!end && !markerTimes.contains(frames[i].$1)) continue;
    // Frames start..i are a stretch bounded by marker frames (or the ends).
    final last = end ? frames.length - 1 : i;
    if (last > start) {
      var d = 0.0;
      for (var j = start + 1; j <= last; j++) {
        d += (frames[j].$2 - frames[j - 1].$2).length;
      }
      final g = MarkerGap(startUs: frames[start].$1, endUs: frames[last].$1, distanceM: d);
      if (g.durationS >= minS) gaps.add(g);
    }
    start = i;
  }
  gaps.sort((a, b) => b.durationS.compareTo(a.durationS));
  return gaps;
}
