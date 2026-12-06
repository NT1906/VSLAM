import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

import '../core/se3.dart';
import '../estimation/config.dart';
import 'marker_observation.dart';

/// Resolves the planar-square pose ambiguity (spec 4.4) with information a
/// single image does not have: gravity and other views of the same marker.
///
/// A marker seen nearly head-on, or small in the image, has two IPPE poses
/// that fit its corners about equally well: the true one and one "flipped"
/// about the line of sight. [MarkerObservation.evaluate] marks it
/// `ambiguous`. In the device recording loop3 (2026-12-06) marker 4 was
/// ambiguous in all 87 views (median 8° off its normal) and so was never
/// placed in the map. Two facts settle most such views:
///
/// 1. **Gravity.** The markers hang upright on vertical walls (EXPERIMENTS,
///    "upright as printed"), so the true pose has the marker's +y axis
///    pointing up. When one pose is upright (within
///    [SlamConfig.ambiguityUprightDeg]) and the other is tilted by more
///    than [SlamConfig.ambiguityTiltedDeg], the upright one is taken. A
///    marker mounted any other way never satisfies the first test, so the
///    rule then does nothing.
/// 2. **Other views.** The marker does not move, so its true orientation in
///    the ARKit world is the same from every viewpoint, while the flipped
///    pose mirrors the normal about the line of sight and so turns with the
///    viewpoint. A pose is supported by an earlier view from a direction at
///    least [SlamConfig.ambiguityMinViewChangeDeg] different when one of
///    that view's poses is within [SlamConfig.ambiguityMatchDeg]. The pose
///    with at least [SlamConfig.ambiguityMinSupport] supporting views, while
///    the other has none, is taken. Earlier views that were accepted or
///    already resolved count with their one pose; once there are enough of
///    those, unresolved views (both poses) are no longer used as evidence.
///
/// Two poses closer than [SlamConfig.ambiguityMatchDeg] differ by less than
/// the corner noise allows to tell apart; the best one is kept.
///
/// On loop3, every marker that also had unambiguous views got the same
/// normal direction from the resolved views (within about 1°), and marker
/// 4's resolved normal points the same way as marker 3's on that wall.
///
/// The world is ARKit's, so the history is cleared whenever a frame has no
/// tracked pose: tracking may restart with a new origin.
class AmbiguityResolver {
  AmbiguityResolver({this.config = const SlamConfig()});

  final SlamConfig config;
  final Map<int, List<_View>> _views = {};

  /// Views resolved by gravity and by other views so far.
  int resolvedByGravity = 0;
  int resolvedByViews = 0;

  void clear() => _views.clear();

  /// The detections of one frame with every ambiguous one that can be
  /// resolved turned into an accepted detection whose first solution is
  /// the chosen pose. [vTc] is the frame's camera pose in the z-up ARKit
  /// world (null when ARKit was not tracking).
  List<MarkerObservation> resolve(Pose3? vTc, List<MarkerObservation> detections) {
    if (vTc == null) {
      clear();
      return detections;
    }
    final out = <MarkerObservation>[];
    for (final m in detections) {
      final status = m.statusCode;
      if (m.accepted) {
        _record(m.id, vTc, m, [vTc.rotation.multiplied(m.cTm!.rotation)]);
        out.add(m);
      } else if (status == MarkerRejection.ambiguous.code && m.solutions.length > 1) {
        final r = _resolve(m, vTc);
        out.add(r ?? m);
      } else {
        out.add(m);
      }
    }
    return out;
  }

  MarkerObservation? _resolve(MarkerObservation m, Pose3 vTc) {
    final rots = [for (final s in m.solutions.take(2)) vTc.rotation.multiplied(s.cTm.rotation)];
    final sep = _angleDeg(rots[0], rots[1]);
    int? pick;
    var byGravity = false;
    final tilt = [for (final r in rots) _tiltDeg(r)];
    if (tilt[0] <= config.ambiguityUprightDeg && tilt[1] >= config.ambiguityTiltedDeg) {
      pick = 0;
      byGravity = true;
    } else if (tilt[1] <= config.ambiguityUprightDeg && tilt[0] >= config.ambiguityTiltedDeg) {
      pick = 1;
      byGravity = true;
    } else if (sep < config.ambiguityMatchDeg) {
      pick = 0;
    } else {
      final dir = _viewDir(vTc, m);
      final eligible = [
        for (final v in _views[m.id] ?? const <_View>[])
          if (_angleBetween(v.direction, dir) >= config.ambiguityMinViewChangeDeg) v,
      ];
      final settled = [for (final v in eligible) if (v.rotations.length == 1) v];
      final pool = settled.length >= config.ambiguityMinSupport ? settled : eligible;
      int support(Matrix3 r) =>
          pool.where((v) => v.rotations.any((q) => _angleDeg(r, q) < config.ambiguityMatchDeg)).length;
      final s0 = support(rots[0]);
      final s1 = support(rots[1]);
      if (s0 >= config.ambiguityMinSupport && s1 == 0) pick = 0;
      if (s1 >= config.ambiguityMinSupport && s0 == 0) pick = 1;
    }
    if (pick == null) {
      _record(m.id, vTc, m, rots);
      return null;
    }
    if (byGravity) {
      resolvedByGravity++;
    } else {
      resolvedByViews++;
    }
    _record(m.id, vTc, m, <Matrix3>[rots[pick]]);
    final sols = pick == 0 ? m.solutions : [m.solutions[1], m.solutions[0], ...m.solutions.skip(2)];
    return MarkerObservation(
      id: m.id,
      corners: m.corners,
      solutions: sols,
      sidePx: m.sidePx,
      viewAngleDeg: MarkerObservation.viewAngleOf(sols.first.cTm),
      rejection: null,
    );
  }

  void _record(int id, Pose3 vTc, MarkerObservation m, List<Matrix3> rotations) {
    (_views[id] ??= []).add(_View(_viewDir(vTc, m), rotations));
  }

  static Vector3 _viewDir(Pose3 vTc, MarkerObservation m) =>
      vTc.rotation.transformed(m.solutions.first.cTm.translation).normalized();

  /// Angle between the marker's +y axis in the world and world up (+z).
  static double _tiltDeg(Matrix3 wRm) => math.acos(wRm.getColumn(1).z.clamp(-1.0, 1.0)) * 180 / math.pi;

  static double _angleDeg(Matrix3 a, Matrix3 b) => rotationAngle(a.transposed().multiplied(b)) * 180 / math.pi;

  static double _angleBetween(Vector3 a, Vector3 b) => math.acos(a.dot(b).clamp(-1.0, 1.0)) * 180 / math.pi;
}

class _View {
  _View(this.direction, this.rotations);

  /// Unit direction from the camera to the marker in the world.
  final Vector3 direction;

  /// The marker's orientation in the world: one when accepted or resolved,
  /// both IPPE poses when still ambiguous.
  final List<Matrix3> rotations;
}
