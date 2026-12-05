import '../core/se3.dart';
import '../vision/marker_observation.dart';

/// A fix of the ARKit frame V in a known map frame W from one marker
/// detection (spec WP6):
///
///     wTc = wTm · (cTm)⁻¹,   R_wv = yaw part of R_wc · R_vcᵀ,
///     t_wv = t_wc − R_wv · t_vc
///
/// W and V are both gravity aligned, so only the yaw of the rotation is
/// kept (a single PnP pose has a degree or two of tilt error; ARKit's
/// gravity is better). The translation is chosen so the camera stays where
/// the marker puts it: dropping the tilt rotates about the camera, not about
/// V's origin, which can be metres away (there the tilt error would move
/// the camera by centimetres).
class MarkerFix {
  const MarkerFix({required this.wTv, required this.markerId, required this.distanceM});

  final Pose3 wTv;
  final int markerId;

  /// Camera–marker distance of the detection used.
  final double distanceM;

  Map<String, dynamic> toJson() => {'marker_id': markerId, 'distance_m': distanceM, 'wTv': wTv.toJson()};
}

/// The fix from the detections of one frame taken at ARKit pose [vTc], or
/// null when none is an accepted detection of a marker in [known]. Of
/// several, the closest marker is used (its PnP pose is the most precise).
MarkerFix? fixFromDetections(Pose3 vTc, Iterable<MarkerObservation> detections, Map<int, Pose3> known) {
  MarkerObservation? best;
  for (final m in detections) {
    if (!m.accepted || !known.containsKey(m.id)) continue;
    if (best == null || m.distanceM! < best.distanceM!) best = m;
  }
  if (best == null) return null;
  final wTc = known[best.id]! * best.cTm!.inverse();
  final r = projectToYaw(wTc * vTc.inverse()).rotation;
  final wTv = Pose3(r, wTc.translation - r.transformed(vTc.translation));
  return MarkerFix(wTv: wTv, markerId: best.id, distanceM: best.distanceM!);
}

/// Live relocalization against a saved map: waits for the first accepted
/// detection of a mapped marker, fixes V in W from it, then keeps tracking
/// with ARKit (`wTc = wTv · vTc`).
///
/// Every later accepted detection of a mapped marker is compared with the
/// tracked pose ([lastCheckM]), which shows how well the fix holds; it does
/// not move the fix (the pose graph does that afterwards, in batch).
class Relocalizer {
  Relocalizer(this.map);

  /// Marker poses `wTm` of the saved map.
  final Map<int, Pose3> map;

  int? _startUs;
  int? _fixUs;
  MarkerFix? _fix;
  Pose3? _wTc;
  double? _lastCheckM;
  int? _lastCheckId;

  /// Time of the first frame seen; time to first fix counts from here.
  int? get startUs => _startUs;

  MarkerFix? get fix => _fix;
  int? get fixUs => _fixUs;

  /// Seconds from the first frame to the fix; null before the fix.
  double? get timeToFixS => _fixUs == null ? null : (_fixUs! - _startUs!) / 1e6;

  /// Latest camera pose in W; null before the fix or while ARKit is not
  /// tracking.
  Pose3? get wTc => _wTc;

  /// Position difference between the tracked pose and the pose from the
  /// latest accepted detection of a mapped marker, after the fix.
  double? get lastCheckM => _lastCheckM;
  int? get lastCheckId => _lastCheckId;

  /// One frame at time [tUs]: ARKit's pose [vTc] (null when not tracking)
  /// and the markers detected in it. Returns the camera pose in W, or null.
  Pose3? update(int tUs, Pose3? vTc, Iterable<MarkerObservation> detections) {
    _startUs ??= tUs;
    if (vTc == null) return _wTc = null;
    final f = fixFromDetections(vTc, detections, map);
    if (_fix == null) {
      if (f == null) return null;
      _fix = f;
      _fixUs = tUs;
    } else if (f != null) {
      final fromMarker = f.wTv * vTc;
      _lastCheckM = (fromMarker.translation - (_fix!.wTv * vTc).translation).length;
      _lastCheckId = f.markerId;
    }
    return _wTc = _fix!.wTv * vTc;
  }
}
