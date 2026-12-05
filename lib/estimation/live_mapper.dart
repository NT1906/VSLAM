import '../calibration/camera_calibration.dart';
import '../core/se3.dart';
import '../vision/camera_model.dart';
import '../vision/marker_observation.dart';
import '../vision/session_detection.dart';
import 'baselines.dart';
import 'config.dart';
import 'keyframe_selector.dart';
import 'pose_graph.dart';

/// Incremental mode of the pose graph during a live recording (spec WP5,
/// shown in WP7): frames go through the same [KeyframeSelector] as Build
/// map; each keyframe goes to an [IncrementalMapper], which re-optimizes
/// when a marker is seen again after a gap and otherwise propagates the
/// latest optimized keyframe with ARKit odometry. The current camera pose
/// between keyframes is the last keyframe's estimate moved by ARKit's
/// relative motion since.
///
/// W is the mapping frame of the first keyframe ([worldFromVio]), as in
/// batch mapping mode. The gyroscope check runs only in batch (it needs the
/// IMU samples between keyframes, which the live path does not keep).
class LiveMapper {
  LiveMapper({required this.markerSideM, this.calibration, this.config = const SlamConfig()});

  final double markerSideM;
  final CalibrationResult? calibration;
  final SlamConfig config;

  late final KeyframeSelector _selector = KeyframeSelector(config);
  IncrementalMapper? _mapper;
  Pose3? _wTv;
  final List<Pose3> _arkit = [];
  Pose3? _current;
  int _frames = 0;

  List<Keyframe> get keyframes => _selector.keyframes;
  IncrementalMapper? get mapper => _mapper;

  /// ARKit-only keyframe poses in W (baseline 1, live).
  List<Pose3> get arkit => List.unmodifiable(_arkit);

  /// Latest camera pose in W; null before the first keyframe or while ARKit
  /// is not tracking.
  Pose3? get current => _current;

  /// Frames offered so far.
  int get frames => _frames;

  /// One frame: time, ARKit pose `vTc` (null when not tracking), ARKit's
  /// intrinsics of the frame and its marker detections. Returns true when
  /// the frame became a keyframe.
  bool update(int tUs, Pose3? vTc, CameraIntrinsics arkitIntrinsics, List<MarkerObservation> detections) {
    final index = _frames++;
    final usable = [for (final m in detections) if (config.keyframeMarkerStatuses.contains(m.statusCode)) m];
    final ids = {for (final m in usable) m.id}.toList()..sort();
    final kf = _selector.offer(frameIndex: index, tUs: tUs, vTc: vTc, markerIds: ids);
    if (vTc == null) {
      _current = null;
      return false;
    }
    if (kf != null) {
      final intrinsics = chooseIntrinsics(arkitIntrinsics, calibration).$1;
      if (_mapper == null) {
        _wTv = worldFromVio(kf.vTc);
        _mapper = IncrementalMapper(x0: _wTv! * kf.vTc, markerSideM: markerSideM, config: config);
        _mapper!.add(kf, detections: usable, intrinsics: intrinsics);
      } else {
        final prev = keyframes[kf.index - 1];
        _mapper!.add(kf, edge: OdometryEdge(prev, kf), detections: usable, intrinsics: intrinsics);
      }
      _arkit.add(_wTv! * kf.vTc);
    }
    final m = _mapper;
    if (m == null) return false;
    final last = keyframes.last;
    _current = m.poses.last * (last.vTc.inverse() * vTc);
    return kf != null;
  }
}
