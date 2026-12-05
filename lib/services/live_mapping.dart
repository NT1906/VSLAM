import 'package:flutter/foundation.dart';
import 'package:vector_math/vector_math_64.dart';

import '../calibration/camera_calibration.dart';
import '../core/se3.dart';
import '../dataset/session_store.dart';
import '../estimation/live_mapper.dart';
import '../mapping/map_view_data.dart';
import '../mapping/marker_map.dart';
import '../slam/ar_frame.dart';
import '../vision/aruco_detector.dart';
import '../vision/marker_observation.dart';
import 'live_relocalization.dart';
import 'session_controller.dart';

/// The live side of the camera screen: every frame the marker overlay
/// detected goes to live relocalization (when a map is chosen) and, while
/// recording, to the incremental pose graph ([LiveMapper]). Also keeps the
/// latest detection for the diagnostics (markers in view, detection time).
///
/// The live map shows the incremental estimate in the recording's own
/// mapping frame, or, when a map was chosen for relocalization, the
/// relocalized track in that map's frame. A recording's final result is
/// still the batch Optimize step.
class LiveMapping extends ChangeNotifier {
  LiveMapping({required this.session, required this.relocalization, this.store}) {
    session.addListener(_onSession);
    _loadCalibration();
  }

  final SessionController session;
  final LiveRelocalization relocalization;
  final SessionStore? store;

  CalibrationResult? _calibration;
  LiveMapper? _mapper;
  bool _wasRunning = false;
  final List<Vector3> _relocTrack = [];
  List<MarkerObservation> _lastMarkers = const [];
  double? _lastDetectMs;
  int _detectedFrames = 0;
  DateTime? _lastFrameAt;
  final List<DateTime> _recent = [];

  LiveMapper? get mapper => _mapper;

  /// Markers in the latest detected frame, and how long detection took.
  List<MarkerObservation> get lastMarkers => _lastMarkers;
  double? get lastDetectMs => _lastDetectMs;
  int get detectedFrames => _detectedFrames;
  DateTime? get lastFrameAt => _lastFrameAt;

  /// Frames detected per second over the last 3 s (the overlay skips frames
  /// while busy, so this is at most the camera rate).
  double get detectionHz {
    if (_recent.length < 2) return 0;
    final span = _recent.last.difference(_recent.first).inMicroseconds / 1e6;
    return span <= 0 ? 0 : (_recent.length - 1) / span;
  }

  Future<void> _loadCalibration() async {
    final s = store;
    if (s == null) return;
    try {
      _calibration = await CalibrationResult.load(s.root);
    } catch (_) {
      _calibration = null; // ARKit intrinsics, as the overlay does
    }
  }

  void _onSession() {
    final running = session.isRunning;
    if (running && !_wasRunning) {
      _mapper = LiveMapper(markerSideM: session.settings.markerSideM, calibration: _calibration);
      _relocTrack.clear();
      _loadCalibration();
      notifyListeners();
    }
    _wasRunning = running;
  }

  /// One frame with its live detections (from the marker overlay).
  void onDetections(ArFrame frame, FrameDetections found) {
    relocalization.onDetections(frame, found);
    _lastMarkers = found.markers;
    _lastDetectMs = found.detectMs;
    _lastFrameAt = frame.received;
    _detectedFrames++;
    _recent.add(frame.received);
    while (_recent.length > 2 && frame.received.difference(_recent.first) > const Duration(seconds: 3)) {
      _recent.removeAt(0);
    }
    if (session.isRunning) {
      _mapper?.update(frame.time.microsecondsSinceEpoch, frame.vioPose, frame.intrinsics, found.markers);
      final p = relocalization.relocalizer?.wTc;
      if (p != null) _relocTrack.add(p.translation);
    }
    notifyListeners();
  }

  /// What the live map draws.
  MapViewData get mapData {
    final map = relocalization.map;
    if (map != null) {
      return MapViewData(
        title: 'Live · map ${relocalization.room}',
        frame: map.frame,
        layers: [MapLayer(MapLayerKind.live, List.of(_relocTrack))],
        markers: [
          for (final m in map.markers)
            MapMarkerInfo(id: m.id, wTm: m.wTm, acceptedObservations: m.acceptedObservations, keyframeObservations: m.keyframeObservations),
        ],
        markerSideM: map.markerSideM,
        current: relocalization.relocalizer?.wTc,
        notes: [relocalization.status ?? ''],
      );
    }
    final m = _mapper;
    final inc = m?.mapper;
    final last = inc?.lastSolve;
    return MapViewData(
      title: 'Live',
      frame: mappingFrameDescription,
      layers: [
        MapLayer(MapLayerKind.live, [for (final p in inc?.poses ?? const <Pose3>[]) p.translation]),
        MapLayer(MapLayerKind.arkit, [for (final p in m?.arkit ?? const <Pose3>[]) p.translation]),
      ],
      markers: [for (final e in (inc?.markers ?? const <int, Pose3>{}).entries) MapMarkerInfo(id: e.key, wTm: e.value)],
      markerSideM: session.settings.markerSideM,
      current: m?.current,
      notes: [
        if (m == null) 'Press Start: the live map is built while recording.'
        else
          '${m.keyframes.length} keyframes · ${_n(inc?.markers.length ?? 0, 'marker')} · '
              '${_n(inc?.loopClosures.length ?? 0, 'loop closure')} · ${_n(inc?.solves ?? 0, 're-optimization')}'
              '${last == null ? '' : ' (last ${last.iterations} it, ${last.elapsedMs.toStringAsFixed(0)} ms)'}',
      ],
    );
  }

  static String _n(int n, String word) => '$n $word${n == 1 ? '' : 's'}';

  @override
  void dispose() {
    session.removeListener(_onSession);
    super.dispose();
  }
}
