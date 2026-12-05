import 'dart:math' as math;

import 'package:flutter/foundation.dart';
import 'package:vector_math/vector_math_64.dart' show Vector3;

import '../core/se3.dart';
import '../dataset/session_store.dart';
import '../estimation/relocalizer.dart';
import '../mapping/marker_map.dart';
import '../slam/ar_frame.dart';
import '../vision/aruco_detector.dart';
import 'session_controller.dart';

/// Live relocalization on the camera screen (spec WP6): when the recording
/// settings name a saved map, the live marker detections fix the phone in
/// that map's frame and ARKit keeps tracking it. Restarts at every Start,
/// so the time to first fix counts from the start of the recording.
///
/// Uses only the frames the live overlay detects on (it skips frames while
/// busy), so its time to fix can be a frame or two later than the batch one
/// that Optimize computes from every saved frame.
class LiveRelocalization extends ChangeNotifier {
  LiveRelocalization({required this.session, this.store}) {
    session.addListener(_onSession);
    _onSession();
  }

  final SessionController session;
  final SessionStore? store;

  String _room = '';
  bool _wasRunning = false;
  MarkerMap? _map;
  String? _error;
  Relocalizer? _reloc;
  int _loads = 0;

  /// Room of the selected map; empty when none is selected.
  String get room => _room;
  MarkerMap? get map => _map;
  String? get error => _error;
  Relocalizer? get relocalizer => _reloc;

  void _onSession() {
    final room = session.settings.mapRoom;
    if (room != _room) {
      _room = room;
      _load();
    }
    final running = session.isRunning;
    if (running && !_wasRunning) restart();
    _wasRunning = running;
  }

  Future<void> _load() async {
    final load = ++_loads;
    _map = null;
    _reloc = null;
    _error = null;
    notifyListeners();
    final s = store;
    if (_room.isEmpty || s == null) return;
    try {
      final map = await MapStore(s.root).load(_room);
      if (load != _loads) return; // another map was selected meanwhile
      _map = map;
      restart();
    } catch (e) {
      if (load != _loads) return;
      _error = 'Map "$_room" could not be read: $e';
      notifyListeners();
    }
  }

  /// Forgets the fix; the time to first fix counts from the next frame.
  void restart() {
    final m = _map;
    _reloc = m == null ? null : Relocalizer({for (final x in m.markers) x.id: x.wTm});
    notifyListeners();
  }

  /// One frame with its live detections (from the marker overlay).
  void onDetections(ArFrame frame, FrameDetections found) {
    final r = _reloc;
    if (r == null) return;
    r.update(frame.time.microsecondsSinceEpoch, frame.vioPose, found.markers);
    notifyListeners();
  }

  /// One line for the camera screen; null when no map is selected.
  String? get status {
    if (_room.isEmpty) return null;
    if (_error != null) return _error;
    final r = _reloc;
    if (_map == null || r == null) return 'Map $_room: loading…';
    final fix = r.fix;
    if (fix == null) return 'Map $_room: looking for a mapped marker (IDs ${_map!.ids.join(', ')})';
    final p = r.wTc;
    final where = p == null ? 'ARKit not tracking' : _describe(p);
    final check = r.lastCheckM == null ? '' : ' · check ID ${r.lastCheckId} ${(r.lastCheckM! * 100).toStringAsFixed(1)} cm';
    return 'Map $_room: located after ${r.timeToFixS!.toStringAsFixed(1)} s from ID ${fix.markerId} · $where$check';
  }

  static String _describe(Pose3 wTc) {
    final t = wTc.translation;
    // Camera looks along its z axis; heading of that axis in W.
    final h = headingOfAxis(wTc.rotation, Vector3(0, 0, 1));
    return 'x ${t.x.toStringAsFixed(2)} y ${t.y.toStringAsFixed(2)} m'
        '${h == null ? '' : ', heading ${(h * 180 / math.pi).toStringAsFixed(0)}°'}';
  }

  @override
  void dispose() {
    session.removeListener(_onSession);
    super.dispose();
  }
}
