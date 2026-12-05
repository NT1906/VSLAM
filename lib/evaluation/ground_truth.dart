import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

import '../core/se3.dart';
import '../dataset/session_files.dart';

/// A surveyed marker: its pose `wTm` in the tape-measured room frame W.
///
/// Markers taped upright on a wall are entered as a centre and a facing
/// direction ([GroundTruthMarker.onWall]); any other marker as a full pose.
class GroundTruthMarker {
  const GroundTruthMarker({required this.id, required this.wTm, this.facingDeg});

  /// A marker taped flat on a vertical wall, printed side up: centre [c]
  /// (metres, W) and [facingDeg], the heading of its outward normal in W
  /// (degrees from +x toward +y). Marker axes (spec 4.3): z = the normal,
  /// y = world up, x = y × z (to the right, seen from the front).
  factory GroundTruthMarker.onWall(int id, Vector3 c, double facingDeg) {
    final f = facingDeg * math.pi / 180;
    final z = Vector3(math.cos(f), math.sin(f), 0);
    final y = Vector3(0, 0, 1);
    final x = y.cross(z);
    return GroundTruthMarker(id: id, wTm: Pose3(Matrix3.columns(x, y, z), c.clone()), facingDeg: facingDeg);
  }

  final int id;
  final Pose3 wTm;

  /// Set when the marker was entered as centre + facing.
  final double? facingDeg;

  Map<String, dynamic> toJson() => facingDeg != null
      ? {'id': id, 'center_m': _vec(wTm.translation), 'facing_deg': facingDeg}
      : {'id': id, 'pose': wTm.toJson()};

  factory GroundTruthMarker.fromJson(Map<String, dynamic> json) {
    final id = (json['id'] as num).toInt();
    if (json['pose'] case final Map<String, dynamic> p) return GroundTruthMarker(id: id, wTm: Pose3.fromJson(p));
    final c = json['center_m'];
    final f = json['facing_deg'];
    if (c is! List || c.length != 3 || f is! num) {
      throw FormatException('Marker $id needs "pose", or "center_m" [x, y, z] and "facing_deg"');
    }
    return GroundTruthMarker.onWall(id, _parseVec(c), f.toDouble());
  }
}

/// A floor point marked with tape, with its surveyed position in W. WP8
/// compares the estimated trajectory with these when the camera passes over
/// them.
class Checkpoint {
  const Checkpoint(this.name, this.position);

  final String name;
  final Vector3 position;

  Map<String, dynamic> toJson() => {'name': name, 'position_m': _vec(position)};

  factory Checkpoint.fromJson(Map<String, dynamic> json) {
    final p = json['position_m'];
    if (p is! List || (p.length != 2 && p.length != 3)) {
      throw FormatException('Checkpoint "${json['name']}" needs "position_m" [x, y] or [x, y, z]');
    }
    return Checkpoint(json['name'] as String, p.length == 2 ? Vector3(_num(p[0]), _num(p[1]), 0) : _parseVec(p));
  }
}

/// The ground truth of a room (spec WP6): the tape-measured room frame W,
/// the surveyed marker poses and the floor checkpoints. Saved as
/// `ground_truth/<room>.json`; format in `docs/EXPERIMENTS.md`.
class GroundTruth {
  const GroundTruth({
    required this.room,
    required this.frame,
    required this.markers,
    this.checkpoints = const [],
    this.markerSideM,
    this.notes = '',
  });

  static const format = 'vslam-ground-truth';
  static const version = 1;

  final String room;

  /// What W is, in words: which corner is the origin, which walls x and y
  /// run along. z is up from the floor.
  final String frame;

  /// Sorted by ID.
  final List<GroundTruthMarker> markers;
  final List<Checkpoint> checkpoints;

  /// Measured printed side, when it was recorded with the survey.
  final double? markerSideM;
  final String notes;

  Map<int, Pose3> get markerPoses => {for (final m in markers) m.id: m.wTm};

  Map<String, dynamic> toJson() => {
        'format': format,
        'version': version,
        'room': room,
        'frame': frame,
        'marker_side_m': ?markerSideM,
        'notes': notes,
        'markers': [for (final m in markers) m.toJson()],
        'checkpoints': [for (final c in checkpoints) c.toJson()],
      };

  factory GroundTruth.fromJson(Map<String, dynamic> json) {
    if (json['format'] != format) throw FormatException('Not a ground-truth file (format "${json['format']}")');
    final v = (json['version'] as num?)?.toInt();
    if (v != version) throw FormatException('Unsupported ground-truth version $v');
    final markers = [for (final m in json['markers'] as List) GroundTruthMarker.fromJson(m as Map<String, dynamic>)]
      ..sort((a, b) => a.id.compareTo(b.id));
    final ids = <int>{};
    for (final m in markers) {
      if (!ids.add(m.id)) throw FormatException('Marker ${m.id} listed twice');
    }
    return GroundTruth(
      room: json['room'] as String? ?? '',
      frame: json['frame'] as String? ?? '',
      markers: markers,
      checkpoints: [for (final c in json['checkpoints'] as List? ?? const []) Checkpoint.fromJson(c as Map<String, dynamic>)],
      markerSideM: (json['marker_side_m'] as num?)?.toDouble(),
      notes: json['notes'] as String? ?? '',
    );
  }

  String encode() => const JsonEncoder.withIndent('  ').convert(toJson());

  static GroundTruth loadSync(File file) =>
      GroundTruth.fromJson(jsonDecode(file.readAsStringSync()) as Map<String, dynamic>);

  static Future<GroundTruth> load(File file) async =>
      GroundTruth.fromJson(jsonDecode(await file.readAsString()) as Map<String, dynamic>);
}

/// Ground-truth files under `<root>/ground_truth/<room>.json`.
class GroundTruthStore {
  GroundTruthStore(this.root);

  final Directory root;

  Directory get dir => Directory('${root.path}/ground_truth');

  File fileFor(String room) => File('${dir.path}/${SessionFiles.slug(room)}.json');

  Future<File> save(GroundTruth gt) async {
    final f = fileFor(gt.room);
    await f.parent.create(recursive: true);
    return f.writeAsString(gt.encode());
  }

  Future<GroundTruth> load(String room) => GroundTruth.load(fileFor(room));

  /// Checkpoint names over all ground-truth files, sorted, without waiting
  /// (for the Checkpoint button while recording); unreadable files are
  /// skipped.
  List<String> checkpointNamesSync() {
    final names = <String>{};
    for (final room in listSync()) {
      try {
        names.addAll(GroundTruth.loadSync(fileFor(room)).checkpoints.map((c) => c.name));
      } on FormatException {
        continue;
      } on FileSystemException {
        continue;
      }
    }
    return names.toList()..sort();
  }

  /// Room names with a ground-truth file, sorted, without waiting.
  List<String> listSync() {
    if (!dir.existsSync()) return const [];
    return [
      for (final e in dir.listSync())
        if (e is File && e.path.endsWith('.json')) e.uri.pathSegments.last.replaceAll(RegExp(r'\.json$'), ''),
    ]..sort();
  }

  /// Room names with a ground-truth file, sorted.
  Future<List<String>> list() async {
    if (!await dir.exists()) return const [];
    return [
      await for (final e in dir.list())
        if (e is File && e.path.endsWith('.json')) e.uri.pathSegments.last.replaceAll(RegExp(r'\.json$'), ''),
    ]..sort();
  }
}

List<double> _vec(Vector3 v) => [v.x, v.y, v.z];

double _num(Object? v) {
  if (v is! num) throw const FormatException('Expected a number');
  return v.toDouble();
}

Vector3 _parseVec(List<dynamic> v) => Vector3(_num(v[0]), _num(v[1]), _num(v[2]));
