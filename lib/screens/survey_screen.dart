import 'dart:io';

import 'package:flutter/material.dart';
import 'package:vector_math/vector_math_64.dart';

import '../estimation/config.dart';
import '../evaluation/ground_truth.dart';

/// Parses a typed number; accepts a decimal comma. Null when not a number.
double? parseMeasure(String s) => double.tryParse(s.trim().replaceAll(',', '.'));

/// The four wall directions of a rectangular room, as facing angles.
const wallFacings = <int, String>{
  90: 'on the y = 0 wall (faces +y, 90°)',
  0: 'on the x = 0 wall (faces +x, 0°)',
  270: 'on the far wall opposite y = 0 (faces −y, 270°)',
  180: 'on the far wall opposite x = 0 (faces −x, 180°)',
};

/// Problems that make a survey unusable (errors) or doubtful (warnings).
/// Errors block saving.
({List<String> errors, List<String> warnings}) checkSurvey(GroundTruth gt) {
  final errors = <String>[];
  final warnings = <String>[];
  if (gt.room.trim().isEmpty) errors.add('Give the room a name.');
  final ids = <int>{};
  for (final m in gt.markers) {
    if (!ids.add(m.id)) errors.add('Marker ${m.id} is listed twice.');
    if (m.id < 0 || m.id > const SlamConfig().maxMarkerId) {
      errors.add('Marker ID ${m.id}: the printed sheet has IDs 0–${const SlamConfig().maxMarkerId}.');
    }
    final p = m.wTm.translation;
    if (p.z <= 0 || p.z > 4) errors.add('Marker ${m.id}: height ${p.z} m is not a wall height (centre above the floor, metres).');
    if (p.x < 0 || p.y < 0) errors.add('Marker ${m.id}: x and y are measured from the origin corner, so they are not negative.');
    final f = m.facingDeg?.round();
    if (f == 90 && p.y.abs() > 0.05) warnings.add('Marker ${m.id} faces 90° (on the y = 0 wall) but y = ${p.y} m, not 0.');
    if (f == 0 && p.x.abs() > 0.05) warnings.add('Marker ${m.id} faces 0° (on the x = 0 wall) but x = ${p.x} m, not 0.');
  }
  if (gt.markers.length < 2) errors.add('Enter at least 2 markers.');
  if (gt.markers.length < 6) warnings.add('The handout asks for about 6–10 markers; ${gt.markers.length} entered.');
  final names = <String>{};
  for (final c in gt.checkpoints) {
    if (c.name.trim().isEmpty) errors.add('A checkpoint has no name.');
    if (!names.add(c.name)) errors.add('Checkpoint ${c.name} is listed twice.');
    if (c.name.contains(',')) errors.add('Checkpoint ${c.name}: no commas in names.');
  }
  if (gt.checkpoints.length < 3) warnings.add('3–5 floor checkpoints give a useful checkpoint error; ${gt.checkpoints.length} entered.');
  final side = gt.markerSideM;
  if (side == null || side < 0.03 || side > 0.5) errors.add('Marker side: the measured black square, e.g. 14.2 cm.');
  return (errors: errors, warnings: warnings);
}

/// Room survey (WP6/WP8 ground truth) typed in on the phone: room frame,
/// marker centres with the wall they are on, floor checkpoints. Saved as
/// `ground_truth/<room>.json`, the file anchoring, the Checkpoint button and
/// the evaluation read.
class SurveyScreen extends StatefulWidget {
  const SurveyScreen({super.key, required this.root});

  /// App documents folder (`SessionStore.root`).
  final Directory root;

  @override
  State<SurveyScreen> createState() => _SurveyScreenState();
}

class _SurveyScreenState extends State<SurveyScreen> {
  late final GroundTruthStore _store = GroundTruthStore(widget.root);
  late List<String> _rooms = _store.listSync();
  final _room = TextEditingController(text: 'lab');
  final _frame = TextEditingController(
    text: 'origin at the floor corner by the door; x along the wall to the right of the door, y along the door wall; z up',
  );
  final _side = TextEditingController();
  final _notes = TextEditingController();
  final List<GroundTruthMarker> _markers = [];
  final List<Checkpoint> _checkpoints = [];
  String? _message;

  @override
  void initState() {
    super.initState();
    if (_rooms.isNotEmpty) _load(_rooms.first);
  }

  @override
  void dispose() {
    for (final c in [_room, _frame, _side, _notes]) {
      c.dispose();
    }
    super.dispose();
  }

  void _load(String room) {
    try {
      final gt = GroundTruth.loadSync(_store.fileFor(room));
      setState(() {
        _room.text = gt.room;
        _frame.text = gt.frame;
        _side.text = gt.markerSideM == null ? '' : (gt.markerSideM! * 100).toStringAsFixed(1);
        _notes.text = gt.notes;
        _markers
          ..clear()
          ..addAll(gt.markers);
        _checkpoints
          ..clear()
          ..addAll(gt.checkpoints);
        _message = 'Loaded $room.';
      });
    } on Object catch (e) {
      setState(() => _message = 'Could not read $room: $e');
    }
  }

  GroundTruth get _current {
    final cm = parseMeasure(_side.text);
    return GroundTruth(
      room: _room.text.trim(),
      frame: _frame.text.trim(),
      markers: List.of(_markers)..sort((a, b) => a.id.compareTo(b.id)),
      checkpoints: List.of(_checkpoints),
      markerSideM: cm == null ? null : cm / 100,
      notes: _notes.text.trim(),
    );
  }

  Future<void> _save() async {
    final gt = _current;
    final check = checkSurvey(gt);
    if (check.errors.isNotEmpty) {
      setState(() => _message = 'Not saved:\n• ${check.errors.join('\n• ')}');
      return;
    }
    await _store.save(gt);
    setState(() {
      _rooms = _store.listSync();
      _message = 'Saved ground_truth/${_store.fileFor(gt.room).uri.pathSegments.last}.'
          '${check.warnings.isEmpty ? '' : '\nCheck:\n• ${check.warnings.join('\n• ')}'}';
    });
  }

  Future<void> _editMarker([int? index]) async {
    final m = await showDialog<GroundTruthMarker>(
      context: context,
      builder: (_) => _MarkerDialog(initial: index == null ? null : _markers[index]),
    );
    if (m == null) return;
    setState(() {
      if (index == null) {
        _markers.add(m);
      } else {
        _markers[index] = m;
      }
      _markers.sort((a, b) => a.id.compareTo(b.id));
    });
  }

  Future<void> _editCheckpoint([int? index]) async {
    final c = await showDialog<Checkpoint>(
      context: context,
      builder: (_) => _CheckpointDialog(
        initial: index == null ? null : _checkpoints[index],
        suggested: String.fromCharCode('A'.codeUnitAt(0) + _checkpoints.length),
      ),
    );
    if (c == null) return;
    setState(() => index == null ? _checkpoints.add(c) : _checkpoints[index] = c);
  }

  static String _m(double v) => v.toStringAsFixed(2);

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final small = theme.textTheme.bodySmall?.copyWith(color: theme.colorScheme.onSurfaceVariant);
    return Scaffold(
      appBar: AppBar(
        title: const Text('Room survey'),
        actions: [TextButton.icon(onPressed: _save, icon: const Icon(Icons.save_outlined), label: const Text('Save'))],
      ),
      body: SafeArea(
        child: ListView(
          padding: const EdgeInsets.all(16),
          children: [
            Text(
              'Tape-measured ground truth. All lengths in metres from the origin floor corner: x along one wall, '
              'y along the other, z = height above the floor. Marker positions are their centres.',
              style: small,
            ),
            if (_rooms.isNotEmpty) ...[
              const SizedBox(height: 12),
              Wrap(
                spacing: 8,
                crossAxisAlignment: WrapCrossAlignment.center,
                children: [
                  Text('Saved:', style: small),
                  for (final r in _rooms) ActionChip(label: Text(r), onPressed: () => _load(r)),
                ],
              ),
            ],
            const SizedBox(height: 12),
            TextField(controller: _room, decoration: const InputDecoration(labelText: 'Room name', border: OutlineInputBorder())),
            const SizedBox(height: 12),
            TextField(
              controller: _frame,
              maxLines: 3,
              minLines: 2,
              decoration: const InputDecoration(labelText: 'Room frame (which corner, which walls)', border: OutlineInputBorder()),
            ),
            const SizedBox(height: 12),
            TextField(
              controller: _side,
              keyboardType: const TextInputType.numberWithOptions(decimal: true),
              decoration: const InputDecoration(
                labelText: 'Printed marker side (black square), cm',
                border: OutlineInputBorder(),
              ),
            ),
            const SizedBox(height: 20),
            Row(
              children: [
                Expanded(child: Text('Markers (${_markers.length})', style: theme.textTheme.titleMedium)),
                TextButton.icon(onPressed: () => _editMarker(), icon: const Icon(Icons.add), label: const Text('Add marker')),
              ],
            ),
            for (final (i, m) in _markers.indexed)
              ListTile(
                dense: true,
                contentPadding: EdgeInsets.zero,
                title: Text('ID ${m.id}'),
                subtitle: Text(
                  'x ${_m(m.wTm.translation.x)}  y ${_m(m.wTm.translation.y)}  z ${_m(m.wTm.translation.z)} m'
                  '${m.facingDeg == null ? ' · full pose' : ' · faces ${m.facingDeg!.round()}°'}',
                ),
                onTap: () => _editMarker(i),
                trailing: IconButton(
                  icon: const Icon(Icons.delete_outline),
                  tooltip: 'Remove marker ${m.id}',
                  onPressed: () => setState(() => _markers.removeAt(i)),
                ),
              ),
            const SizedBox(height: 12),
            Row(
              children: [
                Expanded(child: Text('Floor checkpoints (${_checkpoints.length})', style: theme.textTheme.titleMedium)),
                TextButton.icon(
                  onPressed: () => _editCheckpoint(),
                  icon: const Icon(Icons.add),
                  label: const Text('Add checkpoint'),
                ),
              ],
            ),
            for (final (i, c) in _checkpoints.indexed)
              ListTile(
                dense: true,
                contentPadding: EdgeInsets.zero,
                title: Text('Checkpoint ${c.name}'),
                subtitle: Text('x ${_m(c.position.x)}  y ${_m(c.position.y)} m'),
                onTap: () => _editCheckpoint(i),
                trailing: IconButton(
                  icon: const Icon(Icons.delete_outline),
                  tooltip: 'Remove checkpoint ${c.name}',
                  onPressed: () => setState(() => _checkpoints.removeAt(i)),
                ),
              ),
            const SizedBox(height: 12),
            TextField(controller: _notes, decoration: const InputDecoration(labelText: 'Notes (optional)', border: OutlineInputBorder())),
            if (_message case final msg?) ...[
              const SizedBox(height: 16),
              Text(msg, style: theme.textTheme.bodyMedium),
            ],
            const SizedBox(height: 16),
            FilledButton.icon(onPressed: _save, icon: const Icon(Icons.save_outlined), label: const Text('Save survey')),
          ],
        ),
      ),
    );
  }
}

class _MarkerDialog extends StatefulWidget {
  const _MarkerDialog({this.initial});

  final GroundTruthMarker? initial;

  @override
  State<_MarkerDialog> createState() => _MarkerDialogState();
}

class _MarkerDialogState extends State<_MarkerDialog> {
  late final _id = TextEditingController(text: widget.initial?.id.toString() ?? '');
  late final _x = TextEditingController(text: _fmt(widget.initial?.wTm.translation.x));
  late final _y = TextEditingController(text: _fmt(widget.initial?.wTm.translation.y));
  late final _z = TextEditingController(text: _fmt(widget.initial?.wTm.translation.z));
  late int _facing = wallFacings.containsKey(widget.initial?.facingDeg?.round()) ? widget.initial!.facingDeg!.round() : 90;
  String? _error;

  static String _fmt(double? v) => v == null ? '' : v.toStringAsFixed(3);

  @override
  void dispose() {
    for (final c in [_id, _x, _y, _z]) {
      c.dispose();
    }
    super.dispose();
  }

  void _ok() {
    final id = int.tryParse(_id.text.trim());
    final x = parseMeasure(_x.text), y = parseMeasure(_y.text), z = parseMeasure(_z.text);
    if (id == null || x == null || y == null || z == null) {
      setState(() => _error = 'Fill in the ID and x, y, z (metres).');
      return;
    }
    Navigator.pop(context, GroundTruthMarker.onWall(id, Vector3(x, y, z), _facing.toDouble()));
  }

  Widget _num(TextEditingController c, String label) => Padding(
        padding: const EdgeInsets.only(top: 8),
        child: TextField(
          controller: c,
          keyboardType: const TextInputType.numberWithOptions(decimal: true),
          decoration: InputDecoration(labelText: label, isDense: true),
        ),
      );

  @override
  Widget build(BuildContext context) => AlertDialog(
        title: Text(widget.initial == null ? 'Add marker' : 'Marker ${widget.initial!.id}'),
        content: SingleChildScrollView(
          child: Column(
            mainAxisSize: MainAxisSize.min,
            children: [
              TextField(
                controller: _id,
                keyboardType: TextInputType.number,
                decoration: const InputDecoration(labelText: 'Marker ID (printed under it)', isDense: true),
              ),
              _num(_x, 'x of centre (m)'),
              _num(_y, 'y of centre (m)'),
              _num(_z, 'z: centre height above floor (m)'),
              const SizedBox(height: 8),
              DropdownButtonFormField<int>(
                initialValue: _facing,
                isExpanded: true,
                decoration: const InputDecoration(labelText: 'Wall', isDense: true),
                items: [
                  for (final e in wallFacings.entries)
                    DropdownMenuItem(value: e.key, child: Text(e.value, overflow: TextOverflow.ellipsis)),
                ],
                onChanged: (v) => setState(() => _facing = v ?? _facing),
              ),
              if (_error case final e?)
                Padding(
                  padding: const EdgeInsets.only(top: 8),
                  child: Text(e, style: TextStyle(color: Theme.of(context).colorScheme.error)),
                ),
            ],
          ),
        ),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context), child: const Text('Cancel')),
          FilledButton(onPressed: _ok, child: const Text('OK')),
        ],
      );
}

class _CheckpointDialog extends StatefulWidget {
  const _CheckpointDialog({this.initial, required this.suggested});

  final Checkpoint? initial;
  final String suggested;

  @override
  State<_CheckpointDialog> createState() => _CheckpointDialogState();
}

class _CheckpointDialogState extends State<_CheckpointDialog> {
  late final _name = TextEditingController(text: widget.initial?.name ?? widget.suggested);
  late final _x = TextEditingController(text: widget.initial == null ? '' : widget.initial!.position.x.toStringAsFixed(3));
  late final _y = TextEditingController(text: widget.initial == null ? '' : widget.initial!.position.y.toStringAsFixed(3));
  String? _error;

  @override
  void dispose() {
    for (final c in [_name, _x, _y]) {
      c.dispose();
    }
    super.dispose();
  }

  void _ok() {
    final x = parseMeasure(_x.text), y = parseMeasure(_y.text);
    final name = _name.text.trim();
    if (name.isEmpty || x == null || y == null) {
      setState(() => _error = 'Fill in the name and x, y (metres).');
      return;
    }
    Navigator.pop(context, Checkpoint(name, Vector3(x, y, 0)));
  }

  @override
  Widget build(BuildContext context) => AlertDialog(
        title: Text(widget.initial == null ? 'Add checkpoint' : 'Checkpoint ${widget.initial!.name}'),
        content: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            TextField(controller: _name, decoration: const InputDecoration(labelText: 'Name (A, B, …)', isDense: true)),
            for (final (c, l) in [(_x, 'x of the tape cross (m)'), (_y, 'y of the tape cross (m)')])
              Padding(
                padding: const EdgeInsets.only(top: 8),
                child: TextField(
                  controller: c,
                  keyboardType: const TextInputType.numberWithOptions(decimal: true),
                  decoration: InputDecoration(labelText: l, isDense: true),
                ),
              ),
            if (_error case final e?)
              Padding(
                padding: const EdgeInsets.only(top: 8),
                child: Text(e, style: TextStyle(color: Theme.of(context).colorScheme.error)),
              ),
          ],
        ),
        actions: [
          TextButton(onPressed: () => Navigator.pop(context), child: const Text('Cancel')),
          FilledButton(onPressed: _ok, child: const Text('OK')),
        ],
      );
}
