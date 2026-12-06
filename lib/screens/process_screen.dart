import 'package:flutter/material.dart';

import '../calibration/camera_calibration.dart';
import '../core/se3.dart';
import '../dataset/session_reader.dart';
import '../dataset/session_store.dart';
import '../estimation/pose_graph.dart';
import '../estimation/session_optimizer.dart';
import '../evaluation/ground_truth.dart';
import '../evaluation/session_metrics.dart';
import '../mapping/marker_map.dart';
import '../services/resource_monitor.dart';
import '../vision/aruco_detector.dart';
import '../vision/session_detection.dart';

/// The processing screen (spec WP7): mode (mapping, anchoring against a
/// ground-truth file, relocalization against a saved map), marker
/// observations on/off (or a subset of markers), the gyroscope check on/off
/// and the ground truth to evaluate against (WP8), then progress. Pops with
/// the [OptimizationRun] when done; the metrics are written to
/// `results/metrics.json` and appended to `results/metrics.csv`.
class ProcessScreen extends StatefulWidget {
  const ProcessScreen({super.key, required this.store, required this.data, this.detector = const ArucoMarkerDetector()});

  final SessionStore store;
  final SessionData data;
  final MarkerDetector detector;

  @override
  State<ProcessScreen> createState() => _ProcessScreenState();
}

class _ProcessScreenState extends State<ProcessScreen> {
  late final List<String> _groundTruths = GroundTruthStore(widget.store.root).listSync();
  late final List<String> _maps = MapStore(widget.store.root).listSync();
  SlamMode _mode = SlamMode.mapping;
  String? _gtRoom;
  String? _mapRoom;
  bool _markers = true;
  late final List<int> _detectedIds = acceptedMarkerIdsSync(widget.data.directory);
  final Set<int> _excluded = {};
  String? _evalGt;
  bool _gyro = true;
  bool _running = false;
  String? _stage;
  double? _progress;
  String? _error;
  final _watch = Stopwatch();

  /// Memory and battery while processing (handout section 9).
  final _usage = ResourceMonitor();

  @override
  void dispose() {
    _usage.stopTimer();
    super.dispose();
  }

  @override
  void initState() {
    super.initState();
    _gtRoom = _groundTruths.isEmpty ? null : _groundTruths.first;
    _evalGt = _gtRoom;
    final used = widget.data.meta.settings.mapRoom;
    _mapRoom = _maps.contains(used) ? used : (_maps.isEmpty ? null : _maps.first);
    // A repeat run recorded against a map is processed against it by
    // default.
    if (_maps.contains(used)) _mode = SlamMode.relocalization;
  }

  Future<void> _process() async {
    setState(() {
      _running = true;
      _error = null;
      _stage = 'Starting';
      _progress = null;
    });
    _watch
      ..reset()
      ..start();
    _usage.start();
    try {
      final root = widget.store.root;
      final calibration = await CalibrationResult.load(root);
      Map<int, Pose3>? known;
      String? source;
      String? frame;
      switch (_mode) {
        case SlamMode.mapping:
          break;
        case SlamMode.anchoring:
          final gt = await GroundTruthStore(root).load(_gtRoom!);
          known = gt.markerPoses;
          source = 'ground_truth/$_gtRoom.json';
          frame = 'W = room frame of $source: ${gt.frame}';
        case SlamMode.relocalization:
          final map = await MapStore(root).load(_mapRoom!);
          known = {for (final m in map.markers) m.id: m.wTm};
          source = 'maps/$_mapRoom.json';
          frame = 'W = frame of $source: ${map.frame}';
      }
      final run = await processSessionOptimization(
        widget.data,
        calibration: calibration,
        mode: _mode,
        knownMarkers: known,
        knownSource: source,
        knownFrame: frame,
        useMarkers: _markers,
        markerIds: _excluded.isEmpty ? null : {for (final id in _detectedIds) if (!_excluded.contains(id)) id},
        gyroCheck: _gyro,
        detector: widget.detector,
        onProgress: (f) {
          if (mounted) setState(() => _progress = f);
        },
        onStage: (s) {
          if (mounted) {
            setState(() {
              _stage = s;
              _progress = null;
            });
          }
        },
      );
      final usage = await _usage.stop();
      if (mounted) setState(() => _stage = 'Evaluating');
      final gt = _evalGt == null ? null : await GroundTruthStore(root).load(_evalGt!);
      await evaluateAndWrite(widget.data, run, gt: gt, processing: usage);
      if (mounted) Navigator.pop(context, run);
    } catch (e) {
      _usage.stopTimer();
      if (mounted) {
        setState(() {
          _running = false;
          _error = '$e';
        });
      }
    }
  }

  bool get _ready => switch (_mode) {
        SlamMode.mapping => true,
        SlamMode.anchoring => _gtRoom != null,
        SlamMode.relocalization => _mapRoom != null,
      };

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final small = theme.textTheme.bodySmall?.copyWith(color: theme.colorScheme.onSurfaceVariant);
    final modeHelp = switch (_mode) {
      SlamMode.mapping => 'Markers unknown: placed and refined by the optimizer. W = the first keyframe, gravity aligned.',
      SlamMode.anchoring =>
        'Markers start at their surveyed poses (5 mm / 0.5° priors). W = the tape-measured room frame.',
      SlamMode.relocalization =>
        'Markers held fixed at a saved map; the first detection of a mapped marker places the run in it.',
    };
    return Scaffold(
      appBar: AppBar(title: Text('Process ${widget.data.meta.settings.label}')),
      body: SafeArea(
        child: AbsorbPointer(
          absorbing: _running,
          child: ListView(
            padding: const EdgeInsets.all(16),
            children: [
              Text('Mode', style: theme.textTheme.titleSmall),
              const SizedBox(height: 8),
              SegmentedButton<SlamMode>(
                segments: [
                  const ButtonSegment(value: SlamMode.mapping, label: Text('Mapping')),
                  ButtonSegment(value: SlamMode.anchoring, label: const Text('Anchoring'), enabled: _groundTruths.isNotEmpty),
                  ButtonSegment(value: SlamMode.relocalization, label: const Text('Relocalize'), enabled: _maps.isNotEmpty),
                ],
                selected: {_mode},
                onSelectionChanged: (s) => setState(() => _mode = s.single),
              ),
              const SizedBox(height: 6),
              Text(modeHelp, style: small),
              if (_groundTruths.isEmpty || _maps.isEmpty)
                Padding(
                  padding: const EdgeInsets.only(top: 4),
                  child: Text(
                    [
                      if (_groundTruths.isEmpty) 'Anchoring needs a ground-truth file in ground_truth/ (EXPERIMENTS.md).',
                      if (_maps.isEmpty) 'Relocalize needs a saved map (Save map on a processed session).',
                    ].join(' '),
                    style: small,
                  ),
                ),
              if (_mode == SlamMode.anchoring) ...[
                const SizedBox(height: 12),
                _roomPicker('Ground truth', _groundTruths, _gtRoom, (r) => setState(() {
                      _gtRoom = r;
                      _evalGt = r; // evaluate against the same survey
                    })),
              ],
              if (_mode == SlamMode.relocalization) ...[
                const SizedBox(height: 12),
                _roomPicker('Saved map', _maps, _mapRoom, (r) => setState(() => _mapRoom = r)),
              ],
              const SizedBox(height: 12),
              SwitchListTile(
                contentPadding: EdgeInsets.zero,
                title: const Text('Marker observations'),
                subtitle: Text(
                  _markers
                      ? 'On: marker corners are factors in the pose graph'
                      : 'Off: odometry only (after the first fix in anchoring / relocalization), to compare',
                ),
                value: _markers,
                onChanged: (v) => setState(() => _markers = v),
              ),
              if (_markers && _detectedIds.length > 1) ...[
                Text('Markers used (tap to leave one out)', style: small),
                const SizedBox(height: 4),
                Wrap(
                  spacing: 6,
                  children: [
                    for (final id in _detectedIds)
                      FilterChip(
                        label: Text('$id'),
                        selected: !_excluded.contains(id),
                        onSelected: (on) => setState(() {
                          if (on) {
                            _excluded.remove(id);
                          } else if (_excluded.length < _detectedIds.length - 1) {
                            _excluded.add(id); // keep at least one
                          }
                        }),
                      ),
                  ],
                ),
                const SizedBox(height: 8),
              ],
              SwitchListTile(
                contentPadding: EdgeInsets.zero,
                title: const Text('Gyroscope check'),
                subtitle: const Text('Inflate the odometry noise where the gyroscope disagrees with ARKit'),
                value: _gyro,
                onChanged: (v) => setState(() => _gyro = v),
              ),
              const SizedBox(height: 8),
              DropdownButtonFormField<String?>(
                key: ValueKey('eval-$_evalGt'),
                initialValue: _evalGt,
                decoration: const InputDecoration(labelText: 'Evaluate against ground truth', border: OutlineInputBorder()),
                items: [
                  const DropdownMenuItem(value: null, child: Text('None (drift and timing only)')),
                  for (final r in _groundTruths) DropdownMenuItem(value: r, child: Text(r)),
                ],
                onChanged: (r) => setState(() => _evalGt = r),
              ),
              const SizedBox(height: 16),
              if (_running) ...[
                Text(_stage ?? '', style: theme.textTheme.bodyMedium),
                const SizedBox(height: 6),
                LinearProgressIndicator(value: _progress),
                const SizedBox(height: 4),
                Text('Elapsed ${(_watch.elapsedMilliseconds / 1000).toStringAsFixed(1)} s', style: small),
              ] else
                FilledButton.icon(
                  icon: const Icon(Icons.play_arrow),
                  label: const Text('Process'),
                  onPressed: _ready ? _process : null,
                ),
              if (_error case final e?)
                Padding(
                  padding: const EdgeInsets.only(top: 12),
                  child: Text(e, style: theme.textTheme.bodyMedium?.copyWith(color: theme.colorScheme.error)),
                ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _roomPicker(String label, List<String> rooms, String? value, ValueChanged<String?> onChanged) =>
      DropdownButtonFormField<String>(
        initialValue: value,
        decoration: InputDecoration(labelText: label, border: const OutlineInputBorder()),
        items: [for (final r in rooms) DropdownMenuItem(value: r, child: Text(r))],
        onChanged: onChanged,
      );
}
