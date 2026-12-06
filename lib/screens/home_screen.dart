import 'package:flutter/material.dart';
import 'package:provider/provider.dart';

import '../dataset/session_store.dart';
import '../evaluation/ground_truth.dart';
import '../mapping/marker_map.dart';
import '../services/live_relocalization.dart';
import '../services/session_controller.dart';
import '../slam/slam_service.dart';
import '../widgets/ar_camera_view.dart';
import '../widgets/calibration_panel.dart';
import '../widgets/diagnostics_panel.dart';
import '../widgets/recording_settings_sheet.dart';
import '../widgets/sensor_status_panel.dart';
import 'map_screen.dart';
import 'session_detail_screen.dart';
import 'sessions_screen.dart';

class HomeScreen extends StatefulWidget {
  const HomeScreen({super.key});

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _HomeScreenState extends State<HomeScreen> with WidgetsBindingObserver {
  String? _shownError;
  String? _shownSaved;

  @override
  void initState() {
    super.initState();
    WidgetsBinding.instance.addObserver(this);
    context.read<SlamService>().initialize();
  }

  @override
  void dispose() {
    WidgetsBinding.instance.removeObserver(this);
    super.dispose();
  }

  @override
  void didChangeAppLifecycleState(AppLifecycleState state) {
    // Re-check after the user returns from the ARCore installer or the
    // system permission settings.
    if (state == AppLifecycleState.resumed) {
      final slam = context.read<SlamService>();
      if (!slam.isReady) slam.initialize();
    }
  }

  @override
  Widget build(BuildContext context) {
    final session = context.watch<SessionController>();
    final store = context.read<SessionStore?>();
    _maybeShowError(session.lastError);
    if (store != null) _maybeShowSaved(session, store);

    return Scaffold(
      appBar: AppBar(
        title: const Text('VSLAM'),
        actions: [
          if (store != null)
            IconButton(
              icon: const Icon(Icons.folder_open_outlined),
              tooltip: 'Sessions',
              onPressed: () =>
                  Navigator.push<void>(context, MaterialPageRoute(builder: (_) => SessionsScreen(store: store))),
            ),
          IconButton(
            icon: const Icon(Icons.map_outlined),
            tooltip: 'Live map',
            onPressed: () => Navigator.push<void>(context, MaterialPageRoute(builder: (_) => const LiveMapScreen())),
          ),
          IconButton(
            icon: const Icon(Icons.monitor_heart_outlined),
            tooltip: 'Diagnostics',
            onPressed: () => showModalBottomSheet<void>(
              context: context,
              showDragHandle: true,
              builder: (_) =>
                  const SingleChildScrollView(padding: EdgeInsets.fromLTRB(12, 0, 12, 24), child: DiagnosticsPanel()),
            ),
          ),
          IconButton(
            icon: const Icon(Icons.grid_on_outlined),
            tooltip: 'Calibration',
            onPressed: () => showModalBottomSheet<void>(
              context: context,
              showDragHandle: true,
              isScrollControlled: true,
              barrierColor: Colors.transparent,
              // Captured views live in the panel: only its Close button
              // dismisses it, not a stray tap on the camera view or a drag.
              isDismissible: false,
              enableDrag: false,
              // Lift the panel above the on-screen keyboard.
              builder: (sheetContext) => SingleChildScrollView(
                padding: EdgeInsets.fromLTRB(12, 0, 12, 24 + MediaQuery.viewInsetsOf(sheetContext).bottom),
                child: const CalibrationPanel(),
              ),
            ),
          ),
          IconButton(icon: const Icon(Icons.help_outline), tooltip: 'How to use', onPressed: () => _showHelp(context)),
        ],
      ),
      body: const SafeArea(
        child: Padding(
          padding: EdgeInsets.fromLTRB(12, 0, 12, 0),
          child: Column(
            children: [
              Expanded(child: ArCameraView()),
              SizedBox(height: 6),
              _RecordingBar(),
              _RelocalizationLine(),
              SizedBox(height: 6),
              SensorStatusPanel(),
            ],
          ),
        ),
      ),
      bottomNavigationBar: SafeArea(
        child: Padding(
          padding: const EdgeInsets.fromLTRB(12, 8, 12, 12),
          child: Row(
            children: [
              IconButton.outlined(
                icon: const Icon(Icons.restart_alt),
                tooltip: 'Clear',
                onPressed: session.isRunning || !session.hasData ? null : session.reset,
              ),
              const SizedBox(width: 8),
              Expanded(
                child: session.isRunning
                    ? FilledButton.icon(
                        style: FilledButton.styleFrom(
                          backgroundColor: Theme.of(context).colorScheme.error,
                          foregroundColor: Theme.of(context).colorScheme.onError,
                          minimumSize: const Size.fromHeight(52),
                        ),
                        icon: const Icon(Icons.stop),
                        label: const Text('Stop'),
                        onPressed: session.stop,
                      )
                    : FilledButton.icon(
                        style: FilledButton.styleFrom(minimumSize: const Size.fromHeight(52)),
                        icon: const Icon(Icons.play_arrow),
                        label: const Text('Start'),
                        onPressed: session.start,
                      ),
              ),
            ],
          ),
        ),
      ),
    );
  }

  void _maybeShowError(String? error) {
    if (error == null || error == _shownError) return;
    _shownError = error;
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (!mounted) return;
      ScaffoldMessenger.of(context).showSnackBar(SnackBar(content: Text(error)));
    });
  }

  void _maybeShowSaved(SessionController session, SessionStore store) {
    final saved = session.lastSaved;
    if (saved == null || saved.directory.path == _shownSaved) return;
    _shownSaved = saved.directory.path;
    final counts = saved.meta?.counts;
    WidgetsBinding.instance.addPostFrameCallback((_) {
      if (!mounted) return;
      ScaffoldMessenger.of(context).showSnackBar(
        SnackBar(
          content: Text(
            'Saved ${saved.name}: ${counts?.frames ?? 0} frames, '
            '${(counts?.accelerometer ?? 0) + (counts?.gyroscope ?? 0)} IMU samples',
          ),
          action: SnackBarAction(
            label: 'Open',
            onPressed: () => Navigator.push<void>(
              context,
              MaterialPageRoute(
                builder: (_) => SessionDetailScreen(store: store, directory: saved.directory),
              ),
            ),
          ),
        ),
      );
    });
  }

  void _showHelp(BuildContext context) {
    showDialog<void>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('How to use VSLAM'),
        content: const SingleChildScrollView(
          child: Text(
            '1. Allow camera access. Hold the phone upright and pan slowly until the badge says SLAM tracking '
            '(ARKit is tracking image features).\n'
            '2. Once per phone: the grid icon calibrates the camera (print the board).\n'
            '3. Once per room: folder icon → ruler icon (Room survey). Enter the tape-measured marker centres, '
            'their walls and the floor checkpoints.\n'
            '4. Tap the settings row to set the label, experiment, marker size and, for a repeat run, the map to '
            'relocalize against.\n'
            '5. Press Start, hold still about 5 s, then walk. Markers seen are outlined with their IDs. Over a '
            'floor checkpoint, point the camera straight down and tap Checkpoint. The map icon shows the live map.\n'
            '6. Press Stop. Folder icon → the session: IMU alignment, Optimize (mode, markers, survey to evaluate '
            'against), then Map and Results. Save map makes the room map for repeat runs.\n'
            '7. The heart icon shows diagnostics (rates, markers in view, timing). Sessions and results are also in '
            'the Files app under VSLAM; Export and the share icons send them.',
          ),
        ),
        actions: [TextButton(onPressed: () => Navigator.pop(context), child: const Text('Got it'))],
      ),
    );
  }
}

/// The settings of the next recording (tap to edit), or what is being
/// recorded right now.
class _RecordingBar extends StatelessWidget {
  const _RecordingBar();

  @override
  Widget build(BuildContext context) {
    final session = context.watch<SessionController>();
    final s = session.settings;
    final theme = Theme.of(context);
    final String text;
    if (session.isRunning) {
      text = session.store == null
          ? 'Recording (not saved: no storage)'
          : 'Recording "${s.label}": ${session.recordedFrames} frames saved';
    } else if (session.isSaving) {
      text = 'Finishing files…';
    } else {
      text = '${s.label} · ${s.experiment.label} · marker ${(s.markerSideM * 100).toStringAsFixed(1)} cm';
    }
    return Material(
      color: theme.colorScheme.surfaceContainerHighest,
      borderRadius: BorderRadius.circular(12),
      child: InkWell(
        borderRadius: BorderRadius.circular(12),
        onTap: session.isRunning || session.isSaving
            ? null
            : () async {
                final store = session.store;
                final maps = store == null ? const <String>[] : MapStore(store.root).listSync();
                final updated = await RecordingSettingsSheet.show(context, s, maps: maps);
                if (updated != null) await session.updateSettings(updated);
              },
        child: Padding(
          padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
          child: Row(
            children: [
              Icon(
                session.isRunning ? Icons.fiber_manual_record : Icons.tune,
                size: 18,
                color: session.isRunning ? theme.colorScheme.error : theme.colorScheme.onSurfaceVariant,
              ),
              const SizedBox(width: 8),
              Expanded(
                child: Text(text, style: theme.textTheme.bodyMedium, maxLines: 1, overflow: TextOverflow.ellipsis),
              ),
              if (session.isRunning && session.store != null)
                TextButton.icon(
                  icon: const Icon(Icons.flag_outlined, size: 18),
                  label: Text('Checkpoint${session.checkpointMarks.isEmpty ? '' : ' (${session.checkpointMarks.length})'}'),
                  onPressed: () => _markCheckpoint(context, session),
                ),
              if (!session.isRunning && !session.isSaving)
                Icon(
                  Icons.edit_outlined,
                  size: 18,
                  color: theme.colorScheme.onSurfaceVariant,
                  semanticLabel: 'Recording settings',
                ),
            ],
          ),
        ),
      ),
    );
  }
}

/// Asks which floor checkpoint the camera is over and marks it (WP8).
Future<void> _markCheckpoint(BuildContext context, SessionController session) async {
  final store = session.store;
  final names = store == null ? const <String>[] : GroundTruthStore(store.root).checkpointNamesSync();
  final name = await showDialog<String>(context: context, builder: (_) => _CheckpointDialog(names: names));
  if (name == null || !context.mounted) return;
  final error = await session.markCheckpoint(name);
  if (!context.mounted) return;
  ScaffoldMessenger.of(context).showSnackBar(
    SnackBar(content: Text(error ?? 'Checkpoint $name marked'), duration: const Duration(seconds: 2)),
  );
}

class _CheckpointDialog extends StatefulWidget {
  const _CheckpointDialog({required this.names});

  final List<String> names;

  @override
  State<_CheckpointDialog> createState() => _CheckpointDialogState();
}

class _CheckpointDialogState extends State<_CheckpointDialog> {
  final _text = TextEditingController();

  @override
  void dispose() {
    _text.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return AlertDialog(
      title: const Text('Over which checkpoint?'),
      content: Column(
        mainAxisSize: MainAxisSize.min,
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          const Text('Camera pointing straight down, the tape cross in the middle of the view.'),
          const SizedBox(height: 8),
          if (widget.names.isNotEmpty)
            Wrap(
              spacing: 8,
              children: [
                for (final n in widget.names) ActionChip(label: Text(n), onPressed: () => Navigator.pop(context, n)),
              ],
            ),
          TextField(controller: _text, decoration: const InputDecoration(labelText: 'Other name')),
        ],
      ),
      actions: [
        TextButton(onPressed: () => Navigator.pop(context), child: const Text('Cancel')),
        FilledButton(
          onPressed: () => Navigator.pop(context, _text.text.trim().isEmpty ? null : _text.text.trim()),
          child: const Text('Mark'),
        ),
      ],
    );
  }
}

/// Live relocalization against the map chosen in the recording settings:
/// one line under the recording bar, hidden when no map is chosen.
class _RelocalizationLine extends StatelessWidget {
  const _RelocalizationLine();

  @override
  Widget build(BuildContext context) {
    final LiveRelocalization reloc;
    try {
      reloc = context.watch<LiveRelocalization>();
    } on ProviderNotFoundException {
      return const SizedBox.shrink();
    }
    final text = reloc.status;
    if (text == null) return const SizedBox.shrink();
    final theme = Theme.of(context);
    final located = reloc.relocalizer?.fix != null;
    return Padding(
      padding: const EdgeInsets.only(top: 4),
      child: Row(
        children: [
          Icon(
            located ? Icons.my_location : Icons.location_searching,
            size: 16,
            color: located ? theme.colorScheme.primary : theme.colorScheme.onSurfaceVariant,
          ),
          const SizedBox(width: 6),
          Expanded(child: Text(text, style: theme.textTheme.bodySmall, maxLines: 2, overflow: TextOverflow.ellipsis)),
        ],
      ),
    );
  }
}
