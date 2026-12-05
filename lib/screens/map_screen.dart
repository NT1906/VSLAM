import 'dart:io';

import 'package:flutter/material.dart';
import 'package:provider/provider.dart';

import '../mapping/map_view_data.dart';
import '../services/live_mapping.dart';
import '../widgets/map_painter.dart';

/// The map of a processed session (spec WP7), read from its result files.
class MapScreen extends StatefulWidget {
  const MapScreen({super.key, required this.session, this.title});

  final Directory session;
  final String? title;

  @override
  State<MapScreen> createState() => _MapScreenState();
}

class _MapScreenState extends State<MapScreen> {
  late final Future<MapViewData> _data = loadSessionMap(widget.session, title: widget.title);

  @override
  Widget build(BuildContext context) {
    return Scaffold(
      appBar: AppBar(title: Text(widget.title ?? 'Map')),
      body: SafeArea(
        child: FutureBuilder<MapViewData>(
          future: _data,
          builder: (context, snap) {
            if (snap.hasError) {
              return Center(child: Padding(padding: const EdgeInsets.all(24), child: Text('${snap.error}')));
            }
            final d = snap.data;
            if (d == null) return const Center(child: CircularProgressIndicator());
            return MapPanel(data: d);
          },
        ),
      ),
    );
  }
}

/// The live map during a recording: the incremental pose graph (or the
/// relocalized track when a map was chosen), refitting as it grows until
/// the person zooms or pans.
class LiveMapScreen extends StatelessWidget {
  const LiveMapScreen({super.key});

  @override
  Widget build(BuildContext context) {
    final live = context.watch<LiveMapping>();
    final data = live.mapData;
    return Scaffold(
      appBar: AppBar(title: Text(data.title)),
      body: SafeArea(child: MapPanel(data: data, follow: true)),
    );
  }
}

/// Layer switches, the map, and the notes under it. Used by the session
/// map and the live map.
class MapPanel extends StatefulWidget {
  const MapPanel({super.key, required this.data, this.follow = false});

  final MapViewData data;
  final bool follow;

  @override
  State<MapPanel> createState() => _MapPanelState();
}

class _MapPanelState extends State<MapPanel> {
  // IMU dead reckoning diverges to tens of metres and would shrink
  // everything else, so it starts hidden.
  final Set<MapLayerKind> _visible = {MapLayerKind.optimized, MapLayerKind.arkit, MapLayerKind.live};
  final _map = GlobalKey<MapViewState>();

  @override
  Widget build(BuildContext context) {
    final d = widget.data;
    final theme = Theme.of(context);
    final small = theme.textTheme.bodySmall;
    return Column(
      crossAxisAlignment: CrossAxisAlignment.stretch,
      children: [
        Padding(
          padding: const EdgeInsets.fromLTRB(12, 8, 12, 4),
          child: Wrap(
            spacing: 8,
            runSpacing: 4,
            crossAxisAlignment: WrapCrossAlignment.center,
            children: [
              for (final l in d.layers)
                FilterChip(
                  avatar: Container(width: 14, height: 3, color: layerColor(l.kind, theme.colorScheme)),
                  label: Text('${l.kind.label} · ${l.lengthM.toStringAsFixed(2)} m'),
                  selected: _visible.contains(l.kind),
                  showCheckmark: false,
                  onSelected: (on) => setState(() => on ? _visible.add(l.kind) : _visible.remove(l.kind)),
                ),
              IconButton(
                tooltip: 'Fit all',
                icon: const Icon(Icons.fit_screen_outlined),
                onPressed: () => _map.currentState?.fitAll(),
              ),
            ],
          ),
        ),
        Expanded(
          child: Container(
            margin: const EdgeInsets.symmetric(horizontal: 12),
            decoration: BoxDecoration(
              border: Border.all(color: theme.colorScheme.outlineVariant),
              borderRadius: BorderRadius.circular(8),
            ),
            clipBehavior: Clip.antiAlias,
            child: MapView(
              key: _map,
              data: d,
              visible: {..._visible},
              follow: widget.follow,
              onMarkerTap: (m) => showMarkerSheet(context, m),
            ),
          ),
        ),
        Padding(
          padding: const EdgeInsets.fromLTRB(12, 6, 12, 10),
          child: Column(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              Text('${d.markers.length} marker${d.markers.length == 1 ? '' : 's'} · tap one for its pose · pinch to zoom, drag to pan, double-tap to fit',
                  style: small),
              for (final n in d.notes) Text(n, style: small),
              Text(d.frame, style: small?.copyWith(color: theme.colorScheme.onSurfaceVariant), maxLines: 3),
            ],
          ),
        ),
      ],
    );
  }
}

/// Pose and observation counts of one marker.
Future<void> showMarkerSheet(BuildContext context, MapMarkerInfo m) {
  final t = m.wTm.translation;
  final f = m.facing;
  final rows = <(String, String)>[
    ('Position', 'x ${t.x.toStringAsFixed(3)}  y ${t.y.toStringAsFixed(3)}  z ${t.z.toStringAsFixed(3)} m'),
    ('Facing', f == null ? 'nearly flat (normal within 11° of vertical)' : '${(f * 180 / 3.141592653589793).toStringAsFixed(1)}° from +x toward +y'),
    ('Normal', '${m.normalElevationDeg.toStringAsFixed(1)}° above horizontal'),
    if (m.acceptedObservations != null) ('Seen', '${m.acceptedObservations} accepted detections'),
    if (m.keyframeObservations != null) ('In keyframes', '${m.keyframeObservations} observations (marker factors)'),
  ];
  return showModalBottomSheet<void>(
    context: context,
    showDragHandle: true,
    builder: (context) {
      final theme = Theme.of(context);
      return Padding(
        padding: const EdgeInsets.fromLTRB(16, 0, 16, 24),
        child: Column(
          mainAxisSize: MainAxisSize.min,
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Text('Marker ID ${m.id}', style: theme.textTheme.titleMedium),
            const SizedBox(height: 8),
            for (final (label, value) in rows)
              Padding(
                padding: const EdgeInsets.symmetric(vertical: 2),
                child: Row(
                  crossAxisAlignment: CrossAxisAlignment.start,
                  children: [
                    SizedBox(width: 100, child: Text(label, style: theme.textTheme.labelMedium)),
                    Expanded(child: Text(value, style: theme.textTheme.bodySmall)),
                  ],
                ),
              ),
          ],
        ),
      );
    },
  );
}
