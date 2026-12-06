import 'dart:io';

import 'package:flutter/material.dart';
import 'package:share_plus/share_plus.dart';

import '../dataset/session_files.dart';
import '../evaluation/session_metrics.dart';

/// The results screen (spec WP8): the metrics of the latest Optimize run of
/// a session, per trajectory (optimized, ARKit only, IMU only), and a table
/// comparing every run of the session from `results/metrics.csv`. Share
/// sends the CSV and JSON.
class ResultsScreen extends StatefulWidget {
  const ResultsScreen({super.key, required this.session, required this.title});

  final Directory session;
  final String title;

  @override
  State<ResultsScreen> createState() => _ResultsScreenState();
}

/// Metres as centimetres, e.g. `3.4 cm`.
String fmtCm(num? m) => m == null ? '–' : '${(m * 100).toStringAsFixed(1)} cm';

String fmtNum(num? v, String unit, [int digits = 1]) => v == null ? '–' : '${v.toStringAsFixed(digits)}$unit';

class _ResultsScreenState extends State<ResultsScreen> {
  late final Map<String, dynamic>? _latest = readLatestMetricsSync(widget.session);
  late final List<RunComparison> _runs = compareRuns(readMetricsCsvSync(widget.session));

  Future<void> _share(Rect origin) async {
    final dir = '${widget.session.path}/${SessionFiles.results}';
    final files = [
      for (final name in [metricsCsvFile, metricsFile])
        if (File('$dir/$name').existsSync()) XFile('$dir/$name'),
    ];
    if (files.isEmpty) return;
    await SharePlus.instance.share(ShareParams(files: files, sharePositionOrigin: origin));
  }

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    final small = theme.textTheme.bodySmall?.copyWith(color: theme.colorScheme.onSurfaceVariant);
    final m = _latest;
    return Scaffold(
      appBar: AppBar(
        title: Text('Results · ${widget.title}'),
        actions: [
          Builder(
            builder: (context) => IconButton(
              icon: const Icon(Icons.ios_share),
              tooltip: 'Share metrics',
              onPressed: m == null
                  ? null
                  : () {
                      final box = context.findRenderObject() as RenderBox?;
                      _share(box == null ? Rect.zero : box.localToGlobal(Offset.zero) & box.size);
                    },
            ),
          ),
        ],
      ),
      body: m == null
          ? const Center(
              child: Padding(
                padding: EdgeInsets.all(24),
                child: Text('No results yet. Press Optimize on this session first.', textAlign: TextAlign.center),
              ),
            )
          : ListView(
              padding: const EdgeInsets.all(16),
              children: [
                Text('Latest run', style: theme.textTheme.titleMedium),
                const SizedBox(height: 4),
                Text(m['label'] as String, style: theme.textTheme.bodyLarge),
                Text(
                  m['ground_truth'] == null
                      ? 'No ground truth: drift and timing only.'
                      : 'Ground truth ${m['ground_truth']}: ${m['alignment']}. '
                          '${m['checkpoint_visits']} checkpoint visits marked.',
                  style: small,
                ),
                const SizedBox(height: 12),
                _trajectoryTable(m, theme),
                const SizedBox(height: 12),
                ..._summaryLines(m).map((l) => Padding(
                      padding: const EdgeInsets.symmetric(vertical: 2),
                      child: Row(
                        crossAxisAlignment: CrossAxisAlignment.start,
                        children: [
                          SizedBox(width: 150, child: Text(l.$1, style: small)),
                          Expanded(child: Text(l.$2)),
                        ],
                      ),
                    )),
                const SizedBox(height: 20),
                Text('All runs of this session (${_runs.length})', style: theme.textTheme.titleMedium),
                const SizedBox(height: 4),
                Text('Optimized vs ARKit only. Drift: start–end gap per metre walked (closed loops).', style: small),
                const SizedBox(height: 8),
                _comparisonTable(),
              ],
            ),
    );
  }

  Widget _trajectoryTable(Map<String, dynamic> m, ThemeData theme) {
    const names = {'optimized': 'Optimized', 'arkit': 'ARKit only', 'imu': 'IMU only'};
    final trajs = (m['trajectories'] as List).cast<Map<String, dynamic>>();
    return SingleChildScrollView(
      scrollDirection: Axis.horizontal,
      child: DataTable(
        columnSpacing: 16,
        headingRowHeight: 36,
        dataRowMinHeight: 32,
        dataRowMaxHeight: 40,
        columns: const [
          DataColumn(label: Text('Trajectory')),
          DataColumn(label: Text('Length'), numeric: true),
          DataColumn(label: Text('End gap'), numeric: true),
          DataColumn(label: Text('Drift'), numeric: true),
          DataColumn(label: Text('Checkpoint RMS'), numeric: true),
          DataColumn(label: Text('Heading mean'), numeric: true),
        ],
        rows: [
          for (final t in trajs)
            DataRow(cells: [
              DataCell(Text(names[t['name']] ?? '${t['name']}')),
              DataCell(Text(fmtNum(t['length_m'] as num?, ' m', 2))),
              DataCell(Text(fmtCm((t['endpoint'] as Map?)?['gap_m'] as num?))),
              DataCell(Text(fmtNum(_pct((t['endpoint'] as Map?)?['per_metre'] as num?), ' %', 2))),
              DataCell(Text(fmtCm((t['checkpoint_error_m'] as Map?)?['rms'] as num?))),
              DataCell(Text(fmtNum((t['heading_error_deg'] as Map?)?['mean'] as num?, '°', 2))),
            ]),
        ],
      ),
    );
  }

  static num? _pct(num? f) => f == null || !f.isFinite ? null : f * 100;

  List<(String, String)> _summaryLines(Map<String, dynamic> m) {
    final mp = m['marker_position_error_m'] as Map?;
    final mo = m['marker_orientation_error_deg'] as Map?;
    final loop = m['loop_closure_residual_m'] as Map?;
    final fix = m['first_fix'] as Map?;
    final rate = m['detection_rate'] as num?;
    return [
      ('Mode', '${m['mode']}'),
      if (mp != null)
        ('Marker error', '${fmtCm(mp['mean'] as num)} mean, ${fmtCm(mp['max'] as num)} max (${mp['n']} markers)'),
      if (mo != null) ('Marker orientation', '${fmtNum(mo['mean'] as num, '°', 2)} mean, ${fmtNum(mo['max'] as num, '°', 2)} max'),
      (
        'Loop closures',
        loop == null ? 'none' : '${loop['n']}, residual ${fmtCm(loop['mean'] as num)} mean, ${fmtCm(loop['max'] as num)} max',
      ),
      if (fix != null) ('First fix', '${fmtNum(fix['from_first_frame_s'] as num?, ' s')} after the first frame'),
      if (m['shift_at_fix_m'] case final num s) ('Shift at first fix', fmtCm(s)),
      if ((m['marker_gaps'] as List?)?.cast<Map<String, dynamic>>() case final gaps? when gaps.isNotEmpty)
        (
          'Without markers',
          'longest ${fmtNum(gaps.first['duration_s'] as num, ' s')} over ${fmtNum(gaps.first['distance_m'] as num, ' m', 2)}; '
              '${gaps.length} stretch${gaps.length == 1 ? '' : 'es'} of 1 s or more',
        ),
      if (m['detections_rejected'] case final num r) ('Rejected detections', '${r.toInt()}'),
      if (rate != null)
        ('Detection', '${fmtNum(rate * 100, ' %')} of frames with a marker, ${fmtNum(m['detect_ms_mean'] as num?, ' ms')} per frame'),
      ('Optimization', '${fmtNum(m['optimization_ms'] as num, ' ms', 0)}, ${m['iterations']} iterations, ${m['gated']} gated'),
      if (m['tracking_lost_rate_pct'] case final num t) ('Tracking lost', '${fmtNum(t, ' %')} of frames'),
      if (m['detection_rejection_rate_pct'] case final num d) ('Detections refused', '${fmtNum(d, ' %')} of all detections'),
      if (m['resources_recording'] case final Map<String, dynamic> u) ('While recording', _usage(u)),
      if (m['resources_processing'] case final Map<String, dynamic> u) ('While processing', _usage(u)),
    ];
  }

  static String _usage(Map<String, dynamic> u) {
    final bat = u['battery_used_pct'] as num?;
    final perH = u['battery_pct_per_hour'] as num?;
    return 'memory ${fmtNum(u['memory_peak_mb'] as num?, ' MB', 0)} peak, ${fmtNum(u['memory_mean_mb'] as num?, ' MB', 0)} mean; '
        '${bat == null ? 'battery not measured (charging)' : 'battery −${fmtNum(bat, ' %', 0)}'}'
        '${perH == null ? '' : ' (${fmtNum(perH, ' %/h', 0)})'} in ${fmtNum(u['duration_s'] as num?, ' s', 0)}; '
        'thermal ${u['thermal_max_name']}';
  }

  Widget _comparisonTable() {
    DataCell cm(RunComparison r, String key) => DataCell(Text(fmtCm(r[key])));
    DataCell pct(RunComparison r, String key) => DataCell(Text(fmtNum(r[key], ' %', 2)));
    return SingleChildScrollView(
      scrollDirection: Axis.horizontal,
      child: DataTable(
        columnSpacing: 14,
        headingRowHeight: 36,
        dataRowMinHeight: 32,
        dataRowMaxHeight: 40,
        columns: const [
          DataColumn(label: Text('Run')),
          DataColumn(label: Text('Checkpoint RMS'), numeric: true),
          DataColumn(label: Text('ARKit'), numeric: true),
          DataColumn(label: Text('Drift'), numeric: true),
          DataColumn(label: Text('ARKit'), numeric: true),
          DataColumn(label: Text('Marker error'), numeric: true),
          DataColumn(label: Text('Time'), numeric: true),
        ],
        rows: [
          for (final r in _runs)
            DataRow(cells: [
              DataCell(Text(r.label)),
              cm(r, 'checkpoint_error_rms/optimized'),
              cm(r, 'checkpoint_error_rms/arkit'),
              pct(r, 'drift_per_metre/optimized'),
              pct(r, 'drift_per_metre/arkit'),
              cm(r, 'marker_position_error_mean/optimized'),
              DataCell(Text(fmtNum(r['optimization_time/optimized'], ' ms', 0))),
            ]),
        ],
      ),
    );
  }
}
