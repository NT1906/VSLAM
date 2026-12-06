import 'package:flutter/material.dart';
import 'package:provider/provider.dart';
import 'package:vector_math/vector_math_64.dart' show Vector3;

import '../dataset/session_store.dart';
import '../services/imu_service.dart';
import '../services/latest_results.dart';
import '../services/live_mapping.dart';
import '../services/resource_monitor.dart';
import '../services/session_controller.dart';
import '../slam/slam_service.dart';
import 'periodic_rebuild.dart';

/// Detailed camera, IMU, marker and estimator status for the person running
/// the test (spec WP7: rates, markers in view, time offset, last
/// optimization time, iterations and final cost).
class DiagnosticsPanel extends StatefulWidget {
  const DiagnosticsPanel({super.key});

  @override
  State<DiagnosticsPanel> createState() => _DiagnosticsPanelState();
}

class _DiagnosticsPanelState extends State<DiagnosticsPanel> {
  LatestResult? _alignment;
  LatestResult? _optimization;
  ResourceSample? _usage;
  bool _sampling = false;

  /// Reads memory and power once per rebuild (the panel rebuilds about once
  /// a second); the answer shows on the next rebuild.
  void _sampleUsage() {
    if (_sampling) return;
    _sampling = true;
    platformResources().then((m) {
      _usage = ResourceSample.fromPlatform(m, 0);
      _sampling = false;
    });
  }

  @override
  void initState() {
    super.initState();
    final store = _read<SessionStore?>(context);
    if (store != null) {
      _alignment = latestAlignment(store);
      _optimization = latestOptimization(store);
    }
  }

  static T? _read<T>(BuildContext context) {
    try {
      return context.read<T>();
    } on ProviderNotFoundException {
      return null;
    }
  }

  @override
  Widget build(BuildContext context) {
    return PeriodicRebuild(
      builder: (context) {
        final slam = context.read<SlamService>();
        final imu = context.read<ImuService>();
        final session = context.read<SessionController>();
        final live = _read<LiveMapping>(context);
        _sampleUsage();
        final k = slam.lastIntrinsics;
        String f(double? v, [int d = 1]) => v == null ? '—' : v.toStringAsFixed(d);
        String vec(Vector3? v) => v == null ? '—' : '(${f(v.x, 2)}, ${f(v.y, 2)}, ${f(v.z, 2)})';

        final rows = <(String, String)>[
          (
            'AR session',
            switch (slam.availability) {
              ArAvailability.checking => 'checking…',
              ArAvailability.supported => slam.cameraGranted ? 'supported' : 'camera permission needed',
              ArAvailability.needsInstall => 'needs Google Play Services for AR',
              ArAvailability.unsupported => 'not supported on this device',
            },
          ),
          ('Tracking', '${slam.trackingState.name}${slam.trackingReason == null ? '' : ' (${slam.trackingReason})'}'),
          ('Frames', '${f(slam.frameHz)} Hz in (requested ${f(slam.frameRate, 0)} Hz)'),
          ('Image', k == null ? '—' : '${k.width}×${k.height}, AR SDK intrinsics'),
          if (k != null) ('Intrinsics', 'fx ${f(k.fx)} fy ${f(k.fy)} cx ${f(k.cx)} cy ${f(k.cy)}'),
          ('Accelerometer', '${f(imu.accelerometerHz, 0)} Hz, ${imu.accelerometerSamples} samples'),
          ('  latest', '${vec(imu.lastAccel?.value)} m/s²'),
          ('Gyroscope', '${f(imu.gyroscopeHz, 0)} Hz, ${imu.gyroscopeSamples} samples'),
          ('  latest', '${vec(imu.lastGyro?.value)} rad/s'),
          (
            'Recording',
            session.isRunning
                ? 'running, ${session.poses} AR poses, ${session.recordedFrames} frames saved'
                : 'stopped',
          ),
          if (live != null) ...[
            ('Markers in view', _markersInView(live)),
            (
              'Detection',
              live.detectedFrames == 0
                  ? 'no frame detected yet'
                  : '${f(live.detectionHz)} Hz, last ${f(live.lastDetectMs, 0)} ms per frame',
            ),
            ('Live graph', _liveGraph(live)),
          ],
          ('Memory', _usage?.memoryMb == null ? '—' : '${f(_usage!.memoryMb, 0)} MB (app footprint)'),
          (
            'Power',
            _usage == null
                ? '—'
                : 'battery ${_usage!.battery == null ? '—' : '${(_usage!.battery! * 100).round()} %'}'
                    '${_usage!.charging ? ', charging' : ''}, thermal ${ResourceSummary.thermalName(_usage!.thermal)}'
                    '${_usage!.lowPower ? ', Low Power Mode' : ''}',
          ),
          if (session.lastResources case final u?) ('Last recording', _usageText(u)),
          ('Time offset', _offset()),
          ('Last Optimize', _lastOptimize()),
          ('Device', '${session.device.model}, ${session.device.os}'),
          if (slam.error != null) ('AR error', slam.error!),
          if (imu.error != null) ('IMU error', imu.error!),
        ];
        final theme = Theme.of(context);
        return Card(
          margin: EdgeInsets.zero,
          child: Padding(
            padding: const EdgeInsets.all(10),
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                for (final (label, value) in rows)
                  Padding(
                    padding: const EdgeInsets.symmetric(vertical: 1.5),
                    child: Row(
                      crossAxisAlignment: CrossAxisAlignment.start,
                      children: [
                        SizedBox(
                          width: 104,
                          child: Text(
                            label,
                            style: theme.textTheme.labelMedium?.copyWith(color: theme.colorScheme.onSurfaceVariant),
                          ),
                        ),
                        Expanded(child: Text(value, style: theme.textTheme.bodySmall)),
                      ],
                    ),
                  ),
                const SizedBox(height: 4),
                Text(
                  'Camera frames, ARKit poses and IMU samples are timestamped on one clock (boot time). '
                  'The residual camera–IMU delay is estimated from a recording in the calibration step.',
                  style: theme.textTheme.bodySmall,
                ),
              ],
            ),
          ),
        );
      },
    );
  }

  static String _markersInView(LiveMapping live) {
    final ms = live.lastMarkers;
    if (live.detectedFrames == 0) return '—';
    if (ms.isEmpty) return 'none';
    final ok = [for (final m in ms) if (m.accepted) m.id];
    final bad = [for (final m in ms) if (!m.accepted) '${m.id} (${m.statusCode})'];
    return [
      if (ok.isNotEmpty) 'accepted ${ok.join(', ')}',
      if (bad.isNotEmpty) 'rejected ${bad.join(', ')}',
    ].join('; ');
  }

  static String _liveGraph(LiveMapping live) {
    final m = live.mapper;
    final inc = m?.mapper;
    if (m == null || inc == null) return 'starts with a recording';
    final last = inc.lastSolve;
    String n(int c, String w) => '$c $w${c == 1 ? '' : 's'}';
    return '${m.keyframes.length} keyframes, ${n(inc.markers.length, 'marker')}, ${n(inc.loopClosures.length, 'loop closure')}; '
        '${last == null ? 'no re-optimization yet' : 'last re-optimization ${last.elapsedMs.toStringAsFixed(0)} ms, '
            '${last.iterations} iterations, final cost ${last.finalCost.toStringAsFixed(1)}'}';
  }

  static String _usageText(ResourceSummary u) {
    final peak = u.peakMemoryMb == null ? '—' : '${u.peakMemoryMb!.toStringAsFixed(0)} MB';
    final bat = u.batteryUsedPct == null ? 'battery not measured (charging)' : 'battery −${u.batteryUsedPct!.toStringAsFixed(0)} %';
    return 'peak memory $peak, $bat in ${u.durationS.toStringAsFixed(0)} s, thermal ${ResourceSummary.thermalName(u.thermalMax)}';
  }

  String _offset() {
    final a = _alignment;
    if (a == null) return 'not measured (session screen → IMU alignment)';
    final us = (a.json['offset_us'] as num?)?.toDouble();
    return '${us == null ? '—' : (us / 1000).toStringAsFixed(1)} ms, from ${a.session}';
  }

  String _lastOptimize() {
    final o = _optimization;
    if (o == null) return 'none yet';
    final j = o.json;
    return '${(j['elapsed_ms'] as num?)?.toStringAsFixed(0) ?? '—'} ms, ${j['iterations']} iterations, '
        'final cost ${(j['final_cost'] as num?)?.toStringAsFixed(1) ?? '—'} (${j['mode']}, ${o.session})';
  }
}
