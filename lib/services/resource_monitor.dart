import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/services.dart';

/// One reading of the app's memory and the phone's power state.
class ResourceSample {
  const ResourceSample({
    required this.tS,
    this.memoryMb,
    this.battery,
    this.charging = false,
    this.thermal = 0,
    this.lowPower = false,
  });

  /// Seconds since the monitor started.
  final double tS;

  /// App memory footprint (phys_footprint), MB; null when unknown.
  final double? memoryMb;

  /// Battery level 0–1; null when unknown (simulator).
  final double? battery;
  final bool charging;

  /// 0 nominal, 1 fair, 2 serious, 3 critical.
  final int thermal;
  final bool lowPower;

  /// Parses the native `resources` answer, taken at [tS].
  static ResourceSample? fromPlatform(Map<Object?, Object?>? m, double tS) {
    if (m == null) return null;
    final mem = (m['memory_mb'] as num?)?.toDouble();
    final bat = (m['battery'] as num?)?.toDouble();
    return ResourceSample(
      tS: tS,
      memoryMb: mem == null || mem < 0 ? null : mem,
      battery: bat == null || bat < 0 ? null : bat,
      charging: m['charging'] == true,
      thermal: (m['thermal'] as num?)?.toInt() ?? 0,
      lowPower: m['low_power'] == true,
    );
  }
}

/// Memory and power use over one activity (a recording or a processing
/// run), summarized from periodic samples.
class ResourceSummary {
  const ResourceSummary({
    required this.durationS,
    required this.samples,
    this.peakMemoryMb,
    this.meanMemoryMb,
    this.batteryStart,
    this.batteryEnd,
    this.charging = false,
    this.thermalMax = 0,
    this.lowPower = false,
  });

  final double durationS;
  final int samples;
  final double? peakMemoryMb;
  final double? meanMemoryMb;

  /// Battery level 0–1 at the first and last sample.
  final double? batteryStart;
  final double? batteryEnd;

  /// True when the phone was charging at any sample (battery use is then
  /// not meaningful).
  final bool charging;
  final int thermalMax;
  final bool lowPower;

  /// Battery used, percentage points (1 % steps on iOS); null when unknown
  /// or charging.
  double? get batteryUsedPct {
    final a = batteryStart, b = batteryEnd;
    if (a == null || b == null || charging) return null;
    return math.max(0, (a - b) * 100);
  }

  /// Battery used per hour at this rate, %/h. iOS reports the level in
  /// 1 % steps, so a short activity resolves only about 1 % over its
  /// duration; null for activities under 60 s.
  double? get batteryPctPerHour {
    final used = batteryUsedPct;
    if (used == null || durationS < 60) return null;
    return used / (durationS / 3600);
  }

  static String thermalName(int t) => switch (t) { 0 => 'nominal', 1 => 'fair', 2 => 'serious', _ => 'critical' };

  /// Summary of [samples] (in time order); null when there are none.
  static ResourceSummary? of(List<ResourceSample> samples) {
    if (samples.isEmpty) return null;
    final mem = [for (final s in samples) if (s.memoryMb != null) s.memoryMb!];
    final bat = [for (final s in samples) if (s.battery != null) s.battery!];
    return ResourceSummary(
      durationS: samples.last.tS - samples.first.tS,
      samples: samples.length,
      peakMemoryMb: mem.isEmpty ? null : mem.reduce(math.max),
      meanMemoryMb: mem.isEmpty ? null : mem.reduce((a, b) => a + b) / mem.length,
      batteryStart: bat.isEmpty ? null : bat.first,
      batteryEnd: bat.isEmpty ? null : bat.last,
      charging: samples.any((s) => s.charging),
      thermalMax: samples.map((s) => s.thermal).reduce(math.max),
      lowPower: samples.any((s) => s.lowPower),
    );
  }

  Map<String, dynamic> toJson() => {
        'duration_s': durationS,
        'samples': samples,
        'memory_peak_mb': peakMemoryMb,
        'memory_mean_mb': meanMemoryMb,
        'battery_start': batteryStart,
        'battery_end': batteryEnd,
        'battery_used_pct': batteryUsedPct,
        'battery_pct_per_hour': batteryPctPerHour,
        'charging': charging,
        'thermal_max': thermalMax,
        'thermal_max_name': thermalName(thermalMax),
        'low_power_mode': lowPower,
      };

  static ResourceSummary fromJson(Map<String, dynamic> j) => ResourceSummary(
        durationS: (j['duration_s'] as num?)?.toDouble() ?? 0,
        samples: (j['samples'] as num?)?.toInt() ?? 0,
        peakMemoryMb: (j['memory_peak_mb'] as num?)?.toDouble(),
        meanMemoryMb: (j['memory_mean_mb'] as num?)?.toDouble(),
        batteryStart: (j['battery_start'] as num?)?.toDouble(),
        batteryEnd: (j['battery_end'] as num?)?.toDouble(),
        charging: j['charging'] == true,
        thermalMax: (j['thermal_max'] as num?)?.toInt() ?? 0,
        lowPower: j['low_power_mode'] == true,
      );
}

/// Reads one resource sample; null when there is no native side.
typedef ResourceSampler = Future<Map<Object?, Object?>?> Function();

/// The native `resources` call on the `vslam/ar` channel; null in tests and
/// on platforms without the plugin.
Future<Map<Object?, Object?>?> platformResources() async {
  try {
    return await const MethodChannel('vslam/ar').invokeMethod<Map<Object?, Object?>>('resources');
  } on MissingPluginException {
    return null;
  } on PlatformException {
    return null;
  }
}

/// Samples memory and power once a second between [start] and [stop]
/// (handout section 9: memory and power use of the embedded
/// implementation).
class ResourceMonitor {
  ResourceMonitor({ResourceSampler? sampler, this.interval = const Duration(seconds: 1)})
      : _sampler = sampler ?? platformResources;

  final ResourceSampler _sampler;
  final Duration interval;
  final List<ResourceSample> _samples = [];
  final Stopwatch _clock = Stopwatch();
  Timer? _timer;
  bool _busy = false;

  bool get isRunning => _timer != null;

  /// The latest sample, or null.
  ResourceSample? get latest => _samples.isEmpty ? null : _samples.last;

  void start() {
    stopTimer();
    _samples.clear();
    _clock
      ..reset()
      ..start();
    _sample();
    _timer = Timer.periodic(interval, (_) => _sample());
  }

  Future<void> _sample() async {
    if (_busy) return;
    _busy = true;
    try {
      final s = ResourceSample.fromPlatform(await _sampler(), _clock.elapsedMicroseconds / 1e6);
      if (s != null) _samples.add(s);
    } finally {
      _busy = false;
    }
  }

  /// Cancels the timer without a final sample (dispose).
  void stopTimer() {
    _timer?.cancel();
    _timer = null;
  }

  /// Takes a final sample and returns the summary (null when the native
  /// side answered nothing).
  Future<ResourceSummary?> stop() async {
    if (_timer == null) return null;
    stopTimer();
    while (_busy) {
      await Future<void>.delayed(const Duration(milliseconds: 5));
    }
    await _sample();
    _clock.stop();
    return ResourceSummary.of(List.of(_samples));
  }
}

/// `resources.json` of a session: `{"recording": summary}`.
Future<void> writeRecordingResources(Directory session, String file, ResourceSummary s) async {
  await File('${session.path}/$file').writeAsString(const JsonEncoder.withIndent('  ').convert({'recording': s.toJson()}));
}

/// The recording summary in [session]'s `resources.json`, or null.
ResourceSummary? readRecordingResourcesSync(Directory session, String file) {
  final f = File('${session.path}/$file');
  if (!f.existsSync()) return null;
  final j = jsonDecode(f.readAsStringSync());
  final r = j is Map<String, dynamic> ? j['recording'] : null;
  return r is Map<String, dynamic> ? ResourceSummary.fromJson(r) : null;
}
