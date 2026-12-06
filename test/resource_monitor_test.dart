import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:vslam/services/resource_monitor.dart';

void main() {
  test('summary: peak and mean memory, battery used and per hour, thermal', () {
    final s = ResourceSummary.of([
      const ResourceSample(tS: 0, memoryMb: 200, battery: 0.80, thermal: 0),
      const ResourceSample(tS: 60, memoryMb: 260, battery: 0.79, thermal: 1),
      const ResourceSample(tS: 120, memoryMb: 230, battery: 0.78, thermal: 0),
    ])!;
    expect(s.durationS, 120);
    expect(s.peakMemoryMb, 260);
    expect(s.meanMemoryMb, closeTo(230, 1e-9));
    expect(s.batteryUsedPct, closeTo(2, 1e-9));
    expect(s.batteryPctPerHour, closeTo(60, 1e-9));
    expect(s.thermalMax, 1);
    expect(s.toJson()['thermal_max_name'], 'fair');
  });

  test('battery use is not reported while charging or for short runs', () {
    final charging = ResourceSummary.of([
      const ResourceSample(tS: 0, battery: 0.5, charging: true),
      const ResourceSample(tS: 120, battery: 0.6, charging: true),
    ])!;
    expect(charging.batteryUsedPct, isNull);
    final short = ResourceSummary.of([
      const ResourceSample(tS: 0, battery: 0.5),
      const ResourceSample(tS: 20, battery: 0.5),
    ])!;
    expect(short.batteryUsedPct, 0);
    expect(short.batteryPctPerHour, isNull);
    expect(ResourceSummary.of(const []), isNull);
  });

  test('native answer: unknown values (-1) become null', () {
    final s = ResourceSample.fromPlatform({'memory_mb': -1.0, 'battery': -1.0, 'thermal': 2, 'low_power': true}, 3)!;
    expect(s.memoryMb, isNull);
    expect(s.battery, isNull);
    expect(s.thermal, 2);
    expect(s.lowPower, isTrue);
    expect(ResourceSample.fromPlatform(null, 0), isNull);
  });

  test('monitor samples between start and stop; json round trip', () async {
    var mem = 100.0;
    final m = ResourceMonitor(
      sampler: () async => {'memory_mb': mem += 10, 'battery': 0.9, 'charging': false, 'thermal': 0},
      interval: const Duration(milliseconds: 10),
    );
    m.start();
    await Future<void>.delayed(const Duration(milliseconds: 60));
    final s = (await m.stop())!;
    expect(m.isRunning, isFalse);
    expect(s.samples, greaterThanOrEqualTo(3));
    expect(s.peakMemoryMb, mem);

    final dir = await Directory.systemTemp.createTemp('res');
    addTearDown(() => dir.delete(recursive: true));
    await writeRecordingResources(dir, 'resources.json', s);
    final back = readRecordingResourcesSync(dir, 'resources.json')!;
    expect(back.peakMemoryMb, s.peakMemoryMb);
    expect(back.samples, s.samples);
    expect(readRecordingResourcesSync(dir, 'missing.json'), isNull);
  });

  test('without a native side the monitor reports nothing', () async {
    TestWidgetsFlutterBinding.ensureInitialized();
    final m = ResourceMonitor(interval: const Duration(milliseconds: 10));
    m.start();
    await Future<void>.delayed(const Duration(milliseconds: 30));
    expect(await m.stop(), isNull);
  });
}
