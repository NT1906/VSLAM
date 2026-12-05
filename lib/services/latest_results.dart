import 'dart:convert';
import 'dart:io';

import '../calibration/session_alignment.dart';
import '../dataset/session_files.dart';
import '../dataset/session_store.dart';
import '../estimation/session_optimizer.dart';

/// A result file of one session: which session, when it was written, and
/// its JSON.
class LatestResult {
  const LatestResult(this.session, this.modified, this.json);

  final String session;
  final DateTime modified;
  final Map<String, dynamic> json;
}

/// The most recently written `results/<file>` over all sessions, or null.
/// For the diagnostics (time offset, last optimization); a directory scan,
/// done once when the panel opens.
LatestResult? latestResult(SessionStore store, String file) {
  final dir = store.sessionsDir;
  if (!dir.existsSync()) return null;
  LatestResult? best;
  for (final e in dir.listSync()) {
    if (e is! Directory) continue;
    final f = File('${e.path}/${SessionFiles.results}/$file');
    if (!f.existsSync()) continue;
    final m = f.lastModifiedSync();
    if (best != null && !m.isAfter(best.modified)) continue;
    try {
      best = LatestResult(e.uri.pathSegments.where((s) => s.isNotEmpty).last, m,
          jsonDecode(f.readAsStringSync()) as Map<String, dynamic>);
    } on FormatException {
      continue; // half-written or foreign file
    }
  }
  return best;
}

/// The latest camera–IMU alignment (session screen → IMU alignment).
LatestResult? latestAlignment(SessionStore store) => latestResult(store, imuAlignmentFile);

/// The latest batch optimization (Optimize).
LatestResult? latestOptimization(SessionStore store) => latestResult(store, optimizationSummaryFile);
