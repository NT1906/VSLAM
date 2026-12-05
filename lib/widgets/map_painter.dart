import 'dart:math' as math;

import 'package:flutter/material.dart';
import 'package:vector_math/vector_math_64.dart' show Vector2, Vector3;

import '../mapping/map_view_data.dart';

/// Top-down view transform: W's x to the right, y up the screen; [scale]
/// pixels per metre, [centre] the W point at the middle of the view.
class MapTransform {
  const MapTransform(this.scale, this.centre, this.size);

  /// Fits [lo]–[hi] into [size] with a margin of [marginPx].
  factory MapTransform.fit(Vector2 lo, Vector2 hi, Size size, {double marginPx = 32}) {
    final w = math.max(size.width - 2 * marginPx, 1.0);
    final h = math.max(size.height - 2 * marginPx, 1.0);
    final s = math.min(w / math.max(hi.x - lo.x, 1e-6), h / math.max(hi.y - lo.y, 1e-6));
    return MapTransform(s, (lo + hi) / 2, size);
  }

  final double scale;
  final Vector2 centre;
  final Size size;

  Offset toScreen(Vector3 p) =>
      Offset(size.width / 2 + (p.x - centre.x) * scale, size.height / 2 - (p.y - centre.y) * scale);

  Vector2 toWorld(Offset o) =>
      Vector2(centre.x + (o.dx - size.width / 2) / scale, centre.y - (o.dy - size.height / 2) / scale);
}

/// Style of each trajectory kind: plain colours from the theme, dashed for
/// baselines.
Color layerColor(MapLayerKind k, ColorScheme c) => switch (k) {
      MapLayerKind.optimized => c.primary,
      MapLayerKind.live => c.primary,
      MapLayerKind.arkit => c.outline,
      MapLayerKind.imu => c.tertiary,
    };

bool layerDashed(MapLayerKind k) => k == MapLayerKind.arkit || k == MapLayerKind.imu;

/// The interactive top-down map: pinch to zoom, drag to pan, double-tap to
/// fit everything, tap a marker for [onMarkerTap].
class MapView extends StatefulWidget {
  const MapView({super.key, required this.data, required this.visible, this.onMarkerTap, this.follow = false});

  final MapViewData data;
  final Set<MapLayerKind> visible;
  final void Function(MapMarkerInfo marker)? onMarkerTap;

  /// Live view: keep refitting as the data grows until the person zooms or
  /// pans.
  final bool follow;

  @override
  State<MapView> createState() => MapViewState();
}

class MapViewState extends State<MapView> {
  MapTransform? _t;
  bool _userMoved = false;
  double _startScale = 1;
  Vector2? _startCentre;
  Offset? _startFocal;

  /// Current transform (for tests).
  MapTransform? get transform => _t;

  MapTransform _fit(Size size) {
    final b = widget.data.bounds(widget.visible);
    return b == null ? MapTransform(100, Vector2.zero(), size) : MapTransform.fit(b.$1, b.$2, size);
  }

  void fitAll() => setState(() {
        _t = null;
        _userMoved = false;
      });

  @override
  void didUpdateWidget(MapView oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (!oldWidget.visible.containsAll(widget.visible) || (widget.follow && !_userMoved)) _t = null;
  }

  MapMarkerInfo? _hit(Offset at, MapTransform t) {
    MapMarkerInfo? best;
    var bestD = 24.0; // px
    for (final m in widget.data.markers) {
      final d = (t.toScreen(m.wTm.translation) - at).distance;
      if (d < bestD) {
        best = m;
        bestD = d;
      }
    }
    return best;
  }

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return LayoutBuilder(builder: (context, constraints) {
      final size = constraints.biggest;
      var t = _t;
      if (t == null || t.size != size) {
        t = _t == null ? _fit(size) : MapTransform(_t!.scale, _t!.centre, size);
        _t = t;
      }
      final view = t;
      return GestureDetector(
        behavior: HitTestBehavior.opaque,
        onDoubleTap: fitAll,
        onTapUp: (d) {
          final m = _hit(d.localPosition, view);
          if (m != null) widget.onMarkerTap?.call(m);
        },
        onScaleStart: (d) {
          _startScale = view.scale;
          _startCentre = view.centre;
          _startFocal = d.localFocalPoint;
        },
        onScaleUpdate: (d) {
          final c0 = _startCentre!;
          final f0 = _startFocal!;
          final s = (_startScale * d.scale).clamp(5.0, 5000.0);
          // Keep the W point that was under the first focal point under
          // the current one.
          final anchor = MapTransform(_startScale, c0, size).toWorld(f0);
          final f = d.localFocalPoint;
          final centre = Vector2(anchor.x - (f.dx - size.width / 2) / s, anchor.y + (f.dy - size.height / 2) / s);
          setState(() {
            _userMoved = true;
            _t = MapTransform(s, centre, size);
          });
        },
        child: ClipRect(
          child: CustomPaint(
            size: size,
            painter: MapPainter(
              data: widget.data,
              visible: widget.visible,
              transform: view,
              colors: colors,
              textStyle: Theme.of(context).textTheme.labelSmall ?? const TextStyle(fontSize: 11),
            ),
          ),
        ),
      );
    });
  }
}

class MapPainter extends CustomPainter {
  MapPainter({
    required this.data,
    required this.visible,
    required this.transform,
    required this.colors,
    required this.textStyle,
  });

  final MapViewData data;
  final Set<MapLayerKind> visible;
  final MapTransform transform;
  final ColorScheme colors;
  final TextStyle textStyle;

  @override
  void paint(Canvas canvas, Size size) {
    final t = transform;

    // W origin.
    final o = t.toScreen(Vector3.zero());
    final axis = Paint()
      ..color = colors.outlineVariant
      ..strokeWidth = 1;
    canvas.drawLine(o - const Offset(6, 0), o + const Offset(6, 0), axis);
    canvas.drawLine(o - const Offset(0, 6), o + const Offset(0, 6), axis);

    // Trajectories (baselines first, the result on top).
    final order = [MapLayerKind.imu, MapLayerKind.arkit, MapLayerKind.optimized, MapLayerKind.live];
    for (final kind in order) {
      if (!visible.contains(kind)) continue;
      final layer = data.layer(kind);
      if (layer == null || layer.points.isEmpty) continue;
      final paint = Paint()
        ..color = layerColor(kind, colors)
        ..strokeWidth = kind == MapLayerKind.optimized || kind == MapLayerKind.live ? 2.2 : 1.5
        ..style = PaintingStyle.stroke
        ..strokeJoin = StrokeJoin.round;
      final pts = [for (final p in layer.points) t.toScreen(p)];
      if (layerDashed(kind)) {
        _dashed(canvas, pts, paint);
      } else {
        canvas.drawPath(Path()..addPolygon(pts, false), paint);
      }
      final fill = Paint()..color = paint.color;
      canvas.drawCircle(pts.first, 3.5, fill); // start
      canvas.drawRect(Rect.fromCenter(center: pts.last, width: 7, height: 7), fill); // end
    }

    // Markers: a bar along the face, a tick toward the facing direction,
    // and the ID.
    for (final m in data.markers) {
      final c = t.toScreen(m.wTm.translation);
      final paint = Paint()
        ..color = colors.onSurface
        ..strokeWidth = 3
        ..strokeCap = StrokeCap.square;
      final f = m.facing;
      if (f != null) {
        final along = Offset(-math.sin(f), -math.cos(f)); // screen direction of the face (W x-axis of the marker)
        final out = Offset(math.cos(f), -math.sin(f));
        canvas.drawLine(c - along * 9, c + along * 9, paint);
        canvas.drawLine(c, c + out * 12, paint..strokeWidth = 1.5);
      } else {
        canvas.drawRect(Rect.fromCenter(center: c, width: 12, height: 12), paint..style = PaintingStyle.stroke);
      }
      _text(canvas, '${m.id}', c + (f == null ? const Offset(9, -16) : Offset(math.cos(f), -math.sin(f)) * 22 - const Offset(4, 7)),
          textStyle.copyWith(color: colors.onSurface, fontWeight: FontWeight.w600));
    }

    // Live camera.
    final cur = data.current;
    if (cur != null) {
      final c = t.toScreen(cur.translation);
      final paint = Paint()..color = colors.error;
      canvas.drawCircle(c, 5, paint);
      final look = cur.rotation.getColumn(2);
      final h = math.sqrt(look.x * look.x + look.y * look.y);
      if (h > 0.2) canvas.drawLine(c, c + Offset(look.x / h, -look.y / h) * 18, paint..strokeWidth = 2);
    }

    // Scale bar, bottom left.
    final len = niceScaleLength(size.width * 0.3 / t.scale);
    if (len > 0) {
      final px = len * t.scale;
      final y = size.height - 14;
      final bar = Paint()
        ..color = colors.onSurface
        ..strokeWidth = 2;
      canvas.drawLine(Offset(12, y), Offset(12 + px, y), bar);
      canvas.drawLine(Offset(12, y - 4), Offset(12, y + 4), bar);
      canvas.drawLine(Offset(12 + px, y - 4), Offset(12 + px, y + 4), bar);
      _text(canvas, scaleLabel(len), Offset(12, y - 18), textStyle.copyWith(color: colors.onSurface));
    }

    // Axes of W, bottom right.
    final a = Offset(size.width - 40, size.height - 14);
    final ax = Paint()
      ..color = colors.onSurfaceVariant
      ..strokeWidth = 1.5;
    canvas.drawLine(a, a + const Offset(22, 0), ax);
    canvas.drawLine(a, a - const Offset(0, 22), ax);
    _text(canvas, 'x', a + const Offset(24, -8), textStyle.copyWith(color: colors.onSurfaceVariant));
    _text(canvas, 'y', a + const Offset(-4, -36), textStyle.copyWith(color: colors.onSurfaceVariant));
  }

  void _dashed(Canvas canvas, List<Offset> pts, Paint paint) {
    const on = 6.0, off = 4.0;
    var draw = true;
    var left = on;
    for (var i = 1; i < pts.length; i++) {
      var a = pts[i - 1];
      final b = pts[i];
      var seg = (b - a).distance;
      if (seg == 0) continue;
      final dir = (b - a) / seg;
      while (seg > 0) {
        final step = math.min(left, seg);
        final next = a + dir * step;
        if (draw) canvas.drawLine(a, next, paint);
        a = next;
        seg -= step;
        left -= step;
        if (left <= 0) {
          draw = !draw;
          left = draw ? on : off;
        }
      }
    }
  }

  void _text(Canvas canvas, String s, Offset at, TextStyle style) {
    final tp = TextPainter(text: TextSpan(text: s, style: style), textDirection: TextDirection.ltr)..layout();
    tp.paint(canvas, at);
  }

  @override
  bool shouldRepaint(MapPainter old) =>
      old.data != data || old.visible != visible || old.transform != transform || old.colors != colors;
}
