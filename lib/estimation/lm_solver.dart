import 'dart:math' as math;
import 'dart:typed_data';

import 'factors.dart';

/// Levenberg–Marquardt on the pose graph (spec 4.5), with the structure of
/// the problem used to solve each step quickly:
///
/// - Keyframe poses are connected only to their neighbours (odometry), so
///   the pose block `H_pp` of the normal equations is block-tridiagonal.
///   Marker factors add to its diagonal blocks only.
/// - Markers are few (6–10). The marker block `H_mm` is small and dense.
///
/// Each step solves
///
///     [ H_pp  H_pm ] [δp]   [−g_p]
///     [ H_mp  H_mm ] [δm] = [−g_m]
///
/// by eliminating the poses with a block-tridiagonal (block Thomas)
/// solve, giving the Schur complement on the marker block
/// `S = H_mm − H_mp H_pp⁻¹ H_pm`, a dense 6M × 6M system. Cost is linear in
/// the number of keyframes instead of cubic.
///
/// Robust weighting: factors marked [Factor.robust] get the Huber loss on
/// the norm of their whitened residual (IRLS: weight 1 inside δ, δ/|r|
/// outside).
class LmOptions {
  const LmOptions({
    this.maxIterations = 100,
    this.huberDelta = 1.345,
    this.relativeTolerance = 1e-6,
    this.initialLambda = 1e-4,
  });

  final int maxIterations;
  final double huberDelta;

  /// Stop when an accepted step lowers the cost by less than this fraction
  /// (Ceres' default function tolerance). Tighter values only add the slow
  /// tail of IRLS: on the reference walk, 1e-10 took 91 iterations to gain
  /// 0.007 % of the cost after iteration 12.
  final double relativeTolerance;
  final double initialLambda;
}

class LmResult {
  const LmResult({
    required this.iterations,
    required this.initialCost,
    required this.finalCost,
    required this.converged,
    required this.elapsedMs,
  });

  /// Linearizations (Gauss–Newton steps attempted).
  final int iterations;
  final double initialCost;
  final double finalCost;
  final bool converged;
  final double elapsedMs;

  Map<String, dynamic> toJson() => {
        'iterations': iterations,
        'initial_cost': initialCost,
        'final_cost': finalCost,
        'converged': converged,
        'elapsed_ms': elapsedMs,
      };
}

/// The variables the solver changes: every pose not in [fixedPoses], and
/// the markers in [markerVariables].
class SolverProblem {
  SolverProblem({
    required this.values,
    required this.factors,
    this.fixedPoses = const {},
    required this.markerVariables,
  });

  GraphValues values;
  final List<Factor> factors;
  final Set<int> fixedPoses;
  final List<int> markerVariables;

  bool isActive(Factor f) => f is! MarkerFactor || f.active;
}

/// Huber loss `ρ(s)` of the whitened residual norm `s`, and its IRLS weight.
(double, double) huber(double s, double delta) =>
    s <= delta ? (0.5 * s * s, 1.0) : (delta * (s - 0.5 * delta), delta / s);

double _norm(Float64List r) {
  var s = 0.0;
  for (final x in r) {
    s += x * x;
  }
  return math.sqrt(s);
}

/// Total cost `Σ ρ` at [v].
double totalCost(SolverProblem p, GraphValues v, LmOptions o) {
  var cost = 0.0;
  for (final f in p.factors) {
    if (!p.isActive(f)) continue;
    final r = f.residual(v);
    if (r == null) continue;
    final s = _norm(r);
    cost += f.robust ? huber(s, o.huberDelta).$1 : 0.5 * s * s;
  }
  return cost;
}

/// Normal equations in the block layout described above.
class _Normal {
  _Normal(this.n, this.m)
      : d = List.generate(n, (_) => Float64List(36)),
        u = List.generate(math.max(0, n - 1), (_) => Float64List(36)),
        gp = Float64List(6 * n),
        hpm = List.generate(n, (_) => <int, Float64List>{}),
        hmm = Float64List(36 * m * m),
        gm = Float64List(6 * m);

  final int n;
  final int m;
  final List<Float64List> d; // H(k, k)
  final List<Float64List> u; // H(k, k+1)
  final Float64List gp;
  final List<Map<int, Float64List>> hpm; // H(pose k, marker j)
  final Float64List hmm; // dense 6m × 6m
  final Float64List gm;
}

/// `out += w · aᵀ b` for row-major `rows × 6` blocks a, b; out is 6 × 6.
void _addAtB(Float64List out, Float64List a, Float64List b, int rows, double w) {
  for (var i = 0; i < 6; i++) {
    for (var j = 0; j < 6; j++) {
      var s = 0.0;
      for (var r = 0; r < rows; r++) {
        s += a[r * 6 + i] * b[r * 6 + j];
      }
      out[i * 6 + j] += w * s;
    }
  }
}

_Normal _build(SolverProblem p, Map<int, int> markerIndex, LmOptions o) {
  final n = p.values.poses.length;
  final h = _Normal(n, markerIndex.length);
  for (final f in p.factors) {
    if (!p.isActive(f)) continue;
    final lin = f.linearize(p.values);
    if (lin == null) continue;
    final r = lin.residual;
    final w = f.robust ? huber(_norm(r), o.huberDelta).$2 : 1.0;
    final rows = f.dim;
    final blocks = [
      for (final e in lin.jacobians.entries)
        if (e.key.isMarker || !p.fixedPoses.contains(e.key.index)) e,
    ];
    for (final a in blocks) {
      // Gradient g = Jᵀ r.
      final ga = a.key.isMarker ? h.gm : h.gp;
      final off = a.key.isMarker ? 6 * markerIndex[a.key.index]! : 6 * a.key.index;
      for (var c = 0; c < 6; c++) {
        var s = 0.0;
        for (var row = 0; row < rows; row++) {
          s += a.value[row * 6 + c] * r[row];
        }
        ga[off + c] += w * s;
      }
      for (final b in blocks) {
        final ka = a.key;
        final kb = b.key;
        if (!ka.isMarker && !kb.isMarker) {
          if (ka.index == kb.index) {
            _addAtB(h.d[ka.index], a.value, b.value, rows, w);
          } else if (kb.index == ka.index + 1) {
            _addAtB(h.u[ka.index], a.value, b.value, rows, w);
          } else if (kb.index != ka.index - 1) {
            throw StateError('Factor links poses ${ka.index} and ${kb.index}: only consecutive poses may be linked');
          }
        } else if (!ka.isMarker && kb.isMarker) {
          _addAtB(h.hpm[ka.index].putIfAbsent(markerIndex[kb.index]!, () => Float64List(36)), a.value, b.value, rows, w);
        } else if (ka.isMarker && kb.isMarker) {
          final ia = markerIndex[ka.index]!;
          final ib = markerIndex[kb.index]!;
          final blk = Float64List(36);
          _addAtB(blk, a.value, b.value, rows, w);
          final stride = 6 * h.m;
          for (var i = 0; i < 6; i++) {
            for (var j = 0; j < 6; j++) {
              h.hmm[(6 * ia + i) * stride + 6 * ib + j] += blk[i * 6 + j];
            }
          }
        }
      }
    }
  }
  // Fixed poses: identity block, zero gradient, no couplings, so δ = 0.
  for (final k in p.fixedPoses) {
    for (var i = 0; i < 6; i++) {
      h.d[k][i * 7] = 1;
    }
  }
  return h;
}

// ---- Dense helpers --------------------------------------------------------

/// In-place Cholesky of the symmetric positive-definite `n × n` [a]
/// (row-major); returns false when it is not positive definite.
bool _cholesky(Float64List a, int n) {
  for (var j = 0; j < n; j++) {
    var s = a[j * n + j];
    for (var k = 0; k < j; k++) {
      s -= a[j * n + k] * a[j * n + k];
    }
    if (!(s > 0)) return false;
    final l = math.sqrt(s);
    a[j * n + j] = l;
    for (var i = j + 1; i < n; i++) {
      var t = a[i * n + j];
      for (var k = 0; k < j; k++) {
        t -= a[i * n + k] * a[j * n + k];
      }
      a[i * n + j] = t / l;
    }
  }
  return true;
}

/// Solves `L Lᵀ x = b` in place for each of the [cols] columns of the
/// row-major `n × cols` [b], with [l] from [_cholesky].
void _cholSolve(Float64List l, int n, Float64List b, int cols) {
  for (var c = 0; c < cols; c++) {
    for (var i = 0; i < n; i++) {
      var s = b[i * cols + c];
      for (var k = 0; k < i; k++) {
        s -= l[i * n + k] * b[k * cols + c];
      }
      b[i * cols + c] = s / l[i * n + i];
    }
    for (var i = n - 1; i >= 0; i--) {
      var s = b[i * cols + c];
      for (var k = i + 1; k < n; k++) {
        s -= l[k * n + i] * b[k * cols + c];
      }
      b[i * cols + c] = s / l[i * n + i];
    }
  }
}

/// `6 × cols` result of 6 × 6 [a] (transposed when [transA]) times the
/// `6 × cols` [b].
Float64List _mul6(Float64List a, Float64List b, int cols, {bool transA = false}) {
  final out = Float64List(6 * cols);
  for (var i = 0; i < 6; i++) {
    for (var k = 0; k < 6; k++) {
      final aik = transA ? a[k * 6 + i] : a[i * 6 + k];
      if (aik == 0) continue;
      for (var c = 0; c < cols; c++) {
        out[i * cols + c] += aik * b[k * cols + c];
      }
    }
  }
  return out;
}

/// Solves the damped system for the step; null when it is singular.
Float64List? _solveStep(_Normal h, double lambda) {
  final n = h.n;
  final m = h.m;
  final cols = 1 + 6 * m; // [−g_p | H_pm]
  // Right-hand sides per pose.
  final rhs = List.generate(n, (k) {
    final b = Float64List(6 * cols);
    for (var i = 0; i < 6; i++) {
      b[i * cols] = -h.gp[6 * k + i];
    }
    for (final e in h.hpm[k].entries) {
      for (var i = 0; i < 6; i++) {
        for (var j = 0; j < 6; j++) {
          b[i * cols + 1 + 6 * e.key + j] = e.value[i * 6 + j];
        }
      }
    }
    return b;
  });
  Float64List damped(Float64List blk) {
    final c = Float64List.fromList(blk);
    for (var i = 0; i < 6; i++) {
      c[i * 7] += lambda * math.max(blk[i * 7], 1e-9);
    }
    return c;
  }

  // Block Thomas, forward: M_k = D_k − U_{k−1}ᵀ M_{k−1}⁻¹ U_{k−1},
  // Y_k = R_k − U_{k−1}ᵀ M_{k−1}⁻¹ Y_{k−1}.
  final chol = <Float64List>[];
  final y = <Float64List>[];
  for (var k = 0; k < n; k++) {
    final mk = damped(h.d[k]);
    final yk = rhs[k];
    if (k > 0) {
      final uPrev = h.u[k - 1];
      // M_{k−1}⁻¹ U_{k−1} and M_{k−1}⁻¹ Y_{k−1}.
      final mInvU = Float64List.fromList(uPrev);
      _cholSolve(chol[k - 1], 6, mInvU, 6);
      final corr = _mul6(uPrev, mInvU, 6, transA: true);
      for (var i = 0; i < 36; i++) {
        mk[i] -= corr[i];
      }
      final mInvY = Float64List.fromList(y[k - 1]);
      _cholSolve(chol[k - 1], 6, mInvY, cols);
      final corrY = _mul6(uPrev, mInvY, cols, transA: true);
      for (var i = 0; i < yk.length; i++) {
        yk[i] -= corrY[i];
      }
    }
    if (!_cholesky(mk, 6)) return null;
    chol.add(mk);
    y.add(yk);
  }
  // Back substitution: X_k = M_k⁻¹ (Y_k − U_k X_{k+1}).
  final x = List<Float64List?>.filled(n, null);
  for (var k = n - 1; k >= 0; k--) {
    final b = Float64List.fromList(y[k]);
    if (k < n - 1) {
      final ux = _mul6(h.u[k], x[k + 1]!, cols);
      for (var i = 0; i < b.length; i++) {
        b[i] -= ux[i];
      }
    }
    _cholSolve(chol[k], 6, b, cols);
    x[k] = b;
  }
  // X_k = [H_pp⁻¹(−g_p) | H_pp⁻¹ H_pm] restricted to pose k.
  final delta = Float64List(6 * n + 6 * m);
  if (m > 0) {
    final s = 6 * m;
    // S = H_mm − H_mpᵀ W, b = −g_m − H_mpᵀ yp.
    final schur = Float64List.fromList(h.hmm);
    for (var i = 0; i < s; i++) {
      schur[i * s + i] += lambda * math.max(h.hmm[i * s + i], 1e-9);
    }
    final bm = Float64List(s);
    for (var i = 0; i < s; i++) {
      bm[i] = -h.gm[i];
    }
    for (var k = 0; k < n; k++) {
      for (final e in h.hpm[k].entries) {
        final j = e.key;
        final blk = e.value; // 6 × 6, rows pose, cols marker j
        for (var a = 0; a < 6; a++) {
          final row = 6 * j + a;
          for (var r = 0; r < 6; r++) {
            final v = blk[r * 6 + a]; // H_mp(row, r) = H_pm(r, row)
            if (v == 0) continue;
            bm[row] -= v * x[k]![r * cols];
            for (var c = 0; c < s; c++) {
              schur[row * s + c] -= v * x[k]![r * cols + 1 + c];
            }
          }
        }
      }
    }
    if (!_cholesky(schur, s)) return null;
    _cholSolve(schur, s, bm, 1);
    for (var i = 0; i < s; i++) {
      delta[6 * n + i] = bm[i];
    }
    for (var k = 0; k < n; k++) {
      for (var r = 0; r < 6; r++) {
        var v = x[k]![r * cols];
        for (var c = 0; c < s; c++) {
          v -= x[k]![r * cols + 1 + c] * bm[c];
        }
        delta[6 * k + r] = v;
      }
    }
  } else {
    for (var k = 0; k < n; k++) {
      for (var r = 0; r < 6; r++) {
        delta[6 * k + r] = x[k]![r * cols];
      }
    }
  }
  return delta;
}

GraphValues _retract(SolverProblem p, Map<int, int> markerIndex, Float64List delta) {
  final n = p.values.poses.length;
  return GraphValues(
    [
      for (var k = 0; k < n; k++) p.fixedPoses.contains(k) ? p.values.poses[k] : p.values.poses[k].retract(delta, 6 * k),
    ],
    {
      for (final e in p.values.markers.entries)
        e.key: markerIndex.containsKey(e.key) ? e.value.retract(delta, 6 * n + 6 * markerIndex[e.key]!) : e.value,
    },
  );
}

/// Runs LM from the current values of [p]; updates `p.values` in place.
LmResult solveLm(SolverProblem p, [LmOptions o = const LmOptions(), void Function(int iteration, double cost, double lambda)? onIteration]) {
  final watch = Stopwatch()..start();
  final markerIndex = {for (final (i, id) in p.markerVariables.indexed) id: i};
  var cost = totalCost(p, p.values, o);
  final initial = cost;
  var lambda = o.initialLambda;
  var iterations = 0;
  var converged = false;
  while (iterations < o.maxIterations) {
    iterations++;
    final h = _build(p, markerIndex, o);
    var accepted = false;
    var newCost = cost;
    GraphValues? candidate;
    for (var attempt = 0; attempt < 12; attempt++) {
      final delta = _solveStep(h, lambda);
      if (delta != null) {
        candidate = _retract(p, markerIndex, delta);
        newCost = totalCost(p, candidate, o);
        if (newCost < cost) {
          accepted = true;
          break;
        }
      }
      lambda *= 10;
    }
    if (!accepted) {
      converged = true; // no step lowers the cost: at a minimum
      break;
    }
    p.values = candidate!;
    final decrease = cost - newCost;
    cost = newCost;
    onIteration?.call(iterations, cost, lambda);
    lambda = math.max(lambda / 10, 1e-12);
    if (decrease < o.relativeTolerance * cost) {
      converged = true;
      break;
    }
  }
  return LmResult(
    iterations: iterations,
    initialCost: initial,
    finalCost: cost,
    converged: converged,
    elapsedMs: watch.elapsedMicroseconds / 1000,
  );
}
