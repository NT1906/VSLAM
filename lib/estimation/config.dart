/// Every threshold and noise parameter of the estimation pipeline, in one
/// place (spec section 4.4). Values are starting points; they are tuned on
/// recorded data and the tuned values are reported in `docs/PROGRESS.md`.
///
/// WP3 added the marker-detection part, WP4 the keyframe and IMU
/// dead-reckoning part. Later packages add factor and solver parameters.
class SlamConfig {
  const SlamConfig({
    this.maxMarkerId = 9,
    this.minMarkerSidePx = 20,
    this.maxViewAngleDeg = 65,
    this.maxReprojectionRmsPx = 2.0,
    this.ippeAmbiguityRatio = 2.0,
    this.ambiguityUprightDeg = 15,
    this.ambiguityTiltedDeg = 35,
    this.ambiguityMatchDeg = 5,
    this.ambiguityMinViewChangeDeg = 6,
    this.ambiguityMinSupport = 3,
    this.cornerSigmaPx = 0.5,
    this.keyframeTranslationM = 0.25,
    this.keyframeRotationDeg = 15,
    this.keyframeMarkerGapS = 0.3,
    this.keyframeMarkerStatuses = const {'ok', 'ambiguous'},
    this.gravity = 9.80665,
    this.imuRestSeconds = 2.0,
    this.imuRestSearchSeconds = 15.0,
    this.imuRestMaxGyroStd = 0.03,
    this.imuRestMaxAccStd = 0.15,
    this.imuRestMaxGyroMean = 0.05,
    this.odometrySigmaT0M = 0.002,
    this.odometrySigmaTPerM = 0.02,
    this.odometrySigmaRDeg = 0.3,
    this.trackingGapInflation = 10,
    this.huberDelta = 1.345,
    this.gyroCheckMinDeg = 1.0,
    this.gyroCheckDegPerS = 0.3,
    this.gyroCheckInflation = 10,
    this.gateMinWhitened = 5.1,
    this.gateMedianFactor = 3.0,
    this.anchorSigmaM = 0.005,
    this.anchorSigmaDeg = 0.5,
    this.loopMinGapS = 8.0,
    this.lmMaxIterations = 100,
  });

  /// A detection is rejected when its ID is above this: the printed sheet
  /// (`docs/markers_4x4_50_ids0-9.pdf`) has IDs 0–9, so a higher ID is a
  /// pattern in the scene that decoded as a marker (keyboard keys did, as
  /// ID 17, during calibration on the phone). Raise it if more markers are
  /// printed.
  final int maxMarkerId;

  /// A detection is rejected when its shortest image edge is shorter than
  /// this (pixels at the 960 × 720 frame size). Below it the corners carry
  /// too little geometry for a pose.
  final double minMarkerSidePx;

  /// A detection is rejected when the angle between the marker normal and
  /// the ray from the marker centre to the camera exceeds this (degrees).
  /// At grazing angles one marker axis is foreshortened to a few pixels.
  final double maxViewAngleDeg;

  /// A detection is rejected when the best PnP pose reprojects the four
  /// corners with an RMS error above this (pixels): the quad is then not the
  /// image of a flat square (partly occluded, bent paper, false detection).
  final double maxReprojectionRmsPx;

  /// IPPE ambiguity test. A planar square has two pose solutions; the second
  /// is the first one "flipped" about the line of sight. The detection is
  /// rejected as ambiguous when the second solution's reprojection RMS is
  /// below `ippeAmbiguityRatio × max(best RMS, cornerSigmaPx)`: corner noise
  /// of that size could then swap the two. Flooring the best RMS at the
  /// corner noise keeps a near-perfect best fit (synthetic data, RMS ≈ 0.01
  /// px) from making every alternative look "much worse".
  final double ippeAmbiguityRatio;

  /// Resolving ambiguous detections ([AmbiguityResolver], spec 4.4).
  /// Gravity: a pose whose marker +y axis is within [ambiguityUprightDeg]
  /// of world up is taken over one tilted by more than
  /// [ambiguityTiltedDeg]. The 15° allows for crooked taping (marker 3 in
  /// loop3 hangs 9° off); the flipped pose, when tilt tells them apart, was
  /// tilted by about 50°.
  final double ambiguityUprightDeg;
  final double ambiguityTiltedDeg;

  /// Other views: two orientations "match" within [ambiguityMatchDeg];
  /// only views from a direction at least [ambiguityMinViewChangeDeg]
  /// different count (from the same direction the flipped pose repeats
  /// too); a pose needs [ambiguityMinSupport] supporting views and the
  /// other none. Two poses closer than [ambiguityMatchDeg] are not told
  /// apart; the better fit is kept.
  final double ambiguityMatchDeg;
  final double ambiguityMinViewChangeDeg;
  final int ambiguityMinSupport;

  /// Standard deviation of a detected corner, pixels at 960 px width
  /// (spec section 4.4). Used here for the ambiguity floor; the marker
  /// factor (WP5) uses it as its measurement noise.
  final double cornerSigmaPx;

  // ---- Keyframes (spec 4.4, WP4) ----------------------------------------

  /// A tracked frame becomes a keyframe when the camera has moved at least
  /// this far (metres) since the previous keyframe.
  final double keyframeTranslationM;

  /// ... or turned at least this much (degrees, angle of the relative
  /// rotation) since the previous keyframe.
  final double keyframeRotationDeg;

  /// ... or it has a usable marker detection and at least this many seconds
  /// have passed since the previous keyframe.
  final double keyframeMarkerGapS;

  /// Detection statuses (`detections.csv`) that count as "a marker
  /// detection" for the keyframe rule. `ok` and `ambiguous` both have good
  /// corners (ambiguous only means the PnP pose is not unique, which the
  /// reprojection factor of WP5 does not need); `small`, `no_pose` and
  /// `reproj` do not, and `angle` (grazing view) gives foreshortened corners.
  final Set<String> keyframeMarkerStatuses;

  // ---- IMU dead reckoning (spec 4.6, baseline 2) ---------------------------

  /// Magnitude of gravity, m/s². The accelerometer bias estimated at rest
  /// absorbs the difference to the local value.
  final double gravity;

  /// Length of the at-rest window the biases are estimated from, seconds.
  final double imuRestSeconds;

  /// The at-rest window is searched from the first keyframe (ARKit
  /// tracking, so the orientation is known) up to this many seconds later.
  final double imuRestSearchSeconds;

  /// A window counts as "at rest" when the largest per-axis standard
  /// deviation of the gyroscope is below this (rad/s) ...
  final double imuRestMaxGyroStd;

  /// ... and that of the accelerometer below this (m/s²). On the iPhone 15
  /// lying on a table both were ≈ 0.001 rad/s and 0.007 m/s² (check 1.3);
  /// the limits leave room for a phone held still by hand, while walking
  /// gives about ten times more.
  final double imuRestMaxAccStd;

  /// ... and the mean gyroscope rate is below this (rad/s, vector norm).
  /// A slow, steady turn has a small standard deviation but a non-zero
  /// mean; without this limit its rate was taken as the gyro bias (WP4
  /// device recording: 0.09 rad/s "bias" while ARKit showed a 9.5° turn in
  /// the 2 s window). The iPhone 15's gyro bias at rest was within
  /// 0.002 rad/s (check 1.3), so 0.05 leaves a wide margin.
  final double imuRestMaxGyroMean;

  // ---- Pose graph (spec 4.4, 4.5, WP5) ------------------------------------

  /// Odometry factor noise per axis: translation σ = [odometrySigmaT0M] +
  /// [odometrySigmaTPerM] × step length (m), rotation σ =
  /// [odometrySigmaRDeg] per keyframe step. Spec starting values.
  final double odometrySigmaT0M;
  final double odometrySigmaTPerM;
  final double odometrySigmaRDeg;

  /// Both σ of an edge are multiplied by this when ARKit lost tracking
  /// between its keyframes (it may have relocalized).
  final double trackingGapInflation;

  /// Huber threshold on the norm of a marker factor's whitened 8-vector
  /// (spec 4.4; 1.345 gives 95 % efficiency for Gaussian noise).
  final double huberDelta;

  /// Gyroscope check: an edge is flagged when the gyro and ARKit rotations
  /// differ by more than [gyroCheckMinDeg] + [gyroCheckDegPerS] × Δt
  /// (degrees). The time term covers an uncorrected gyro bias (iPhone 15 at
  /// rest: ≈ 0.002 rad/s = 0.11°/s, check 1.3) on long keyframe gaps.
  final double gyroCheckMinDeg;
  final double gyroCheckDegPerS;

  /// Both σ of a flagged edge are multiplied by this.
  final double gyroCheckInflation;

  /// Gating pass (spec 6): after the first convergence, a marker
  /// observation is dropped when its whitened residual norm exceeds both
  /// [gateMinWhitened] (≈ √χ²₈(0.999) = √26.1: unlikely for 8 Gaussian
  /// numbers at the assumed σ) and [gateMedianFactor] × the median norm (so
  /// that a σ that is too small for real data does not drop everything).
  final double gateMinWhitened;
  final double gateMedianFactor;

  /// Anchoring mode: prior σ on each surveyed marker pose, per axis.
  final double anchorSigmaM;
  final double anchorSigmaDeg;

  /// A marker seen again after at least this many seconds unseen counts as
  /// a loop closure; its predicted-versus-stored position is logged.
  final double loopMinGapS;

  /// Levenberg–Marquardt iteration cap (spec 6: converge in < 50).
  final int lmMaxIterations;

  /// Ambiguity threshold on the second solution's RMS for a best RMS of
  /// [bestRms].
  double ambiguityThresholdPx(double bestRms) =>
      ippeAmbiguityRatio * (bestRms > cornerSigmaPx ? bestRms : cornerSigmaPx);
}
