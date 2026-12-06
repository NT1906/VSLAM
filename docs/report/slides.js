// Presentation deck: node slides.js  (needs the npm package "pptxgenjs";
// APPLY_THEME=<path to apply_theme.js> optionally writes the theme colours).
const path = require('path');
const pptxgen = require('pptxgenjs');

const DIR = __dirname;
const fig = (f) => path.join(DIR, 'figures', f);

const THEME = {
  name: 'VSLAM',
  headFontFace: 'Georgia',
  bodyFontFace: 'Arial',
  colors: {
    dk1: '191919', lt1: 'FFFFFF', dk2: '1B2430', lt2: 'F2F4F7',
    accent1: 'F47230', accent2: '257DE0', accent3: '00B894', accent4: '8A8A8A', accent5: 'F2A600', accent6: '6A4CE2',
    hlink: '257DE0', folHlink: '6A4CE2',
  },
};
const HEX = { ink: '191919', ink2: '555555', navy: '1B2430', light: 'F2F4F7', orange: 'F47230', blue: '257DE0', gray: '8A8A8A', white: 'FFFFFF', ice: 'C9D3E0' };

const pres = new pptxgen();
pres.layout = 'LAYOUT_16x9'; // 10 × 5.625 in
pres.title = 'Visual–Inertial SLAM with Fiducial Landmark Anchors on an iPhone';
pres.author = 'Sriram Abbaraju, Nisarg Trivedi, Yashvi Doshi';
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };

pres.defineSlideMaster({
  title: 'DARK',
  background: { color: HEX.navy },
  objects: [
    { placeholder: { options: { name: 'title', type: 'title', x: 0.6, y: 0.9, w: 8.8, h: 2.1, fontFace: THEME.headFontFace, fontSize: 34, bold: true, color: HEX.white, valign: 'bottom' }, text: '' } },
    { placeholder: { options: { name: 'body', type: 'body', x: 0.6, y: 3.15, w: 8.8, h: 1.6, fontFace: THEME.bodyFontFace, fontSize: 16, color: HEX.ice, valign: 'top' }, text: '' } },
  ],
});
pres.defineSlideMaster({
  title: 'CONTENT',
  background: { color: HEX.white },
  objects: [
    { placeholder: { options: { name: 'title', type: 'title', x: 0.5, y: 0.3, w: 9.0, h: 0.75, fontFace: THEME.headFontFace, fontSize: 28, bold: true, color: HEX.navy, valign: 'middle', margin: 0 }, text: '' } },
  ],
  slideNumber: { x: 9.2, y: 5.2, w: 0.5, h: 0.3, fontFace: THEME.bodyFontFace, fontSize: 10, color: HEX.gray, align: 'right' },
});

let n = 0;
const name = (s) => `${s}-${++n}`;
function content(title, section) {
  const s = pres.addSlide({ masterName: 'CONTENT', sectionTitle: section });
  s.addText(title, { placeholder: 'title' });
  return s;
}
function text(s, t, o) {
  s.addText(t, { isTextBox: true, fontFace: THEME.bodyFontFace, color: HEX.ink, fontSize: 14, valign: 'top', margin: 0, objectName: name('text'), ...o });
}
function bullets(s, items, o) {
  s.addText(items.map((t, i) => ({ text: t, options: { bullet: { indent: 14 }, breakLine: i < items.length - 1, paraSpaceAfter: 6 } })),
    { isTextBox: true, fontFace: THEME.bodyFontFace, color: HEX.ink, fontSize: 14, valign: 'top', margin: 0, objectName: name('list'), ...o });
}
function card(s, x, y, w, h, head, body, accent = HEX.blue) {
  s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x, y, w, h, rectRadius: 0.08, fill: { color: HEX.light }, line: { color: HEX.light }, objectName: name('card') });
  s.addShape(pres.shapes.OVAL, { x: x + 0.2, y: y + 0.22, w: 0.22, h: 0.22, fill: { color: accent }, line: { color: accent }, objectName: name('dot') });
  text(s, head, { x: x + 0.55, y: y + 0.15, w: w - 0.7, h: 0.4, fontSize: 15, bold: true, color: HEX.navy, valign: 'middle' });
  text(s, body, { x: x + 0.2, y: y + 0.62, w: w - 0.4, h: h - 0.75, fontSize: 12, color: HEX.ink2 });
}
function stat(s, x, y, w, big, label, color = HEX.orange) {
  text(s, big, { x, y, w, h: 0.75, fontSize: 40, bold: true, color, fontFace: THEME.headFontFace, valign: 'bottom' });
  text(s, label, { x, y: y + 0.8, w, h: 0.7, fontSize: 12, color: HEX.ink2 });
}
function image(s, file, x, y, w, h) {
  s.addImage({ path: fig(file), x, y, w, h, objectName: name('figure'), altText: file.replace('.png', '').replace(/_/g, ' ') });
}

// 1. Title
pres.addSection({ title: 'Introduction' });
let s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Introduction' });
s.addText('Visual–Inertial SLAM with Fiducial Landmark Anchors on an iPhone', { placeholder: 'title' });
s.addText([
  { text: 'IE415: Control of Autonomous Systems', options: { breakLine: true } },
  { text: 'Sriram Abbaraju · Nisarg Trivedi · Yashvi Doshi', options: { breakLine: true, color: HEX.white } },
  { text: '6 December 2026' },
], { placeholder: 'body' });
s.addNotes('One iPhone app records, processes, maps and evaluates. We will show how it works, what we measured, and where the markers matter.');

// 2. Problem
s = content('A phone, a room, ten markers', 'Introduction');
text(s, 'Estimate the trajectory of a phone carried through a room, build a map of ArUco markers on the walls, and show one against the other — with numbers. The markers must support the estimator, not replace it.', { x: 0.5, y: 1.2, w: 9.0, h: 0.75, fontSize: 15 });
card(s, 0.5, 2.15, 4.4, 1.35, 'Landmarks', 'Mapping mode: marker poses are unknowns, estimated with the trajectory.', HEX.blue);
card(s, 5.1, 2.15, 4.4, 1.35, 'Loop-closure identifiers', 'A marker seen again after ≥ 8 s ties the current keyframe to its first sighting.', HEX.orange);
card(s, 0.5, 3.7, 4.4, 1.35, 'Anchors', 'Anchoring mode: tape-measured markers fix the room frame through priors.', HEX.orange);
card(s, 5.1, 3.7, 4.4, 1.35, 'Relocalization references', 'Relocalization mode: a saved map places a later run from its first sighting.', HEX.blue);
s.addNotes('All four roles from the handout are implemented as three modes of one pose graph.');

// 3. Architecture
pres.addSection({ title: 'System' });
s = content('Everything runs on the phone', 'System');
image(s, 'architecture.png', 0.5, 1.15, 5.9, 3.2);
bullets(s, [
  'Swift: ARKit + CoreMotion, image reduction, one clock',
  'Dart: recorder, detection, our pose graph, screens',
  'Live and replayed data share one interface: a session is re-processed with the code that ran live',
], { x: 6.7, y: 1.3, w: 2.9, h: 3.4, fontSize: 13 });
text(s, 'ARKit is used only for relative motion between keyframes; trajectory and markers come from our own optimizer.', { x: 0.5, y: 4.55, w: 8.7, h: 0.5, fontSize: 12, italic: true, color: HEX.ink2 });

// 4. Acquisition and calibration
s = content('Synchronized sensing and calibration', 'System');
stat(s, 0.5, 1.2, 2.9, '100 Hz', 'IMU, with camera frames at 10 Hz (960×720), on one clock; 0 dropped frames');
stat(s, 3.55, 1.2, 2.9, '0.397 px', 'calibration RMS (18 views, board on a laptop screen); fx 726.2 vs ARKit 721.8');
stat(s, 6.6, 1.2, 2.9, '0.10°', 'measured camera–IMU rotation vs Apple\'s documented axes');
bullets(s, [
  'Focus locked, so intrinsics are fixed for the whole run; exact rescaling for the 2×2 box filter',
  'Our calibration adds the radial distortion ARKit does not report (≈ 1.5 px at the corners)',
  'Time offset: no large offset (residual same at 0 and 0.3 ms); the estimator uses 0',
  'Each recording is a self-describing folder: frames, poses, IMU, metadata, results',
], { x: 0.5, y: 3.0, w: 9.0, h: 2.0, fontSize: 13 });

// 5. Markers
s = content('Markers: detect, reject, disambiguate', 'System');
bullets(s, [
  'OpenCV ArUco (DICT_4X4_50), sub-pixel corners, IPPE gives both poses of the square',
  'Rejection rules: unknown ID, small, no pose, reprojection > 2 px, angle > 65°, ambiguous',
  'Head-on views are ambiguous in every single image — resolved with gravity (markers hang upright) and with other views (the true pose repeats, the flipped one turns)',
  'Ambiguous corners still enter the graph; the PnP pose only initializes',
], { x: 0.5, y: 1.2, w: 5.6, h: 3.8, fontSize: 13 });
s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: 6.5, y: 1.25, w: 3.0, h: 3.6, rectRadius: 0.08, fill: { color: HEX.light }, line: { color: HEX.light }, objectName: name('panel') });
stat(s, 6.75, 1.4, 2.6, '77', 'accepted views of marker 4 on the closed loop after resolving (before: 0)');
stat(s, 6.75, 3.05, 2.6, '292', 'views resolved (155 by gravity, 137 by other views); normals agree within ≈ 1°', HEX.blue);
s.addNotes('A keyboard decoded as ID 17 and passed every geometric rule, hence the unknown-ID rule.');

// 6. Estimation
pres.addSection({ title: 'Estimation' });
s = content('A pose graph of our own', 'Estimation');
s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: 0.5, y: 1.2, w: 9.0, h: 0.85, rectRadius: 0.08, fill: { color: HEX.navy }, line: { color: HEX.navy }, objectName: name('eqbox') });
image(s, 'cost_function.png', 0.7, 1.225, 8.6, 0.8);
card(s, 0.5, 2.3, 2.9, 2.2, 'Odometry', 'ARKit\'s relative pose between consecutive keyframes. σ = 2 mm + 2 % of the step, 0.3°; ×10 across tracking gaps or when the gyro check flags the edge.', HEX.gray);
card(s, 3.55, 2.3, 2.9, 2.2, 'Marker corners', 'Four corners projected through the calibrated camera with distortion, σ = 0.5 px, Huber loss, gating after the first solve.', HEX.orange);
card(s, 6.6, 2.3, 2.9, 2.2, 'Priors', 'Anchoring: surveyed markers at 5 mm / 0.5°. Relocalization: saved-map markers held fixed.', HEX.blue);
s.addNotes('State: keyframe poses X_k and marker poses L_i in SE(3). ARKit estimates velocity and biases internally; our IMU state appears in the dead-reckoning baseline.');

// 7. Solver and loop closure
s = content('Solver and loop closure', 'Estimation');
bullets(s, [
  'Levenberg–Marquardt on SE(3), analytic Jacobians, checked against finite differences',
  'Poses form a block-tridiagonal system: O(n) elimination, then a small dense Schur complement for the markers',
  'Incremental mapper: keyframes in time order, re-solve at every loop closure — a batch start from drifted odometry fell into a local minimum (60 cm in simulation)',
  'A loop closes at the first accepted re-sighting — the fix that found the missing closures on our first device loop',
], { x: 0.5, y: 1.2, w: 5.4, h: 3.9, fontSize: 13 });
s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: 6.3, y: 1.25, w: 3.2, h: 3.6, rectRadius: 0.08, fill: { color: HEX.light }, line: { color: HEX.light }, objectName: name('panel') });
text(s, 'Simulation, before the device', { x: 6.5, y: 1.4, w: 2.8, h: 0.35, fontSize: 13, bold: true, color: HEX.navy });
stat(s, 6.5, 1.8, 2.8, '4 cm', 'mapping RMSE, from 21 cm with drifting odometry (5 seeds)');
stat(s, 6.5, 3.25, 2.8, '0.5 cm', 'anchoring and relocalization RMSE', HEX.blue);

// 8. Experiments
pres.addSection({ title: 'Experiments' });
s = content('Experiments and ground truth', 'Experiments');
s.addTable([
  [{ text: 'Experiment', options: { bold: true, color: HEX.white, fill: { color: HEX.navy } } }, { text: 'Session', options: { bold: true, color: HEX.white, fill: { color: HEX.navy } } }, { text: 'Walk', options: { bold: true, color: HEX.white, fill: { color: HEX.navy } } }],
  ['Simple path', 'simple1', 'L path out and back, 6.3 m'],
  ['Marker loss', 'loss1', '12.8 m; 9 s with no marker'],
  ['Closed loop', 'loop3', 'around the room, 15.9 m'],
  ['Repeat run', 'repeat1', 'relocalized in the loop3 map'],
  ['Difficult', 'hard1, sparse', 'fast walking; half the markers'],
  ['Anchoring', 'anchor1', 'past four tape-measured markers'],
], { x: 0.5, y: 1.2, w: 5.4, colW: [1.35, 1.25, 2.8], fontFace: THEME.bodyFontFace, fontSize: 12, color: HEX.ink, border: { type: 'solid', pt: 0.5, color: 'DDDDDD' }, rowH: 0.42, objectName: name('table') });
card(s, 6.2, 1.2, 3.3, 1.75, 'Resting spot', 'Start and end in one taped spot: the true start–end gap is zero. Repeatable to 1–2 cm.', HEX.orange);
card(s, 6.2, 3.15, 3.3, 1.75, 'Tape survey', 'Markers 0–3 measured from a floor corner, for anchoring and marker accuracy.', HEX.blue);
s.addNotes('iPhone 15, ten 14.2 cm markers upright at 1.2–1.6 m. Every run is processed with marker observations on and off: the baseline on the same data.');

// 9. Closed loop
pres.addSection({ title: 'Results' });
s = content('Closed loop: 2 cm after 16 m', 'Results');
image(s, 'loop3_map.png', 0.4, 1.1, 5.75, 4.25);
stat(s, 6.5, 1.2, 3.0, '1.96 cm', 'end error with marker factors (ARKit only: 2.30 cm)');
stat(s, 6.5, 2.55, 3.0, '4', 'loop closures; residuals 1–12 cm', HEX.blue);
text(s, '181 keyframes, 10 markers, 11 LM iterations, 225 ms on the phone.', { x: 6.5, y: 3.95, w: 3.0, h: 0.8, fontSize: 12, color: HEX.ink2 });

// 10. End-point errors (native chart)
s = content('ARKit drifts little in one room', 'Results');
const cats = ['loop3', 'loop3 sparse', 'loss1', 'hard1', 'simple1'];
s.addChart(pres.charts.BAR, [
  { name: 'With marker factors', labels: cats, values: [1.96, 1.95, 2.24, 2.39, 4.09] },
  { name: 'ARKit only', labels: cats, values: [2.30, 2.30, 1.81, 1.26, 3.95] },
], {
  x: 0.4, y: 1.1, w: 5.9, h: 4.1, barDir: 'col', barGapWidthPct: 60, chartColors: [HEX.blue, HEX.gray],
  showValue: true, dataLabelPosition: 'outEnd', dataLabelFontSize: 10, dataLabelColor: HEX.ink2, dataLabelFormatCode: '0.00', dataLabelFontFace: '+mn-lt',
  showLegend: true, legendPos: 't', legendFontSize: 11, legendFontFace: '+mn-lt',
  catAxisLabelColor: HEX.ink2, catAxisLabelFontSize: 11, catAxisLabelFontFace: '+mn-lt', valAxisLabelColor: HEX.ink2, valAxisLabelFontSize: 10, valAxisLabelFontFace: '+mn-lt',
  valAxisTitle: 'end error (cm)', showValAxisTitle: true, valAxisTitleFontSize: 11, valAxisTitleColor: HEX.ink2, valAxisTitleFontFace: '+mn-lt',
  valAxisMinVal: 0, valAxisMaxVal: 5, valGridLine: { color: 'E6E6E6', size: 0.5 }, catGridLine: { style: 'none' }, objectName: name('chart'),
});
bullets(s, [
  '1.3–2.3 cm over 12–16 m: at the resolution of the resting spot (1–2 cm)',
  'So on closed walks the two cannot be told apart — we do not claim an improvement there',
  'With markers the error is steadier: 1.96–2.39 cm on the loops',
  '9 s without markers and fast walking: tracking held throughout',
], { x: 6.6, y: 1.3, w: 3.0, h: 3.8, fontSize: 13 });

// 11. Relocalization
s = content('Where markers matter: the repeat run', 'Results');
image(s, 'repeat1_reloc.png', 0.4, 1.1, 5.75, 4.25);
stat(s, 6.5, 1.2, 3.0, '3.0 cm', 'end error, relocalized with every marker observation');
stat(s, 6.5, 2.55, 3.0, '16.3 cm', 'one marker fix, then odometry only', HEX.gray);
text(s, 'First fix after 0.0 s: marker 1 was in the first frame. The map origin is the resting spot, so it is the true end point.', { x: 6.5, y: 3.95, w: 3.0, h: 0.9, fontSize: 12, color: HEX.ink2 });

// 12. Anchoring
s = content('Markers within 1 cm of the tape', 'Results');
image(s, 'anchor1_markers.png', 0.4, 1.15, 6.0, 2.36);
stat(s, 6.7, 1.15, 2.8, '0.92 cm', 'mapping: camera only, knowing just the printed size (max 1.09 cm)');
stat(s, 6.7, 2.6, 2.8, '0.63 cm', 'anchoring to the survey (max 1.00 cm)', HEX.blue);
bullets(s, [
  'The camera found a tape mistake: marker 1 was written down at 0.85 m; the map said 1.42 m; the re-measure gave 1.40 m',
  'Orientation error 2.2–2.9° mean; camera heading 1.1–1.5°',
], { x: 0.5, y: 3.85, w: 6.0, h: 1.3, fontSize: 13 });

// 13. Baselines
s = content('Without vision, the IMU is lost in seconds', 'Results');
image(s, 'imu_drift.png', 0.4, 1.15, 5.6, 2.71);
bullets(s, [
  'Dead reckoning with biases from a still window: 1–2 m off after 5 s, 30 m after 27 s',
  'Inertial data is useful fused with vision — inside ARKit, and in our gyro check of every odometry edge',
], { x: 0.5, y: 4.0, w: 5.5, h: 1.2, fontSize: 13 });
image(s, 'loss1_gap.png', 6.25, 1.25, 3.3, 2.33);
text(s, 'Marker loss: 9 s and 1.6 m with no marker in view; odometry carries the gap, end error 2.2 cm.', { x: 6.25, y: 3.75, w: 3.3, h: 1.0, fontSize: 12, color: HEX.ink2 });

// 14. Discussion
pres.addSection({ title: 'Conclusions' });
s = content('What the markers change', 'Conclusions');
card(s, 0.5, 1.2, 4.4, 1.75, 'Observability', 'Visual–inertial odometry sees roll, pitch and scale, not absolute position and yaw. One known marker fixes all four.', HEX.orange);
card(s, 5.1, 1.2, 4.4, 1.75, 'Drift', 'Unknown markers cannot fix the frame, but each re-sighting measures and removes the drift since the first one.', HEX.blue);
card(s, 0.5, 3.15, 4.4, 1.75, 'Scale', 'The printed side is a second scale source; it agrees with ARKit\'s to about 1 cm over 1.4 m.', HEX.blue);
card(s, 5.1, 3.15, 4.4, 1.75, 'Failure modes', 'Head-on ambiguity, false IDs in the scene, ARKit stuck relocalizing — each found on the device and handled.', HEX.orange);

// 15. Limitations
s = content('Limitations and next steps', 'Conclusions');
bullets(s, [
  'Ground truth of 1–2 cm cannot resolve ARKit\'s drift in one room: floor checkpoints or motion capture next',
  'Four surveyed markers and a short anchoring walk',
  'Live map and live relocalization not timed on the device',
  'IMU fused inside ARKit, not in our graph: preintegration factors would add velocity and biases',
  'Memory 0.48–0.51 GB; power only bounded (battery unchanged over a 31 s walk)',
  'One phone, one room; poor lighting and occlusion not tested',
], { x: 0.5, y: 1.2, w: 5.6, h: 3.9, fontSize: 14 });
s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: 6.5, y: 1.25, w: 3.0, h: 3.6, rectRadius: 0.08, fill: { color: HEX.light }, line: { color: HEX.light }, objectName: name('panel') });
stat(s, 6.75, 1.4, 2.6, '157', 'automated tests, simulator with fixed thresholds', HEX.blue);
stat(s, 6.75, 3.05, 2.6, '8', 'device recordings in the dataset, each re-processable');

// 16. Close
s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Conclusions' });
s.addText('Live demonstration', { placeholder: 'title' });
s.addText([
  { text: 'Record → detect → optimize → map → results, on the phone', options: { breakLine: true } },
  { text: 'github.com/NT1906/VSLAM', options: { color: HEX.white } },
], { placeholder: 'body' });

(async () => {
  const out = path.join(DIR, 'slides.pptx');
  await pres.writeFile({ fileName: out });
  if (process.env.APPLY_THEME) await require(process.env.APPLY_THEME).applyTheme(out, THEME);
  console.log('wrote slides.pptx');
})();
