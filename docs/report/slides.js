// Presentation deck (10 slides): node slides.js
// Needs the npm package pptxgenjs. Figures: tools/make_slide_figures.py
// (all drawn from the recordings; no screenshots).
// APPLY_THEME=<path to apply_theme.js> optionally writes the theme colours.
const path = require('path');
const pptxgen = require('pptxgenjs');

const DIR = __dirname;
const fig = (f) => path.join(DIR, 'figures', f);
const sfig = (f) => path.join(DIR, 'figures', 'slides', f);

const HEX = {
  ink: '101317', ink2: '1B2027', text: '14171C', muted: '6B7280', faint: 'A3AAB5', rule: 'DADDE2', mist: 'F3F4F6',
  orange: 'FF5A1F', green: '2FD27A', white: 'FFFFFF', pale: 'C9CED6', darkrule: '2A313B',
};
const THEME = {
  name: 'VSLAM',
  headFontFace: 'Arial',
  bodyFontFace: 'Arial',
  colors: {
    dk1: HEX.text, lt1: HEX.white, dk2: HEX.ink, lt2: HEX.mist,
    accent1: HEX.orange, accent2: HEX.green, accent3: '3A7BD5', accent4: HEX.faint, accent5: 'F2A600', accent6: '7A5AE0',
    hlink: '3A7BD5', folHlink: '7A5AE0',
  },
};

const pres = new pptxgen();
pres.layout = 'LAYOUT_16x9'; // 10 × 5.625 in
pres.title = 'Where am I? An iPhone that maps a room using wall markers';
pres.author = 'Sriram Abbaraju, Nisarg Trivedi, Yashvi Doshi';
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };

pres.defineSlideMaster({ title: 'DARK', background: { color: HEX.ink }, objects: [] });
pres.defineSlideMaster({
  title: 'CONTENT',
  background: { color: HEX.white },
  objects: [
    { placeholder: { options: { name: 'title', type: 'title', x: 0.55, y: 0.62, w: 8.9, h: 0.62, fontFace: 'Arial', fontSize: 27, bold: true, color: HEX.text, valign: 'top', align: 'left', margin: 0 }, text: '' } },
    { text: { text: 'IE415 · Visual–inertial SLAM on an iPhone', options: { x: 1.0, y: 5.2, w: 4, h: 0.25, fontFace: 'Arial', fontSize: 9, color: HEX.faint, margin: 0, valign: 'middle' } } },
  ],
  slideNumber: { x: 9.0, y: 5.2, w: 0.45, h: 0.25, fontFace: 'Arial', fontSize: 9, color: HEX.faint, align: 'right' },
});

let k = 0;
const name = (s) => `${s}-${++k}`;
const text = (s, t, o) => s.addText(t, { isTextBox: true, fontFace: 'Arial', color: HEX.text, fontSize: 14, valign: 'top', margin: 0, objectName: name('text'), ...o });
const rule = (s, x, y, w, color = HEX.rule) => s.addShape(pres.shapes.LINE, { x, y, w, h: 0, line: { color, width: 0.75 }, objectName: name('rule') });
const vrule = (s, x, y, h, color = HEX.rule) => s.addShape(pres.shapes.LINE, { x, y, w: 0, h, line: { color, width: 0.75 }, objectName: name('rule') });
const kicker = (s, t, o = {}) => text(s, t.toUpperCase(), { x: 0.55, y: 0.32, w: 8.9, h: 0.25, fontSize: 10, bold: true, color: HEX.orange, charSpacing: 1.5, ...o });
const img = (s, file, x, y, w, h, alt, o = {}) => s.addImage({ path: file, x, y, w, h, objectName: name('image'), altText: alt, ...o });
// Slide index motif: the real ArUco pattern of one marker ID, like the sheets on our walls.
const tag = (s, id) => img(s, sfig(`glyph_${id}.png`), 0.55, 5.18, 0.28, 0.28, `ArUco marker ${id}`);
function content(kick, title, section, id) {
  const s = pres.addSlide({ masterName: 'CONTENT', sectionTitle: section });
  kicker(s, kick);
  s.addText(title, { placeholder: 'title' });
  tag(s, id);
  return s;
}
function bigNumber(s, x, y, w, big, label, color = HEX.text, size = 30) {
  text(s, big, { x, y, w, h: 0.55, fontSize: size, bold: true, color, valign: 'bottom' });
  text(s, label, { x, y: y + 0.6, w, h: 0.5, fontSize: 11, color: HEX.muted });
}

// 1. Title ---------------------------------------------------------------------
pres.addSection({ title: 'Introduction' });
let s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Introduction' });
img(s, sfig('hero_demo.png'), 4.5, 0, 5.5, 5.625, 'Our demo walk drawn from the recording: the optimized path, ARKit alone, loop closures and the ten markers');
text(s, 'IE415 · CONTROL OF AUTONOMOUS SYSTEMS', { x: 0.6, y: 0.55, w: 3.8, h: 0.25, fontSize: 10, bold: true, color: HEX.orange, charSpacing: 1.5 });
text(s, 'Where am I?', { x: 0.6, y: 1.35, w: 3.9, h: 0.95, fontSize: 46, bold: true, color: HEX.white, valign: 'bottom' });
text(s, 'An iPhone that maps a room, and finds itself in it, using ten printed markers on the walls.', { x: 0.6, y: 2.45, w: 3.7, h: 1.0, fontSize: 16, color: HEX.pale });
rule(s, 0.6, 3.75, 3.6, HEX.darkrule);
text(s, [
  { text: 'Sriram Abbaraju · Nisarg Trivedi · Yashvi Doshi', options: { breakLine: true, color: HEX.white } },
  { text: 'Visual–inertial SLAM with ArUco markers', options: { color: HEX.faint } },
], { x: 0.6, y: 3.9, w: 3.8, h: 0.6, fontSize: 12, paraSpaceAfter: 4 });
[['our path', HEX.orange, 'solid'], ['ARKit alone', HEX.faint, 'dash'], ['loop closure', null, null]].forEach(([l, col, dash], i) => {
  const x = 0.6 + i * 1.2;
  if (col) s.addShape(pres.shapes.LINE, { x, y: 4.97, w: 0.28, h: 0, line: { color: col, width: 2, dashType: dash }, objectName: name('legend') });
  else s.addShape(pres.shapes.OVAL, { x: x + 0.07, y: 4.9, w: 0.14, h: 0.14, fill: { color: HEX.ink }, line: { color: HEX.white, width: 1.25 }, objectName: name('legend') });
  text(s, l, { x: x + 0.34, y: 4.87, w: 0.85, h: 0.2, fontSize: 9, color: HEX.pale, valign: 'middle' });
});
s.addNotes('Hi. Our project answers one question for a phone: where am I? We built an app that tracks a phone as you walk around a room, and maps ten printed markers on the walls. Everything runs on the iPhone. The picture is drawn from our real demo walk: the orange line is our path, 15.6 metres, with all ten markers and five loop closures.');

// 2. Problem and idea ------------------------------------------------------------
s = content('01 — The problem', 'Indoors, the phone drifts', 'Introduction', 1);
text(s, 'A phone can track its own motion, but every step adds a tiny error. After a while it is no longer sure where it is, like walking with your eyes closed.', { x: 0.55, y: 1.45, w: 4.9, h: 0.95, fontSize: 15, color: HEX.muted });
text(s, [{ text: 'Our idea: ', options: { bold: true, color: HEX.text } }, { text: 'ten printed squares on the walls. They never move, so the phone can use them as landmarks to correct itself, build a map, and find its place again later.' }],
  { x: 0.55, y: 2.55, w: 4.9, h: 1.15, fontSize: 15, color: HEX.muted });
[['1', 'iPhone 15'], ['10', 'ArUco markers'], ['14.2 cm', 'per marker'], ['0', 'extra hardware']].forEach(([b, l], i) => {
  const x = 0.55 + [0, 0.95, 2.3, 3.75][i];
  if (i) vrule(s, x - 0.15, 4.05, 0.85);
  bigNumber(s, x, 3.95, [0.8, 1.2, 1.3, 1.4][i], b, l, HEX.text, 22);
});
s.addShape(pres.shapes.RECTANGLE, { x: 5.95, y: 0, w: 4.05, h: 5.625, fill: { color: HEX.mist }, line: { color: HEX.mist }, objectName: name('panel') });
img(s, sfig('glyph_0.png'), 6.6, 0.85, 2.75, 2.75, 'ArUco marker 0, the real pattern printed for the walls');
text(s, 'Marker 0, as printed', { x: 6.45, y: 3.85, w: 3.05, h: 0.3, fontSize: 12, bold: true, align: 'center' });
text(s, 'A 4×4 black-and-white code. The phone reads its ID and measures its four corners.', { x: 6.45, y: 4.2, w: 3.05, h: 0.6, fontSize: 11, color: HEX.muted, align: 'center' });
s.addNotes('Indoors, GPS does not work. The phone can track its own motion, but small errors add up, so it drifts. Our idea: put ten printed squares on the walls. This is marker zero. They never move, so the phone can use them as landmarks to correct itself, build a map, and find its place again later.');

// 3. How it works -----------------------------------------------------------------
pres.addSection({ title: 'How it works' });
s = content('02 — How it works', 'Five steps, all on the phone', 'How it works', 2);
const steps = [
  ['01', 'Sense', 'Camera at 10 Hz and motion sensor at 100 Hz, on one clock', sfig('imu_trace.png'), 'Gyroscope trace from a recording'],
  ['02', 'Detect', 'Find the markers in each image and check them', sfig('detect_render.png'), 'One of our markers as the detector found it: ID, corners and distance'],
  ['03', 'Connect', 'Join phone positions and markers into a graph', sfig('posegraph_loop3.png'), 'Pose graph of the closed loop'],
  ['04', 'Optimize', 'Adjust everything until all measurements agree', sfig('hero_demo.png'), 'Optimized demo walk'],
  ['05', 'Show', 'Map, path and scores on the screen', sfig('repeat_run.png'), 'Path and markers on the map'],
];
steps.forEach(([n, head, body, file, alt], i) => {
  const x = 0.55 + i * 1.8;
  rule(s, x, 1.5, 1.62, i === 0 ? HEX.orange : HEX.rule);
  text(s, n, { x, y: 1.6, w: 1.6, h: 0.3, fontSize: 11, bold: true, color: HEX.orange });
  text(s, head, { x, y: 1.88, w: 1.6, h: 0.35, fontSize: 16, bold: true });
  text(s, body, { x, y: 2.25, w: 1.6, h: 0.72, fontSize: 11, color: HEX.muted });
  img(s, file, x, 3.1, 1.62, 1.85, alt, { sizing: { type: 'cover', w: 1.62, h: 1.85 } });
});
s.addNotes('Five steps. One: the phone senses, the camera ten times a second and the motion sensor a hundred times a second, all on one clock. Two: it finds the markers in the images. Three: it connects phone positions and markers into a graph. Four: it optimizes that graph. Five: it shows the map and the scores. Every picture here is from our own recordings.');

// 4. Sensing -----------------------------------------------------------------------
s = content('03 — Step 1: sensing', 'Clean, synchronized data comes first', 'How it works', 3);
[['100 Hz', 'motion sensor (IMU): accelerometer and gyroscope'], ['10 Hz', 'camera images, 960 × 720'], ['0', 'dropped frames, in every experiment'], ['0.397 px', 'camera calibration error, from a chessboard']].forEach(([b, l], i) => {
  const y = 1.45 + i * 0.9;
  rule(s, 0.55, y, 3.7);
  text(s, b, { x: 0.55, y: y + 0.12, w: 1.7, h: 0.6, fontSize: 26, bold: true, color: i === 0 ? HEX.orange : HEX.text, valign: 'middle' });
  text(s, l, { x: 2.35, y: y + 0.12, w: 1.9, h: 0.6, fontSize: 11, color: HEX.muted, valign: 'middle' });
});
img(s, sfig('imu_trace.png'), 4.75, 1.45, 4.7, 1.79, 'Twelve seconds of gyroscope data at 100 Hz');
[['One clock', 'Camera and IMU are stamped on the same clock, so their data lines up exactly.'],
  ['Calibrated', 'Lens bending is measured and corrected. Camera and IMU agree to 0.1°.'],
  ['Saved', 'Images and sensor data go into one folder we can replay later.']].forEach(([h, b], i) => {
  const x = 4.75 + i * 1.6;
  text(s, h, { x, y: 3.55, w: 1.45, h: 0.3, fontSize: 12, bold: true });
  text(s, b, { x, y: 3.88, w: 1.45, h: 1.1, fontSize: 11, color: HEX.muted });
});
s.addNotes('Good results need good data. The motion sensor gives a hundred readings a second, the camera ten frames a second, on one shared clock. The orange line is the phone turning, from the gyroscope. We calibrated the camera to a third of a pixel, no frames were dropped, and every walk is saved so it can be replayed.');

// 5. Markers -------------------------------------------------------------------------
s = content('04 — Step 2: seeing the markers', 'Find them, check them, trust them', 'How it works', 4);
img(s, sfig('detect_render.png'), 0.55, 1.45, 2.6, 0.914, 'Markers 7, 6 and 5 redrawn where the detector found them, with corners and distances');
text(s, 'What the detector found: ID, 4 corners, distance', { x: 0.55, y: 2.42, w: 2.6, h: 0.2, fontSize: 9, color: HEX.faint });
img(s, sfig('mirror_trick.png'), 0.55, 2.85, 2.6, 1.544, 'Side view: the upright reading of a wall marker is kept, the tilted mirror reading is dropped');
text(s, 'The mirror trick, seen from the side', { x: 0.55, y: 4.47, w: 2.6, h: 0.2, fontSize: 9, color: HEX.faint });
[['Detect', 'Find each square, read its ID, measure its four corners and its distance.'],
  ['Check', 'Throw out views that are blurry, tiny, too slanted, or not one of our IDs. A keyboard once read as marker 17.'],
  ['Fix the mirror trick', 'Seen straight on, a square can look flipped. Gravity (markers hang upright) and other views tell which way is right.']].forEach(([h, b], i) => {
  const y = 1.4 + i * 1.2;
  rule(s, 3.55, y, 3.35);
  text(s, `0${i + 1}`, { x: 3.55, y: y + 0.12, w: 0.45, h: 0.3, fontSize: 11, bold: true, color: HEX.orange });
  text(s, h, { x: 4.05, y: y + 0.1, w: 2.85, h: 0.32, fontSize: 14, bold: true });
  text(s, b, { x: 4.05, y: y + 0.44, w: 2.85, h: 0.72, fontSize: 11, color: HEX.muted });
});
text(s, '77', { x: 7.35, y: 1.3, w: 2.1, h: 0.95, fontSize: 54, bold: true, color: HEX.orange, valign: 'bottom' });
text(s, 'usable views of marker 4 after fixing the mirror trick. Before: 0.', { x: 7.35, y: 2.25, w: 2.1, h: 0.65, fontSize: 11, color: HEX.muted });
text(s, '292', { x: 7.35, y: 3.1, w: 2.1, h: 0.95, fontSize: 54, bold: true, valign: 'bottom' });
text(s, 'marker views rescued on one walk around the room.', { x: 7.35, y: 4.05, w: 2.1, h: 0.65, fontSize: 11, color: HEX.muted });
s.addNotes('Here is a real frame from our walk: markers 5, 6 and 7 found, each with its distance. The app checks every view and throws out bad ones; once a keyboard was read as marker 17. The tricky part: a square seen straight on can look flipped, like a mirror image. Gravity and other views tell us which is right. That rescued 292 views; marker 4 went from zero usable views to 77.');

// 6. Pose graph (dark) ------------------------------------------------------------------
pres.addSection({ title: 'The optimizer' });
s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'The optimizer' });
img(s, sfig('posegraph_loop3.png'), 0, 0, 6.0, 5.625, 'The pose graph of our closed-loop walk: keyframes, marker sightings and loop closures');
text(s, '05 — STEPS 3 AND 4', { x: 6.4, y: 0.55, w: 3.2, h: 0.25, fontSize: 10, bold: true, color: HEX.orange, charSpacing: 1.5 });
text(s, 'The pose graph', { x: 6.4, y: 0.88, w: 3.2, h: 0.55, fontSize: 27, bold: true, color: HEX.white });
[['dot', HEX.white, 'Where the phone was', '181 snapshots on one walk, joined by its own motion.'],
  ['line', HEX.green, 'Marker sightings', 'Each green line: this marker was seen from here.'],
  ['line', HEX.orange, 'Loop closures', 'Back at a marker seen earlier: the end of the walk is tied to the start, so the drift is removed.']].forEach(([sym, col, h, b], i) => {
  const y = 1.7 + i * 0.92;
  if (sym === 'dot') s.addShape(pres.shapes.OVAL, { x: 6.45, y: y + 0.09, w: 0.12, h: 0.12, fill: { color: col }, line: { color: col }, objectName: name('legend') });
  else s.addShape(pres.shapes.LINE, { x: 6.4, y: y + 0.15, w: 0.24, h: 0, line: { color: col, width: 2.5 }, objectName: name('legend') });
  text(s, h, { x: 6.75, y, w: 2.9, h: 0.3, fontSize: 13, bold: true, color: HEX.white });
  text(s, b, { x: 6.75, y: y + 0.3, w: 2.85, h: 0.58, fontSize: 11, color: HEX.pale });
});
rule(s, 6.4, 4.5, 3.2, HEX.darkrule);
text(s, [{ text: 'The optimizer ', options: { bold: true, color: HEX.white } }, { text: 'moves every dot and marker until all the lines agree as well as possible: 225 ms on the phone.' }], { x: 6.4, y: 4.6, w: 3.2, h: 0.72, fontSize: 11, color: HEX.pale });
s.addNotes('This is the real graph from our closed-loop walk. White dots are where the phone was. Green lines are marker sightings. Orange lines are loop closures: the phone came back to a marker it saw earlier, which ties the end of the walk to the start. The optimizer, Levenberg–Marquardt, moves everything until all the lines agree. On the phone this takes about a quarter of a second.');

// 7. Control concepts ---------------------------------------------------------------------
pres.addSection({ title: 'Control concepts' });
s = content('06 — From the course', 'Control concepts we used from IE415', 'Control concepts', 6);
const rows = [
  ['State estimation', 'Work out what we cannot measure directly', 'Phone and marker positions'],
  ['Sensor fusion', 'Combine sensors so each corrects the others', 'Camera + IMU + markers'],
  ['Optimal estimation', 'Choose the answer that fits all data best', 'Least squares, Levenberg–Marquardt'],
  ['Feedback correction', 'Use a measured error to correct the estimate', 'Loop closure at a known marker'],
  ['Noise and weighting', 'Trust each sensor according to its noise', '0.5 px corners, 2 mm + 2 % motion'],
  ['Observability', 'Some states cannot be seen by some sensors', 'One marker fixes position and heading'],
  ['Robust estimation', 'Do not let bad data ruin the result', 'Checks, Huber cost, gating'],
  ['Dead reckoning', 'Integrating sensors alone drifts away', 'IMU alone: 30 m off in 30 s'],
];
text(s, 'Concept', { x: 0.55, y: 1.38, w: 2.3, h: 0.25, fontSize: 10, bold: true, color: HEX.faint });
text(s, 'In simple words', { x: 2.95, y: 1.38, w: 3.4, h: 0.25, fontSize: 10, bold: true, color: HEX.faint });
text(s, 'Where it is in our system', { x: 6.45, y: 1.38, w: 3.0, h: 0.25, fontSize: 10, bold: true, color: HEX.faint });
rows.forEach(([c, w, where], i) => {
  const y = 1.68 + i * 0.425;
  rule(s, 0.55, y, 8.9, i === 0 ? HEX.text : HEX.rule);
  text(s, c, { x: 0.55, y: y + 0.07, w: 2.3, h: 0.3, fontSize: 12.5, bold: true, valign: 'middle' });
  text(s, w, { x: 2.95, y: y + 0.07, w: 3.4, h: 0.3, fontSize: 12, color: HEX.muted, valign: 'middle' });
  text(s, where, { x: 6.45, y: y + 0.07, w: 3.0, h: 0.3, fontSize: 12, valign: 'middle' });
});
rule(s, 0.55, 1.68 + rows.length * 0.425, 8.9);
s.addNotes('These are the ideas from our course that the project uses. State estimation and sensor fusion: we work out where the phone and markers are by combining sensors. Optimal estimation: the answer that fits everything best. Feedback correction: the error at a known marker corrects the path, that is our loop closure. Noise weighting, observability, robust estimation, and dead reckoning, which shows why integrating the IMU alone drifts away.');

// 8. Results ----------------------------------------------------------------------------
pres.addSection({ title: 'Results' });
s = content('07 — Results', 'Coming back to a saved map: 3 cm', 'Results', 7);
text(s, 'Five experiments: simple path · marker loss (9 s) · closed loop · repeat run · fast walking with few markers', { x: 0.55, y: 1.22, w: 8.9, h: 0.25, fontSize: 11, color: HEX.muted });
img(s, sfig('repeat_run.png'), 0.5, 1.55, 4.1, 3.53, 'The repeat run inside the saved map: our path using every marker and the path using only the first marker');
img(s, sfig('repeat_zoom.png'), 5.2, 1.6, 1.55, 1.55, 'The end of the repeat run, zoomed in, 10 cm grid');
text(s, [{ text: '3.0 cm', options: { bold: true, color: HEX.orange, fontSize: 22, breakLine: true } }, { text: 'end error using every marker it sees', options: { color: HEX.muted } }], { x: 6.95, y: 1.6, w: 2.5, h: 0.75, fontSize: 11 });
text(s, [{ text: '16.3 cm', options: { bold: true, color: HEX.faint, fontSize: 22, breakLine: true } }, { text: 'using only the first marker', options: { color: HEX.muted } }], { x: 6.95, y: 2.42, w: 2.5, h: 0.75, fontSize: 11 });
text(s, 'The end, zoomed. + is the true end point; grid 10 cm.', { x: 5.2, y: 3.2, w: 4.25, h: 0.25, fontSize: 9, color: HEX.faint });
rule(s, 5.2, 3.62, 4.25);
[['1.96 cm', 'end error, 15.9 m loop'], ['0.92 cm', 'markers vs. tape measure'], ['30 m+', 'IMU alone after 30 s']].forEach(([b, l], i) => {
  bigNumber(s, 5.2 + i * 1.45, 3.75, 1.35, b, l, HEX.text, 20);
});
s.addNotes('We ran all five experiments from the handout. The biggest win is coming back to a saved map. Using every marker it sees, the walk ended 3 centimetres from the true end point, against 16 using only the first marker. On a full loop the end error was under 2 centimetres after almost 16 metres. The camera alone placed the markers within 1 centimetre of a tape measure. And the IMU alone drifts by tens of metres in half a minute. Honest note: in one room ARKit alone is already about 2 centimetres, so on loops the markers change little; they matter most when coming back.');

// 9. App ---------------------------------------------------------------------------------
pres.addSection({ title: 'The app' });
s = content('08 — The app', 'Everything in one app', 'The app', 8);
s.addShape(pres.shapes.ROUNDED_RECTANGLE, { x: 0.55, y: 1.35, w: 2.25, h: 3.75, rectRadius: 0.18, fill: { color: HEX.ink }, line: { color: HEX.ink }, objectName: name('phone') });
img(s, sfig('hero_demo.png'), 0.65, 1.47, 2.05, 3.27, 'The map the app builds: our demo walk with its markers', { sizing: { type: 'cover', w: 2.05, h: 3.27 } });
text(s, 'The map the app draws', { x: 0.55, y: 4.8, w: 2.25, h: 0.25, fontSize: 9, color: HEX.pale, align: 'center' });
const feats = [
  ['Record', 'Start/Stop; markers outlined live'], ['Diagnostics', 'Tracking, rates, memory, battery'],
  ['Live map', 'The path grows as you walk'], ['Sessions', 'Save, rename, export, replay'],
  ['Optimize', 'Mapping, anchoring, relocalize'], ['Map view', 'Paths and markers; tap one'],
  ['Results', 'Every metric, exported as CSV'], ['Relocalize', 'Find your place in a saved map'],
];
feats.forEach(([h, b], i) => {
  const x = 3.2 + (i % 2) * 3.15;
  const y = 1.38 + Math.floor(i / 2) * 0.66;
  rule(s, x, y, 2.95);
  text(s, h, { x, y: y + 0.08, w: 2.95, h: 0.27, fontSize: 13, bold: true });
  text(s, b, { x, y: y + 0.35, w: 2.95, h: 0.25, fontSize: 11, color: HEX.muted });
});
s.addShape(pres.shapes.RECTANGLE, { x: 3.2, y: 4.15, w: 6.25, h: 0.95, fill: { color: HEX.mist }, line: { color: HEX.mist }, objectName: name('panel') });
[['0 %', 'tracking lost, fast walking'], ['0.5 GB', 'memory while recording'], ['1 of 8', 'walks failed; now blocked'], ['157', 'automated tests pass']].forEach(([b, l], i) => {
  const x = 3.4 + i * 1.53;
  text(s, b, { x, y: 4.22, w: 1.45, h: 0.42, fontSize: 19, bold: true, color: i === 0 ? HEX.orange : HEX.text, valign: 'bottom' });
  text(s, l, { x, y: 4.66, w: 1.45, h: 0.38, fontSize: 9.5, color: HEX.muted });
});
s.addNotes('The app puts everything in one place: record with live marker outlines, check the sensors, watch the live map, keep every walk as a session, optimize in three modes, view the map, read and export the results, and relocalize in a saved map. It is reliable: no tracking lost even when walking fast, about half a gigabyte of memory, and 157 automated tests. One early walk failed because ARKit was stuck; the app now refuses to start in that state.');

// 10. Conclusion (dark) -----------------------------------------------------------------
pres.addSection({ title: 'Conclusion' });
s = pres.addSlide({ masterName: 'DARK', sectionTitle: 'Conclusion' });
text(s, '09 — CONCLUSION', { x: 0.6, y: 0.55, w: 5, h: 0.25, fontSize: 10, bold: true, color: HEX.orange, charSpacing: 1.5 });
text(s, 'A phone, ten squares of paper, and our own optimizer', { x: 0.6, y: 0.9, w: 8.8, h: 1.1, fontSize: 30, bold: true, color: HEX.white });
[['Built', 'Sensing, calibration, marker checks, our own optimizer, maps and scores, all running on an iPhone.'],
  ['Measured', 'About 2 cm on a full loop, 3 cm when coming back to a saved map, markers within 1 cm of the tape.'],
  ['Learned', 'Markers matter most for fixing the room frame and for finding our place again on a later visit.']].forEach(([h, b], i) => {
  const x = 0.6 + i * 3.0;
  rule(s, x, 2.35, 2.7, i === 0 ? HEX.orange : HEX.darkrule);
  text(s, h, { x, y: 2.5, w: 2.7, h: 0.35, fontSize: 16, bold: true, color: HEX.white });
  text(s, b, { x, y: 2.9, w: 2.65, h: 1.0, fontSize: 12, color: HEX.pale });
});
img(s, sfig('glyph_9.png'), 0.6, 4.45, 0.5, 0.5, 'ArUco marker 9');
text(s, [{ text: 'Live demo next', options: { bold: true, color: HEX.white, breakLine: true } }, { text: 'github.com/NT1906/VSLAM', options: { color: HEX.faint } }], { x: 1.3, y: 4.43, w: 5, h: 0.6, fontSize: 13 });
s.addNotes('To sum up: we built a complete SLAM system on an iPhone. We measured about 2 centimetres on a full loop, 3 centimetres when coming back to a saved map, and markers within 1 centimetre of a tape measure. The main lesson: markers matter most for fixing the room frame and finding our place again. Now, the live demo.');

(async () => {
  const out = path.join(DIR, 'slides.pptx');
  await pres.writeFile({ fileName: out });
  if (process.env.APPLY_THEME) await require(process.env.APPLY_THEME).applyTheme(out, THEME);
  console.log('wrote slides.pptx');
})().catch((e) => { console.error(e); process.exit(1); });
