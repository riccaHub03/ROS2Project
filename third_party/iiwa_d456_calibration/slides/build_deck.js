// Calibration deck for the real sorting cell (KUKA LBR iiwa 7 + RealSense D456): what to calibrate, how to run the
// tools in this repository, and the principles behind them. Numbers are read from slides/assets/*.json (copied from
// results/). Style rule from the user: no small or light-coloured annotation text (body >= 15 pt, tables and code
// >= 14 pt, dark text only, no footer, no slide numbers).
// Build: ./build.sh   (needs pptxgenjs: npm install pptxgenjs, or NODE_PATH pointing at a node_modules that has it)
'use strict';
const fs = require('fs');
const path = require('path');
const pptxgen = require('pptxgenjs');

const SKILL = process.env.PPTX_SKILL ||
  '/home/siqin/.claude/skills/synced/af22043f-f6fb-49ff-8480-1880b4fe9d94_2e75dc57-b4a8-467f-9d7d-bf9e093c0af2/pptx';
let applyTheme = null;
try { ({ applyTheme } = require(path.join(SKILL, 'scripts/apply_theme.js'))); } catch (e) { applyTheme = null; }

const HERE = __dirname;
const A = (f) => path.join(HERE, 'assets', f);
const J = (f) => JSON.parse(fs.readFileSync(A(f), 'utf8'));
const OUT = path.join(HERE, 'calibration_real_cell_iiwa_d456.pptx');

// ---------------------------------------------------------------- theme (NPG palette, as the lab-session deck)
const THEME = {
  name: 'Real-cell calibration (NPG)',
  headFontFace: 'Arial',
  bodyFontFace: 'Arial',
  colors: {
    dk1: '1A1A1A', lt1: 'FFFFFF', dk2: '3C5488', lt2: 'F3F4F7',
    accent1: '3C5488', accent2: 'E64B35', accent3: '00A087', accent4: '4DBBD5', accent5: 'F39B7F', accent6: '8491B4',
    hlink: '3C5488', folHlink: '3C5488',
  },
};
const HEX = THEME.colors;
const TINT = { navy: 'E4E8F1', red: 'FCE5E1', teal: 'DDF2EE', cyan: 'E2F4F8', grey: 'F3F4F7', line: 'C8CCD6' };
const TEAL_TEXT = '00785F';      // darker teal so status text stays dark enough to read

const pres = new pptxgen();
pres.layout = 'LAYOUT_WIDE';     // 13.333 x 7.5 in
pres.theme = { headFontFace: THEME.headFontFace, bodyFontFace: THEME.bodyFontFace };
pres.author = 'NEARLab, Politecnico di Milano';
pres.company = 'Politecnico di Milano';
pres.title = 'Calibrating the real sorting cell: KUKA LBR iiwa 7 and RealSense D456';
const C = pres.SchemeColor;

const SW = 13.333, L = 0.6, R = SW - 0.6, CW = R - L, TOP = 1.55;
const MONO = 'Courier New';

pres.defineSlideMaster({
  title: 'TITLE',
  background: { color: 'FFFFFF' },
  objects: [
    { placeholder: { options: { name: 'title', type: 'title', x: L, y: 1.3, w: 7.0, h: 2.4, fontSize: 38, bold: true,
      color: C.text1, valign: 'bottom', margin: 0, align: 'left' }, text: '' } },
    { placeholder: { options: { name: 'subtitle', type: 'body', x: L, y: 3.95, w: 7.0, h: 1.1, fontSize: 20,
      color: C.accent1, valign: 'top', margin: 0, align: 'left' }, text: '' } },
    { placeholder: { options: { name: 'details', type: 'body', x: L, y: 5.45, w: 7.0, h: 0.9, fontSize: 16,
      color: C.text1, valign: 'top', margin: 0, align: 'left' }, text: '' } },
  ],
});
pres.defineSlideMaster({
  title: 'CONTENT',
  background: { color: 'FFFFFF' },
  margin: [0.5, 0.6, 0.5, 0.6],
  objects: [
    { placeholder: { options: { name: 'kicker', type: 'body', x: L, y: 0.28, w: 9.0, h: 0.34, fontSize: 15, bold: true,
      color: C.accent2, valign: 'middle', margin: 0, align: 'left' }, text: '' } },
    { placeholder: { options: { name: 'title', type: 'title', x: L, y: 0.62, w: CW, h: 0.75, fontSize: 30, bold: true,
      color: C.text1, valign: 'middle', margin: 0, align: 'left' }, text: '' } },
  ],
});

// ---------------------------------------------------------------- helpers
function T(slide, text, o) {
  slide.addText(text, Object.assign({ isTextBox: true, margin: 0, valign: 'top', fontSize: 16, color: C.text1,
    align: 'left', paraSpaceAfter: 0 }, o));
}
function box(slide, x, y, w, h, o = {}) {
  const opts = { x, y, w, h, fill: { color: o.fill || 'FFFFFF' }, rectRadius: o.r === undefined ? 0.06 : o.r,
    line: o.noline ? { type: 'none' } : { color: o.line || TINT.line, width: o.lw || 1 } };
  if (o.name) opts.objectName = o.name;
  slide.addShape(pres.shapes.ROUNDED_RECTANGLE, opts);
  if (o.text !== undefined) {
    T(slide, o.text, { x: x + 0.1, y: y + 0.06, w: w - 0.2, h: h - 0.12, align: o.align || 'center',
      valign: o.valign || 'middle', fontSize: o.fs || 16, bold: o.bold !== false, color: o.color || C.text1 });
  }
}
function arrow(slide, x1, y1, x2, y2, o = {}) {
  const opts = { x: Math.min(x1, x2), y: Math.min(y1, y2), w: Math.max(Math.abs(x2 - x1), 0.001),
    h: Math.max(Math.abs(y2 - y1), 0.001),
    line: { color: o.color || '5A5A5A', width: o.lw || 2, dashType: o.dash || 'solid', endArrowType: 'triangle' } };
  if (x2 < x1) opts.flipH = true;
  if (y2 < y1) opts.flipV = true;
  slide.addShape(pres.shapes.LINE, opts);
}
function code(slide, lines, x, y, w, o = {}) {
  const fs_ = o.fs || 14;
  const h = o.h || (0.16 + lines.length * fs_ / 72 * 1.25);
  box(slide, x, y, w, h, { fill: TINT.grey, noline: true, r: 0.04 });
  const runs = lines.map((ln, i) => ({ text: ln, options: { breakLine: i < lines.length - 1 } }));
  T(slide, runs, { x: x + 0.14, y: y + 0.07, w: w - 0.28, h: h - 0.14, fontFace: MONO, fontSize: fs_, valign: 'middle' });
  return h;
}
function bullets(slide, items, x, y, w, h, o = {}) {
  const runs = [];
  items.forEach((it, i) => {
    const last = i === items.length - 1;
    if (Array.isArray(it)) {
      runs.push({ text: it[0] + ' ', options: { bold: true, bullet: true, color: C.text1 } });
      runs.push({ text: it[1], options: { breakLine: !last } });
    } else {
      runs.push({ text: it, options: { bullet: true, breakLine: !last } });
    }
  });
  T(slide, runs, { x, y, w, h, fontSize: o.fs || 16, paraSpaceAfter: o.gap || 6 });
}
function heading(slide, text, x, y, w, color) {
  T(slide, text, { x, y, w, h: 0.4, fontSize: 18, bold: true, color: color || C.accent1, valign: 'middle' });
}
function stat(slide, x, y, w, big, label, color) {
  T(slide, big, { x, y, w, h: 0.75, fontSize: 34, bold: true, color: color || C.accent1, valign: 'bottom' });
  T(slide, label, { x, y: y + 0.8, w, h: 0.7, fontSize: 15, color: C.text1 });
}
function pngSize(file) {
  const b = fs.readFileSync(file);
  return { w: b.readUInt32BE(16), h: b.readUInt32BE(20) };
}
function fitImage(slide, file, x, y, w, h, alt) {
  const s = pngSize(file);
  const k = Math.min(w / s.w, h / s.h);
  const iw = s.w * k, ih = s.h * k;
  slide.addImage({ path: file, x: x + (w - iw) / 2, y: y + (h - ih) / 2, w: iw, h: ih, altText: alt || '' });
  return { x: x + (w - iw) / 2, y: y + (h - ih) / 2, w: iw, h: ih };
}
function content(section, kicker, title) {
  const s = pres.addSlide({ masterName: 'CONTENT', sectionTitle: section });
  s.addText(kicker, { placeholder: 'kicker' });
  s.addText(title, { placeholder: 'title' });
  return s;
}
const chartText = { catAxisLabelFontFace: '+mn-lt', valAxisLabelFontFace: '+mn-lt', legendFontFace: '+mn-lt',
  titleFontFace: '+mn-lt', catAxisTitleFontFace: '+mn-lt', valAxisTitleFontFace: '+mn-lt', dataLabelFontFace: '+mn-lt' };
const f1 = (v) => (v >= 0 ? '+' : '−') + Math.abs(v).toFixed(1);

// ---------------------------------------------------------------- data
const camChk = J('camera_check.json');
const intr = J('intrinsics_report.json');
const sweep = J('board_sweep.json');
const mock = J('mock_compare.json');
const mockVer = J('mock_verify.json');
const why = J('why_calibrate.json');   // slides/why_numbers.py
const prin = J('principle_numbers.json');   // slides/make_principle_figs.py
const usb = (camChk.usb && camChk.usb[0]) || { usb_version: '3.20', speed_mbps: 5000 };
const colorHz = camChk.rates_hz.color;
const depth = camChk.depth;

pres.addSection({ title: 'Overview' });
// ================================================================= 1 title
{
  const s = pres.addSlide({ masterName: 'TITLE', sectionTitle: 'Overview' });
  s.addText('Calibrating the real sorting cell', { placeholder: 'title' });
  s.addText('KUKA LBR iiwa 7 and RealSense D456: why we calibrate, what we calibrate, and how to run the tools',
    { placeholder: 'subtitle' });
  s.addText([{ text: 'NEARLab, Politecnico di Milano', options: { breakLine: true } },
             { text: '23 November 2026', options: {} }], { placeholder: 'details' });
  box(s, 8.0, 0.55, 4.73, 6.4, { fill: TINT.grey, noline: true, r: 0.05, name: 'title_panel' });
  fitImage(s, A('iiwa7_render.png'), 8.3, 0.85, 4.13, 5.8, 'Rendering of the KUKA LBR iiwa 7 robot model');
  s.addNotes('This deck explains why the real sorting cell needs calibration, which three calibrations it needs now, '
    + 'how to run the tools in the calibration repository, and the principle behind each tool. The camera steps have '
    + 'been done on the real D456; the hand-eye step waits for the board on the flange.');
}

// ================================================================= why 1: from pixel to robot target
{
  const s = content('Overview', 'Why calibrate', 'The agent sees pixels; the robot moves in its base frame');
  const bw = 4.1, bh = 0.62, gap = 0.5, y0 = TOP + 0.05;
  const steps = [
    ['Pixel (u, v) of an instrument or a hand', TINT.grey],
    ['Viewing ray from the camera', TINT.navy],
    ['3D point in the camera frame', TINT.navy],
    ['3D point in the robot base lbr_link_0', TINT.teal],
    ['Grasp pose and clearance to the hand', TINT.red],
  ];
  const links = [['1', 'colour intrinsics'], ['2', 'depth'], ['3', 'hand-eye'], ['', 'the sorting agent plans']];
  steps.forEach(([t, fill], i) => {
    const y = y0 + i * (bh + gap);
    box(s, L, y, bw, bh, { fill, line: TINT.line, text: t, fs: 16, bold: false });
    if (i < links.length) {
      const ay = y + bh, ax = L + 0.55;
      arrow(s, ax, ay + 0.04, ax, ay + gap - 0.04, { lw: 2 });
      const [num, lab] = links[i];
      T(s, num ? `${num}   ${lab}` : lab, { x: ax + 0.3, y: ay + 0.03, w: bw - 0.9, h: gap - 0.06, fontSize: 16,
        bold: true, color: num ? HEX.accent2 : HEX.dk1, valign: 'middle' });
    }
  });
  const rx = L + bw + 0.6, rw = R - rx;
  heading(s, 'If one link is wrong', rx, y0, rw, HEX.accent1);
  bullets(s, [
    ['Intrinsics:', 'every viewing ray tilts a little; the error grows towards the image edges'],
    ['Depth:', 'points slide along the ray, too near or too far; the grasp lands off the instrument'],
    ['Hand-eye:', 'the whole scene shifts and turns; the robot reaches beside the instrument, and the clearance '
      + 'to the hand is measured at the wrong place'],
  ], rx, y0 + 0.55, rw, 2.9, { fs: 16, gap: 12 });
  box(s, rx, y0 + 3.7, rw, 1.15, { fill: TINT.navy, line: HEX.accent1, lw: 1.5, align: 'left', fs: 18,
    text: 'Calibration turns the agent\'s pixels into robot coordinates. The errors of all three links add up at the instrument.' });
  s.addNotes('The sorting agent finds instruments and hands in the colour image, so everything it knows starts as a '
    + 'pixel. The intrinsics turn the pixel into a viewing ray, the depth gives the distance along that ray, and the '
    + 'hand-eye calibration moves the point from the camera frame into the robot base, where the grasp and the '
    + 'clearance to the hand are planned. Each link is one of the three calibrations.');
}

// ================================================================= why 2: how much error matters
{
  const s = content('Overview', 'Why calibrate', `How much error matters at ${why.z_work_m.toFixed(2)} m from the camera`);
  const lw = 3.7;
  const d105 = why.depth_sigma_mm['1.05'];
  [[`${why.pixel_mm.toFixed(1)} mm`, 'one colour pixel at the work area', HEX.accent1],
   [`${why.one_degree_mm.toFixed(0)} mm`, 'one degree of camera tilt at the work area', HEX.accent2],
   [`${d105.d456.toFixed(1)} mm`, `D456 depth noise at 1.05 m (model; measured ${depth.plane_rms_mm.toFixed(2)} mm at ${depth.distance_m.toFixed(2)} m)`, TEAL_TEXT],
  ].forEach((it, i) => stat(s, L, TOP - 0.05 + i * 1.65, lw, it[0], it[1], it[2]));
  const cx = L + lw + 0.5, cw = R - cx;
  const data = [{ name: 'Mean error (mm)',
    labels: ['Camera pose off by 1° and 10 mm', 'Simulation: 0.2° and 1.5 mm per axis',
             'Rehearsal: mock robot, rendered camera'],
    values: [why.example_1deg_10mm.work_area_mean_mm, why.sim_pose_error.work_area_mean_mm, mock.work_area_error_mm_mean] }];
  s.addChart(pres.charts.BAR, data, Object.assign({ x: cx, y: TOP, w: cw, h: 3.6, barDir: 'bar', chartColors: [HEX.accent1],
    catAxisOrientation: 'maxMin', showValue: true, dataLabelPosition: 'outEnd', dataLabelFormatCode: '0.0',
    dataLabelFontSize: 14, dataLabelColor: HEX.dk1, showLegend: false, showTitle: true,
    title: 'Work-area error from the camera pose (mean, mm)', titleFontSize: 16, titleColor: HEX.dk1,
    catAxisLabelFontSize: 14, catAxisLabelColor: HEX.dk1, valAxisLabelFontSize: 14, valAxisLabelColor: HEX.dk1,
    valAxisMinVal: 0, valAxisMaxVal: 25, valAxisHidden: true, barGapWidthPct: 60,
    valGridLine: { style: 'none' }, catGridLine: { style: 'none' } }, chartText));
  T(s, 'In the hand scenes of the simulation the free corridor beside the hand is 5.6–8\u00a0cm: one degree of camera '
    + 'error alone uses about a third of it. Step 4 accepts a hand-eye result only at 2.5 mm or less on held-out poses.',
    { x: cx, y: TOP + 3.8, w: cw, h: 1.1, fontSize: 16 });
  s.addNotes('One pixel of the 1280x720 colour image covers 1.6 mm at the work area, and one degree of camera '
    + 'orientation moves every point by 18 mm. The chart applies three camera-pose errors to points of the work area '
    + '(0.9 to 1.2 m deep, 50 cm across): a pose set up by eye and tape measure could easily be off by a degree and a '
    + 'centimetre; the sorting simulation assumes 0.2 degrees and 1.5 mm per axis; the rehearsal of our tools reached '
    + 'below 1 mm. Numbers from slides/why_numbers.py.');
}

// ================================================================= why 3: simulation vs real cell
{
  const s = content('Overview', 'Why calibrate', 'Calibration tells whether simulation results hold');
  const head = (t) => ({ text: t, options: { bold: true, color: 'FFFFFF', fill: { color: HEX.accent1 } } });
  const b = (t) => ({ text: t, options: { bold: true } });
  const d121 = why.depth_sigma_mm['1.21'];
  const rows = [
    [head(''), head('Sorting simulation'), head('Real cell: D456 and iiwa 7')],
    [b('Camera pose'), `${why.sim_pose_error.rot_deg_per_axis}° and ${why.sim_pose_error.trans_mm_per_axis} mm per axis: `
      + `${why.sim_pose_error.work_area_mean_mm.toFixed(1)} mm mean in the work area`,
     `hand-eye accepted at ≤ 2.5 mm held-out; rehearsal ${mock.work_area_error_mm_mean.toFixed(2)} mm; real run pending`],
    [b(`Depth noise at ${depth.distance_m.toFixed(2)} m`), `${d121.d435_sim.toFixed(1)} mm (D435 model, 50 mm baseline)`,
     `${depth.plane_rms_mm.toFixed(2)} mm measured (D456, 95 mm baseline)`],
    [b('Colour intrinsics'), 'exact', 'factory kept: within 2σ of our own fit on 75 views'],
  ];
  s.addTable(rows, { x: L, y: TOP + 0.05, w: CW, colW: [2.6, 4.6, 4.93], fontSize: 16, color: HEX.dk1, fontFace: 'Arial',
    border: { type: 'solid', color: TINT.line, pt: 0.75 }, valign: 'middle', rowH: 0.72, fill: { color: 'FFFFFF' },
    margin: [0.05, 0.12, 0.05, 0.12] });
  const y1 = TOP + 3.35, w2 = (CW - 0.4) / 2;
  [[L, TINT.teal, TEAL_TEXT, 'Real errors within the simulated ones', 'the margins tested in simulation hold on the real cell'],
   [L + w2 + 0.4, TINT.red, HEX.accent2, 'Real errors larger', 'enlarge the margins, or improve the calibration, before the sorting runs'],
  ].forEach(([x, fill, line, h1, body]) => {
    box(s, x, y1, w2, 1.45, { fill, line, lw: 1.5 });
    T(s, [{ text: h1, options: { bold: true, color: line === TEAL_TEXT ? TEAL_TEXT : HEX.accent2, breakLine: true } },
          { text: body, options: {} }], { x: x + 0.25, y: y1 + 0.18, w: w2 - 0.5, h: 1.1, fontSize: 18, paraSpaceAfter: 6 });
  });
  s.addNotes('The sorting method was developed and tested in simulation with a deliberately imperfect camera: every world '
    + 'samples a camera-pose error and D435 depth noise. Its safety margins are sized for those errors. The real '
    + 'calibration measures the same quantities on the real cell. The D456 depth is already about half as noisy as the '
    + 'simulated D435; the hand-eye run will tell the camera-pose error.');
}

// ================================================================= 2 the list
{
  const s = content('Overview', 'Overview', 'Three calibrations the real cell needs now');
  const head = (t) => ({ text: t, options: { bold: true, color: 'FFFFFF', fill: { color: HEX.accent1 } } });
  const st = (t, kind) => ({ text: t, options: { bold: true,
    color: kind === 'done' ? TEAL_TEXT : kind === 'ready' ? HEX.accent1 : kind === 'next' ? HEX.accent2 : HEX.dk1 } });
  const tableOpts = (y, colW, rowH) => ({ x: L, y, w: CW, colW, fontSize: 16, color: HEX.dk1, fontFace: 'Arial',
    border: { type: 'solid', color: TINT.line, pt: 0.75 }, valign: 'middle', rowH, fill: { color: 'FFFFFF' },
    margin: [0.04, 0.1, 0.04, 0.1] });
  const rows = [
    [head('#'), head('Calibration'), head('What it gives'), head('Tool'), head('Status')],
    ['1', 'Colour intrinsics', 'pixel ↔ viewing ray', 'intrinsics_check.py', st('Done: factory kept', 'done')],
    ['2', 'Depth quality', 'depth noise and bias', 'camera_check.py, depth_health.py', st('Done: noise as modelled', 'done')],
    ['3', 'Camera ↔ robot base', 'camera pose in lbr_link_0', 'handeye_collect / solve / verify', st('Ready: needs the robot', 'ready')],
  ];
  s.addTable(rows, tableOpts(TOP + 0.05, [0.45, 2.45, 2.75, 3.55, 2.93], 0.55));
  heading(s, 'Not done now', L, TOP + 2.55, CW, HEX.accent2);
  const later = [
    [head('Calibration'), head('Why not now')],
    ['Load data on the flange', 'Not needed: the robot runs joint position control'],
    ['Tool frame and gripper', 'Later: the gripper is not usable yet'],
    ['Table plane, camera–robot timing, optical tracker, statistical safety margins',
     'Later: decided when the sorting runs need them'],
  ];
  s.addTable(later, tableOpts(TOP + 3.05, [5.4, 6.73], 0.55));
  s.addNotes('Rows 1 and 2 were done on 23 November with the real D456. Row 3 is the hand-eye calibration: the tools are '
    + 'tested on lbr-stack mock hardware and wait for the board on the flange. Load data is left out because the robot '
    + 'runs joint position control; the gripper calibrations wait until the gripper can be used.');
}

pres.addSection({ title: 'Principle' });
// ================================================================= 3 the equation
{
  const s = content('Principle', 'Principle', 'One equation behind the hand-eye calibration');
  // frame boxes
  const bw = 2.55, bh = 0.85;
  const P = { base: [L + 0.1, 4.95], flange: [L + 0.1, 2.0], board: [L + 4.55, 2.0], cam: [L + 4.55, 4.95] };
  box(s, P.base[0], P.base[1], bw, bh, { fill: TINT.navy, line: HEX.accent1, text: 'Robot base\nlbr_link_0', fs: 16 });
  box(s, P.flange[0], P.flange[1], bw, bh, { fill: TINT.navy, line: HEX.accent1, text: 'Flange', fs: 16 });
  box(s, P.board[0], P.board[1], bw, bh, { fill: TINT.red, line: HEX.accent2, text: 'ChArUco board', fs: 16 });
  box(s, P.cam[0], P.cam[1], bw, bh, { fill: TINT.teal, line: HEX.accent3, text: 'D456 camera', fs: 16 });
  arrow(s, P.base[0] + bw / 2, P.base[1], P.flange[0] + bw / 2, P.flange[1] + bh, { color: HEX.accent1 });
  T(s, 'joint angles q\nforward kinematics\n(known)', { x: P.base[0] + bw / 2 + 0.12, y: 3.15, w: 1.9, h: 1.0, fontSize: 15,
    color: HEX.accent1, bold: true });
  arrow(s, P.flange[0] + bw, P.flange[1] + bh / 2, P.board[0], P.board[1] + bh / 2, { color: HEX.accent2 });
  T(s, 'Y: board on flange', { x: P.flange[0] + bw + 0.05, y: 1.5, w: 1.85, h: 0.45, fontSize: 15, color: HEX.accent2,
    bold: true, align: 'center', valign: 'bottom' });
  arrow(s, P.cam[0] + bw / 2, P.cam[1], P.board[0] + bw / 2, P.board[1] + bh, { color: HEX.accent3 });
  T(s, 'board seen in\nthe image (PnP,\nmeasured)', { x: P.cam[0] + bw / 2 + 0.12, y: 3.15, w: 1.9, h: 1.0, fontSize: 15,
    color: TEAL_TEXT, bold: true });
  arrow(s, P.cam[0], P.cam[1] + bh / 2, P.base[0] + bw, P.base[1] + bh / 2, { color: HEX.dk1, lw: 2.5 });
  T(s, 'X: camera in base', { x: P.base[0] + bw + 0.05, y: P.base[1] + bh / 2 + 0.08, w: 1.85, h: 0.45, fontSize: 15,
    color: HEX.dk1, bold: true, align: 'center' });
  // right column
  const rx = 8.35, rw = R - rx;
  heading(s, 'For every robot pose i', rx, TOP + 0.1, rw);
  box(s, rx, TOP + 0.6, rw, 0.95, { fill: TINT.grey, noline: true,
    text: 'T(camera ← board) =\nX · T(base ← flange, qᵢ) · Y', fs: 17, color: HEX.dk1 });
  bullets(s, [
    ['Unknown, fixed:', 'X (what we want) and Y (how the board sits on the flange).'],
    ['Known per pose:', 'flange pose from the joint angles; board pose from the image.'],
    ['16 poses', 'give 16 equations for 2 unknowns: solve both together, so the board never has to be measured.'],
    ['Eye-to-hand:', 'the camera stands still, the board moves with the robot.'],
  ], rx, TOP + 1.8, rw, 3.9, { fs: 16, gap: 10 });
  s.addNotes('The loop of four frames closes for every robot pose: base to flange is known from the joint angles and '
    + 'the robot model, camera to board is measured in the image, and the two fixed links X and Y are unknown. Each pose '
    + 'adds one equation; with poses that differ in orientation the two unknowns become determined.');
}

// ================================================================= principle: hand-eye (how it is solved)
{
  const s = content('Principle', 'Principle · hand-eye', 'How X and Y are found');
  const fw = 5.6;
  fitImage(s, A('principle_handeye.png'), L, TOP - 0.05, fw, 4.7,
    'Two rotation axes of the flange in the robot base and the same axes seen by the camera, related by the rotation of X');
  const rx = L + fw + 0.45, rw = R - rx;
  const items = [
    ['Compare two poses and Y cancels.', 'The board\'s motion seen by the camera, A, is the flange\'s motion in the base, B, '
      + 'written in camera axes: A · X = X · B.', 1.2],
    ['Rotation first.', 'Each motion turns about an axis; the camera sees it as a = R_X · b. Two motions about different '
      + 'axes fix R_X; one axis alone leaves X free to spin about it.', 1.45],
    ['Then the translation,', 'from linear equations. Seven classic solvers (Tsai–Lenz, Park–Martin and others) give '
      + 'the starting values.', 0.95],
    ['Refine on pixels.', 'X and Y move together until every predicted corner lands on its detected pixel. Leaving out '
      + 'one pose at a time measures the real error.', 1.2],
  ];
  let y = TOP - 0.05;
  items.forEach(([h1, body, hh], i) => {
    T(s, String(i + 1), { x: rx, y, w: 0.4, h: 0.45, fontSize: 20, bold: true, color: HEX.accent2 });
    T(s, [{ text: h1 + ' ', options: { bold: true } }, { text: body, options: {} }],
      { x: rx + 0.45, y: y + 0.03, w: rw - 0.45, h: hh, fontSize: 16 });
    y += hh + 0.12;
  });
  s.addNotes('With two poses i and j, T(camera, board)_i times the inverse of T(camera, board)_j equals X times the '
    + 'relative flange motion times the inverse of X, so Y drops out. Both sides are the same rigid motion seen from two '
    + 'frames: they turn by the same angle, about axes related by the rotation of X. The solver checks that the angles '
    + 'agree before solving; a mismatch means a slipped board or a wrong joint reading. Our plan tilts the board about '
    + 'two horizontal axes and spins it about its normal, and step 4 demands at least 25 degrees of spread.');
}

// ================================================================= 4 set-up
{
  const s = content('Principle', 'Before you start', 'Set-up: camera, board, mount');
  const cw3 = (CW - 0.5) / 3, y0 = TOP + 0.1, hh = 4.55;
  const cards = [
    ['Camera', HEX.accent3, TINT.teal, [
      'Opposite the robot, about 0.9 m above the table, looking down 55–60°',
      'At least 0.6 m from the nearest instrument (depth minimum 0.52 m)',
      'Locked on a tripod: if it moves, redo the hand-eye steps',
      'USB 3 port on the laptop, no hub']],
    ['Board', HEX.accent2, TINT.red, [
      'Print the A4 PDF at 100 % (actual size)',
      'Check: bar = 100 mm, four squares = 180 mm',
      'Glue flat on 3–5 mm acrylic or aluminium',
      'Matte paper: no glare']],
    ['Mount', HEX.accent1, TINT.navy, [
      'Rigid on the flange or the gripper: it must not move at all',
      'Printed side facing out, along the flange axis',
      'Light: board and holder below 0.5 kg',
      'Position need not be measured: it is solved']],
  ];
  cards.forEach((c, i) => {
    const x = L + i * (cw3 + 0.25);
    box(s, x, y0, cw3, hh, { fill: c[2], line: c[1], lw: 1.5, r: 0.05 });
    heading(s, c[0], x + 0.25, y0 + 0.2, cw3 - 0.5, c[1] === HEX.accent3 ? TEAL_TEXT : c[1]);
    bullets(s, c[3], x + 0.25, y0 + 0.75, cw3 - 0.5, hh - 0.9, { fs: 16, gap: 10 });
  });
  code(s, ['cd ~/ros2_workspaces/humble/medical_semantic_instrument_sorting/realrobot/calibration',
           'source env.sh        # in every terminal'], L, 6.35, CW, { fs: 14 });
  s.addNotes('The camera position copies the simulated mount so that the agent sees the scene as in simulation. env.sh '
    + 'loads ROS 2 Humble, lbr-stack for FRI 1.16 and a Fast DDS profile; without that profile most 1280x720 frames '
    + 'are dropped.');
}

pres.addSection({ title: 'Camera' });
// ================================================================= principle: depth
{
  const s = content('Camera', 'Principle · depth', 'Depth: triangulation between two infrared cameras');
  const lw = 6.0;
  fitImage(s, A('principle_depth.png'), L, TOP - 0.1, lw, 3.3,
    'Two infrared cameras 95 mm apart and a projector; one projected dot seen at different places in the two images');
  bullets(s, [
    ['z = f · B / d:', 'the projected dot is shifted by the disparity d between the left and right image'],
    ['Error:', 'matching is good to about 0.08 px, so σz = z² · 0.08 / (f · B); twice the distance, four times the error'],
    ['Aligned depth:', 'every depth pixel is moved into the colour camera with the factory extrinsics'],
  ], L, TOP + 3.35, lw, 2.2, { fs: 16, gap: 6 });
  const cx = L + lw + 0.45, cw = R - cx, dc = why.depth_curve;
  const labels = dc.z_m.map((z) => z.toFixed(1));
  s.addChart(pres.charts.LINE, [
    { name: 'D456 (ours, 95 mm baseline)', labels, values: dc.d456_mm },
    { name: 'D435 (simulation, 50 mm)', labels, values: dc.d435_sim_mm },
  ], Object.assign({ x: cx, y: TOP - 0.05, w: cw, h: 3.9, chartColors: [HEX.accent3, HEX.accent6], lineSize: 3,
    lineDataSymbol: 'circle', lineDataSymbolSize: 7, showLegend: true, legendPos: 'b', legendFontSize: 14,
    legendColor: HEX.dk1, showTitle: true, title: 'Depth noise σz (mm) against distance (m)', titleFontSize: 16,
    titleColor: HEX.dk1, catAxisLabelFontSize: 14, valAxisLabelFontSize: 14, catAxisLabelColor: HEX.dk1,
    valAxisLabelColor: HEX.dk1, valAxisMinVal: 0, valAxisMaxVal: 9, valAxisMajorUnit: 3,
    valGridLine: { color: 'D9D9D9', size: 0.75 }, catGridLine: { style: 'none' } }, chartText));
  stat(s, cx + 0.2, TOP + 3.9, cw - 0.2, `${depth.plane_rms_mm.toFixed(2)} mm`,
    `measured on our D456 at ${depth.distance_m.toFixed(2)} m (model ${depth.expected_rms_mm.toFixed(2)} mm)`, TEAL_TEXT);
  s.addNotes('The D456 projects an infrared dot pattern so that even plain surfaces have texture. Each of the two '
    + 'infrared cameras sees a dot at a slightly different column; that shift is the disparity. Depth is inversely '
    + 'proportional to disparity, so a fixed matching error of a fraction of a pixel gives a depth error that grows '
    + 'with the square of the distance and shrinks with a longer baseline. The camera check fits a plane to the depth '
    + 'of a flat surface and compares its scatter with this model.');
}

// ================================================================= 5 step 1
{
  const s = content('Camera', 'Step 1 · no robot needed', 'Camera check');
  const lw = 6.3;
  heading(s, 'Run', L, TOP + 0.05, lw);
  const h1 = code(s, ['scripts/camera.sh                 # terminal C',
                      'python3 scripts/camera_check.py   # second terminal'], L, TOP + 0.5, lw, { fs: 14 });
  heading(s, 'What it checks', L, TOP + 0.75 + h1, lw);
  bullets(s, [
    'Device, firmware and USB link speed',
    'Colour and aligned-depth frame rates',
    'Factory intrinsics saved with the result',
    'Depth noise on a flat surface 0.6–1.2 m away, against the stereo model σz = z² · 0.08 px / (f · 95 mm)',
  ], L, TOP + 1.25 + h1, lw, 2.6, { fs: 16, gap: 8 });
  // results
  const rx = L + lw + 0.6, rw = R - rx;
  box(s, rx, TOP + 0.05, rw, 4.95, { fill: TINT.grey, noline: true, r: 0.05 });
  heading(s, 'Our D456, 23 November', rx + 0.3, TOP + 0.2, rw - 0.6, HEX.dk1);
  stat(s, rx + 0.3, TOP + 0.65, rw - 0.6, `USB ${parseFloat(usb.usb_version).toFixed(1)}`,
    `${(usb.speed_mbps / 1000).toFixed(0)} Gbit/s link, firmware 5.17.3.10`, TEAL_TEXT);
  stat(s, rx + 0.3, TOP + 2.15, rw - 0.6, `${colorHz.toFixed(1)} Hz`, 'colour and aligned depth at 1280 × 720', HEX.accent1);
  stat(s, rx + 0.3, TOP + 3.65, rw - 0.6, `${depth.plane_rms_mm.toFixed(2)} mm`,
    `depth noise at ${depth.distance_m.toFixed(2)} m (model ${depth.expected_rms_mm.toFixed(2)} mm)`, HEX.accent2);
  s.addNotes('Depth noise of an active stereo camera grows with the square of the distance; at 1.2 m the D456 model '
    + 'predicts about 2.9 mm and we measured 2.96 mm on a flat surface, so the stereo calibration is fine. If the noise '
    + 'were well above the model, depth_health.py runs Intel\'s on-chip self-check (read-only unless --write).');
}

// ================================================================= principle: colour intrinsics
{
  const s = content('Camera', 'Principle · colour intrinsics', 'Colour intrinsics: from a 3D point to a pixel');
  const fw = 6.1;
  fitImage(s, A('principle_intrinsics.png'), L, TOP - 0.1, fw, 4.9,
    'Pinhole projection of a point onto the image, and the measured lens distortion of the D456 across the image');
  const rx = L + fw + 0.4, rw = R - rx;
  const shift = prin.distortion_max_shift_px;
  heading(s, 'The model', rx, TOP - 0.1, rw, HEX.accent1);
  code(s, ['u = fx · x / z + cx', 'v = fy · y / z + cy'], rx, TOP + 0.35, rw, { fs: 16 });
  bullets(s, [
    ['fx, fy:', 'focal length in pixels (our D456: 644)'],
    ['cx, cy:', 'where the optical axis meets the image'],
    ['D:', `five lens numbers; on our D456 they shift the image edges by up to ${shift.toFixed(1)} px, `
      + `about ${Math.round(shift * why.pixel_mm)} mm at the work area`],
  ], rx, TOP + 1.2, rw, 1.7, { fs: 16, gap: 6 });
  heading(s, 'How it is measured', rx, TOP + 3.0, rw, HEX.accent2);
  bullets(s, [
    'Every board corner has a known position: each view gives about 15 known points and their pixels.',
    'The fit finds K, D and the board poses that put every predicted corner on its detected pixel.',
    'Tilted views separate focal length from distance; views near the edges pin down D.',
  ], rx, TOP + 3.45, rw, 1.95, { fs: 16, gap: 6 });
  s.addNotes('The pinhole model maps a point in the camera frame to a pixel with four numbers; the distortion model '
    + 'then bends the result slightly. The lower picture shows how far the factory distortion of our D456 moves each '
    + 'pixel: zero at the centre, almost 9 px at the left and right edges. A board seen straight on cannot tell a '
    + 'closer board with a shorter focal length from a farther one with a longer focal length; tilted views remove '
    + 'that ambiguity, which is why the check asks for tilts of 30 to 45 degrees.');
}

// ================================================================= 6 step 2
{
  const s = content('Camera', 'Step 2 · no robot needed', 'Colour intrinsics check');
  const lw = 6.55;
  heading(s, 'Principle', L, TOP + 0.05, lw);
  bullets(s, [
    ['ChArUco:', 'a chessboard whose squares carry ArUco codes, so every corner is identified and located to sub-pixel.'],
    ['Fit:', 'OpenCV calibrateCamera on all views, with the standard deviation of each parameter.'],
    ['Decision:', 'use our own intrinsics only if they differ from the factory ones by more than 3σ and 2 px and are not worse on held-out views.'],
  ], L, TOP + 0.5, lw, 2.6, { fs: 16, gap: 8 });
  heading(s, 'Run', L, TOP + 3.0, lw);
  code(s, ['python3 scripts/intrinsics_check.py'], L, TOP + 3.45, lw, { fs: 14 });
  T(s, 'Board 0.35–0.6 m away, tilted 30–45°, in every part of the image; hold still 1 s. Keys: c grab, d drop, q finish.',
    { x: L, y: TOP + 4.05, w: lw, h: 0.85, fontSize: 16 });
  // right: image + result table
  const rx = L + lw + 0.45, rw = R - rx;
  const im = fitImage(s, A('intrinsics_view.png'), rx, TOP + 0.05, rw, 2.55,
    'Real D456 view of the board with the 15 detected corners marked');
  T(s, '15 corners found, 0.13 px reprojection error', { x: rx, y: im.y + im.h + 0.06, w: rw, h: 0.36, fontSize: 14,
    bold: true, align: 'center' });
  const sg = intr.sigma, dl = intr.delta;
  const head = (t) => ({ text: t, options: { bold: true, color: 'FFFFFF', fill: { color: HEX.accent1 } } });
  const rows = [[head('own − factory'), head('fx'), head('fy'), head('cx'), head('cy')],
    ['difference (px)', f1(dl.fx), f1(dl.fy), f1(dl.cx), f1(dl.cy)],
    ['1σ (px)', sg.fx.toFixed(1), sg.fy.toFixed(1), sg.cx.toFixed(1), sg.cy.toFixed(1)]];
  s.addTable(rows, { x: rx, y: TOP + 3.05, w: rw, colW: [1.8, (rw - 1.8) / 4, (rw - 1.8) / 4, (rw - 1.8) / 4, (rw - 1.8) / 4],
    fontSize: 14, color: HEX.dk1, fontFace: 'Arial', border: { type: 'solid', color: TINT.line, pt: 0.75 },
    align: 'center', valign: 'middle', rowH: 0.4 });
  T(s, `${intr.n_views} views: all differences within 2σ → factory intrinsics kept`, { x: rx, y: TOP + 4.4, w: rw, h: 0.6,
    fontSize: 16, bold: true, color: TEAL_TEXT });
  s.addNotes('The per-view reprojection error alone cannot judge intrinsics: the board pose of each view absorbs most '
    + 'of a focal-length error (in our test a 6 px error raised it by only 0.03 px). The standard deviations of the own '
    + 'fit tell how precise the check is; close and tilted views make them small. Three sessions with 75 views gave '
    + 'about 1.5 px.');
}

pres.addSection({ title: 'Robot control' });
// ================================================================= robot 1: the chain
{
  const s = content('Robot control', 'Moving the robot from the laptop', 'How a program on this laptop moves the robot');
  const bw = 2.6, gp = (CW - 4 * bw) / 3, y0 = TOP + 0.1, bh = 1.3;
  const nodes = [
    ['Your program', 'Python + rclpy, on the laptop', TINT.red, HEX.accent2],
    ['lbr-stack driver', 'lbr_fri_ros2, on the laptop', TINT.navy, HEX.accent1],
    ['LBRServer', 'app on the KUKA controller', TINT.navy, HEX.accent1],
    ['LBR iiwa 7', '7 joints; T1 or AUT on the smartPAD', TINT.teal, TEAL_TEXT],
  ];
  nodes.forEach(([h1, h2, fill, line], i) => {
    const x = L + i * (bw + gp);
    box(s, x, y0, bw, bh, { fill, line, lw: 1.5 });
    T(s, [{ text: h1, options: { bold: true, breakLine: true } }, { text: h2, options: {} }],
      { x: x + 0.12, y: y0 + 0.1, w: bw - 0.24, h: bh - 0.2, fontSize: 16, align: 'center', valign: 'middle', paraSpaceAfter: 4 });
    if (i < 3) arrow(s, x + bw + 0.06, y0 + bh / 2, x + bw + gp - 0.06, y0 + bh / 2, { lw: 2.5 });
  });
  const links = ['joint positions, 100 Hz', 'FRI, UDP every 10 ms', 'motor control'];
  links.forEach((t, i) => {
    const cx = L + (i + 1) * (bw + gp) - gp / 2, lw = bw + gp - 0.2;
    T(s, t, { x: cx - lw / 2, y: y0 + bh + 0.1, w: lw, h: 0.4, fontSize: 16, align: 'center', bold: true, color: HEX.accent1 });
  });
  T(s, [{ text: 'Command topic: ', options: { bold: true } }, { text: '/lbr/command/joint_position', options: { breakLine: true } },
        { text: 'Feedback topics: ', options: { bold: true } },
        { text: '/lbr/joint_states (measured joints), /lbr/state (FRI session, T1 / AUT mode)', options: {} }],
    { x: L, y: y0 + bh + 0.65, w: CW, h: 0.75, fontSize: 16, paraSpaceAfter: 2 });
  const y1 = TOP + 3.05, cw3 = (CW - 0.6) / 3;
  [['Stream small steps', 'Send the next joint position every 10 ms. At 0.2 rad/s one step is 0.002 rad.'],
   ['Start and stop smoothly', 'A cosine profile: the speed is zero at the start and at every waypoint.'],
   ['Stopping ends the session', 'T1: releasing the enabling switch or Start. AUT: the STOP key or E-stop. The driver then '
     + 'stops serving the robot: restart it, then LBRServer.'],
  ].forEach(([h1, body], i) => {
    const x = L + i * (cw3 + 0.3);
    box(s, x, y1, cw3, 2.1, { fill: TINT.grey, noline: true });
    T(s, [{ text: h1, options: { bold: true, color: HEX.accent2, breakLine: true } }, { text: body, options: {} }],
      { x: x + 0.2, y: y1 + 0.15, w: cw3 - 0.4, h: 1.85, fontSize: 16, paraSpaceAfter: 6 });
  });
  s.addNotes('The program never talks to the robot directly. It publishes joint positions on a ROS 2 topic; the '
    + 'lbr-stack driver forwards each one over FRI to the LBRServer application, which runs on the KUKA controller and '
    + 'drives the motors. The same chain is used by the hand-eye collection in step 3. In T1 the operator holds the '
    + 'enabling switch and Start for the whole motion.');
}

// ================================================================= robot 2: the program
{
  const s = content('Robot control', 'Moving the robot from the laptop', 'The demo program: move_demo.py');
  const cw = 6.9;
  heading(s, 'Simplified from demo_motion/move_demo.py', L, TOP - 0.05, cw, HEX.accent1);
  code(s, [
    '# 1 listen to the robot, open the command topic',
    "sub(JointState, '/lbr/joint_states', on_joints)",
    "sub(LBRState,   '/lbr/state',        on_state)",
    'pub = publisher(LBRJointPositionCommand,',
    "                '/lbr/command/joint_position')",
    '# 2 plan: duration from the speed limit',
    'T = pi/2 * max|qb - qa| / 0.2',
    '# 3 every 10 ms: where should the robot be now?',
    's = 0.5 * (1 - cos(pi * t / T))',
    'q = qa + s * (qb - qa)',
    '# 4 check, then send',
    'if stale or session != ACTIVE or |q - q_meas| > 0.08:',
    '    stop sending            # robot holds still',
    'pub.publish(LBRJointPositionCommand(joint_position=q))',
  ], L, TOP + 0.45, cw, { fs: 14 });
  const rx = L + cw + 0.45, rw = R - rx;
  heading(s, 'Run it', rx, TOP - 0.05, rw, HEX.accent2);
  const steps = [
    ['Rehearse without the robot', 'demo_motion/test_mock.sh', 1],
    ['Driver, then LBRServer; T1: hold enabling + Start, AUT: add --aut', null, 2],
    ['Read the plan, type y', 'python3 demo_motion/move_demo.py', 1],
    ['Release at any time: the robot stops', null, 1],
  ];
  let y = TOP + 0.45;
  steps.forEach(([t, cmd, nl], i) => {
    T(s, String(i + 1), { x: rx, y, w: 0.35, h: 0.4, fontSize: 18, bold: true, color: HEX.accent2 });
    T(s, t, { x: rx + 0.4, y: y + 0.02, w: rw - 0.4, h: 0.32 * nl + 0.06, fontSize: 16 });
    y += 0.32 * nl + 0.2;
    if (cmd) y += code(s, [cmd], rx + 0.4, y, rw - 0.4, { fs: 14 }) + 0.3;
    else y += 0.15;
  });
  s.addNotes('The program has four parts: subscribe to the joint states and the FRI state, plan the moves from the '
    + 'current pose, compute the commanded position every 10 ms with a cosine profile, and check before every send. '
    + 'The real file adds the joint-limit check, the plan printout, the confirmation and a CSV log of commanded and '
    + 'measured angles. To write your own motion, change the waypoint list at the top of the file.');
}

// ================================================================= robot 3: what it does
{
  const s = content('Robot control', 'Moving the robot from the laptop', 'What the demo does');
  const mv = J('move_demo_mock.json');
  const rel = (arr) => arr.map((v) => +(v - arr[0]).toFixed(2));
  const labels = mv.t.map((t) => (Math.abs(t - Math.round(t / 5) * 5) < 0.01 ? String(Math.round(t)) : ''));
  const data = [
    { name: 'A1 (base)', labels, values: rel(mv.A1) },
    { name: 'A6 (wrist)', labels, values: rel(mv.A6) },
    { name: 'A7 (flange)', labels, values: rel(mv.A7) },
  ];
  const cwid = 7.6;
  s.addChart(pres.charts.LINE, data, Object.assign({ x: L, y: TOP, w: cwid, h: 4.9, chartColors: [HEX.accent2, HEX.accent1, HEX.accent3],
    lineSize: 3, lineDataSymbol: 'none', showLegend: true, legendPos: 'b', legendFontSize: 14, legendColor: HEX.dk1,
    showTitle: true, title: 'Commanded joint angles from the start pose (deg)', titleFontSize: 16, titleColor: HEX.dk1,
    catAxisLabelFontSize: 14, valAxisLabelFontSize: 14, catAxisLabelColor: HEX.dk1, valAxisLabelColor: HEX.dk1,
    showCatAxisTitle: true, catAxisTitle: 'time (s)', catAxisTitleFontSize: 14, catAxisTitleColor: HEX.dk1,
    valAxisMinVal: -40, valAxisMaxVal: 40, valAxisMajorUnit: 10, catAxisLabelFrequency: 1,
    valGridLine: { color: 'D9D9D9', size: 0.75 }, catGridLine: { style: 'none' } }, chartText));
  const rx = L + cwid + 0.5, rw = R - rx;
  [[`${Math.round(mv.duration_s)} s`, 'seven smooth moves: A1 ±15°, A6 ±10°, A7 ±30°, back to the start', HEX.accent1],
   ['100 Hz', `${mv.n_commands} commands in ${mv.duration_s.toFixed(1)} s, every joint at most 0.2 rad/s`, TEAL_TEXT],
   ['0.25 s', 'to stop sending after the driver went silent (tested by killing it mid-motion)', HEX.accent2],
  ].forEach((it, i) => stat(s, rx, TOP - 0.05 + i * 1.65, rw, it[0], it[1], it[2]));
  s.addNotes('Recorded on lbr-stack mock hardware on 24 November; the real-robot run is the next step. The offsets are '
    + 'relative to wherever the robot stands, so jog it first to a pose with free space around the arm. --scale 0.5 '
    + 'halves every move; the program refuses waypoints closer than 10 degrees to a joint limit.');
}

pres.addSection({ title: 'Hand-eye' });
// ================================================================= 7 step 3
{
  const s = content('Hand-eye', 'Step 3 · robot in T1 or AUT (--aut)', 'Collecting hand-eye data');
  const lw = 7.4;
  const steps = [
    ['Find a start pose', ['python3 scripts/board_view.py'], 'Jog with the smartPAD until the frame turns green: whole board, 0.6–1.1 m, facing the camera.'],
    ['Start the driver', ['ros2 launch lbr_bringup hardware.launch.py \\', '  ctrl:=lbr_joint_position_command_controller \\', '  model:=iiwa7'], null],
    ['Start LBRServer', [], 'smartPAD: 10 ms · 192.168.10.11 · POSITION_CONTROL · POSITION; T1: hold enabling + Start; AUT: press Start once.'],
    ['Collect', ['python3 scripts/handeye_collect.py'], 'Read the plan, type y (AUT: add --aut, 3 s countdown); about 1.5 min.'],
  ];
  let y = TOP + 0.05;
  steps.forEach((st, i) => {
    T(s, String(i + 1), { x: L, y, w: 0.4, h: 0.4, fontSize: 22, bold: true, color: HEX.accent2 });
    T(s, st[0], { x: L + 0.45, y: y + 0.02, w: lw - 0.45, h: 0.38, fontSize: 18, bold: true });
    y += 0.42;
    if (st[1].length) y += code(s, st[1], L + 0.45, y, lw - 0.45, { fs: 14 }) + 0.06;
    if (st[2]) { const nl = Math.ceil(st[2].length / 70); T(s, st[2], { x: L + 0.45, y, w: lw - 0.45, h: 0.3 * nl, fontSize: 15 }); y += 0.3 * nl + 0.02; }
    y += 0.1;
  });
  const rx = L + lw + 0.4, rw = R - rx;
  box(s, rx, TOP + 0.05, rw, 4.95, { fill: TINT.navy, line: HEX.accent1, lw: 1.5, r: 0.05 });
  heading(s, 'What the robot does', rx + 0.25, TOP + 0.2, rw - 0.5, HEX.accent1);
  bullets(s, [
    '16 poses around the start: tilts 15–20°, spins 45°, shifts 4–8 cm',
    'Stops 1 s at each pose, averages the corners of 5 frames',
    '≤ 0.2 rad/s per joint, ≤ 0.15 m/s at elbow, wrist and flange',
    '8° from every joint limit, never more than 8 cm below the start',
    'Stops on release (T1), q, Ctrl-C, FRI or mode change, tracking error > 0.08 rad',
    'Released halfway? Restart driver and LBRServer, then --resume',
  ], rx + 0.25, TOP + 0.7, rw - 0.5, 4.2, { fs: 15, gap: 7 });
  s.addNotes('The start pose is the only thing the operator chooses. The planner keeps every pose inside joint-limit '
    + 'margins and close to the start, and orders the poses to keep the moves short. The T1 hold-to-run rule means the '
    + 'enabling switch and Start must stay pressed for the whole run; any release ends the FRI session and the driver '
    + 'exits, so --resume skips the poses already saved.');
}

// ================================================================= 8 step 4
{
  const s = content('Hand-eye', 'Step 4 · no robot needed', 'Solving: classic starts, joint refinement');
  const cy = TOP + 0.15, ch = 1.25;
  const chips = [
    ['Corners + joint angles\nof every pose', TINT.grey, HEX.dk1],
    ['7 classic solvers\n(Tsai–Lenz, Park–Martin …)', TINT.navy, HEX.accent1],
    ['Start = lowest\npixel error', TINT.cyan, HEX.dk1],
    ['Refine X and Y\non all corner pixels', TINT.red, HEX.accent2],
    ['Leave-one-out\ncheck', TINT.teal, TEAL_TEXT],
  ];
  const n = chips.length, gap = 0.32, cw = (CW - gap * (n - 1)) / n;
  chips.forEach((c, i) => {
    const x = L + i * (cw + gap);
    box(s, x, cy, cw, ch, { fill: c[1], line: c[2] === HEX.dk1 ? TINT.line : c[2], text: c[0], fs: 15, color: c[2] });
    if (i < n - 1) arrow(s, x + cw + 0.02, cy + ch / 2, x + cw + gap - 0.02, cy + ch / 2);
  });
  const lw = 6.1;
  heading(s, 'Why refine', L, cy + ch + 0.35, lw);
  bullets(s, [
    'Classic solvers use only the board poses; in our cell geometry two of them were 30 mm off in simulation.',
    'The refinement fits the camera pose and the board-on-flange pose to every detected corner at once, robust to outliers.',
  ], L, cy + ch + 0.8, lw, 1.7, { fs: 16, gap: 8 });
  code(s, ['python3 scripts/handeye_solve.py DIR',
           'python3 scripts/handeye_solve.py DIR --install'], L, 5.6, lw, { fs: 14 });
  T(s, 'DIR = results/handeye_<time>; --install makes it config/handeye_current.json',
    { x: L, y: 6.32, w: lw, h: 0.6, fontSize: 15 });
  const rx = L + lw + 0.6, rw = R - rx;
  heading(s, 'Verdict GOOD when', rx, cy + ch + 0.35, rw, HEX.dk1);
  const head = (t) => ({ text: t, options: { bold: true, color: 'FFFFFF', fill: { color: HEX.accent1 } } });
  s.addTable([[head('Quantity'), head('Limit')],
    ['pixel RMS of the model', '≤ 0.6 px'],
    ['leave-one-out board error', '≤ 2.5 mm median, ≤ 6 mm max'],
    ['camera position 1σ', '≤ 1.5 mm per axis'],
    ['spread of flange orientations', '≥ 25°'],
    ['usable poses', '≥ 10']], { x: rx, y: cy + ch + 0.8, w: rw, colW: [3.0, rw - 3.0], fontSize: 14, color: HEX.dk1,
    fontFace: 'Arial', border: { type: 'solid', color: TINT.line, pt: 0.75 }, valign: 'middle', rowH: 0.42 });
  s.addNotes('The seven OpenCV solvers (calibrateHandEye in the eye-to-hand form and calibrateRobotWorldHandEye) give '
    + 'starting values. The final estimate minimises the reprojection error of all board corners over all poses, with X '
    + 'and Y as the twelve unknowns. Leave-one-out refits without each pose and predicts it, which is the honest error. '
    + 'The solver also compares the D456 depth with the board plane seen in colour, which gives the depth bias.');
}

// ================================================================= 9 step 5
{
  const s = content('Hand-eye', 'Step 5 · robot in T1 or AUT (--aut)', 'Verify, then use the result');
  const lw = 6.1;
  heading(s, 'Verify on new poses', L, TOP + 0.05, lw);
  code(s, ['python3 scripts/handeye_verify.py --move'], L, TOP + 0.5, lw, { fs: 14 });
  bullets(s, [
    '6 poses not used for calibration; GOOD if the board centre is within 3 mm (median) and 6 mm (max)',
    'Without --move: live overlay of the robot and the predicted board on the image',
  ], L, TOP + 1.1, lw, 1.7, { fs: 16, gap: 8 });
  heading(s, 'Publish the pose in ROS', L, TOP + 2.85, lw);
  code(s, ['cd results/handeye_<time>/solve_<time>', 'bash static_tf.sh'], L, TOP + 3.3, lw, { fs: 14 });
  T(s, 'Publishes lbr_link_0 → camera_link: the RealSense frames join the robot\'s TF tree.',
    { x: L, y: TOP + 4.05, w: lw, h: 0.7, fontSize: 16 });
  const rx = L + lw + 0.6, rw = R - rx;
  box(s, rx, TOP + 0.05, rw, 2.95, { fill: TINT.grey, noline: true, r: 0.05 });
  heading(s, 'config/handeye_current.json', rx + 0.25, TOP + 0.15, rw - 0.5, HEX.dk1);
  bullets(s, [
    ['T_base_color_optical:', 'colour camera in lbr_link_0; aligned depth and point clouds live in this frame'],
    ['K, D, metrics:', 'intrinsics used and every number of step 4'],
    ['sim_world:', 'the same pose in the sorting simulation\'s world frame'],
  ], rx + 0.25, TOP + 0.62, rw - 0.5, 2.3, { fs: 15, gap: 8 });
  heading(s, 'Redo when', rx, TOP + 3.2, rw);
  const head = (t) => ({ text: t, options: { bold: true, color: 'FFFFFF', fill: { color: HEX.accent1 } } });
  s.addTable([[head('Change'), head('Redo')],
    ['camera moved or bumped', 'steps 3–5'],
    ['board remounted', 'nothing'],
    ['new resolution or depth preset', 'nothing']], { x: rx, y: TOP + 3.65, w: rw, colW: [rw - 1.5, 1.5], fontSize: 14,
    color: HEX.dk1, fontFace: 'Arial', border: { type: 'solid', color: TINT.line, pt: 0.75 }, valign: 'middle', rowH: 0.4 });
  s.addNotes('The json file also holds T_base_camera_link (the camera body, through the factory extrinsics) and the '
    + 'board-on-flange pose used by the verification. The sim_world entry assumes the simulated base position; check '
    + 'the real table height before using it.');
}

pres.addSection({ title: 'Evidence and next steps' });
// ================================================================= 10 tests
{
  const s = content('Evidence and next steps', 'Before the robot', 'How we tested the tools');
  const boards = [['A4 5x7 35mm', 'A4, 5 × 7 squares of 35 mm'], ['A4 4x6 45mm', 'A4, 4 × 6 squares of 45 mm (ours)'],
                  ['A3 5x7 50mm', 'A3, 5 × 7 squares of 50 mm']];
  const dists = [...new Set(sweep.map((r) => r.z))].sort((a, b) => a - b);
  const data = boards.map(([key, name]) => ({ name, labels: dists.map((d) => d.toFixed(2) + ' m'),
    values: dists.map((d) => { const rs = sweep.filter((r) => r.board === key && r.z === d);
      return Math.round(100 * rs.reduce((a, r) => a + r.success, 0) / rs.length); }) }));
  const cwid = 6.4;
  s.addChart(pres.charts.LINE, data, Object.assign({ x: L, y: TOP, w: cwid, h: 4.9, chartColors: [HEX.accent6, HEX.accent2, HEX.accent1],
    lineSize: 3, lineDataSymbol: 'circle', lineDataSymbolSize: 9, showLegend: true, legendPos: 'b', legendFontSize: 14,
    legendColor: HEX.dk1, showTitle: true, title: 'Board detected (%) in rendered D456 images', titleFontSize: 16,
    titleColor: HEX.dk1, catAxisLabelFontSize: 14, valAxisLabelFontSize: 14, catAxisLabelColor: HEX.dk1,
    valAxisLabelColor: HEX.dk1, valAxisMinVal: 40, valAxisMaxVal: 100, valAxisMajorUnit: 20,
    valGridLine: { color: 'D9D9D9', size: 0.75 }, catGridLine: { style: 'none' } }, chartText));
  const rx = L + cwid + 0.5, rw = R - rx;
  const items = [
    [`${mock.work_area_error_mm_mean.toFixed(2)} mm`, 'mean error of work-area points after a full rehearsal on lbr-stack mock hardware with a rendered camera', HEX.accent1],
    [`${mock.depth_bias_true_mm.toFixed(1)} → ${mock.depth_bias_reported_mm.toFixed(1)} mm`, 'a depth bias added on purpose was found again', TEAL_TEXT],
    ['0.5 px', 'corner offset of OpenCV 4.11\'s ChArUco detector, found and removed (now below 0.005 px)', HEX.accent2],
  ];
  items.forEach((it, i) => stat(s, rx, TOP - 0.05 + i * 1.65, rw, it[0], it[1], it[2]));
  s.addNotes('Each board was rendered 12 times per distance and tilt with D456 intrinsics, blur and noise. The A4 board '
    + 'with 45 mm squares is almost as robust as an A3 board. In the mock rehearsal the robot model of the fake world '
    + `had small link errors (0.3 mm, 0.02 deg per joint) that the solver did not know; held-out board errors were `
    + `${mockVer.median_centre_mm.toFixed(2)} mm median. Nothing here replaces the first run on the real robot.`);
}

// ================================================================= 11 next
{
  const s = content('Evidence and next steps', 'Next', 'Next: the hand-eye calibration on the real robot');
  const cw2 = (CW - 0.4) / 2, y0 = TOP + 0.05;
  box(s, L, y0, cw2, 4.0, { fill: TINT.red, line: HEX.accent2, lw: 1.5, r: 0.05 });
  heading(s, 'Needed from the lab', L + 0.25, y0 + 0.2, cw2 - 0.5, HEX.accent2);
  bullets(s, [
    ['Board holder:', 'a plate or 3D-printed adapter that holds the board rigidly on the flange'],
    ['Flange face:', 'hole pattern of the face the holder screws to'],
    ['Cell time:', 'about 15 min with one operator for steps 3 to 5'],
  ], L + 0.25, y0 + 0.75, cw2 - 0.5, 3.1, { fs: 16, gap: 10 });
  const rx = L + cw2 + 0.4;
  box(s, rx, y0, cw2, 4.0, { fill: TINT.navy, line: HEX.accent1, lw: 1.5, r: 0.05 });
  heading(s, 'Order', rx + 0.25, y0 + 0.2, cw2 - 0.5, HEX.accent1);
  const order = ['Mount the board, find the start pose', 'Collect about 16 poses (step 3)', 'Solve and install (step 4)',
                 'Verify on 6 held-out poses (step 5)', 'Publish the camera pose to the sorting cell'];
  order.forEach((t, i) => {
    T(s, String(i + 1), { x: rx + 0.25, y: y0 + 0.75 + i * 0.6, w: 0.4, h: 0.45, fontSize: 18, bold: true, color: HEX.accent2 });
    T(s, t, { x: rx + 0.7, y: y0 + 0.78 + i * 0.6, w: cw2 - 0.95, h: 0.45, fontSize: 16 });
  });
  code(s, ['github.com/jackysqing-max/iiwa-d456-calibration   (private)'], L, y0 + 4.35, CW, { fs: 14 });
  s.addNotes('The board holder is the one open item that blocks the robot steps. The code, the board PDFs, the Chinese '
    + 'procedure and this deck are in the private repository.');
}

// ---------------------------------------------------------------- write
pres.writeFile({ fileName: OUT }).then(async () => {
  if (applyTheme) await applyTheme(OUT, THEME);
  console.log('wrote ' + OUT);
});
