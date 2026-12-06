"""Figures for the slides, drawn from the recorded data.

Usage: make_slide_figures.py <runs dir> <demo results dir> <sessions dir> <map lab.json> <cells.json> <out dir>

<runs dir> is the same folder make_figures.py reads (loop3, repeat1_on,
repeat1_off, ... each a copy of a session's results/). <demo results dir>
is the results/ folder of the demo walk. <cells.json> holds the ArUco
DICT_4X4_50 cell patterns of IDs 0-9 (from lib/vision/marker_sheet.dart).
"""
import csv, json, math, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.offsetbox import OffsetImage, AnnotationBbox
from PIL import Image, ImageDraw, ImageFont

RUNS, DEMO, SESSIONS, LAB, CELLS, OUT = sys.argv[1:7]
os.makedirs(OUT, exist_ok=True)

INK = '#101317'; GRID_D = '#1B2027'; PAPER = '#FFFFFF'; TEXT = '#14171C'; MUTED = '#6B7280'
ORANGE = '#FF5A1F'; GREEN = '#2FD27A'; ARK = '#7D8794'; LIGHTLINE = '#E5E7EB'
plt.rcParams.update({'font.family': 'Arial', 'font.size': 10, 'savefig.dpi': 300})
cells = {int(k): np.array(v) for k, v in json.load(open(CELLS)).items()}


def glyph(i, dark_bg):
    """The real 6x6 ArUco pattern of ID i, with a quiet zone, as an RGBA array."""
    c = cells[i]
    n = 8
    img = np.ones((n, n, 4))
    img[1:7, 1:7, :3] = np.where(c[..., None] == 1, 0.0, 1.0)
    if dark_bg:  # white quiet zone reads as a printed sheet on a dark map
        pass
    return np.kron(img, np.ones((12, 12, 1)))


def traj(path):
    return np.array([[float(r['tx']), float(r['ty']), float(r['tz'])] for r in csv.DictReader(open(path))])


def quat_R(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def markers(path):
    return {m['id']: (np.array(m['pose']['t']), quat_R(m['pose']['q'])) for m in json.load(open(path))['markers']}


def draw_markers(ax, ms, dark, zoom=0.11, off=0.36, wall_color=None, label=True):
    wc = wall_color or ('#FFFFFF' if dark else TEXT)
    for i, (t, R) in ms.items():
        xa, n = R[:, 0], R[:, 2]
        nh = n[:2] / (np.linalg.norm(n[:2]) + 1e-9)
        a, b = t - xa * 0.071, t + xa * 0.071
        ax.plot([a[0], b[0]], [a[1], b[1]], color=wc, lw=3.2, solid_capstyle='butt', zorder=6)
        g = t[:2] - nh * off
        ab = AnnotationBbox(OffsetImage(glyph(i, dark), zoom=zoom, interpolation='nearest'), (g[0], g[1]), frameon=False, zorder=7)
        ax.add_artist(ab)
        if label:
            lp = t[:2] - nh * (off + 0.27)
            ax.text(lp[0], lp[1], f'{i}', color=wc, fontsize=9, fontweight='bold', ha='center', va='center', zorder=7)


def fit_limits(ax, pts, w_in, h_in, pad=0.35, shift=(0, 0)):
    lo, hi = pts.min(0) - pad, pts.max(0) + pad
    cx, cy = (lo + hi) / 2 + np.array(shift)
    sx, sy = hi - lo
    aspect = w_in / h_in
    if sx / sy > aspect:
        sy = sx / aspect
    else:
        sx = sy * aspect
    ax.set_xlim(cx - sx/2, cx + sx/2); ax.set_ylim(cy - sy/2, cy + sy/2)
    return sx


def canvas(w_in, h_in, dark):
    fig = plt.figure(figsize=(w_in, h_in), facecolor=INK if dark else PAPER)
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_facecolor(INK if dark else PAPER)
    ax.set_aspect('equal'); ax.axis('off')
    return fig, ax


def grid(ax, dark, step=0.5):
    x0, x1 = ax.get_xlim(); y0, y1 = ax.get_ylim()
    c = GRID_D if dark else '#F0F1F3'
    for x in np.arange(math.floor(x0/step)*step, x1, step):
        ax.axvline(x, color=c, lw=0.6, zorder=0)
    for y in np.arange(math.floor(y0/step)*step, y1, step):
        ax.axhline(y, color=c, lw=0.6, zorder=0)


def scale_bar(ax, dark, length=1.0, where=(0.06, 0.06)):
    x0, x1 = ax.get_xlim(); y0, y1 = ax.get_ylim()
    x = x0 + (x1-x0)*where[0]; y = y0 + (y1-y0)*where[1]
    c = '#C9CED6' if dark else MUTED
    ax.plot([x, x+length], [y, y], color=c, lw=1.5, solid_capstyle='butt', zorder=8)
    for xx in (x, x+length):
        ax.plot([xx, xx], [y-0.05, y+0.05], color=c, lw=1.5, zorder=8)
    ax.text(x+length/2, y+0.12, f'{length:g} m', color=c, fontsize=9, ha='center', va='bottom', zorder=8)


def rotate_to_view(pts_list, ms, yaw):
    """Rotates everything about z so the map sits square on the slide."""
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return [p @ Rz.T for p in pts_list], {i: (Rz @ t, Rz @ R) for i, (t, R) in ms.items()}


def dominant_yaw(ms):
    angs = [math.atan2(R[1, 0], R[0, 0]) % (math.pi/2) for _, R in ms.values()]
    return -float(np.median(angs))


# 1. Hero: the demo walk -------------------------------------------------------
opt, ark = traj(f'{DEMO}/traj_optimized.csv'), traj(f'{DEMO}/traj_arkit.csv')
ms = markers(f'{DEMO}/map.json')
yaw = dominant_yaw(ms)
(opt, ark), ms = rotate_to_view([opt, ark], ms, yaw)
lc = json.load(open(f'{DEMO}/optimization.json'))['loop_closures']
W, H = 5.5, 5.625
fig, ax = canvas(W, H, True)
allp = np.vstack([opt[:, :2]] + [t[:2][None] for t, _ in ms.values()])
fit_limits(ax, allp, W, H, pad=1.1)
grid(ax, True)
ax.plot(ark[:, 0], ark[:, 1], color=ARK, lw=1.1, ls=(0, (4, 3)), zorder=3)
ax.plot(opt[:, 0], opt[:, 1], color=ORANGE, lw=6, alpha=0.18, solid_capstyle='round', zorder=4)
ax.plot(opt[:, 0], opt[:, 1], color=ORANGE, lw=2.0, solid_capstyle='round', zorder=5)
for l in lc:
    p = opt[l['keyframe']]
    ax.plot(p[0], p[1], 'o', ms=9, mfc=INK, mec='#FFFFFF', mew=1.6, zorder=8)
ax.plot(opt[0, 0], opt[0, 1], 'o', ms=7, color='#FFFFFF', zorder=9)
draw_markers(ax, ms, True)
scale_bar(ax, True, where=(0.07, 0.05))
fig.savefig(f'{OUT}/hero_demo.png', facecolor=INK); plt.close(fig)

# 2. Pose graph from loop3 -----------------------------------------------------
d = f'{RUNS}/loop3'
opt = traj(f'{d}/traj_optimized.csv')
ms = markers(f'{d}/map.json')
rows = list(csv.DictReader(open(f'{d}/traj_arkit.csv')))
seen = [[int(x) for x in r['marker_ids'].split('|') if x] for r in rows]
lc = json.load(open(f'{d}/optimization.json'))['loop_closures']
yaw = dominant_yaw(ms)
(opt,), ms = rotate_to_view([opt], ms, yaw)
W, H = 6.0, 5.625
fig, ax = canvas(W, H, True)
allp = np.vstack([opt[:, :2]] + [t[:2][None] for t, _ in ms.values()])
fit_limits(ax, allp, W, H, pad=0.7)
for k, ids in enumerate(seen):
    for i in ids:
        if i in ms:
            t = ms[i][0]
            ax.plot([opt[k, 0], t[0]], [opt[k, 1], t[1]], color=GREEN, lw=0.45, alpha=0.22, zorder=2)
for l in lc:
    p, t = opt[l['keyframe']], ms[l['marker']][0]
    ax.plot([p[0], t[0]], [p[1], t[1]], color=ORANGE, lw=2.2, zorder=4)
ax.plot(opt[:, 0], opt[:, 1], color='#C9CED6', lw=1.0, zorder=3)
ax.plot(opt[:, 0], opt[:, 1], 'o', ms=2.6, color='#FFFFFF', zorder=4)
for l in lc:
    p = opt[l['keyframe']]
    ax.plot(p[0], p[1], 'o', ms=9, mfc=INK, mec=ORANGE, mew=2, zorder=6)
draw_markers(ax, ms, True)
scale_bar(ax, True, where=(0.07, 0.05))
fig.savefig(f'{OUT}/posegraph_loop3.png', facecolor=INK); plt.close(fig)

# 3. Repeat run in the saved map ----------------------------------------------
lab = markers(LAB)
on, off = traj(f'{RUNS}/repeat1_on/traj_optimized.csv'), traj(f'{RUNS}/repeat1_off/traj_optimized.csv')
W, H = 5.0, 4.3
fig, ax = canvas(W, H, False)
allp = np.vstack([on[:, :2], off[:, :2]] + [t[:2][None] for t, _ in lab.values()])
fit_limits(ax, allp, W, H, pad=0.95)
grid(ax, False)
ax.plot(off[:, 0], off[:, 1], color='#A3AAB5', lw=1.6, zorder=3)
ax.plot(on[:, 0], on[:, 1], color=ORANGE, lw=2.2, zorder=4)
ax.plot(on[0, 0], on[0, 1], 'o', ms=6, color=TEXT, zorder=6)
ax.plot(0, 0, marker='+', ms=12, mew=1.8, color=TEXT, zorder=7)
draw_markers(ax, lab, False, zoom=0.09, off=0.32)
scale_bar(ax, False, where=(0.05, 0.06))
fig.savefig(f'{OUT}/repeat_run.png', facecolor=PAPER); plt.close(fig)
# the end, zoomed: 10 cm grid
fig, ia = canvas(2.4, 2.4, False)
ia.set_xlim(-0.24, 0.24); ia.set_ylim(-0.24, 0.24)
for x in np.arange(-0.2, 0.21, 0.1):
    ia.axvline(x, color='#ECEEF1', lw=0.8, zorder=0); ia.axhline(x, color='#ECEEF1', lw=0.8, zorder=0)
ia.plot(off[:, 0], off[:, 1], color='#A3AAB5', lw=2.2, zorder=3); ia.plot(on[:, 0], on[:, 1], color=ORANGE, lw=2.8, zorder=4)
ia.plot(0, 0, marker='+', ms=18, mew=2.4, color=TEXT, zorder=6)
ia.plot(on[-1, 0], on[-1, 1], 'o', ms=8, color=ORANGE, zorder=5); ia.plot(off[-1, 0], off[-1, 1], 'o', ms=8, color='#A3AAB5', zorder=5)
fig.savefig(f'{OUT}/repeat_zoom.png', facecolor=PAPER); plt.close(fig)

# 4. Camera frame with the detected markers ------------------------------------
sess = [s for s in sorted(os.listdir(SESSIONS)) if s.endswith('_loop3')][0]
frames = {r['t_us']: r['file'] for r in csv.DictReader(open(f'{SESSIONS}/{sess}/frames.csv'))}
det = list(csv.DictReader(open(f'{RUNS}/loop3/detections.csv')))
by_t = {}
for r in det:
    by_t.setdefault(r['t_us'], []).append(r)
def score(rs):
    ok = [r for r in rs if r['status'] == 'ok']
    return (len(ok), sum(float(r['side_px']) for r in ok))
best_t = max(by_t, key=lambda t: score(by_t[t]))
im = Image.open(f'{SESSIONS}/{sess}/{frames[best_t]}').convert('RGB')
H0 = im.height
im = im.rotate(-90, expand=True)  # the sensor image is landscape; the phone was upright
S = 2
im = im.resize((im.width * S, im.height * S), Image.LANCZOS)
dr = ImageDraw.Draw(im)
font = ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf', 24 * S)
for r in by_t[best_t]:
    pts = [((H0 - 1 - float(r[f'v{j}'])) * S, float(r[f'u{j}']) * S) for j in range(4)]
    col = (47, 210, 122) if r['status'] == 'ok' else (255, 90, 31)
    dr.line(pts + [pts[0]], fill=col, width=3 * S)
    dist = math.sqrt(sum(float(r[k])**2 for k in ('tx', 'ty', 'tz')))
    label = f"ID {r['id']} · {dist:.2f} m" if r['status'] == 'ok' else f"ID {r['id']} · {r['status']}"
    x = min(p[0] for p in pts); y = min(p[1] for p in pts) - 38 * S
    tw = dr.textlength(label, font=font)
    dr.rectangle([x, y, x + tw + 16 * S, y + 32 * S], fill=col)
    dr.text((x + 8 * S, y + 3 * S), label, font=font, fill=(16, 19, 23))
im.save(f'{OUT}/camera_markers.png')

# 5. IMU trace (gyroscope) ------------------------------------------------------
imu = [r for r in csv.DictReader(open(f'{SESSIONS}/{sess}/imu.csv')) if r['sensor'] == 'gyro']
t0 = int(imu[0]['t_us'])
tt = np.array([(int(r['t_us']) - t0) / 1e6 for r in imu]); gz = np.array([float(r['z']) for r in imu])
gx = np.array([float(r['x']) for r in imu]); gy = np.array([float(r['y']) for r in imu])
sel = (tt > 8) & (tt < 20)
fig = plt.figure(figsize=(4.2, 1.6), facecolor=PAPER); ax = fig.add_axes([0.0, 0.12, 1, 0.86])
for v, c, lw in ((gx, '#C4C9D1', 0.9), (gy, '#9AA2AE', 0.9), (gz, ORANGE, 1.4)):
    ax.plot(tt[sel], v[sel], color=c, lw=lw)
ax.axis('off')
ax.text(tt[sel][0], ax.get_ylim()[0], '12 s of gyroscope at 100 Hz', fontsize=8, color=MUTED, va='bottom')
fig.savefig(f'{OUT}/imu_trace.png', facecolor=PAPER); plt.close(fig)

# 6. IMU dead reckoning vs ARKit ----------------------------------------------
fig = plt.figure(figsize=(4.4, 2.6), facecolor=PAPER); ax = fig.add_axes([0.13, 0.2, 0.84, 0.75])
b = json.load(open(f'{RUNS}/loss1/baselines.json'))['imu']['distance_to_arkit']
x = [p['elapsed_s'] for p in b]; y = [p['m'] for p in b]
ax.plot(x, y, color=ORANGE, lw=2.2, marker='o', ms=4)
ax.set_yscale('log'); ax.set_xlabel('seconds', color=MUTED); ax.set_ylabel('metres off', color=MUTED)
for sp in ('top', 'right'):
    ax.spines[sp].set_visible(False)
for sp in ('left', 'bottom'):
    ax.spines[sp].set_color('#CBD0D8')
ax.tick_params(colors=MUTED, labelsize=8); ax.grid(axis='y', color='#F0F1F3', lw=0.6)
fig.savefig(f'{OUT}/imu_drift_small.png', facecolor=PAPER); plt.close(fig)

# 7. Marker glyphs for the slide numbers ---------------------------------------
for i in range(10):
    g = (glyph(i, False)[..., :3] * 255).astype(np.uint8)
    Image.fromarray(g).save(f'{OUT}/glyph_{i}.png')
print('wrote', sorted(os.listdir(OUT)))

# 8. What the detector sees: the markers of the frame above, redrawn ----------------
def perspective_coeffs(dst_quad, src_quad):
    """Coefficients for PIL's PERSPECTIVE transform: output point -> input point."""
    A, b = [], []
    for (x, y), (u, v) in zip(dst_quad, src_quad):
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y]); b.append(u)
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y]); b.append(v)
    return np.linalg.solve(np.array(A, float), np.array(b, float)).tolist()

W0, H0r = 720, 960  # upright frame size (the sensor image rotated)
S2 = 2
canvas_img = Image.new('RGB', (W0 * S2, H0r * S2), (243, 244, 246))
oks = [r for r in by_t[best_t] if r['status'] == 'ok']
quads = {}
for r in oks:
    quad = [((H0 - 1 - float(r[f'v{j}'])) * S2, float(r[f'u{j}']) * S2) for j in range(4)]
    quads[r['id']] = (quad, r)
    gl = Image.fromarray((glyph(int(r['id']), False)[..., :3] * 255).astype(np.uint8))
    n = gl.width
    inner = [(n/8, n/8), (n*7/8, n/8), (n*7/8, n*7/8), (n/8, n*7/8)]  # the black square inside the quiet zone
    # extend the quad outwards to include the white quiet zone (1 of 6 cells on each side)
    c = np.mean(quad, axis=0)
    outer = [tuple(c + (np.array(p) - c) * 8 / 6) for p in quad]
    full = [(0, 0), (n, 0), (n, n), (0, n)]
    warped = gl.transform(canvas_img.size, Image.PERSPECTIVE, perspective_coeffs(outer, full), Image.BICUBIC, fillcolor=None)
    mask = Image.new('L', (n, n), 255).transform(canvas_img.size, Image.PERSPECTIVE, perspective_coeffs(outer, full), Image.BICUBIC)
    canvas_img.paste(warped, (0, 0), mask)
dr = ImageDraw.Draw(canvas_img)
font2 = ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf', 22 * S2)
xs, ys = [], []
for mid, (quad, r) in quads.items():
    dr.line(quad + [quad[0]], fill=(47, 210, 122), width=4 * S2)
    for j, p in enumerate(quad):
        dr.ellipse([p[0] - 7 * S2, p[1] - 7 * S2, p[0] + 7 * S2, p[1] + 7 * S2], fill=(255, 90, 31))
    dist = math.sqrt(sum(float(r[k])**2 for k in ('tx', 'ty', 'tz')))
    label = f'ID {mid} · {dist:.2f} m'
    x = min(p[0] for p in quad); y = min(p[1] for p in quad) - 40 * S2
    tw = dr.textlength(label, font=font2)
    dr.rectangle([x, y, x + tw + 16 * S2, y + 32 * S2], fill=(47, 210, 122))
    dr.text((x + 8 * S2, y + 3 * S2), label, font=font2, fill=(16, 19, 23))
    xs += [p[0] for p in quad] + [x + tw + 16 * S2]; ys += [p[1] for p in quad] + [y]
m = 60 * S2
box = (max(0, min(xs) - m), max(0, min(ys) - m), min(canvas_img.width, max(xs) + m), min(canvas_img.height, max(ys) + m))
canvas_img.crop(box).save(f'{OUT}/detect_render.png')

# 9. The mirror trick, side view (schematic) ------------------------------------------
fig, ax = canvas(3.2, 1.9, False)
ax.set_xlim(-0.2, 3.4); ax.set_ylim(-0.35, 1.9)
ax.plot([3.0, 3.0], [-0.3, 1.7], color='#C9CED6', lw=6, solid_capstyle='butt')          # wall
ax.text(3.0, 1.72, 'wall', ha='center', va='bottom', fontsize=8, color=MUTED)
cy = 0.75
ax.plot([2.93, 2.93], [cy - 0.32, cy + 0.32], color=GREEN, lw=5, solid_capstyle='butt')  # upright reading
a = math.radians(32)
ax.plot([2.93 - 0.32 * math.sin(a), 2.93 + 0.32 * math.sin(a)], [cy + 0.32 * math.cos(a), cy - 0.32 * math.cos(a)], color=ORANGE, lw=3, ls=(0, (3, 2)))
ax.annotate('', xy=(2.45, cy), xytext=(2.9, cy), arrowprops=dict(arrowstyle='-|>', color=GREEN, lw=1.6))
ax.annotate('', xy=(2.5, cy - 0.28), xytext=(2.9, cy), arrowprops=dict(arrowstyle='-|>', color=ORANGE, lw=1.4, ls='--'))
ax.plot([0.15, 0.45, 0.45, 0.15, 0.15], [cy - 0.12, cy - 0.12, cy + 0.12, cy + 0.12, cy - 0.12], color=TEXT, lw=1.6)   # camera
ax.plot([0.45, 2.85], [cy + 0.06, cy + 0.3], color='#DADDE2', lw=0.8); ax.plot([0.45, 2.85], [cy - 0.06, cy - 0.3], color='#DADDE2', lw=0.8)
ax.text(0.3, cy - 0.22, 'phone', ha='center', va='top', fontsize=8, color=MUTED)
ax.annotate('', xy=(1.55, -0.2), xytext=(1.55, 0.25), arrowprops=dict(arrowstyle='-|>', color=TEXT, lw=1.4))
ax.text(1.62, 0.02, 'gravity', fontsize=8, color=TEXT, va='center')
ax.text(2.35, cy + 0.12, 'upright: kept', fontsize=8, color='#1A9E5A', ha='right', fontweight='bold')
ax.text(2.45, cy - 0.45, 'mirror: dropped', fontsize=8, color=ORANGE, ha='right', fontweight='bold')
fig.savefig(f'{OUT}/mirror_trick.png', facecolor=PAPER); plt.close(fig)
print('extra figures written')
