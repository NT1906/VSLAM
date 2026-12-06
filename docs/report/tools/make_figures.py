import json, csv, math, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
# Usage: make_figures.py <replay results dir> <output dir> <map lab.json> <ground_truth room2.json>
# The results dir holds one folder per run (loop3, loss1, repeat1_on, repeat1_off,
# anchor1_mapping, anchor1_anchoring), each a copy of a session's results/ after
# processing it in that mode.
P = sys.argv[1]; OUT = sys.argv[2]
BLUE, ORANGE, AQUA, GRAY, INK, INK2 = '#257de0', '#f47230', '#00b894', '#8a8a8a', '#191919', '#666666'
plt.rcParams.update({'font.family': 'Helvetica', 'font.size': 9, 'axes.edgecolor': '#bbbbbb', 'axes.labelcolor': INK,
    'xtick.color': INK2, 'ytick.color': INK2, 'axes.grid': True, 'grid.color': '#e6e6e6', 'grid.linewidth': 0.6,
    'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False, 'savefig.dpi': 220})

def traj(path):
    return np.array([[float(r['tx']), float(r['ty']), float(r['tz'])] for r in csv.DictReader(open(path))])
def quat_R(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def markers(path):
    out = {}
    for m in json.load(open(path))['markers']:
        R = quat_R(m['pose']['q']); out[m['id']] = (np.array(m['pose']['t']), R)
    return out
def draw_markers(ax, ms, color=INK, side=0.142, label=True, tick=0.18):
    for i, (t, R) in ms.items():
        xa, n = R[:, 0], R[:, 2]
        a, b = t - xa*side/2, t + xa*side/2
        ax.plot([a[0], b[0]], [a[1], b[1]], color=color, lw=3, solid_capstyle='butt', zorder=5)
        nh = n[:2] / (np.linalg.norm(n[:2]) + 1e-9)
        ax.plot([t[0], t[0]+nh[0]*tick*0.5], [t[1], t[1]+nh[1]*tick*0.5], color=color, lw=1, zorder=5)
        if label:
            ax.annotate(str(i), (t[0]-nh[0]*0.18, t[1]-nh[1]*0.18), ha='center', va='center', fontsize=8, color=INK, fontweight='bold', zorder=6)
def finish(ax, fig, name, legend=True):
    ax.set_aspect('equal', adjustable='datalim'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    if legend: ax.legend(loc='best', fontsize=8)
    fig.tight_layout(); fig.savefig(f'{OUT}/{name}.png'); plt.close(fig)

# 1. loop3 closed loop
d = f'{P}/loop3'; opt, ark = traj(d+'/traj_optimized.csv'), traj(d+'/traj_arkit.csv')
fig, ax = plt.subplots(figsize=(6.2, 4.6))
ax.plot(ark[:, 0], ark[:, 1], '--', color=GRAY, lw=1.4, label='ARKit only (baseline)')
ax.plot(opt[:, 0], opt[:, 1], color=BLUE, lw=2, label='Pose graph with marker factors')
lc = json.load(open(d+'/optimization.json'))['loop_closures']
for i, l in enumerate(lc):
    p = opt[l['keyframe']]
    ax.plot(p[0], p[1], 'o', ms=8, mfc='white', mec=ORANGE, mew=2, zorder=7, label='Loop closure' if i == 0 else None)
ax.plot(0, 0, 's', color=INK, ms=7, zorder=8, label='Start / end (resting spot)')
draw_markers(ax, markers(d+'/map.json'))
ax.set_title('Closed loop (loop3): 15.9 m, 10 markers mapped, 4 loop closures', fontsize=10, loc='left', color=INK)
ax.legend(loc='lower left', fontsize=8); finish(ax, fig, 'loop3_map', legend=False)

# 2. repeat1 relocalization
lab = {m['id']: (np.array(m['pose']['t']), quat_R(m['pose']['q'])) for m in json.load(open(sys.argv[3]))['markers']}
on, off = traj(f'{P}/repeat1_on/traj_optimized.csv'), traj(f'{P}/repeat1_off/traj_optimized.csv')
fig, ax = plt.subplots(figsize=(6.2, 4.6))
ax.plot(off[:, 0], off[:, 1], color=ORANGE, lw=1.6, label='One marker fix, then ARKit: ends 16.3 cm off')
ax.plot(on[:, 0], on[:, 1], color=BLUE, lw=2, label='All marker observations: ends 3.0 cm off')
ax.plot(0, 0, 's', color=INK, ms=7, zorder=8, label='Map origin = resting spot (true end)')
for tr, c in ((off, ORANGE), (on, BLUE)):
    ax.plot(tr[0, 0], tr[0, 1], 'o', color=c, ms=6, zorder=7); ax.plot(tr[-1, 0], tr[-1, 1], 'X', color=c, ms=8, mec='white', zorder=9)
draw_markers(ax, lab)
ax.set_title('Repeat run (repeat1) relocalized in the saved map "lab"', fontsize=10, loc='left', color=INK)
finish(ax, fig, 'repeat1_reloc')

# 3. anchor1: survey vs mapping vs anchoring
gt = json.load(open(sys.argv[4]))
sv = {m['id']: np.array(m['center_m']) for m in gt['markers']}
mp = markers(f'{P}/anchor1_mapping/map.json'); an = markers(f'{P}/anchor1_anchoring/map.json')
ids = sorted(sv)
E = np.array([mp[i][0][:2] for i in ids]); T = np.array([sv[i][:2] for i in ids])
ce, ct = E.mean(0), T.mean(0); e, t = E-ce, T-ct
yaw = math.atan2(sum(e[:, 0]*t[:, 1]-e[:, 1]*t[:, 0]), sum(e[:, 0]*t[:, 0]+e[:, 1]*t[:, 1]))
Rz = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]); tr2 = ct - Rz@ce
zoff = np.mean([sv[i][2]-mp[i][0][2] for i in ids])
fig, axs = plt.subplots(1, len(ids), figsize=(6.6, 2.6))
for ax, i in zip(axs, ids):
    s = sv[i]; m2 = Rz@mp[i][0][:2]+tr2; a2 = an[i][0]
    wall = 'x' if gt['markers'][[g['id'] for g in gt['markers']].index(i)]['facing_deg'] == 90 else 'y'
    h = 0 if wall == 'x' else 1   # along-wall coordinate
    ax.plot((s[h]-s[h])*100, 0, 'P', color=INK, ms=10, label='Tape survey')
    ax.plot((m2[h]-s[h])*100, (mp[i][0][2]+zoff-s[2])*100, 'o', color=ORANGE, ms=7, label='Mapping (camera only)')
    ax.plot((a2[h]-s[h])*100, (a2[2]-s[2])*100, 'o', color=BLUE, ms=7, label='Anchoring')
    ax.set_xlim(-1.6, 1.6); ax.set_ylim(-1.6, 1.6); ax.set_aspect('equal')
    ax.set_title(f'Marker {i}', fontsize=9, color=INK); ax.set_xlabel('along wall (cm)', fontsize=8)
    if i == ids[0]: ax.set_ylabel('height (cm)', fontsize=8)
h, l = axs[0].get_legend_handles_labels()
fig.legend(h, l, loc='lower center', ncol=3, fontsize=8, bbox_to_anchor=(0.5, 0.0))
fig.suptitle('Marker positions relative to the tape survey (anchor1), in the wall plane', fontsize=10, x=0.01, ha='left', color=INK)
fig.tight_layout(rect=(0, 0.12, 1, 0.95)); fig.savefig(f'{OUT}/anchor1_markers.png'); plt.close(fig)

# 4. IMU dead reckoning divergence
fig, ax = plt.subplots(figsize=(6.2, 3.0))
for name, c in (('loop3', BLUE), ('loss1', ORANGE)):
    b = json.load(open(f'{P}/{name}/baselines.json'))['imu']['distance_to_arkit']
    ax.plot([x['elapsed_s'] for x in b], [x['m'] for x in b], 'o-', color=c, lw=2, ms=5, label=name)
ax.set_yscale('log'); ax.set_xlabel('time since start of propagation (s)'); ax.set_ylabel('distance from ARKit (m)')
ax.set_title('IMU-only dead reckoning: distance from the ARKit trajectory', fontsize=10, loc='left', color=INK)
ax.legend(); fig.tight_layout(); fig.savefig(f'{OUT}/imu_drift.png'); plt.close(fig)

# 5. start-end gaps
runs = [('loop3\nclosed loop', 1.96, 2.30), ('loop3 sparse\n(5 markers)', 1.95, 2.30), ('loss1\nmarker loss', 2.24, 1.81),
        ('hard1\nfast walking', 2.39, 1.26), ('simple1\nL path', 4.09, 3.95), ('repeat1\nrelocalized', 3.0, 16.3)]
x = np.arange(len(runs)); w = 0.36
fig, ax = plt.subplots(figsize=(6.6, 3.2))
b1 = ax.bar(x-w/2-0.01, [r[1] for r in runs], w, color=BLUE, label='With marker factors')
b2 = ax.bar(x+w/2+0.01, [r[2] for r in runs], w, color=GRAY, label='Without (ARKit / one-marker fix)')
for bars in (b1, b2):
    for b in bars: ax.annotate(f'{b.get_height():.2f}'.rstrip('0').rstrip('.') if b.get_height()<10 else f'{b.get_height():.1f}', (b.get_x()+b.get_width()/2, b.get_height()), ha='center', va='bottom', fontsize=7, color=INK2, xytext=(0, 1), textcoords='offset points')
ax.set_xticks(x, [r[0] for r in runs], fontsize=8); ax.set_ylabel('end-point error (cm)'); ax.grid(axis='x', visible=False)
ax.set_title('Error of the end pose against the resting spot', fontsize=10, loc='left', color=INK)
ax.legend(fontsize=8); fig.tight_layout(); fig.savefig(f'{OUT}/gaps.png'); plt.close(fig)

# 6. loss1 trajectory coloured by marker visibility
d = f'{P}/loss1'; rows = list(csv.DictReader(open(d+'/traj_arkit.csv')))
opt = traj(d+'/traj_optimized.csv'); seen = [bool(r['marker_ids']) for r in rows]
gaps = json.load(open(d+'/metrics.json'))['marker_gaps']; long = max(gaps, key=lambda g: g['duration_s'])
ts = np.array([int(r['t_us']) for r in rows]); inside = (ts >= long['start_us']) & (ts <= long['end_us'])
fig, ax = plt.subplots(figsize=(6.2, 4.4))
ax.plot(opt[:, 0], opt[:, 1], color=BLUE, lw=2, label='Optimized trajectory')
ax.plot(opt[inside, 0], opt[inside, 1], color=ORANGE, lw=3.2, label=f"No marker visible: {long['duration_s']:.1f} s, {long['distance_m']:.1f} m")
ax.plot(0, 0, 's', color=INK, ms=7, zorder=8, label='Start / end')
draw_markers(ax, markers(d+'/map.json'))
ax.set_title('Marker-loss path (loss1): ARKit odometry carries the gap', fontsize=10, loc='left', color=INK)
finish(ax, fig, 'loss1_gap')
print('ok')
