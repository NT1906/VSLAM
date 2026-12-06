# Usage: make_diagram.py <output dir>   (draws figures/architecture.png)
import sys, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
OUT = sys.argv[1]
INK, INK2, BLUE, ORANGE, GRAY = '#191919', '#666666', '#257de0', '#f47230', '#8a8a8a'
plt.rcParams['font.family'] = 'Helvetica'
fig, ax = plt.subplots(figsize=(7.2, 3.9)); ax.set_xlim(0, 100); ax.set_ylim(0, 54); ax.axis('off')
def box(x, y, w, h, title, sub, edge, fill='#ffffff'):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.4,rounding_size=1.2', fc=fill, ec=edge, lw=1.3))
    ax.text(x+w/2, y+h-2.6, title, ha='center', va='top', fontsize=7.6, fontweight='bold', color=INK)
    ax.text(x+w/2, y+h-6.3, sub, ha='center', va='top', fontsize=6.3, color=INK2, linespacing=1.25)
def arrow(x1, y1, x2, y2, c=INK2, txt=None, dy=1.2):
    ax.annotate('', (x2, y2), (x1, y1), arrowprops=dict(arrowstyle='-|>', color=c, lw=1.1, shrinkA=0, shrinkB=0))
    if txt: ax.text((x1+x2)/2, (y1+y2)/2+dy, txt, ha='center', fontsize=5.8, color=INK2)
# acquisition (native)
ax.text(1, 52, 'iPhone: native Swift (ARKit + CoreMotion)', fontsize=7, color=INK2)
box(1, 37, 19, 12, 'ARKit session', 'camera 1920×1440\nVIO pose, intrinsics', GRAY)
box(1, 21, 19, 12, 'CoreMotion', 'accelerometer +\ngyroscope, 100 Hz', GRAY)
box(24, 26, 19, 21, 'ArPlugin', '10 Hz frame select\n2×2 box filter to\n960×720 gray, JPEG\none boot-epoch clock\nfor every stream', GRAY)
arrow(20, 43, 24, 40); arrow(20, 27, 24, 31)
ax.text(52, 52, 'Dart (Flutter), same code live and on replay', fontsize=7, color=INK2)
box(47, 37, 17, 12, 'Session recorder', 'frames, poses, IMU\nmeta.json; replay', BLUE)
box(47, 21, 17, 12, 'ArUco + IPPE', 'DICT_4X4_50, rules,\nambiguity resolver', BLUE)
arrow(43, 41, 47, 43); arrow(43, 32, 47, 28)
box(68, 37, 15, 12, 'Keyframes', '0.25 m / 15° /\nmarker 0.3 s', BLUE)
box(68, 21, 15, 12, 'Gyro check', 'IMU vs ARKit\nrotation per edge', BLUE)
box(86, 21, 13, 28, 'Pose graph', 'odometry +\ncorner factors\n+ priors\nLM, Huber,\nSchur\n\nmapping /\nanchoring /\nrelocalize', ORANGE)
arrow(64, 43, 68, 43); arrow(64, 27, 68, 39, txt=''); arrow(83, 43, 86, 40); arrow(83, 27, 86, 30)
arrow(75.5, 37, 75.5, 33)
box(47, 3, 20, 13, 'Saved map / survey', 'maps/<room>.json\nground_truth/<room>.json', INK2)
box(71, 3, 28, 13, 'Map view, results, live map', 'trajectory vs markers, metrics,\nCSV export, diagnostics', BLUE)
arrow(92.5, 21, 92.5, 16); arrow(67, 9.5, 71, 9.5)
ax.annotate('', (88, 21), (60, 16), arrowprops=dict(arrowstyle='-|>', color=INK2, lw=1.1, connectionstyle='arc3,rad=-0.25'))
ax.text(70, 19.2, 'known markers', fontsize=5.8, color=INK2)
box(24, 3, 19, 13, 'Calibration', 'chessboard, OpenCV\nK, k1, k2; R_ci, δ', GRAY)
arrow(43, 11, 47, 22.5)
fig.tight_layout(); fig.savefig(f'{OUT}/architecture.png', dpi=220); print('ok')
