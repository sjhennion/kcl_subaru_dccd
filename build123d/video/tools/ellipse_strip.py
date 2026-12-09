"""ellipse_strip.py IMG cx cy full_axis_a full_axis_b angle OUT [--r0 0.8 --r1 1.2 --row FRAC --x0 X --x1 X --dark]
Unroll the image along an ellipse (as fitted by ring_count.py: centre, full axes, angle) into a
strip: 360 deg -> 1440 px wide (4 px/deg); radial scale r0..r1 of the ellipse, 3x tall.
Then find tooth peaks along a row and fit a constant spacing over the run x0..x1 where every tooth
is visible. Prints N = 1440/spacing. The strip is saved with image-angle ticks for visual checking."""
import argparse, numpy as np, cv2
from scipy.signal import find_peaks
from PIL import Image, ImageDraw, ImageFont
ap = argparse.ArgumentParser(); ap.add_argument('img')
for k in ('cx', 'cy', 'A', 'B', 'ang'): ap.add_argument(k, type=float)
ap.add_argument('out'); ap.add_argument('--r0', type=float, default=0.8); ap.add_argument('--r1', type=float, default=1.2)
ap.add_argument('--rows', default='0.40,0.45,0.50,0.55'); ap.add_argument('--x0', type=int, default=0)
ap.add_argument('--x1', type=int, default=1440); ap.add_argument('--dark', action='store_true')
ap.add_argument('--theta0', type=float, default=0, help='start parametric angle (deg) so the gap in view falls at the ends')
a = ap.parse_args()
g = cv2.imread(a.img)
th = np.radians(a.theta0 + np.arange(0, 360, 0.25)); rs = np.linspace(a.r0, a.r1, 60)
ca, sa = np.cos(np.radians(a.ang)), np.sin(np.radians(a.ang))
ex, ey = a.A / 2 * np.cos(th), a.B / 2 * np.sin(th)
X = a.cx + np.outer(rs, ex * ca - ey * sa); Y = a.cy + np.outer(rs, ex * sa + ey * ca)
S = cv2.remap(g, X.astype(np.float32), Y.astype(np.float32), cv2.INTER_LINEAR)
S = cv2.resize(S, (S.shape[1], S.shape[0] * 3))
gray = cv2.cvtColor(S, cv2.COLOR_BGR2GRAY).astype(float)
if a.dark: gray = 255 - gray
res = []
for fr in map(float, a.rows.split(',')):
    r = int(fr * gray.shape[0]); p = np.convolve(gray[r - 3:r + 3].mean(0), np.ones(5) / 5, 'same')
    pk, _ = find_peaks(p, distance=30, prominence=12)
    pk = pk[(pk >= a.x0) & (pk <= a.x1)]
    d = np.diff(pk); md = np.median(d)
    k = np.r_[0, np.cumsum(np.round(d / md))]          # index allowing for a skipped tooth
    s = np.polyfit(k, pk, 1)[0]; n = int(k[-1])
    print(f'row {fr:.2f}: {len(pk)} peaks, {n} pitches over {pk[-1]-pk[0]} px, spacing {s:.2f} px -> N = {1440/s:.2f}; '
          f'spacings {d.tolist()}')
    res.append(1440 / s)
print(f'mean N = {np.mean(res):.2f}  (24 -> 60.0 px, 25 -> 57.6 px, 26 -> 55.4 px)')
im = Image.fromarray(S[:, :, ::-1]); dr = ImageDraw.Draw(im); f = ImageFont.truetype('arial.ttf', 14)
ia = np.degrees(np.arctan2(Y[30] - a.cy, X[30] - a.cx)) % 360
for k in range(0, len(th), 60): dr.line([(k, 0), (k, 8)], fill='yellow'); dr.text((k + 2, 8), f'{ia[k]:.0f}', fill='yellow', font=f)
for x in (a.x0, a.x1): dr.line([(x, 0), (x, im.height)], fill='cyan')
im.save(a.out)
