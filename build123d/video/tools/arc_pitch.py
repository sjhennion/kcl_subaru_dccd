"""arc_pitch.py IMG cx cy r_in r_out a0 a1 [--dark] [--search 10] [--out PNG --x0 --y0 --w --h --zoom]
Polar-unwrap an annulus over the arc a0..a1 (image degrees, 0=+x, clockwise), find one peak per
tooth, refine the centre by grid search so the peak spacing is most uniform, then fit
angle = a + pitch*k by least squares. Prints the pitch, 360/pitch and the residuals, and
optionally draws numbered dots on a crop for visual checking."""
import argparse, numpy as np, cv2
from scipy.signal import find_peaks
from PIL import Image, ImageDraw, ImageFont
ap = argparse.ArgumentParser()
for k in ('img',): ap.add_argument(k)
for k in ('cx', 'cy', 'r_in', 'r_out', 'a0', 'a1'): ap.add_argument(k, type=float)
ap.add_argument('--dark', action='store_true'); ap.add_argument('--search', type=int, default=10)
ap.add_argument('--out'); ap.add_argument('--x0', type=int); ap.add_argument('--y0', type=int)
ap.add_argument('--w', type=int); ap.add_argument('--h', type=int); ap.add_argument('--zoom', type=float, default=3)
ap.add_argument('--label', default='')
a = ap.parse_args()
g = cv2.GaussianBlur(cv2.imread(a.img, cv2.IMREAD_GRAYSCALE).astype(np.float32), (3, 3), 0)
th = np.radians(np.arange(a.a0, a.a1, 0.1))
def peaks(cx, cy):
    rs = np.linspace(a.r_in, a.r_out, 6)
    xs = cx + np.outer(rs, np.cos(th)); ys = cy + np.outer(rs, np.sin(th))
    p = cv2.remap(g, xs.astype(np.float32), ys.astype(np.float32), cv2.INTER_LINEAR).mean(0)
    if a.dark: p = -p
    p = np.convolve(p, np.ones(15) / 15, 'same')
    pk, _ = find_peaks(p, distance=60, prominence=(p.max() - p.min()) * 0.08)
    pk = pk[(pk > 20) & (pk < len(p) - 20)]
    return np.degrees(th[pk])
best = None
for dx in range(-a.search, a.search + 1):
    for dy in range(-a.search, a.search + 1):
        ang = peaks(a.cx + dx, a.cy + dy)
        if len(ang) < 5: continue
        d = np.diff(ang); md = np.median(d)
        if np.any(d > 1.5 * md): continue          # a missed tooth: reject this centre
        cv = d.std() / d.mean()
        if best is None or cv < best[0]: best = (cv, dx, dy, ang)
cv, dx, dy, ang = best
k = np.arange(len(ang)); A = np.vstack([np.ones_like(k), k]).T
(c0, pitch), *_ = np.linalg.lstsq(A, ang, rcond=None)
res = ang - (c0 + pitch * k)
n = len(ang); se = np.sqrt((res ** 2).sum() / (n - 2) / ((k - k.mean()) ** 2).sum())
print(f'centre ({a.cx+dx:.0f},{a.cy+dy:.0f})  teeth found {n}  spacing cv {cv:.3f}')
print(f'pitch {pitch:.3f} +/- {se:.3f} deg  ->  N = 360/pitch = {360/pitch:.2f}  (range {360/(pitch+2*se):.2f}-{360/(pitch-2*se):.2f})')
print('rms residual deg', np.sqrt((res ** 2).mean()).round(3))
if a.out:
    cx, cy = a.cx + dx, a.cy + dy; z = a.zoom
    im = Image.open(a.img).convert('RGB').crop((a.x0, a.y0, a.x0 + a.w, a.y0 + a.h))
    im = im.resize((int(a.w * z), int(a.h * z)), Image.LANCZOS); d = ImageDraw.Draw(im)
    f = ImageFont.truetype('arialbd.ttf', 18); r = (a.r_in + a.r_out) / 2
    for i, t in enumerate(ang):
        x = (cx + r * np.cos(np.radians(t)) - a.x0) * z; y = (cy + r * np.sin(np.radians(t)) - a.y0) * z
        d.ellipse([x - 6, y - 6, x + 6, y + 6], fill='red', outline='white', width=2)
        x2 = (cx + (r - 22) * np.cos(np.radians(t)) - a.x0) * z; y2 = (cy + (r - 22) * np.sin(np.radians(t)) - a.y0) * z
        d.text((x2 - 8, y2 - 9), str(i + 1), fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    d.text((6, 4), f'{a.label}  {n} teeth over {ang[-1]-ang[0]:.1f} deg, pitch {pitch:.2f} deg -> N = {360/pitch:.1f}',
           fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    im.save(a.out)
