"""ring_count.py IMG cx cy r_lo r_hi OUT [--label] [--zoom] [--nmin] [--nmax] [--dark] [--band 4]
1) polar image around (cx,cy); per angle sector find the radius with most high-frequency
   angular energy (the tooth band); 2) fit an ellipse to that band; 3) unwrap the image along
   the ellipse (band +-B px), FFT + peak pick; 4) draw numbered dots for visual verification."""
import argparse, numpy as np, cv2
from PIL import Image, ImageDraw, ImageFont
ap = argparse.ArgumentParser()
for k in ('img',): ap.add_argument(k)
for k in ('cx', 'cy', 'r_lo', 'r_hi'): ap.add_argument(k, type=float)
ap.add_argument('out'); ap.add_argument('--label', default=''); ap.add_argument('--zoom', type=float, default=2.5)
ap.add_argument('--nmin', type=int, default=20); ap.add_argument('--nmax', type=int, default=120)
ap.add_argument('--dark', action='store_true'); ap.add_argument('--band', type=float, default=4)
ap.add_argument('--offset', type=float, default=0, help='shift the sampling band outward (+) / inward (-) from the fitted ellipse')
a = ap.parse_args()
g = cv2.GaussianBlur(cv2.imread(a.img, cv2.IMREAD_GRAYSCALE).astype(np.float32), (3, 3), 0)
A = 2048; th = np.linspace(0, 2*np.pi, A, endpoint=False)
rs = np.arange(a.r_lo, a.r_hi, 0.5)
X = a.cx + np.outer(rs, np.cos(th)); Y = a.cy + np.outer(rs, np.sin(th))
P = cv2.remap(g, X.astype(np.float32), Y.astype(np.float32), cv2.INTER_LINEAR)   # (R, A)
hp = P - cv2.GaussianBlur(P, (0, 0), sigmaX=12, sigmaY=0.1)                       # angular high-pass
E = cv2.GaussianBlur(hp ** 2, (0, 0), sigmaX=20, sigmaY=1.5)
ri = rs[E.argmax(0)]
pts = np.c_[a.cx + ri * np.cos(th), a.cy + ri * np.sin(th)].astype(np.float32)
# robust ellipse: fit, drop outliers, refit
el = cv2.fitEllipse(pts)
for _ in range(3):
    (ex, ey), (w, h), ang = el
    t = np.radians(ang); c, s = np.cos(t), np.sin(t)
    dx, dy = pts[:, 0] - ex, pts[:, 1] - ey
    u, v = dx * c + dy * s, -dx * s + dy * c
    rr = np.sqrt((u / (w / 2)) ** 2 + (v / (h / 2)) ** 2)
    keep = np.abs(rr - 1) < 0.04
    el = cv2.fitEllipse(pts[keep])
(ex, ey), (w, h), ang = el
print(f'ellipse centre ({ex:.1f},{ey:.1f}) axes {w:.1f} x {h:.1f} (ratio {min(w,h)/max(w,h):.3f}) angle {ang:.1f}; inliers {keep.mean():.0%}')
t = np.radians(ang); c, s = np.cos(t), np.sin(t)
def on_ellipse(k):   # points of the ellipse scaled so the semi-axes grow by k px
    pa, pb = w / 2 + k, h / 2 + k
    return ex + pa * np.cos(th) * c - pb * np.sin(th) * s, ey + pa * np.cos(th) * s + pb * np.sin(th) * c
prof = []
for k in np.linspace(a.offset - a.band, a.offset + a.band, 7):
    x, y = on_ellipse(k); prof.append(cv2.remap(g, x[None].astype(np.float32), y[None].astype(np.float32), cv2.INTER_LINEAR)[0])
p = np.mean(prof, 0); p = -p if a.dark else p
q = p - p.mean(); F = np.abs(np.fft.rfft(q)); F[:a.nmin] = 0; F[a.nmax + 1:] = 0
top = np.argsort(F)[::-1][:6]
print('FFT top harmonics: ' + ', '.join(f'{k}({F[k]/F[top[0]]:.2f})' for k in top))
N = int(top[0]); per = A / N
kk = max(3, int(per / 4)); ps = np.convolve(np.r_[p[-50:], p, p[:50]], np.ones(kk) / kk, 'same')[50:-50]
taken = []
for i in np.argsort(ps)[::-1]:
    if all(min(abs(i - j), A - abs(i - j)) > 0.6 * per for j in taken): taken.append(i)
    if len(taken) >= int(1.3 * N): break
taken = sorted(i for i in taken if ps[i] > np.percentile(ps, 35))
gaps = np.diff(np.r_[taken, taken[0] + A]) / per
print(f'peaks: {len(taken)}; spacing in periods: min {gaps.min():.2f} max {gaps.max():.2f}; gaps>1.5: {int((gaps > 1.5).sum())}')
open(a.out + '.txt', 'w').write(f'{N} {len(taken)} ' + ' '.join(f'{g_:.2f}' for g_ in gaps))
R = max(w, h) / 2 + 30; x0, y0 = int(ex - R), int(ey - R)
im = Image.open(a.img).convert('RGB').crop((x0, y0, x0 + int(2 * R), y0 + int(2 * R)))
z = a.zoom; im = im.resize((int(im.width * z), int(im.height * z)), Image.LANCZOS)
d = ImageDraw.Draw(im); f = ImageFont.truetype('arialbd.ttf', 13)
xd, yd = on_ellipse(a.offset); xl, yl = on_ellipse(a.offset + 14)
for n, i in enumerate(taken, 1):
    x, y = (xd[i] - x0) * z, (yd[i] - y0) * z
    d.ellipse([x - 3, y - 3, x + 3, y + 3], fill='red', outline='white')
    d.text(((xl[i] - x0) * z, (yl[i] - y0) * z), str(n), fill='yellow', font=f, anchor='mm', stroke_width=2, stroke_fill='black')
d.text((8, 8), f'{a.label}  marked: {len(taken)}  FFT peak: {N}', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
im.save(a.out)
