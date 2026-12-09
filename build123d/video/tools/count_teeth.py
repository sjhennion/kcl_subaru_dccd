"""count_teeth.py IMG cx cy r_in r_out OUT [--dark] [--search 8] [--zoom 4] [--label text]
Polar-unwrap the annulus r_in..r_out around (cx,cy) (refined by grid search maximising the
dominant angular harmonic), find one peak per tooth (bright teeth; --dark for dark teeth),
draw numbered dots on an upscaled crop for visual verification. Prints FFT top harmonics."""
import sys, argparse, numpy as np, cv2
from PIL import Image, ImageDraw, ImageFont
ap = argparse.ArgumentParser()
ap.add_argument('img'); ap.add_argument('cx', type=float); ap.add_argument('cy', type=float)
ap.add_argument('r_in', type=float); ap.add_argument('r_out', type=float); ap.add_argument('out')
ap.add_argument('--dark', action='store_true'); ap.add_argument('--search', type=int, default=8)
ap.add_argument('--zoom', type=float, default=4); ap.add_argument('--label', default='')
ap.add_argument('--nmin', type=int, default=8); ap.add_argument('--nmax', type=int, default=120)
ap.add_argument('--draw_r', type=float, default=0)
ap.add_argument('--arc', default='0,360', help='deg range (image angle, 0=+x, clockwise) to use')
a = ap.parse_args()
g = cv2.imread(a.img, cv2.IMREAD_GRAYSCALE).astype(np.float32)
g = cv2.GaussianBlur(g, (3, 3), 0)
A = 2048; th = np.linspace(0, 2 * np.pi, A, endpoint=False)
a0, a1 = [np.radians(float(v)) for v in a.arc.split(',')]
mask = ((th - a0) % (2 * np.pi)) <= ((a1 - a0) % (2 * np.pi) or 2 * np.pi)
def profile(cx, cy):
    rs = np.linspace(a.r_in, a.r_out, 6)
    xs = cx + np.outer(rs, np.cos(th)); ys = cy + np.outer(rs, np.sin(th))
    p = cv2.remap(g, xs.astype(np.float32), ys.astype(np.float32), cv2.INTER_LINEAR).mean(0)
    return -p if a.dark else p
def spec(p):
    q = (p - p[mask].mean()) * mask
    F = np.abs(np.fft.rfft(q)); F[:a.nmin] = 0; F[a.nmax + 1:] = 0; return F
best = None
for dx in range(-a.search, a.search + 1):
    for dy in range(-a.search, a.search + 1):
        F = spec(profile(a.cx + dx, a.cy + dy)); k = int(F.argmax())
        s = F[k] / (F.sum() + 1e-9)
        if best is None or s > best[0]: best = (s, a.cx + dx, a.cy + dy)
_, cx, cy = best
p = profile(cx, cy); F = spec(p)
top = np.argsort(F)[::-1][:5]
print(f'centre ({cx:.0f},{cy:.0f})  FFT top harmonics: ' + ', '.join(f'{k}({F[k]/F[top[0]]:.2f})' for k in top))
N = int(top[0]); per = A / N
# smooth, then peak-pick with min spacing 0.6 period (circular)
k = np.ones(max(3, int(per / 4))) / max(3, int(per / 4))
ps = np.convolve(np.r_[p[-50:], p, p[:50]], k, 'same')[50:-50]
order = np.argsort(ps)[::-1]; taken = []
for i in order:
    if not mask[i]: continue
    if all(min(abs(i - j), A - abs(i - j)) > 0.6 * per for j in taken):
        if ps[i] > np.percentile(ps[mask], 40): taken.append(i)
taken.sort()
print(f'peaks found: {len(taken)}')
# draw
R = a.r_out + 25; x0, y0 = int(cx - R), int(cy - R)
im = Image.open(a.img).convert('RGB').crop((x0, y0, x0 + int(2 * R), y0 + int(2 * R)))
z = a.zoom; im = im.resize((int(im.width * z), int(im.height * z)), Image.LANCZOS)
d = ImageDraw.Draw(im); f = ImageFont.truetype('arialbd.ttf', max(12, int(3.2 * z)))
rr = a.draw_r or (a.r_in + a.r_out) / 2
for n, i in enumerate(taken, 1):
    x = (cx + rr * np.cos(th[i]) - x0) * z; y = (cy + rr * np.sin(th[i]) - y0) * z
    d.ellipse([x - 2.2*z/2, y - 2.2*z/2, x + 2.2*z/2, y + 2.2*z/2], fill='red', outline='white')
    lx = (cx + (a.r_out + 12) * np.cos(th[i]) - x0) * z; ly = (cy + (a.r_out + 12) * np.sin(th[i]) - y0) * z
    d.text((lx, ly), str(n), fill='yellow', font=f, anchor='mm', stroke_width=2, stroke_fill='black')
d.text((8, 8), f'{a.label}  marked: {len(taken)}  FFT peak: {N}', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
im.save(a.out)
