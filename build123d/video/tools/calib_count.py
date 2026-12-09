"""calib_count.py IMG --ref "cx,cy,A,B,ang" --ref_n 23 --ref_x "x0-x1,x0-x1" --ref_row 0.45 --ref_dark
                     --test "cx,cy,A,B,ang" --test_x "x0-x1" --test_row 0.45 [--test_dark] --out PNG
Count a ring by calibrating against a concentric ring of known tooth count on the same face.
1) Unroll each ring along its ellipse (as ellipse_strip.py does) and take one peak per tooth in the
   given strip x ranges (only where the ring is fully visible), mapped back to image points.
2) Fit centre (cx,cy) + affine flattening (ratio q, axis angle) so the reference points sit at
   theta0 + k*360/ref_n (integer k).
3) With that geometry, fit the test points for N = 20..30 and print the rms residual per N.
Writes a proof image of both rings with numbered dots."""
import argparse, numpy as np, cv2
from scipy.signal import find_peaks
from scipy.optimize import least_squares
from PIL import Image, ImageDraw, ImageFont
ap = argparse.ArgumentParser(); ap.add_argument('img')
ap.add_argument('--ref'); ap.add_argument('--ref_n', type=int); ap.add_argument('--ref_x'); ap.add_argument('--ref_row', type=float, default=0.45)
ap.add_argument('--ref_dark', action='store_true'); ap.add_argument('--ref_r', default='0.85,1.1')
ap.add_argument('--test'); ap.add_argument('--test_x'); ap.add_argument('--test_row', type=float, default=0.45)
ap.add_argument('--test_dark', action='store_true'); ap.add_argument('--test_r', default='0.8,1.2')
ap.add_argument('--out'); ap.add_argument('--crop', default=None); ap.add_argument('--label', default='')
a = ap.parse_args()
G = cv2.imread(a.img); gray = cv2.cvtColor(G, cv2.COLOR_BGR2GRAY).astype(np.float32)

def points(el, xr, row, dark, rr):
    cx, cy, A, B, ang = map(float, el.split(',')); r0, r1 = map(float, rr.split(','))
    th = np.radians(np.arange(0, 360, 0.25)); rs = np.linspace(r0, r1, 60)
    ca, sa = np.cos(np.radians(ang)), np.sin(np.radians(ang))
    ex, ey = A / 2 * np.cos(th), B / 2 * np.sin(th)
    X = cx + np.outer(rs, ex * ca - ey * sa); Y = cy + np.outer(rs, ex * sa + ey * ca)
    S = cv2.remap(gray, X.astype(np.float32), Y.astype(np.float32), cv2.INTER_LINEAR)
    S = cv2.resize(S, (S.shape[1], S.shape[0] * 3)); X3 = cv2.resize(X.astype(np.float32), (X.shape[1], X.shape[0] * 3))
    Y3 = cv2.resize(Y.astype(np.float32), (Y.shape[1], Y.shape[0] * 3))
    r = int(row * S.shape[0]); p = np.convolve(S[r - 3:r + 3].mean(0), np.ones(5) / 5, 'same')
    if dark: p = -p
    pk, _ = find_peaks(p, distance=30, prominence=12)
    keep = np.zeros(len(pk), bool)
    for seg in xr.split(','):
        x0, x1 = map(int, seg.split('-')); keep |= (pk >= x0) & (pk <= x1)
    pk = pk[keep]
    return np.c_[X3[r, pk], Y3[r, pk]]

def angles(P, cx, cy, q, phi):
    d = P - [cx, cy]; c, s = np.cos(phi), np.sin(phi)
    u = d[:, 0] * c + d[:, 1] * s; v = (-d[:, 0] * s + d[:, 1] * c) / q     # undo flattening along the minor axis
    return np.arctan2(v, u)

def fit_n(ang, n):
    pitch = 2 * np.pi / n
    # theta0 by circular mean of (ang mod pitch)
    z = np.exp(1j * ang * n).mean(); t0 = np.angle(z) / n
    k = np.round((ang - t0) / pitch); res = ang - t0 - k * pitch
    return res, k

R = points(a.ref, a.ref_x, a.ref_row, a.ref_dark, a.ref_r)
T = points(a.test, a.test_x, a.test_row, a.test_dark, a.test_r)
cx0, cy0 = map(float, a.ref.split(',')[:2])
def cost(p):
    cx, cy, lq, phi = p
    res, _ = fit_n(angles(R, cx, cy, np.exp(lq), phi), a.ref_n); return res
best = None
for phi0 in np.radians(np.arange(0, 180, 30)):
    s = least_squares(cost, [cx0, cy0, -0.02, phi0], bounds=([cx0 - 25, cy0 - 25, -0.25, -4], [cx0 + 25, cy0 + 25, 0, 4]))
    if best is None or s.cost < best.cost: best = s
cx, cy, lq, phi = best.x; q = np.exp(lq)
rr = np.degrees(np.sqrt((best.fun ** 2).mean()))
print(f'reference: {len(R)} teeth, N={a.ref_n} -> centre ({cx:.1f},{cy:.1f}) q {q:.3f} axis {np.degrees(phi)%180:.1f} deg, rms {rr:.2f} deg '
      f'(pitch {360/a.ref_n:.2f} deg)')
ta = angles(T, cx, cy, q, phi)
span = np.degrees(np.ptp(np.unwrap(np.sort(ta))))
print(f'test: {len(T)} teeth over ~{span:.0f} deg')
out = []
for n in range(20, 31):
    res, k = fit_n(ta, n); dup = len(k) - len(np.unique(k))
    out.append((n, np.degrees(np.sqrt((res ** 2).mean())), dup))
    print(f'  N={n}: rms {out[-1][1]:.2f} deg = {out[-1][1]/(360/n):.3f} pitch; teeth sharing a slot {dup}')
# also: fit free pitch on the test ring with the calibrated centre
tu = np.unwrap(np.sort(ta)); d = np.diff(tu); k = np.r_[0, np.cumsum(np.round(d / np.median(d)))]
pitch = np.polyfit(k, tu, 1)[0]; print(f'  free pitch fit: {np.degrees(pitch):.3f} deg -> N = {2*np.pi/pitch:.2f}')
if a.out:
    x0, y0, w, h = map(int, a.crop.split(',')); z = 2.0
    im = Image.fromarray(cv2.cvtColor(G, cv2.COLOR_BGR2RGB)).crop((x0, y0, x0 + w, y0 + h)).resize((int(w * z), int(h * z)), Image.LANCZOS)
    dr = ImageDraw.Draw(im); f = ImageFont.truetype('arialbd.ttf', 16)
    for P, col in ((R, 'cyan'), (T, 'red')):
        for i, (x, y) in enumerate(P):
            X, Y = (x - x0) * z, (y - y0) * z; dr.ellipse([X - 5, Y - 5, X + 5, Y + 5], fill=col, outline='white')
            if col == 'red': dr.text((X - 6, Y + 6), str(i + 1), fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    dr.text((6, 4), a.label, fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    im.save(a.out)
