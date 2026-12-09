"""dot_ellipse.py IMG OUT x0 y0 x1 y1 [thr]  -> detect small bright tooth-end dots in ROI, robust ellipse fit,
eccentric-anomaly angle of each inlier dot, spacing -> N estimate = 360/median spacing; annotated output."""
import sys, numpy as np, cv2
from PIL import Image, ImageDraw, ImageFont
a = sys.argv; x0, y0, x1, y1 = map(int, a[3:7]); thr = float(a[7]) if len(a) > 7 else 0.6
g = cv2.imread(a[1], cv2.IMREAD_GRAYSCALE).astype(np.float32)
roi = g[y0:y1, x0:x1]
th = cv2.morphologyEx(roi, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13)))
th = cv2.GaussianBlur(th, (3, 3), 0)
loc = (th == cv2.dilate(th, np.ones((9, 9)))) & (th > thr * np.percentile(th, 99.7))
ys, xs = np.nonzero(loc); P = np.c_[xs + x0, ys + y0].astype(np.float32)
best = None
rng = np.random.default_rng(0)
for _ in range(3000):
    s = P[rng.choice(len(P), 5, replace=False)]
    try: el = cv2.fitEllipse(s)
    except: continue
    (cx, cy), (w, h), ang = el
    if min(w, h) < 200: continue
    t = np.radians(ang); c, sn = np.cos(t), np.sin(t)
    u = (P[:, 0] - cx) * c + (P[:, 1] - cy) * sn; v = -(P[:, 0] - cx) * sn + (P[:, 1] - cy) * c
    rr = np.sqrt((u / (w / 2)) ** 2 + (v / (h / 2)) ** 2); inl = np.abs(rr - 1) < 0.015
    if best is None or inl.sum() > best[0]: best = (inl.sum(), inl)
inl = best[1]; el = cv2.fitEllipse(P[inl]); (cx, cy), (w, h), ang = el
t = np.radians(ang); c, sn = np.cos(t), np.sin(t)
u = (P[:, 0] - cx) * c + (P[:, 1] - cy) * sn; v = -(P[:, 0] - cx) * sn + (P[:, 1] - cy) * c
rr = np.sqrt((u / (w / 2)) ** 2 + (v / (h / 2)) ** 2); inl = np.abs(rr - 1) < 0.02
E = np.degrees(np.arctan2(v[inl] / (h / 2), u[inl] / (w / 2))) % 360
E = np.sort(E); d = np.diff(E); med = np.median(d[d > 1])
print(f'dots {len(P)}, inliers {inl.sum()}, ellipse {w:.0f}x{h:.0f} ratio {min(w,h)/max(w,h):.2f}')
gaps = d / med
print(f'median spacing {med:.3f} deg -> N = {360/med:.1f}; spacings in units: ' + ' '.join(f'{x:.1f}' for x in gaps if abs(x - 1) > 0.3))
# count teeth over the visible arc: sum of rounded gaps
span_teeth = int(np.round(gaps).sum()); span_deg = E[-1] - E[0]
print(f'visible arc {span_deg:.1f} deg holds {span_teeth} pitches -> N = {360*span_teeth/span_deg:.1f}')
im = Image.open(a[1]).convert('RGB'); dr = ImageDraw.Draw(im); f = ImageFont.truetype('arialbd.ttf', 16)
Q = P[inl][np.argsort(np.degrees(np.arctan2(v[inl] / (h / 2), u[inl] / (w / 2))) % 360)]
for i, (x, y) in enumerate(Q, 1):
    dr.ellipse([x - 4, y - 4, x + 4, y + 4], fill='red', outline='white')
    if i % 5 == 0 or i == 1: dr.text((x + 6, y - 18), str(i), fill='yellow', font=f, stroke_width=2, stroke_fill='black')
dr.text((10, 10), f'{len(Q)} tooth ends on {span_deg:.0f} deg of fitted ellipse -> N ~ {360*span_teeth/span_deg:.1f}', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
im.crop((x0, y0, x1, y1)).save(a[2])
