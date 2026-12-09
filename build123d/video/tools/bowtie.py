"""bowtie.py IMG OUT x0 y0 x1 y1 : silhouette of an inner LSD plate (dark) with bright bore on bright background.
Fit plate outer ellipse, affine-rectify to a circle of diameter 1000 px, then measure the bore as fractions of plate OD."""
import sys, numpy as np, cv2
a = sys.argv; x0, y0, x1, y1 = map(int, a[3:7])
g = cv2.imread(a[1], cv2.IMREAD_GRAYSCALE)[y0:y1, x0:x1]
g = cv2.GaussianBlur(g, (5, 5), 0)
_, dark = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
cs, _ = cv2.findContours(dark, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
outer = max(cs, key=cv2.contourArea)
(cx, cy), (w, h), ang = cv2.fitEllipse(outer)
# affine: rotate by -ang, scale axes to 1000 px diameter
t = np.radians(ang); R = np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]])
S = np.diag([1000 / w, 1000 / h]); A = S @ R
M = np.c_[A, np.array([600, 600]) - A @ np.array([cx, cy])]
rect = cv2.warpAffine(g, M, (1200, 1200), flags=cv2.INTER_LINEAR, borderValue=255)
_, d2 = cv2.threshold(rect, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
filled = d2.copy(); ff = np.zeros((1202, 1202), np.uint8); cv2.floodFill(filled, ff, (600, 600), 128)
bore = (filled == 128).astype(np.uint8)
ys, xs = np.nonzero(bore); P = np.c_[xs, ys].astype(float); c0 = P.mean(0)
U, s, Vt = np.linalg.svd(P - c0, full_matrices=False); ax = Vt[0]; pe = Vt[1]
pa = (P - c0) @ ax; pp = (P - c0) @ pe
L = pa.max() - pa.min()
# width of wings: perpendicular extent among points with |pa| > 0.75*max
wing = np.abs(pa) > 0.8 * np.abs(pa).max(); Ww = np.percentile(pp[wing], 98) - np.percentile(pp[wing], 2)
# toothed region: perpendicular extent near centre (|pa| < 0.1 L): tip radius = min of |pp| extremes over angular sweep
cont, _ = cv2.findContours(bore, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE); cpts = cont[0][:, 0, :].astype(float) - c0
r = np.hypot(cpts[:, 0], cpts[:, 1]); th = np.degrees(np.arctan2(cpts @ pe, cpts @ ax)) % 180
sel = (th > 40) & (th < 140)   # directions away from the wings
print(f'plate outer ellipse {w:.0f} x {h:.0f} px (ratio {min(w,h)/max(w,h):.2f}) -> rectified OD = 1000')
print(f'bow-tie overall length / OD = {L/1000:.3f}')
print(f'wing width / OD = {Ww/1000:.3f}')
print(f'toothed bore: min radius (tooth tips) / OD = {np.percentile(r[sel],3)/1000:.3f}, max radius (roots) / OD = {np.percentile(r[sel],97)/1000:.3f}')
out = cv2.cvtColor(rect, cv2.COLOR_GRAY2BGR); cv2.drawContours(out, [cont[0]], -1, (0, 0, 255), 2)
cv2.circle(out, (600, 600), 500, (0, 255, 0), 2); cv2.imwrite(a[2], out)
