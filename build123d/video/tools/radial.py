"""radial.py IMG cx cy rmin rmax [search]  -> refine centre (max edge sharpness), print strongest radial edges"""
import sys, cv2, numpy as np
a = sys.argv; cx, cy, r0, r1 = map(float, a[2:6]); S = int(a[6]) if len(a) > 6 else 3
g = cv2.GaussianBlur(cv2.imread(a[1], cv2.IMREAD_GRAYSCALE).astype(np.float32), (3, 3), 0)
th = np.linspace(0, 2*np.pi, 360, endpoint=False); rs = np.arange(r0, r1, 0.25)
def prof(x, y):
    X = x + np.outer(rs, np.cos(th)); Y = y + np.outer(rs, np.sin(th))
    P = cv2.remap(g, X.astype(np.float32), Y.astype(np.float32), cv2.INTER_LINEAR)
    return np.median(P, 1)
best = None
for dx in np.arange(-S, S + .1, .5):
    for dy in np.arange(-S, S + .1, .5):
        d = np.abs(np.diff(prof(cx + dx, cy + dy))); s = d.max()
        if best is None or s > best[0]: best = (s, cx + dx, cy + dy)
_, x, y = best; d = np.diff(prof(x, y))
idx = np.argsort(-np.abs(d))
out = []
for i in idx:
    if all(abs(i - j) > 8 for j in out): out.append(i)
    if len(out) == 3: break
print(f'centre ({x:.1f},{y:.1f}) edges r=' + ', '.join(f'{rs[i]:.1f}({"+" if d[i]>0 else "-"}{abs(d[i]):.1f})' for i in out))
