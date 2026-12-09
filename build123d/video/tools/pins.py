"""pins.py IMG OUT x1,y1 x2,y2 ... -> refine each pin-end centre (radial edge sharpness), report
radius/angle about the pins' centroid, pair gaps; draw proof image."""
import sys, cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
img, out = sys.argv[1], sys.argv[2]; pts0 = [tuple(map(float, s.split(','))) for s in sys.argv[3:]]
g = cv2.GaussianBlur(cv2.imread(img, cv2.IMREAD_GRAYSCALE).astype(np.float32), (3, 3), 0)
th = np.linspace(0, 2*np.pi, 180, endpoint=False); rs = np.arange(10, 30, 0.25)
def score(x, y):
    X = x + np.outer(rs, np.cos(th)); Y = y + np.outer(rs, np.sin(th))
    P = cv2.remap(g, X.astype(np.float32), Y.astype(np.float32), cv2.INTER_LINEAR)
    return np.abs(np.diff(np.median(P, 1))).max()
pts = []
for x0, y0 in pts0:
    best = max(((score(x0+dx, y0+dy), x0+dx, y0+dy) for dx in np.arange(-6, 6.1, .5) for dy in np.arange(-6, 6.1, .5)))
    pts.append(best[1:])
P = np.array(pts); c = P.mean(0); d = P - c
r = np.hypot(d[:, 0], d[:, 1]); a = np.degrees(np.arctan2(d[:, 1], d[:, 0])) % 360
o = np.argsort(a); P, r, a = P[o], r[o], a[o]
gaps = np.diff(np.r_[a, a[0] + 360])
print(f'centroid ({c[0]:.1f},{c[1]:.1f})')
for i in range(len(P)): print(f'  pin {i+1}: ({P[i,0]:.1f},{P[i,1]:.1f}) r={r[i]:.1f} ang={a[i]:.1f} gap_to_next={gaps[i]:.1f}')
im = Image.open(img).convert('RGB'); R = r.max() + 70
x0, y0 = int(c[0] - R), int(c[1] - R); im = im.crop((x0, y0, x0 + int(2*R), y0 + int(2*R))); z = 2.5
im = im.resize((int(im.width*z), int(im.height*z)), Image.LANCZOS); dr = ImageDraw.Draw(im); f = ImageFont.truetype('arialbd.ttf', 18)
cx, cy = (c[0]-x0)*z, (c[1]-y0)*z
dr.ellipse([cx-4, cy-4, cx+4, cy+4], fill='cyan')
for i in range(len(P)):
    px, py = (P[i,0]-x0)*z, (P[i,1]-y0)*z
    dr.line([cx, cy, px, py], fill='cyan', width=2); dr.ellipse([px-5, py-5, px+5, py+5], fill='red', outline='white')
    dr.text((px+10, py-26), f'{i+1}: r={r[i]:.0f}px', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    m = np.radians(a[i] + gaps[i]/2); rr = r.mean()*0.55
    dr.text((cx + rr*np.cos(m)*z, cy + rr*np.sin(m)*z), f'{gaps[i]:.0f}°', fill='lime', font=f, anchor='mm', stroke_width=2, stroke_fill='black')
im.save(out)
