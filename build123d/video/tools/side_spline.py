"""side_spline.py IMG y0 y1 xl xr [--zoomout PNG]
Count a spline seen side-on. Average rows y0..y1, take the cylinder silhouette edges xl..xr
(given, checked on the proof), find groove minima, convert to angle a = asin((x-xc)/R), keep
|a| < 60 deg (foreshortening), fit a constant pitch with integer indices. Prints N = 360/pitch."""
import sys, numpy as np, cv2
from scipy.signal import find_peaks
from PIL import Image, ImageDraw, ImageFont
img, y0, y1, xl, xr = sys.argv[1], *map(int, sys.argv[2:6]); out = sys.argv[6] if len(sys.argv) > 6 else None
g = cv2.imread(img, 0).astype(float)
p = g[y0:y1, :].mean(0); p = np.convolve(p, np.ones(3) / 3, 'same')
xc, R = (xl + xr) / 2, (xr - xl) / 2
seg = p[xl:xr]; hp = seg - np.convolve(seg, np.ones(25) / 25, 'same')
pk, _ = find_peaks(-hp, distance=6, prominence=2.5); x = pk + xl
s = np.clip((x - xc) / R, -1, 1); a = np.degrees(np.arcsin(s)); m = np.abs(a) < 60
a, x = a[m], x[m]; d = np.diff(a); md = np.median(d); k = np.r_[0, np.cumsum(np.round(d / md))]
pitch = np.polyfit(k, a, 1)[0]; res = a - np.polyval(np.polyfit(k, a, 1), k)
print(f'{img[-14:-4]} rows {y0}-{y1}: centre x {xc:.0f}, R {R:.0f} px, {len(a)} grooves within +-60 deg, '
      f'pitch {pitch:.2f} deg -> N = {360/pitch:.1f}, rms {np.sqrt((res**2).mean()):.2f} deg; spacing {np.round(d,1).tolist()}')
if out:
    im = Image.open(img).convert('RGB').crop((xl - 60, y0 - 150, xr + 60, y1 + 150)); z = 2
    im = im.resize((im.width * z, im.height * z), Image.LANCZOS); dr = ImageDraw.Draw(im); f = ImageFont.truetype('arialbd.ttf', 16)
    for i, xx in enumerate(x):
        X = (xx - (xl - 60)) * z; Y = 150 * z + (y1 - y0) * z / 2
        dr.ellipse([X - 5, Y - 5, X + 5, Y + 5], fill='red', outline='white'); dr.text((X - 5, Y + 8), str(i + 1), fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    for xx in (xl, xr): X = (xx - (xl - 60)) * z; dr.line([(X, 0), (X, im.height)], fill='cyan', width=2)
    dr.text((6, 4), f'output spline, side view: {len(x)} grooves in +-60 deg, pitch {pitch:.1f} deg -> N = {360/pitch:.1f}', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    im.save(out)
