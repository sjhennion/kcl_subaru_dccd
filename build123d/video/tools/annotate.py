"""annotate.py IN OUT x0 y0 w h zoom "title" "kind:x,y[:label]" ...   (coords in full-frame px)
kind: d=numbered dot (auto-numbered per kind letter group), c=circle, t=text only"""
import sys
from PIL import Image, ImageDraw, ImageFont
a = sys.argv; x0, y0, w, h = map(int, a[3:7]); z = float(a[7]); title = a[8]
im = Image.open(a[1]).convert('RGB').crop((x0, y0, x0 + w, y0 + h)).resize((int(w * z), int(h * z)), Image.LANCZOS)
d = ImageDraw.Draw(im); f = ImageFont.truetype('arialbd.ttf', 20); cnt = {}
cols = {'d': 'red', 'e': 'cyan', 'g': 'lime', 'm': 'magenta'}
for s in a[9:]:
    k, xy, *lab = s.split(':'); x, y = [float(v) for v in xy.split(',')]; X, Y = (x - x0) * z, (y - y0) * z
    cnt[k] = cnt.get(k, 0) + 1; t = lab[0] if lab else str(cnt[k]); c = cols.get(k, 'yellow')
    d.ellipse([X - 7, Y - 7, X + 7, Y + 7], outline='white', fill=c, width=2)
    d.text((X + 10, Y - 12), t, fill='yellow', font=f, stroke_width=3, stroke_fill='black')
d.text((8, 8), title, fill='yellow', font=f, stroke_width=3, stroke_fill='black')
im.save(a[2])
