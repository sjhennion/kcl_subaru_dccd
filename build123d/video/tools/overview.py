"""overview.py RAWDIR OUTPREFIX t0 t1 step [x y w h] -> sheets (6x5) of raw 2fps frames every `step` s"""
import sys, os
from PIL import Image, ImageDraw, ImageFont
a = sys.argv; raw, pre = a[1], a[2]; t0, t1, st = float(a[3]), float(a[4]), float(a[5])
roi = list(map(int, a[6:10])) if len(a) > 9 else None
f = ImageFont.truetype('arial.ttf', 22); C, R, W = 6, 5, 360
ts = []; t = t0
while t <= t1: ts.append(t); t += st
for p in range(0, len(ts), C * R):
    sh = None
    for i, t in enumerate(ts[p:p + C * R]):
        fn = os.path.join(raw, f't_{int(round(t * 2)) + 1:05d}.jpg')
        if not os.path.exists(fn): continue
        im = Image.open(fn)
        if roi: im = im.crop((roi[0], roi[1], roi[0] + roi[2], roi[1] + roi[3]))
        H = int(W * im.height / im.width)
        if sh is None: sh = Image.new('RGB', (C * W, R * H)); d = ImageDraw.Draw(sh)
        sh.paste(im.resize((W, H)), (i % C * W, i // C * H))
        d.text((i % C * W + 4, i // C * H + 2), f'{int(t//60)}:{t%60:04.1f}', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    sh.save(f'{pre}_{p // (C * R):02d}.jpg', quality=82)
