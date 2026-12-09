"""seqsheet.py RAWDIR OUTPREFIX t0 t1 x y w h [fps=2] [cols=5] [rows=4] [tw=400]: sheets of every raw frame in [t0,t1] cropped to ROI"""
import sys, os
from PIL import Image, ImageDraw, ImageFont
a = sys.argv; raw, pre = a[1], a[2]; t0, t1 = float(a[3]), float(a[4]); x, y, w, h = map(int, a[5:9])
fps = float(a[9]) if len(a) > 9 else 2; C = int(a[10]) if len(a) > 10 else 5; R = int(a[11]) if len(a) > 11 else 4
tw = int(a[12]) if len(a) > 12 else 400; th = int(tw * h / w)
f = ImageFont.truetype('arial.ttf', 20)
ts = [n / fps for n in range(int(t0 * fps), int(t1 * fps) + 1)]
for p in range(0, len(ts), C * R):
    sh = Image.new('RGB', (C * tw, R * th)); d = ImageDraw.Draw(sh)
    for i, t in enumerate(ts[p:p + C * R]):
        fn = os.path.join(raw, f't_{int(round(t * fps)) + 1:05d}.jpg')
        im = Image.open(fn).crop((x, y, x + w, y + h)).resize((tw, th))
        sh.paste(im, (i % C * tw, i // C * th)); d.text((i % C * tw + 4, i // C * th + 2), f'{int(t//60)}:{t%60:04.1f}', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
    sh.save(f'{pre}_{p // (C * R):02d}.jpg', quality=85)
print(len(ts), 'frames')
