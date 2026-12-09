"""contact.py RAWDIR OUT t1 t2 ... (mm:ss or s) -> 4-column contact sheet from the 2 fps frame dump"""
import sys, os
from PIL import Image, ImageDraw, ImageFont
raw, out = sys.argv[1:3]; f = ImageFont.truetype('arialbd.ttf', 20); W, C = 480, 4
ts = [sum(float(x) * 60 ** i for i, x in enumerate(reversed(a.split(':')))) for a in sys.argv[3:]]
ims = [Image.open(os.path.join(raw, f't_{int(round(t * 2)) + 1:05d}.jpg')) for t in ts]
H = int(W * ims[0].height / ims[0].width); R = (len(ims) + C - 1) // C
sh = Image.new('RGB', (C * W, R * H)); d = ImageDraw.Draw(sh)
for i, (t, im) in enumerate(zip(ts, ims)):
    x, y = i % C * W, i // C * H; sh.paste(im.resize((W, H)), (x, y))
    d.text((x + 6, y + 4), f'{int(t // 60):02d}:{t % 60:04.1f}', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
sh.save(out, quality=85); print(out, sh.size, os.path.getsize(out) // 1024, 'KB')
