"""winners.py VIDEO LOCALDIR SHEET.jpg "t|subject" ...  -> lossless native PNGs <id>_<hh-mm-ss.s>_<subject>.png in LOCALDIR
(local only), plus a contact sheet JPG of them with timestamps/subjects."""
import sys, os, subprocess
from PIL import Image, ImageDraw, ImageFont
from _paths import FFMPEG as FF   # DATA/bin, imageio-ffmpeg or PATH (_paths.py)
video, out, sheet = sys.argv[1:4]; os.makedirs(out, exist_ok=True)
vid = os.path.splitext(os.path.basename(video))[0]; items = []
for s in sys.argv[4:]:
    ts, subj = s.split('|'); p = [float(x) for x in ts.split(':')]; t = sum(v * 60 ** i for i, v in enumerate(reversed(p)))
    stamp = f"{int(t//3600):02d}-{int(t%3600//60):02d}-{t%60:04.1f}"
    fn = os.path.join(out, f'{vid}_{stamp}_{subj}.png')
    if not os.path.exists(fn):
        subprocess.run([FF, '-v', 'error', '-y', '-ss', f'{t:.3f}', '-i', video, '-frames:v', '1', fn], check=True)
    items.append((stamp.replace('-', ':', 2), subj, fn))
C, W = 4, 480; f = ImageFont.truetype('arial.ttf', 17)
ims = [Image.open(fn).convert('RGB') for _, _, fn in items]; H = int(W * ims[0].height / ims[0].width)
sh = Image.new('RGB', (C * W, ((len(items) + C - 1) // C) * (H + 24)), 'black'); d = ImageDraw.Draw(sh)
for i, ((st, subj, _), im) in enumerate(zip(items, ims)):
    x, y = i % C * W, i // C * (H + 24); sh.paste(im.resize((W, H)), (x, y))
    d.text((x + 4, y + H + 2), f'{st}  {subj}', fill='white', font=f)
sh.save(sheet, quality=85); print(len(items), 'winners')
