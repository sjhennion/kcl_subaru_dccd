"""seeksheet.py VIDEO OUTPREFIX t0 t1 step [cols rows width] -> contact sheets of frames grabbed by seeking
(no full decode). Frames are cached as 1280-wide jpg in <OUTPREFIX>_cache/."""
import sys, os, subprocess
from PIL import Image, ImageDraw, ImageFont
def run(cmd):
    """try the NVIDIA AV1 decoder first (the 4K downloads are AV1; libaom is ~30x slower), else default"""
    i = cmd.index('-i')
    r = subprocess.run(cmd[:i] + ['-c:v', 'av1_cuvid'] + cmd[i:], capture_output=True)
    if r.returncode != 0: subprocess.run(cmd, check=True)
from _paths import FFMPEG as FF   # DATA/bin, imageio-ffmpeg or PATH (_paths.py)
a = sys.argv; video, pre = a[1], a[2]; t0, t1, st = float(a[3]), float(a[4]), float(a[5])
C, R, W = (int(a[6]), int(a[7]), int(a[8])) if len(a) > 8 else (6, 5, 360)
cache = os.path.join(os.path.dirname(pre) or '.', 'seek_cache'); os.makedirs(cache, exist_ok=True)
vid = os.path.splitext(os.path.basename(video))[0]
f = ImageFont.truetype('arial.ttf', 22)
ts = []; t = t0
while t <= t1 + 1e-6: ts.append(round(t, 2)); t += st
def frame(t):
    fn = os.path.join(cache, f'{vid}_{t:08.2f}.jpg')
    if not os.path.exists(fn):
        run([FF, '-v', 'error', '-y', '-ss', f'{t:.3f}', '-i', video, '-frames:v', '1',
                        '-vf', 'scale=1280:-2', '-q:v', '3', fn])
    return Image.open(fn)
for p in range(0, len(ts), C * R):
    sh = None
    for i, t in enumerate(ts[p:p + C * R]):
        im = frame(t); H = int(W * im.height / im.width)
        if sh is None: sh = Image.new('RGB', (C * W, R * H)); d = ImageDraw.Draw(sh)
        sh.paste(im.resize((W, H)), (i % C * W, i // C * H))
        d.text((i % C * W + 4, i // C * H + 2), f'{int(t//60)}:{t%60:04.1f}', fill='yellow', font=f,
               stroke_width=2, stroke_fill='black')
    sh.save(f'{pre}_{p // (C * R):02d}.jpg', quality=82); print(f'{pre}_{p // (C * R):02d}.jpg')
