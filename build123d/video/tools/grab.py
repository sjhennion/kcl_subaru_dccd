"""grab.py VIDEO OUTDIR t1 [t2 ...]  -> lossless PNG at native res, named <id>_<hh-mm-ss.s>.png"""
import sys, os, subprocess
def run(cmd):
    """try the NVIDIA AV1 decoder first (the 4K downloads are AV1; libaom is ~30x slower), else default"""
    i = cmd.index('-i')
    r = subprocess.run(cmd[:i] + ['-c:v', 'av1_cuvid'] + cmd[i:], capture_output=True)
    if r.returncode != 0: subprocess.run(cmd, check=True)
from _paths import FFMPEG as FF   # DATA/bin, imageio-ffmpeg or PATH (_paths.py)
video, out = sys.argv[1], sys.argv[2]; os.makedirs(out, exist_ok=True)
vid = os.path.splitext(os.path.basename(video))[0]
for a in sys.argv[3:]:
    if ':' in a:
        p = [float(x) for x in a.split(':')]; t = sum(v * 60 ** i for i, v in enumerate(reversed(p)))
    else: t = float(a)
    name = f"{vid}_{int(t//3600):02d}-{int(t%3600//60):02d}-{t%60:04.1f}.png"
    run([FF, '-v', 'error', '-y', '-ss', f'{t:.3f}', '-i', video, '-frames:v', '1', os.path.join(out, name)])
    print(name)
