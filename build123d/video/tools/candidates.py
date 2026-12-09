"""candidates.py VIDEO WORKDIR [fps]
Dump frames (every 1/fps s + scene changes), score sharpness (Laplacian variance),
drop the blurriest half, drop near-duplicates (phash < 6), write review sheets."""
import sys, os, subprocess, re, json, glob
import cv2, numpy as np, imagehash
from PIL import Image, ImageDraw, ImageFont
video, work = sys.argv[1], sys.argv[2]
fps = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
from _paths import FFMPEG as FF   # DATA/bin, imageio-ffmpeg or PATH (_paths.py)
raw = os.path.join(work, 'raw'); os.makedirs(raw, exist_ok=True)
if not glob.glob(raw + '/t_*.jpg'):
    subprocess.run([FF, '-v', 'error', '-i', video, '-vf', f'fps={fps}', '-q:v', '2', raw + '/t_%05d.jpg'], check=True)
if not os.path.exists(os.path.join(work, 'scenes.txt')):
    p = subprocess.run([FF, '-i', video, '-vf', "select='gt(scene,0.25)',showinfo", '-vsync', 'vfr', '-q:v', '2', raw + '/s_%05d.jpg'],
                       capture_output=True, text=True, errors='replace')
    ts = re.findall(r'pts_time:([\d.]+)', p.stderr)
    open(os.path.join(work, 'scenes.txt'), 'w').write('\n'.join(ts))
scene_ts = [float(x) for x in open(os.path.join(work, 'scenes.txt')).read().split()]
frames = []
for f in sorted(glob.glob(raw + '/t_*.jpg')):
    n = int(re.search(r'(\d+)', os.path.basename(f)).group(1)); frames.append(((n - 1) / fps, f))
for i, f in enumerate(sorted(glob.glob(raw + '/s_*.jpg'))):
    if i < len(scene_ts): frames.append((scene_ts[i], f))
frames.sort()
rows = []
for t, f in frames:
    g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
    g = cv2.resize(g, (960, int(960 * g.shape[0] / g.shape[1])))
    rows.append({'t': t, 'f': f, 'sharp': float(cv2.Laplacian(g, cv2.CV_64F).var()),
                 'h': imagehash.phash(Image.open(f))})
med = float(np.median([r['sharp'] for r in rows]))
keep = []
for r in sorted([r for r in rows if r['sharp'] >= med], key=lambda r: -r['sharp']):
    if all(r['h'] - k['h'] >= 6 for k in keep): keep.append(r)
keep.sort(key=lambda r: r['t'])
json.dump([{'t': r['t'], 'f': r['f'], 'sharp': r['sharp']} for r in keep], open(os.path.join(work, 'keep.json'), 'w'), indent=0)
print(f'{len(rows)} frames, median sharpness {med:.0f}, kept {len(keep)}')
# review sheets: 5x4 grid of 384x216
def ts(t): return f'{int(t//3600):02d}:{int(t%3600//60):02d}:{t%60:04.1f}'
font = ImageFont.truetype('arial.ttf', 22)
os.makedirs(os.path.join(work, 'sheets'), exist_ok=True)
W, H, C, R = 384, 216, 5, 4
for p in range(0, len(keep), C * R):
    sheet = Image.new('RGB', (W * C, H * R), 'black'); d = ImageDraw.Draw(sheet)
    for i, r in enumerate(keep[p:p + C * R]):
        im = Image.open(r['f']).convert('RGB'); im.thumbnail((W, H))
        x, y = i % C * W, i // C * H; sheet.paste(im, (x, y))
        d.rectangle([x, y, x + 120, y + 26], fill='black'); d.text((x + 3, y + 2), ts(r['t'])[3:], fill='yellow', font=font)
    sheet.save(os.path.join(work, 'sheets', f'sheet_{p // (C * R):03d}.jpg'), quality=88)
