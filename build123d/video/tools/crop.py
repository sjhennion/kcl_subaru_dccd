"""crop.py IN OUT x y w h [scale]  -> crop (and upscale with Lanczos) for viewing"""
import sys
from PIL import Image
a = sys.argv; x, y, w, h = map(int, a[3:7]); s = float(a[7]) if len(a) > 7 else 1
im = Image.open(a[1]).crop((x, y, x + w, y + h))
if s != 1: im = im.resize((int(w * s), int(h * s)), Image.LANCZOS)
im.save(a[2])
