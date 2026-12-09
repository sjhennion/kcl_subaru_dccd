"""ruler_stack.py IMG tick_x0 tick_x1 stack_x0 stack_x1 y0 y1 OUT
Ruler scale: FFT of the tick-band darkness profile along y -> px per tick period (reported for
candidate tenths period ~15-40 px). Stack: profile of the band beside the ruler; strongest
positive/negative vertical gradients = top/bottom edges. Saves an annotated crop."""
import sys, numpy as np, cv2
from PIL import Image, ImageDraw, ImageFont
a = sys.argv; img = a[1]; tx0, tx1, sx0, sx1, y0, y1 = map(int, a[2:8]); out = a[8]
g = cv2.imread(img, cv2.IMREAD_GRAYSCALE).astype(float)
tp = g[y0:y1, tx0:tx1].mean(1); tp = tp - np.convolve(tp, np.ones(31) / 31, 'same')
n = len(tp); F = np.abs(np.fft.rfft(tp * np.hanning(n), 8 * n)); fr = np.fft.rfftfreq(8 * n)
per = 1 / fr[1:]; F = F[1:]
sel = (per > 15) & (per < 40); ten = per[sel][F[sel].argmax()]
sel2 = (per > 3) & (per < 8); fine = per[sel2][F[sel2].argmax()]
print(f'tenths period {ten:.2f} px  (fine tick period {fine:.2f} px, ratio {ten/fine:.2f})')
sp = cv2.GaussianBlur(g, (5, 5), 0)[y0:y1, sx0:sx1].mean(1); d = np.gradient(sp)
# largest |gradient| near the top half and bottom half
h = len(d) // 3; top = int(np.argmax(np.abs(d[:h])))
lo, hi = top + int(5.5 * ten), min(len(d), top + int(7.5 * ten)); bot = lo + int(np.argmax(np.abs(d[lo:hi])))
H = bot - top
print(f'stack edges y={y0+top}..{y0+bot}  height {H} px = {H/ten*0.1:.3f} in = {H/ten*2.54:.2f} mm')
im = Image.open(img).convert('RGB').crop((tx0 - 60, y0, sx1 + 20, y1)); z = 2.5
im = im.resize((int(im.width * z), int(im.height * z)), Image.LANCZOS); dr = ImageDraw.Draw(im)
f = ImageFont.truetype('arialbd.ttf', 20)
for y in (top, bot): dr.line([0, y * z, im.width, y * z], fill='red', width=2)
dr.text((6, 6), f'{H} px = {H/ten*0.1:.3f} in ({H/ten*2.54:.2f} mm); 0.1 in = {ten:.1f} px', fill='yellow', font=f, stroke_width=2, stroke_fill='black')
im.save(out)
