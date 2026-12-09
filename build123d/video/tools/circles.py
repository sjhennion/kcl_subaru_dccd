"""circles.py IMG x y w h minR maxR [param2] -> HoughCircles in ROI, printed in full-image coords"""
import sys, cv2, numpy as np
a = sys.argv; x, y, w, h, r0, r1 = map(int, a[2:8]); p2 = float(a[8]) if len(a) > 8 else 30
g = cv2.imread(a[1], cv2.IMREAD_GRAYSCALE)[y:y+h, x:x+w]
g = cv2.medianBlur(g, 5)
c = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT, 1.2, r0 * 1.5, param1=100, param2=p2, minRadius=r0, maxRadius=r1)
for cx, cy, r in (c[0] if c is not None else []):
    print(f'{cx + x:.1f} {cy + y:.1f} {r:.1f}')
