"""arc_count.py IMG cx cy A B ang t0 t1 [r] : unroll along the ellipse (full axes A,B, parametric angle t),
find one peak per tooth between parametric angles t0..t1 on rows around radius r, fit a constant pitch
(allowing skipped teeth) and print N = 360/pitch for each row. Assumes an affine view (parametric angle =
true angle on the gear face)."""
import sys, numpy as np, cv2
from scipy.signal import find_peaks
img=sys.argv[1]; cx,cy,A,B,ang,t0,t1=map(float,sys.argv[2:9]); r0=float(sys.argv[9]) if len(sys.argv)>9 else 1.0
g=cv2.imread(img,0).astype(np.float32)
th=np.radians(np.arange(0,360,0.25)); ca,sa=np.cos(np.radians(ang)),np.sin(np.radians(ang))
for rr in (r0-0.06,r0-0.03,r0,r0+0.03):
    ex,ey=rr*A/2*np.cos(th),rr*B/2*np.sin(th); X=cx+ex*ca-ey*sa; Y=cy+ex*sa+ey*ca
    p=cv2.remap(g,X[None].astype(np.float32),Y[None].astype(np.float32),cv2.INTER_LINEAR)[0].astype(float)
    p=p-cv2.GaussianBlur(p[None],(0,0),20)[0]; p=np.convolve(p,np.ones(5)/5,'same')
    i0,i1=int(t0*4),int(t1*4); pk,_=find_peaks(p[i0:i1],distance=20,prominence=3); pk=(pk+i0)/4.0
    if len(pk)<4: print(rr,'too few'); continue
    d=np.diff(pk); pit=np.median(d)
    k=np.round((pk-pk[0])/pit); fit=np.polyfit(k,pk,1); res=pk-np.polyval(fit,k)
    print(f'r {rr:.2f}: {len(pk)} peaks over {pk[0]:.1f}-{pk[-1]:.1f} deg, spans {int(k[-1])} pitches, pitch {fit[0]:.2f} deg -> N = {360/fit[0]:.2f}; resid rms {res.std():.2f} deg; peaks {np.round(pk,1).tolist()}')
