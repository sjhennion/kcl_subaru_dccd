"""silhouette_tips.py IMG cx cy A B ang t0 t1 OUT : along rays of the ellipse (parametric angle t, full axes
A,B), find the outline radius (strongest bright->dark or dark->bright step between r 0.85 and 1.25) and
take its local maxima as tooth tips. Prints tip angles and the fitted pitch; saves a marked crop."""
import sys, numpy as np, cv2
from scipy.signal import find_peaks
img=sys.argv[1]; cx,cy,A,B,ang,t0,t1=map(float,sys.argv[2:9]); out=sys.argv[9]
G=cv2.GaussianBlur(cv2.imread(img,0).astype(np.float32),(0,0),1.2)
ts=np.arange(t0,t1,0.25); rs=np.linspace(0.85,1.25,161); ca,sa=np.cos(np.radians(ang)),np.sin(np.radians(ang))
T,R=np.meshgrid(np.radians(ts),rs); ex,ey=R*A/2*np.cos(T),R*B/2*np.sin(T)
X=cx+ex*ca-ey*sa; Y=cy+ex*sa+ey*ca
P=cv2.remap(G,X.astype(np.float32),Y.astype(np.float32),cv2.INTER_LINEAR)
D=np.abs(np.diff(P,axis=0)); ri=D.argmax(0); rad=rs[ri]
rad_s=np.convolve(rad,np.ones(3)/3,'same')
pk,_=find_peaks(rad_s,distance=12,prominence=0.012); ta=ts[pk]
d=np.diff(ta); pit=np.median(d); k=np.round((ta-ta[0])/pit); fit=np.polyfit(k,ta,1)
print(f'{len(ta)} tips over {ta[0]:.1f}-{ta[-1]:.1f} deg, {int(k[-1])} pitches, pitch {fit[0]:.2f} -> N {360/fit[0]:.2f}; gaps>1.5p: {(d>1.5*pit).sum()} <0.6p: {(d<0.6*pit).sum()}')
print('tips', np.round(ta,1).tolist())
im=cv2.imread(img); 
for j,i in enumerate(pk):
    x,y=int(X[ri[i],i]),int(Y[ri[i],i]); cv2.circle(im,(x,y),3,(0,0,255),-1)
x0,y0=int(cx-A*0.7),int(cy-B*0.9); crop=im[y0:int(cy+B*0.9),x0:int(cx+A*0.7)]
cv2.imwrite(out,cv2.resize(crop,None,fx=3,fy=3,interpolation=cv2.INTER_LANCZOS4))
np.save(out+'.npy',np.c_[ta,X[ri[pk],pk],Y[ri[pk],pk]])
