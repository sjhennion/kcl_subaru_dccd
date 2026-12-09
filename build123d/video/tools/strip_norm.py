"""strip_norm.py IMG cx cy A B ang OUT [label] : unroll along an ellipse (full axes A,B), normalise local
contrast, find one peak per tooth on three rows, print counts/spacings, save a numbered proof strip."""
import sys, numpy as np, cv2
from scipy.signal import find_peaks
from PIL import Image, ImageDraw, ImageFont
img=sys.argv[1]; cx,cy,A,B,ang=map(float,sys.argv[2:7]); out=sys.argv[7]; label=sys.argv[8] if len(sys.argv)>8 else ''
g=cv2.imread(img,0).astype(np.float32)
th=np.radians(np.arange(0,360,0.25)); rs=np.linspace(0.9,1.1,60); ca,sa=np.cos(np.radians(ang)),np.sin(np.radians(ang))
ex,ey=A/2*np.cos(th),B/2*np.sin(th); X=cx+np.outer(rs,ex*ca-ey*sa); Y=cy+np.outer(rs,ex*sa+ey*ca)
S=cv2.remap(g,X.astype(np.float32),Y.astype(np.float32),cv2.INTER_LINEAR); S=cv2.resize(S,(1440,180)).astype(float)
m=cv2.GaussianBlur(S,(0,0),25); sd=np.sqrt(cv2.GaussianBlur((S-m)**2,(0,0),25))+4; N=(S-m)/sd
best=None
for row in (0.45,0.5,0.55):
    r=int(row*180); p=np.convolve(N[r-4:r+4].mean(0),np.ones(5)/5,'same')
    p3=np.r_[p,p,p]; pk,_=find_peaks(p3,distance=20,prominence=0.5); pk=pk[(pk>=1440)&(pk<2880)]-1440   # circular
    d=np.diff(np.r_[pk,pk[0]+1440]); print(f'row {row}: {len(pk)} peaks round the full circle; spacing min {d.min()} max {d.max()} median {np.median(d):.0f}; >1.5x median: {(d>1.5*np.median(d)).sum()}, <0.6x: {(d<0.6*np.median(d)).sum()}')
    if row==0.5: best=(r,pk)
im=np.clip(N*40+128,0,255).astype(np.uint8); I=Image.fromarray(im).convert('RGB'); dr=ImageDraw.Draw(I); f=ImageFont.truetype('arialbd.ttf',11)
ia=np.degrees(np.arctan2(Y[30]-cy,X[30]-cx))%360
for k in range(0,1440,60): dr.line([(k,0),(k,8)],fill='yellow'); dr.text((k+2,8),f'{ia[k]:.0f}',fill='yellow',font=f)
r,pk=best
for i,x in enumerate(pk): dr.ellipse([x-3,r-3,x+3,r+3],fill='red'); dr.text((x-5,r+8+(i%2)*12),str(i+1),fill='yellow',font=f)
dr.text((4,160),f'{label}  {len(pk)} teeth',fill='yellow',font=f)
I.save(out)
