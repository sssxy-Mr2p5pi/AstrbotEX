import json,tarfile,sys
import cv2,numpy as np
from pathlib import Path
from astrbot_ex.fixed_wrist.empty_route import native_planes,marker_windows,EmptyView
from astrbot_ex.fixed_wrist.planner import Planner
d=Path(sys.argv[1])
p=Planner(dict(json.loads((d/'route-profile.json').read_text())['fixed_wrist'],mode='commissioned'))
with tarfile.open(d/'resume-native.tar') as t:
 for f in sorted((d/'resumed-route').glob('*-baseline-0.json')):
  row=json.loads(f.read_text());key=row['native_sha256'];raw=json.load(t.extractfile(next(x for x in t if key in x.name)))
  dark,g,mm=native_planes(raw);v=EmptyView(raw,p)
  from astrbot_ex.fixed_wrist.measure import rays
  for c in cv2.findContours(dark.astype('uint8'),cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)[0]:
   (x,y),rad=cv2.minEnclosingCircle(c);area=cv2.contourArea(c)
   if area<5 or area>600:continue
   u,w=round(x),round(y);h=int(np.ceil(rad))+4
   if min(u-h,w-h,dark.shape[1]-u-h-1,dark.shape[0]-w-h-1)<0:continue
   ys,xs=np.mgrid[w-h:w+h+1,u-h:u+h+1];rr=np.hypot(xs-x,ys-y);ring=(rr>rad)&(rr<rad+3.5)&g[ys,xs];z=v.z[ys[ring],xs[ring]];z=z[np.isfinite(z)]
   if len(z)==0:continue
   pt=(rays([[x,y]],v.k)[0]*np.median(z))@v.t[:3,:3].T+v.t[:3,3];off=(pt-v.tcp)@v.turn[:3,:3]*1000
   if np.linalg.norm(off-[-26,-68,34])<12: print(f.name,off.round(1),u,w,area,round(4*np.pi*area/cv2.arcLength(c,True)**2,3),len(z),np.median(abs(z-np.median(z))))
