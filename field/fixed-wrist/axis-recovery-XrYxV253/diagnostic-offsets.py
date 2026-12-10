import json,sys,numpy as np
from pathlib import Path
from scipy.spatial.distance import cdist
from astrbot_ex.fixed_wrist.empty_route import EmptyView,native_planes,marker_windows,WAYPOINTS
from astrbot_ex.fixed_wrist.kinematics import JOINT_NAMES
from astrbot_ex.fixed_wrist.measure import rays,yaw_transform
from astrbot_ex.fixed_wrist.planner import Planner
d=Path(sys.argv[1]);p=json.loads((d/'route-profile.json').read_text())['fixed_wrist'];planner=Planner(dict(p,mode='commissioned'))
old=json.loads((d/'waypoints/0003-baseline-0.json').read_text())['frame'];ref=EmptyView(old,planner).screws()
rows=[]
for row in json.loads((d/'stationary-diagnostic.json').read_text()):
 f=row['frame']; assert f['boot']==old['boot'] and f['device']==old['device']
 raw=[]
 for name in JOINT_NAMES:
  a,b=row['brackets'][name];assert a[2]==b[2]==old['driver'] and abs(a[1]-b[1])<=2
  raw.append((a[1]+b[1])/2)
 turn=yaw_transform((raw[0]-planner.zero[0])/planner.scale[0]);tr=turn@np.array(p['T_turntable_rgb'])
 dark,green,mm=native_planes(f);cand=[]
 for x,y,r,u,v,h in marker_windows(dark):
  ys,xs=np.mgrid[v-h:v+h+1,u-h:u+h+1];rr=np.hypot(xs-x,ys-y);ring=(rr>r)&(rr<r+3.5)&green[ys,xs]
  z=mm[ys[ring],xs[ring]];z=z[z>0].astype(float)*.001-p['depth_bias_m']
  if len(z)<12 or np.median(abs(z-np.median(z)))>.003:continue
  pt=(rays([[x,y]],f['intrinsics'])[0]*np.median(z))@tr[:3,:3].T+tr[:3,3]
  cand.append((pt-planner.checked(raw))@turn[:3,:3])
 cand=np.array(cand);dist=cdist(ref,cand);j=dist.argmin(axis=1)
 matched=bool(np.all((dist<=.008).sum(axis=1)==1) and len(set(j))==len(j) and np.all(dist.argmin(axis=0)[j]==np.arange(len(j))))
 errors=np.linalg.norm(cand[j]-ref+(planner.checked(raw)-WAYPOINTS[0])@turn[:3,:3],axis=1)*1000
 rows.append(dict(frame_id=f['identity']['frame_id'],age_ms=row['age_ms'],raw=raw,matched=matched,errors_mm=errors.tolist() if matched else None,elbow=row['brackets']['arm_elbow'][0][3:]))
(d/'stationary-offsets.json').write_text(json.dumps(rows,indent=2));print([(r['matched'],round(max(r['errors_mm']),2) if r['matched'] else None,r['raw']) for r in rows])
