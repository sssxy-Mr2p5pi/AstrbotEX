"""Index the visible corners of the 10x7 printed checker in upright coordinates, then solve in native RGB optics."""
import argparse, json, hashlib
from pathlib import Path
import cv2 as cv
import numpy as np

GRID=np.float64([(i,j) for j in range(1,7) for i in range(1,10)])
ORIGIN=np.float64([9,4])
HOME_SEEDS=np.float32([[104.4,308.3],[228,347],[228,384.5],[105,380.7]])
HOME_KEYS=np.float32([[2,2],[9,4],[9,6],[2,6]])
GROUPS=[('.',503,None),('holdout-L',487,'.'),('fit-L1',471,'holdout-L'),('fit-L2',455,'fit-L1'),('holdout-R',519,'.'),('fit-R1',535,'holdout-R'),('fit-R2',551,'fit-R1'),('return-home',503,'.')]
def xy(H,pts):
 return cv.perspectiveTransform(np.asarray(pts,np.float64).reshape(-1,1,2),H).reshape(-1,2)
def fitgrid(image,prior):
 gray=cv.cvtColor(image,cv.COLOR_BGR2GRAY);h,w=gray.shape
 H=prior.copy()
 for attempt in range(4):
  pred=xy(H,GRID)
  safe=np.flatnonzero((pred[:,0]>10)&(pred[:,0]<w-10)&(pred[:,1]>10)&(pred[:,1]<h-10))
  init=np.float32(pred[safe]).reshape(-1,1,2)
  corners=cv.cornerSubPix(gray,init,(5,5),(-1,-1),(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_COUNT,35,.015)).reshape(-1,2)
  good=[]; pix=[]
  for idx,uv in zip(safe,corners):
   i,j=GRID[idx]; shift=uv-pred[idx]; expected=[];values=[]
   if np.linalg.norm(shift)>7:continue
   for dx,dy in [(-.26,-.26),(.26,-.26),(-.26,.26),(.26,.26)]:
    pt=(xy(H,[[i+dx,j+dy]])[0]+shift).round().astype(int)
    rgb=image[pt[1],pt[0]].astype(float)
    if np.ptp(rgb)>44:break
    values.append(float(gray[pt[1],pt[0]]));expected.append((int(np.floor(i+dx)+np.floor(j+dy))%2)==1)
   if len(values)!=4:continue
   a=np.array(values);white=np.array(expected)
   if a[white].min()-a[~white].max()<36:continue
   good.append(idx);pix.append(uv)
  if len(good)<8:raise ValueError(f'only {len(good)} verified checker intersections')
  inds=np.asarray(good);pix=np.asarray(pix)
  H,inliers=cv.findHomography(GRID[inds],pix,cv.RANSAC,1.15)
  if H is None:raise ValueError('homography failed')
  inds=inds[inliers.ravel()>0];pix=pix[inliers.ravel()>0]
 if len(inds)<10 or np.ptp(GRID[inds,0])<3 or np.ptp(GRID[inds,1])<2:raise ValueError('insufficient independent row/column support')
 return H,inds,pix
def native(uv):return np.column_stack((uv[:,1],479-uv[:,0]))
def upr(uv):return np.column_stack((479-uv[:,1],uv[:,0]))
def project_axes(im,H,pts,ids):
 for p,g in zip(pts,ids):
  cv.circle(im,tuple(p.round().astype(int)),2,(0,255,255),-1)
 for i,j,name in [(9,4,'O'),(2,6,'2,6'),(9,6,'9,6')]:
  x,y=xy(H,[[i,j]])[0].round().astype(int)
  cv.drawMarker(im,(x,y),(0,0,255),cv.MARKER_CROSS,8,1)
  cv.putText(im,name,(x+2,y-4),cv.FONT_HERSHEY_PLAIN,.68,(0,0,255),1)
 return im
def analyze(root):
 root=Path(root);dest=root/'corners';dest.mkdir(exist_ok=True)
 maps={}; logs=[]
 for label,target,parent in GROUPS:
  base=root/label/'nano-rgbd';files=sorted(base.glob('frame-*/rgb.png'))
  if len(files)!=3:continue
  H=cv.getPerspectiveTransform(HOME_KEYS,HOME_SEEDS) if parent is None else maps[parent][0].copy()
  if parent is not None:
   # Raw is used only for initialising corner search. The final PnP uses measured pixels.
   H=np.float64([[1,0,1.42*(target-maps[parent][1])],[0,1,0],[0,0,1]])@H
  sols=[]
  for path in files:
   meta=json.loads((path.parent/'capture.json').read_bytes());assert hashlib.sha256(path.read_bytes()).hexdigest()==meta['sha256']['rgb.png']
   raw=cv.imread(str(path));im=cv.rotate(raw,cv.ROTATE_90_CLOCKWISE)
   H,idx,px=fitgrid(im,H); uv=native(px)
   obj=np.column_stack(((GRID[idx]-ORIGIN)*20,np.zeros(len(idx))))
   k=meta['rgb_intrinsics'];K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.]])
   D=np.array(k['coeff'])
   poses=cv.solvePnPGeneric(obj,uv,K,D,flags=cv.SOLVEPNP_IPPE)
   r,t=cv.solvePnPRefineLM(obj,uv,K,D,poses[1][0],poses[2][0])
   R=cv.Rodrigues(r)[0];t=t.ravel();xyz=obj@R.T+t
   proj=cv.projectPoints(obj,r,t,K,D)[0].reshape(-1,2)
   err=np.linalg.norm(proj-uv,axis=1)
   if np.max(err)>2 or np.sqrt(np.mean(err**2))>1 or xyz[:,2].min()<=0:raise ValueError(f'{label} invalid reprojection {err.max()}')
   z=np.load(path.parent/'depth_m.npy',allow_pickle=False)
   obs=[]
   for u,v in uv.round().astype(int):
    patch=z[v-2:v+3,u-2:u+3];finite=patch[np.isfinite(patch)&(patch>0)]
    obs.append(float(np.median(finite)*1000) if len(finite)>=5 else None)
   row=dict(group=label,target_raw=target,frame_key=meta['frame_key'],rgb_system_ns=meta['rgb_system_ns'],depth_system_ns=meta['depth_system_ns'],origin_grid=[9,4],indices=GRID[idx].astype(int).tolist(),pixels_native=uv.tolist(),native_rgb_from_board_R=R.tolist(),native_rgb_from_board_t_mm=t.tolist(),measured_depth_mm=obs,corner_rms_px=float(np.sqrt(np.mean(err**2))),rgb_depth_skew_ms=abs(meta['depth_system_ns']-meta['rgb_system_ns'])/1e6)
   sols.append(row); name=('home' if label=='.' else label)+'-'+path.parent.name
   cv.imwrite(str(dest/(name+'.jpg')),project_axes(im,H,px,GRID[idx]))
  maps[label]=(H.copy(),target);logs.extend(sols)
  print(label,[(len(r['indices']),round(r['corner_rms_px'],2)) for r in sols],flush=True)
 (dest/'observations.json').write_text(json.dumps(logs,allow_nan=False))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();analyze(a.root)
