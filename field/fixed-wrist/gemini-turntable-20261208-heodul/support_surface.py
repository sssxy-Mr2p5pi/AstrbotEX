"""Robustly fit the tabletop to a clear ROI in registered RGB-D."""
import json, cv2 as cv, numpy as np
def load_json(p):return json.loads(p.read_text())
def unit(v):return v/np.linalg.norm(v)
def fit_floor(root,rows,label):
 rng=np.random.default_rng(506)
 # This ROI shows the grey support surface to the right of the ruler in the upright reference view.
 tests=[]
 for frame in sorted((root/label/'nano-rgbd').glob('frame-*')):
  meta=load_json(frame/'capture.json');k=meta['rgb_intrinsics'];K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.0]])
  R=np.array(next(r['native_rgb_from_board_R'] for r in rows if r['frame_key']==meta['frame_key']))
  t=np.array(next(r['native_rgb_from_board_t_mm'] for r in rows if r['frame_key']==meta['frame_key']))
  yy,xx=np.mgrid[490:620:3,265:455:3];uv=np.column_stack((yy.ravel(),479-xx.ravel()))
  z=np.load(frame/'depth_m.npy')[uv[:,1],uv[:,0]]*1000; keep=np.isfinite(z)&(z>0)
  if keep.sum()<60:continue
  rays=cv.undistortPoints(np.float64(uv[keep,None,:]),K,np.array(k['coeff'])).reshape(-1,2)
  cloud=(np.column_stack((rays,np.ones(len(rays))))*z[keep,None]-t)@R
  best=None
  for _ in range(250):
   patch=cloud[rng.choice(len(cloud),3,False)];perp=np.cross(patch[1]-patch[0],patch[2]-patch[0])
   if np.linalg.norm(perp)<1:continue
   v=unit(perp);mask=np.abs((cloud-patch[0])@v)<3
   if best is None or mask.sum()>best.sum():best=mask
  cc=cloud[best].mean(0);_,_,vt=np.linalg.svd(cloud[best]-cc,full_matrices=False);nf=vt[-1];nf*=np.sign(-nf[1])
  tests.append(dict(frame=meta['frame_key'],roi_upright_xyxy=[265,490,455,620],depth_points=len(cloud),floor_inliers=int(best.sum()),O_to_measured_floor_mm=float(-cc@nf),normal_board=nf.tolist(),centroid_board_mm=cc.tolist()))
 return tests
