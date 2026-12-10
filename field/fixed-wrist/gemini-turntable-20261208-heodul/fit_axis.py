"""Fit a one-axis camera trajectory, register the operator's forward direction and score withheld observations."""
import json,hashlib,sys
from pathlib import Path
import cv2 as cv
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as RR
from board_observations import fitgrid,GRID,ORIGIN
root=Path(__file__).resolve().parent
def rv(R):return RR.from_matrix(R).as_rotvec()
def rot(a):return RR.from_rotvec(a).as_matrix()
def unit(x):return x/np.linalg.norm(x)
def load_json(p):return json.loads(p.read_text())
def xyz(row):
 g=np.array(row['indices']);return np.column_stack(((g-ORIGIN)*20,np.zeros(len(g))))
def matrix(R,t):
 M=np.eye(4);M[:3,:3]=R;M[:3,3]=t;return M
def proj(obj,R,t,K,D):return cv.projectPoints(obj,rv(R),t,K,D)[0].reshape(-1,2)
def get_c(row):
 R=np.asarray(row['native_rgb_from_board_R']);return -R.T@np.array(row['native_rgb_from_board_t_mm'])
def read_joint(rows):
 states={j:{} for j in ['arm_base','arm_shoulder','arm_elbow']}
 for p in [root/'home-states.jsonl',*root.glob('scan-states*.jsonl')]:
  for l in p.read_text().splitlines():
   m=json.loads(l)
   if m['source']=='real' and m['valid'] and not m['error'] and m['phase']=='idle':
    states[m['joint']][m['read_ns']]=m['raw']
 for m in rows:
  t=m['rgb_system_ns'];m['encoders']={}
  for j,s in states.items():
   ts=np.array(sorted(s));i=np.searchsorted(ts,t)
   if i==0 or i==len(ts) or max(t-ts[i-1],ts[i]-t)>200e6:raise ValueError((m['group'],j,'unbracketed exposure'))
   rr=[s[ts[i-1]],s[ts[i]]]
   if abs(rr[0]-rr[1])>5:raise ValueError('unstable exposure')
   m['encoders'][j]=dict(bracketing_raw=rr,max_age_ms=float(max(t-ts[i-1],ts[i]-t)/1e6))
def fit(train,K,D):
 by={key:[r for r in train if r['group']==key] for key in dict.fromkeys(r['group'] for r in train)}
 keys=list(by);assert keys[0]=='.'
 reference=by['.'][1];R0=np.asarray(reference['native_rgb_from_board_R']);C0=get_c(reference)
 rel=[np.asarray(by[k][1]['native_rgb_from_board_R']).T@R0 for k in keys[1:]]
 _,_,vt=np.linalg.svd(np.vstack([q-np.eye(3) for q in rel]));n=unit(vt[-1]);n*=np.sign(-n[1])
 kr=[np.dot(rv(q),n) for q in rel]
 mat=np.vstack([np.eye(3)-q for q in rel]);rhs=np.concatenate([get_c(by[k][1])-q@C0 for k,q in zip(keys[1:],rel)])
 axis=np.linalg.lstsq(mat[:,[0,2]],rhs,rcond=None)[0]
 initial=np.r_[rv(R0),C0,n[[0,2]]/-n[1],axis,kr]
 def unpack(v):
  axis=np.array([v[8],0.,v[9]]);n=unit(np.array([v[6],-1.,v[7]]))
  return rot(v[:3]),v[3:6],n,axis,dict(zip(keys,[0.,*v[10:]]))
 def pose(v,k):
  R0,C0,n,a,ang=unpack(v);q=rot(n*ang[k]);R=R0@q.T;C=a+q@(C0-a)
  return R,-R@C
 groups=[]
 for k,rs in by.items():groups.append((k,np.concatenate([xyz(r) for r in rs]),np.concatenate([r['pixels_native'] for r in rs])))
 def residual(v):return np.concatenate([(proj(obj,*pose(v,k),K,D)-px).ravel() for k,obj,px in groups])
 opt=least_squares(residual,initial,loss='soft_l1',f_scale=.6,x_scale='jac',ftol=1e-11,max_nfev=200)
 if not opt.success:raise ValueError(opt.message)
 return unpack(opt.x)
def ruler_reference(n):
 # Calibrate the effective focal length in each phone photo from the known vertical checker.
 # Pixel endpoints are directed toward the board and lie on the same red-marked long edge.
 photos=[
  ('direction-top.jpg',[[2,1],[9,1],[2,6],[9,6]],[[295,263],[658,263],[368,364],[667,364]],[[569,1063],[575,810]]),
  ('direction-side.jpg',[[3,1],[9,1],[3,6],[9,6]],[[670,330],[903,329],[687,505],[900,503]],[[831,1064],[825,820]])]
 out=[]
 for file,ids,seeds,line in photos:
  im=cv.imread(str(root/file));h,w=im.shape[:2]
  H=cv.getPerspectiveTransform(np.float32(ids),np.float32(seeds));H,idx,uv=fitgrid(im,H)
  obj=np.column_stack(((GRID[idx]-ORIGIN)*20,np.zeros(len(idx))))
  directions=[]
  for xoff,yoff in [(0,0),(-.02,0),(.02,0),(0,-.02),(0,.02)]:
   cx=w*(.5+xoff);cy=h*(.5+yoff)
   def cam(f):return np.array([[f,0.,cx],[0.,f,cy],[0.,0.,1.]])
   K=cam(max(h,w)); ok,r,t=cv.solvePnP(obj,uv,K,None);assert ok
   def fun(v):return (cv.projectPoints(obj,v[1:4],v[4:7],cam(np.exp(v[0])),None)[0].reshape(-1,2)-uv).ravel()
   sol=least_squares(fun,np.r_[np.log(K[0,0]),r.ravel(),t.ravel()],x_scale='jac',max_nfev=500)
   v=sol.x;f=float(np.exp(v[0]));K=cam(f);R=rot(v[1:4]);C=-R.T@v[4:7]
   rays=np.column_stack((cv.undistortPoints(np.array(line,dtype=float)[:,None],K,None).reshape(-1,2),[1,1]))@R
   scale=(-100.2-C@n)/(rays@n)
   if min(scale)<=0:raise ValueError('phone reference plane is behind camera')
   p=C+scale[:,None]*rays;direction=unit(p[1]-p[0]);directions.append(direction)
   if xoff==yoff==0:
    record=dict(file=file,rms_px=float(np.sqrt(np.mean(np.sum(fun(v).reshape(-1,2)**2,axis=1)))),focal_px=f,used_corners=len(idx),line_native=line,direction_board=direction.tolist(),plane_endpoints_mm=p.tolist())
  record['principal_point_sensitivity_deg']=max(angle(directions[0],t) for t in directions);out.append(record)
 return out
def angle(x,y):return float(np.rad2deg(np.arccos(np.clip(unit(x)@unit(y),-1,1))))
def summary(x):return dict(median=float(np.nanmedian(x)),p95=float(np.nanpercentile(x,95)),max=float(np.nanmax(x)))
def run():
 rows=load_json(root/'corners/observations.json');read_joint(rows)
 k=load_json(root/'nano-rgbd/frame-002/capture.json')['rgb_intrinsics'];K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0.,0.,1.]]);D=np.array(k['coeff'])
 groups={r['group'] for r in rows};assert groups=={'.','fit-L1','fit-L2','fit-R1','fit-R2','holdout-L','holdout-R','return-home'}
 train=[r for r in rows if r['group']=='.' or r['group'].startswith('fit-')]
 R0,C0,n,a,phi=fit(train,K,D)
 enc={k:np.mean([v for r in rows if r['group']==k for v in r['encoders']['arm_base']['bracketing_raw']]) for k in groups}
 raw0=enc['.'];ds=np.array([enc[k]-raw0 for k in phi]);slope=float(ds@np.array(list(phi.values()))/(ds@ds))
 from support_surface import fit_floor
 floor=fit_floor(root,rows,'.')
 floor_normal=unit(np.mean([f['normal_board'] for f in floor],axis=0))
 def intersect_axis(a,n):
  return a+n*((-100.2-a@floor_normal)/(n@floor_normal))
 A=intersect_axis(a,n);phone=ruler_reference(floor_normal)
 fw=np.array(phone[0]['direction_board']);left=unit(np.cross(n,fw)); W=np.stack((np.cross(left,n),left,n))
 out=dict(table_normal_board=floor_normal.tolist(),table_plane_source='3 registered depth frames at reference; O 100.2 mm above support surface',camera='Gemini 305 CV2TC510009H',units='metres in transforms; millimetres in diagnostics',board_axes='printed right, printed down, cross product; O at inner crossing (9,4) indexed from the outer upper left',height_O_mm=100.2,zero_heading='fixed long edge, toward board; primary overhead photo, second view checks sensitivity',raw_zero_reference=raw0,deg_per_raw=float(np.degrees(slope)),fit_pose_yaw_deg={k:float(np.degrees(a)) for k,a in phi.items()},pose_raw=enc,axis_unit_board=n.tolist(),axis_at_base_datum_board_mm=A.tolist(),phone_reference=phone,phone_heading_difference_deg=angle(np.array(phone[0]['direction_board']),np.array(phone[1]['direction_board'])),T_turntable_rgb=matrix(W@R0.T,W@(C0-A)/1000).tolist(),T_base_at_reference_from_board=matrix(W,-W@A/1000).tolist(),reference_frame='base +X directed along marked ruler, +Y left, +Z up along fitted rotation axis',fit_pose_labels=list(phi),evaluations={})
 for key in sorted(groups):
  sub=[r for r in rows if r['group']==key]; geom=[];cloud=[];pix=[];center=[];ori=[]
  for r in sub:
   raw=np.mean(r['encoders']['arm_base']['bracketing_raw']);q=rot(n*slope*(raw-raw0));R=R0@q.T;C=A+q@(C0-A)
   obj=xyz(r); uv=np.array(r['pixels_native']);Robs=np.array(r['native_rgb_from_board_R']);Co=get_c(r)
   g=(obj-Co)@Robs.T@R+C;geom.extend(np.linalg.norm(g-obj,axis=1))
   depth=np.array(r['measured_depth_mm'],float)
   rays=np.column_stack((cv.undistortPoints(uv[:,None],K,D).reshape(-1,2),np.ones(len(uv))))
   actual=(rays*depth[:,None])@R+C; cloud.extend(np.linalg.norm(actual-obj,axis=1))
   center.append(float(np.linalg.norm(C-Co)));ori.append(float(np.linalg.norm(rv(R@Robs.T))*180/np.pi))
   pix.extend(np.linalg.norm(proj(obj,R,-R@C,K,D)-uv,axis=1))
  out['evaluations'][key]=dict(frames=len(sub),corners=sum(len(r['indices']) for r in sub),pixel_encoder_prediction_px=summary(pix),rgb_pnp_corner_base_error_mm=summary(geom),rgbd_corner_base_error_mm=summary(cloud),valid_registered_depth_count=int(np.isfinite(cloud).sum()),camera_center_disagreement_mm=summary(center),orientation_disagreement_deg=summary(ori))
 out['refit_without_one_pose']={}
 for skip in list(phi)[1:]:
  R1,C1,n1,a1,ph=fit([r for r in train if r['group']!=skip],K,D);A1=intersect_axis(a1,n1)
  out['refit_without_one_pose'][skip]=dict(axis_tilt_delta_deg=angle(n,n1),axis_origin_delta_mm=float(np.linalg.norm(A-A1)),camera_height_delta_mm=float((C1-A1)@n1-(C0-A)@n))
 out['per_frame']=[dict(group=r['group'],frame_key=r['frame_key'],encoders=r['encoders'],observed_corners=len(r['indices']),corner_fit_rms_px=r['corner_rms_px'],rgb_depth_skew_ms=r['rgb_depth_skew_ms']) for r in rows]
 out.update(calibration_kind='real_field_estimate',deployment_status='observe_only',installation_datum='Measured support surface. Assumes the fixed base rests directly on this surface.',scope='Absolute field-scale validation is limited to this board and measured yaw interval; the reference yaw is relative to the user-identified straightedge.')
 (root/'gemini-extrinsics-candidate.json').write_text(json.dumps(out,indent=2,allow_nan=False))
if __name__=='__main__':run()
