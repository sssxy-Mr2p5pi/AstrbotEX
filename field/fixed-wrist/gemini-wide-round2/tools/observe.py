"""Identify numbered grid intersections in rectified optics; score in native RGB coordinates."""
import hashlib
import json
import sys
from pathlib import Path
import cv2 as cv
import numpy as np
from scipy.spatial.transform import Rotation
from capture_pose import ROOT, OLD
sys.path.insert(0,str(OLD))
from board_observations import GRID, ORIGIN, fitgrid, upr, native
def read(p):
    return json.loads(p.read_text())
def write(p,x):
    p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def projector(K,D,X):
    return cv.projectPoints(X,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)
def bracket(folder, stamp):
    groups={}
    for line in (folder/'states.jsonl').read_text().splitlines():
        s=json.loads(line)
        if s['valid'] and s['source']=='real' and s['phase']=='idle' and not s['error']:
            groups.setdefault(s['joint'],[]).append((s['read_ns'],s['raw']))
    out={}
    for j in ('arm_base','arm_elbow','arm_shoulder'):
        data=sorted(groups[j]); i=int(np.searchsorted([k[0] for k in data],stamp))
        if not 0<i<len(data):raise ValueError('missing bracketing state: '+j)
        p,q=data[i-1:i+1]; age=max(stamp-p[0],q[0]-stamp)
        if age>200e6 or abs(q[1]-p[1])>5: raise ValueError('stale or moving: '+j)
        out[j]=[p,q]
    return out
def meanraw(row):
    return np.mean([v for _,v in row['encoders']['arm_base']])
def initial(label,K,D,raw):
    specified=ROOT/label/'numbered-seeds.json'
    if specified.exists():
        seeds=read(specified)
        u=native(np.asarray(seeds['upright_rgb_px'],float))
        rect=upr(cv.undistortPoints(u[:,None],K,D,P=K).reshape(-1,2))
        return cv.getPerspectiveTransform(np.float32(seeds['inner_ij']),rect.astype(np.float32))
    keys=np.float32([[5,1],[9,1],[5,5],[9,5]])
    seeds=np.float32([[306,291],[390,290],[306,369],[389,373]])
    if label=='B-zero':
        u=cv.undistortPoints(native(seeds).astype(float)[:,None],K,D,P=K).reshape(-1,2)
        return cv.getPerspectiveTransform(keys,upr(u).astype(np.float32))
    if label.startswith('A-') or label.startswith('depth-'):
        if label.startswith('depth-') and label!='depth-zero':
            origin=read(ROOT/'A-return'/'observations.json')[1]
            shift=float(label.split('-')[1])
            old=read(OLD/'gemini-extrinsics-candidate.json')
            ref=pose_at(origin['raw'],old)@transform(origin);ref[0,3]+=shift/1000
            pred=np.linalg.inv(pose_at(raw,old))@ref
            obj=np.c_[(GRID-ORIGIN)*.02,np.zeros(len(GRID))]
            return cv.findHomography(GRID,upr(projector(K,None,obj@pred[:3,:3].T+pred[:3,3])))[0]
        reference=next(r for r in read(OLD/'corners/observations.json') if r['group']=='.')
        pts=np.array(reference['pixels_native'])
        und=cv.undistortPoints(pts[:,None],K,D,P=K).reshape(-1,2)
        return cv.findHomography(np.array(reference['indices'],float),upr(und))[0]
    raise ValueError('unregistered first pose '+label)
def pose_at(raw,old):
    T=np.array(old['T_turntable_rgb']); theta=np.deg2rad((raw-old['raw_zero_reference'])*old['deg_per_raw'])
    rot=np.eye(4); rot[:3,:3]=Rotation.from_rotvec([0,0,theta]).as_matrix()
    return rot@T
def transform(row):
    T=np.eye(4);T[:3,:3]=row['R'];T[:3,3]=np.array(row['t_mm'])/1000
    return T
def observe(label,previous=None):
    folder=ROOT/label; old=read(OLD/'gemini-extrinsics-candidate.json')
    rows=[]; seen=set()
    for frame in sorted((folder/'nano-rgbd').glob('frame-*')):
        m=read(frame/'capture.json'); key=m['frame_key']; skew=abs(m['rgb_system_ns']-m['depth_system_ns'])/1e6
        if key in seen or skew>20 or m['serial']!='CV2TC510009H':raise ValueError('pair identity or clock')
        seen.add(key)
        for name,digest in m['sha256'].items():
            if hashlib.sha256((frame/name).read_bytes()).hexdigest()!=digest:raise ValueError(name)
        enc=bracket(folder,m['rgb_system_ns']); row=dict(frame_key=key,encoders=enc,skew_ms=skew,group=label)
        k=m['rgb_intrinsics']; K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.]])
        D=np.array(k['coeff']); im=cv.imread(str(frame/'rgb.png')); rect=cv.rotate(cv.undistort(im,K,D),cv.ROTATE_90_CLOCKWISE)
        prev=rows[-1] if rows else (read(ROOT/previous/'observations.json')[1] if previous else None)
        if prev is None:
            H=initial(label,K,D,meanraw(row))
        else:
            pred=np.linalg.inv(pose_at(meanraw(row),old))@pose_at(meanraw(prev),old)@transform(prev)
            xyz=np.c_[(GRID-ORIGIN)*.02,np.zeros(len(GRID))]
            uv=upr(projector(K,None,xyz@pred[:3,:3].T+pred[:3,3]))
            H=cv.findHomography(GRID,uv)[0]
        H,ix,px=fitgrid(rect,H); und=native(px)
        xy=cv.undistortPoints(und[:,None],K,None).reshape(-1,2); uv=projector(K,D,np.c_[xy,np.ones(len(xy))])
        obj=np.c_[(GRID[ix]-ORIGIN)*20,np.zeros(len(ix))]
        _,r,t=cv.solvePnP(obj,uv,K,D)
        R=cv.Rodrigues(r)[0]; X=obj@R.T+t.ravel()
        errs=np.linalg.norm(projector(K,D,X)-uv,axis=1)
        if min(X[:,2])<=0 or errs.max()>2 or np.mean(errs**2)**.5>1:raise ValueError('bad PnP')
        row.update(indices=GRID[ix].astype(int).tolist(),pixels=uv.tolist(),R=R.tolist(),t_mm=t.ravel().tolist(),rms_px=float(np.mean(errs**2)**.5),raw=float(meanraw(row)))
        rows.append(row)
        overlay=im.copy()
        for (i,j),(u,v) in zip(GRID[ix],uv):
            pt=tuple(np.rint([u,v]).astype(int));cv.circle(overlay,pt,2,(0,180,255),-1)
            if i==9 and j==4:cv.drawMarker(overlay,pt,(0,0,255),cv.MARKER_CROSS,12,2)
        cv.imwrite(str(frame/'grid.jpg'),cv.rotate(overlay,cv.ROTATE_90_CLOCKWISE))
    if len(rows)!=3:raise ValueError('incomplete triplet')
    write(folder/'observations.json',rows)
    print(label,[(len(r['indices']),r['raw'],round(r['rms_px'],3)) for r in rows],flush=True)
if __name__=='__main__':observe(*sys.argv[1:])
