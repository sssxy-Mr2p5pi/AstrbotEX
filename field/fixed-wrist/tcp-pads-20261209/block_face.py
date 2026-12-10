"""Estimate the visible broad face of the black gauge in native Gemini coordinates."""
from pathlib import Path
import hashlib,json,sys
import cv2 as cv
import numpy as np
ROOT=Path(__file__).resolve().parent
SOURCE=ROOT.parent/'gemini-wide-round2'
sys.path.insert(0,str(SOURCE/'tools'))
from observe import bracket

T=np.array(json.loads((SOURCE/'axis-candidate.json').read_text())['T_turntable_rgb'])
SDK=json.loads((ROOT.parent/'shoulder-elbow-rgbd-20261209/fit.json').read_text())['axis_results']

def rays(uv,k):
    K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.]])
    xy=cv.undistortPoints(np.asarray(uv,dtype=float).reshape(-1,1,2),K,np.array(k['coeff'])).reshape(-1,2)
    return np.c_[xy,np.ones(len(xy))]

def frame_analysis(frame,folder):
    m=json.loads((frame/'capture.json').read_text()); k=m['rgb_intrinsics']
    assert m['serial']=='CV2TC510009H' and m['depth_space']=='rgb_optical_z_m' and abs(m['depth_system_ns']-m['rgb_system_ns'])<20e6
    for n,h in m['sha256'].items():assert hashlib.sha256((frame/n).read_bytes()).hexdigest()==h
    enc=bracket(folder,m['rgb_system_ns']);bracket(folder,m['depth_system_ns'])
    raw={j:float(np.mean([x[1] for x in vals])) for j,vals in enc.items()}
    qr=[np.deg2rad((raw['arm_'+a]-SDK[a]['raw_at_zero'])*SDK[a]['deg_per_raw']) for a in ['shoulder','elbow']]
    qs,qe=qr
    wrist=np.array([8.14+128.4*np.sin(qs)+138*np.cos(qe),0,84.4+128.4*np.cos(qs)-138*np.sin(qe)])
    z=np.load(frame/'depth_m.npy')*1000-3
    im=cv.imread(str(frame/'rgb.png'));b,g,r=cv.split(im.astype(float))
    # Fixed box ROI applies only to the first, operator-placed block.
    dark=(b<108)&(g<90)&(r<90)&(g<1.18*r+5)&(g<1.16*b+4)
    # Obtain the lateral boundaries from clear scan lines below the fingers.
    left=[];right=[]
    for x in range(452,510,2):
        yy=np.flatnonzero(dark[175:335,x])+175
        if len(yy)<85:continue
        gaps=np.where(np.diff(yy)>3)[0]+1
        segment=max(np.split(yy,gaps),key=len)
        if len(segment)>=90 and 186<=segment[0]<=210 and 302<=segment[-1]<=327:
            left.append([x,segment[0]]);right.append([x,segment[-1]])
    if len(left)<15: raise ValueError('Broad face moved or no longer identifiable')
    # Occupied upper and lower pixel edges along visible central columns.
    top=[];bottom=[]
    for y in range(224,287,2):
        xx=np.flatnonzero(dark[y,375:545])+375
        if len(xx)<90:continue
        segments=np.split(xx,np.where(np.diff(xx)>4)[0]+1)
        target=next((s for s in segments if s[0]<=470<=s[-1]),None)
        if target is None or len(target)<90:continue
        top.append([target[0],y]);bottom.append([target[-1],y])
    if len(top)<12: raise ValueError('Vertical face edges obscured')
    faces=np.array([left,right],dtype=float)
    mid_x=(np.median(np.array(top)[:,0])+np.median(np.array(bottom)[:,0]))/2
    mid_y=np.mean(np.median(faces[:,:,1],axis=1))
    yy,xx=np.mgrid[199:310,444:514]
    select=dark[yy,xx]&np.isfinite(z[yy,xx])&(z[yy,xx]>165)&(z[yy,xx]<320)
    uv=np.column_stack([xx[select],yy[select]]); vec=rays(uv,k)
    points=(vec*z[uv[:,1],uv[:,0],None])@T[:3,:3].T+T[:3,3]*1000
    mask=np.ones(len(points),dtype=bool)
    for _ in range(4):
        pp=points[mask];center=np.mean(pp,axis=0);_,_,vt=np.linalg.svd(pp-center,full_matrices=False);normal=vt[-1]
        err=(points-center)@normal
        mad=np.median(abs(err[mask]-np.median(err[mask])))
        mask=abs(err)<max(3.,3*1.4826*mad)
    if normal[0]<0:normal=-normal
    origin=T[:3,3]*1000
    if mask.sum()<500 or normal[0]<.8:raise ValueError('Cannot identify front face')
    def on_plane(uv):
        d=rays(uv,k)@T[:3,:3].T
        return origin+d*((center-origin)@normal/(d@normal))[:,None]
    front=on_plane([[mid_x,mid_y]])[0]
    left_xyz=on_plane(left);right_xyz=on_plane(right)
    # Face spans in the plane, sampled on opposite image edges.
    width=np.median(np.linalg.norm(right_xyz-left_xyz,axis=1))
    height=np.median(np.linalg.norm(on_plane(bottom)-on_plane(top),axis=1))
    return dict(key=m['frame_key'],raw=raw,wrist_reference_xyz_mm=wrist.tolist(),face_center_xyz_mm=front.tolist(),
                normal_inward=normal.tolist(),visible_width_mm=float(width),visible_height_mm=float(height),
                inferred_block_center_xyz_mm=(front+17.5*normal).tolist(),depth_plane_p95_mm=float(np.percentile(abs(err[mask]),95)),
                retained_points=int(mask.sum()),boundary_center_uv=[mid_x,mid_y])

if __name__=='__main__':
    for name in sys.argv[1:]:
        folder=ROOT/name; rows=[frame_analysis(f,folder) for f in sorted((folder/'nano-rgbd').glob('frame-*'))]
        if len(rows)!=3: raise ValueError('Triplet incomplete')
        (folder/'block-face.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
        for k in ('raw','wrist_reference_xyz_mm','face_center_xyz_mm','visible_width_mm','visible_height_mm','inferred_block_center_xyz_mm','depth_plane_p95_mm'):
            v=rows[1][k];print(name,k,v if isinstance(v,dict) else np.round(v,2))
