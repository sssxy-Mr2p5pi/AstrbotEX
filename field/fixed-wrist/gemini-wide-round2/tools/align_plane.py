"""Measure target/pad offsets in a surveyed stationary working plane from frozen wrist images."""
import argparse
import base64
from observe import *
def evaluate(sample,camera,detection):
    K=np.asarray(camera['K']);D=np.asarray(camera['D'])
    image=ROOT/sample['image']; digest=hashlib.sha256(image.read_bytes()).hexdigest()
    if digest!=sample['sha256'] or detection['sha256']!=digest:raise ValueError('unpaired wrist evidence')
    xy=np.float64(sample['paper_xy_mm']);uv=np.float64(sample['paper_uv'])
    if len(xy)<4 or np.linalg.matrix_rank(xy-xy.mean(0))!=2:raise ValueError('need non-collinear paper reference points')
    obj=np.c_[xy,np.zeros(len(xy))];ok,r,t=cv.solvePnP(obj,uv,K,D)
    R=cv.Rodrigues(r)[0];n=R[:,2]
    if not ok or np.max(np.linalg.norm(cv.projectPoints(obj,r,t,K,D)[0].reshape(-1,2)-uv,axis=1))>2:raise ValueError('plane reference invalid')
    def plane(p,height):
        points=np.array(p,dtype=float).reshape(-1,1,2)
        rays=np.c_[cv.undistortPoints(points,K,D).reshape(-1,2),np.ones(len(points))]
        distance=(height+n@t.ravel())/(rays@n)
        if np.any(distance<=0):raise ValueError('surface behind camera; check paper handedness')
        return ((rays*distance[:,None]-t.ravel())@R)[:,:2]
    def offset(lft,rgt,target):return np.asarray(target)-(np.asarray(lft)+rgt)/2
    heights=sample['heights_above_paper_mm'];manual=sample['manual_uv'];truth=np.array(sample['surveyed_offset_xy_mm'])
    manual_visible=all(manual.get(k) is not None for k in ('left','right'))
    result=dict(image=sample['image'],manual_two_pads=manual_visible,truth_mm=truth.tolist())
    if manual_visible and manual.get('target') is not None:
        pts=[plane(manual[k],heights[k])[0] for k in ('left','right','target')]
        v=offset(*pts);result.update(manual_xy_mm=v.tolist(),manual_error_mm=float(np.linalg.norm(v-truth)))
    objects=detection['objects']
    def find(names):return [o for o in objects if o.get('class_name') in names]
    sets=[find({'gripper_left'}),find({'gripper_right'}),find({'cube','sim_block'})]
    result['two_pads_detected']=all(len(g)==1 for g in sets[:2])
    if not all(len(g)==1 for g in sets):
        return dict(result,state='insufficient_or_ambiguous_observation')
    clouds=[]
    for name,g in zip(('left','right','target'),sets):
        mask=cv.imdecode(np.frombuffer(base64.b64decode(g[0]['mask_png']),np.uint8),cv.IMREAD_GRAYSCALE)
        y,x=np.nonzero(mask)
        if mask.shape!=(480,640) or len(x)<12:raise ValueError('invalid native mask')
        clouds.append(plane(np.column_stack((x,y)),heights[name]))
    lft,rgt,target=clouds;axis=rgt.mean(0)-lft.mean(0);axis=axis/np.linalg.norm(axis);perp=np.array([-axis[1],axis[0]])
    mid=axis*(np.quantile(lft@axis,.95)+np.quantile(rgt@axis,.05))/2+perp*(np.median(lft@perp)+np.median(rgt@perp))/2
    v=np.median(target,axis=0)-mid
    return dict(result,state='measured',yolo_xy_mm=v.tolist(),yolo_error_mm=float(np.linalg.norm(v-truth)))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('survey',type=Path);p.add_argument('camera',type=Path);a=p.parse_args()
    rows=[]
    for s in read(a.survey):
        rows.append(evaluate(s,read(a.camera),read(ROOT/s['detection'])))
    write(ROOT/'static-alignment.json',rows)
