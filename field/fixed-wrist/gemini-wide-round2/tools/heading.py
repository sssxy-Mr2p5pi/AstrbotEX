"""Compare the fixed straightedge to the previous +X using the B-board as a transfer reference."""
from observe import *
from scipy.optimize import least_squares
def run():
    photo=next((ROOT/'photos').glob('*75_4.jpg')); im=cv.imread(str(photo))
    keys=np.float32([[5,1],[9,1],[7,3],[9,3]])
    seeds=np.float32([[468,429],[603,239],[585,488],[642,391]])+[260.,900.]
    _,ix,px=fitgrid(im,cv.getPerspectiveTransform(keys,seeds.astype(np.float32)))
    obj=np.c_[(GRID[ix]-ORIGIN)*20,np.zeros(len(ix))]
    old=read(OLD/'gemini-extrinsics-candidate.json'); rows=read(ROOT/'B-zero/observations.json')
    old_base_A=np.array(old['T_base_at_reference_from_board']); raw0=old['raw_zero_reference']
    endpoints=np.float64([[2460,2194],[1860,2216]]) # base end toward target; long outer edge of fixed triangle
    h,w=im.shape[:2]; fex=np.hypot(h,w)*23/np.hypot(24,36)
    trials=[]
    for dx,dy,fmode in [(0,0,'fit'),(.02,0,'fit'),(-.02,0,'fit'),(0,.02,'fit'),(0,-.02,'fit'),(0,0,'exif')]:
        def camera(f): return np.array([[f,0,w*(.5+dx)],[0,f,h*(.5+dy)],[0,0,1.]])
        _,r,t=cv.solvePnP(obj,px,camera(fex),None)
        def residual(v):
            K=camera(fex if fmode=='exif' else np.exp(v[6]))
            return (cv.projectPoints(obj,v[:3],v[3:6],K,None)[0].reshape(-1,2)-px).ravel()
        start=np.r_[r.ravel(),t.ravel()]
        sol=least_squares(residual,start if fmode=='exif' else np.r_[start,np.log(fex)],x_scale='jac')
        v=sol.x; f=fex if fmode=='exif' else np.exp(v[6]); R=cv.Rodrigues(v[:3])[0]
        K=camera(f);C=-R.T@v[3:6];rays=np.c_[cv.undistortPoints(endpoints[:,None],K,None).reshape(-1,2),[1,1]]@R
        angles=[]; board_positions=[]; board_angles=[]
        for row in rows:
            base_from_B=pose_at(row['raw'],old)@transform(row)
            up=base_from_B[:3,:3].T@old_base_A[:3,:3]@np.array(old['table_normal_board'])
            lam=(-100.2-C@up)/(rays@up)
            if min(lam)<=0:raise ValueError('plane behind camera')
            a,b=(C+lam[:,None]*rays)@base_from_B[:3,:3].T
            delta=b-a;angles.append(float(np.rad2deg(np.arctan2(delta[1],delta[0]))))
            board_positions.append(((base_from_B[:3,3]-old_base_A[:3,3])*1000).tolist())
            rot=base_from_B[:3,:3]@old_base_A[:3,:3].T
            board_angles.append(float(np.degrees(np.arctan2(rot[1,0],rot[0,0]))))
        trials.append(dict(mode=fmode,principal_offset=[dx,dy],focal_px=f,rms_px=float(np.sqrt(np.mean(residual(v).reshape(-1,2).__pow__(2).sum(1)))),heading_from_old_x_deg=angles))
    for xy in px: cv.circle(im,tuple(np.rint(xy).astype(int)),5,(0,220,255),-1)
    cv.arrowedLine(im,tuple(endpoints[0].astype(int)),tuple(endpoints[1].astype(int)),(220,150,0),9)
    cv.imwrite(str(ROOT/'B-heading-check.jpg'),cv.resize(im,None,fx=.4,fy=.4))
    out=dict(photo=photo.name,verified_corners=len(ix),manual_edge_native_px=endpoints.tolist(),ref_raw=raw0,
        home_observed_raw=[r['raw'] for r in rows],modelled_home_yaw_deg=[(r['raw']-raw0)*old['deg_per_raw'] for r in rows],
        board_shift_in_old_base_mm=board_positions,board_yaw_change_deg=board_angles,trials=trials)
    write(ROOT/'B-heading-check.json',out);print(out)
if __name__=='__main__':run()
