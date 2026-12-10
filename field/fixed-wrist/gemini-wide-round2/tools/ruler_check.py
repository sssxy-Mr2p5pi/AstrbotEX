"""Use the independent 150 mm ruler to check the side-view phone pose; reserve 100 mm scale for validation."""
from observe import *
from support_surface import fit_floor
from scipy.optimize import least_squares
def run():
    photo=next((ROOT/'photos').glob('*75_4.jpg')); im=cv.imread(str(photo)); h,w=im.shape[:2]
    old=read(OLD/'gemini-extrinsics-candidate.json')
    seeds=np.float32([[468,429],[603,239],[585,488],[642,391]])+np.float32([260,900])
    _,ix,px=fitgrid(im,cv.getPerspectiveTransform(np.float32([[5,1],[9,1],[7,3],[9,3]]),seeds))
    X=np.c_[(GRID[ix]-ORIGIN)*20,np.zeros(len(ix))]; rows=read(ROOT/'B-zero/observations.json')
    fl=fit_floor(ROOT,[dict(frame_key=r['frame_key'],native_rgb_from_board_R=r['R'],native_rgb_from_board_t_mm=r['t_mm']) for r in rows],'B-zero')
    up=np.mean([i['normal_board'] for i in fl],axis=0);up/=np.linalg.norm(up)
    fex=np.hypot(h,w)*23/np.hypot(24,36)
    # Native pixels: tops of the long ticks at 0 and 15 cm; triangle ticks 0 and 10 cm.
    lines=np.float64([[1576,2080],[2256,2048],[1970,2206],[2449,2190]])
    angles=[];results=[]
    for dx,dy,height in [(0,0,1),(0,0,0),(0,0,3),(.02,0,1),(-.02,0,1),(0,.02,1),(0,-.02,1)]:
        def K(f):return np.array([[f,0,w*(.5+dx)],[0,f,h*(.5+dy)],[0,0,1.]])
        _,r,t=cv.solvePnP(X,px,K(fex),None)
        def values(v):
            m=K(np.exp(v[6]));Rc=cv.Rodrigues(v[:3])[0];C=-Rc.T@v[3:6]
            rays=np.c_[cv.undistortPoints(lines[:,None],m,None).reshape(-1,2),np.ones(4)]@Rc
            lam=(-100.2+height-C@up)/(rays@up)
            if min(lam)<=0:raise ValueError('scale rays behind camera')
            pts=C+lam[:,None]*rays
            residual=(cv.projectPoints(X,v[:3],v[3:6],m,None)[0].reshape(-1,2)-px).ravel()
            return pts,residual
        def cost(v):
            pts,rep=values(v)
            return np.r_[rep/3,(np.linalg.norm(pts[1]-pts[0])-150)/1.]
        sol=least_squares(cost,np.r_[r.ravel(),t.ravel(),np.log(fex)],x_scale='jac')
        pts,rep=values(sol.x); measured=[]
        for row in rows:
            world=pose_at(row['raw'],old)@transform(row);forward=world[:3,:3]@(pts[2]-pts[3]);measured.append(np.degrees(np.arctan2(forward[1],forward[0])))
        angles.extend(measured)
        results.append(dict(fit_f_px=np.exp(sol.x[6]),principal_fraction=[dx,dy],ruler_elevation_mm=height,rms_px=float(np.sqrt(np.mean(rep.reshape(-1,2).__pow__(2).sum(1)))),fitted_ruler_mm=float(np.linalg.norm(pts[1]-pts[0])),held_triangle_mm=float(np.linalg.norm(pts[3]-pts[2])),triangle_heading_deg=float(np.mean(measured))))
    out=dict(photo=photo.name,pixel_observations=lines.tolist(),crosscheck=results,heading_sensitivity_deg=[min(angles),max(angles)],measured_floor=fl)
    write(ROOT/'B-metric-heading.json',out); print(results[0],out['heading_sensitivity_deg'])
if __name__=='__main__':run()
