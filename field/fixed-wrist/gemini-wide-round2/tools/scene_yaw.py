"""Compare the camera heading against frozen room landmarks visible before the board moved."""
from observe import *
from scipy.optimize import minimize_scalar
def run(label):
    old=read(OLD/'gemini-extrinsics-candidate.json'); rows=read(ROOT/label/'observations.json')
    results=[]
    for f,row in zip(sorted((ROOT/label/'nano-rgbd').glob('frame-*')),rows):
        new=cv.imread(str(f/'rgb.png'),0)
        for ref in sorted((OLD/'nano-rgbd').glob('frame-*')):
            oldim=cv.imread(str(ref/'rgb.png'),0); meta=read(ref/'capture.json');k=meta['rgb_intrinsics']
            K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.]])
            D=np.array(k['coeff'])
            mask=np.zeros((640,480),np.uint8)
            # Stationary room only: wall label, black bin, wall/floor seam and undisturbed floor.
            for poly in [[(350,0),(479,0),(479,166),(350,166)],[(0,220),(105,220),(105,240),(30,240),(30,341),(0,341)],[(375,310),(479,310),(479,580),(340,580),(340,385)],[(202,481),(317,482),(470,610),(470,639),(205,639)]]:
                cv.fillPoly(mask,[np.array(poly)],255)
            mask=cv.rotate(mask,cv.ROTATE_90_COUNTERCLOCKWISE)
            p=cv.goodFeaturesToTrack(oldim,350,.005,6,mask=mask)
            q,ok,e=cv.calcOpticalFlowPyrLK(oldim,new,p,None,winSize=(17,17))
            b,ok2,_=cv.calcOpticalFlowPyrLK(new,oldim,q,None,winSize=(17,17))
            take=ok.ravel().astype(bool)&ok2.ravel().astype(bool)&(np.linalg.norm(p-b,axis=2).ravel()<.45)&(e.ravel()<14)
            pu=p[take,0].astype(float);qu=q[take,0].astype(float)
            rays=np.c_[cv.undistortPoints(pu[:,None],K,D).reshape(-1,2),np.ones(len(pu))]
            depth=np.load(ref/'depth_m.npy'); z=[]
            for u,v in pu.round().astype(int):
                patch=depth[max(0,v-2):v+3,max(0,u-2):u+3]
                good=patch[np.isfinite(patch)&(patch>0)]
                z.append(np.median(good) if len(good)>=5 else np.nan)
            z=np.array(z); valid=np.isfinite(z)
            if valid.sum()<10: continue
            X=rays[valid]*z[valid,None]; targets=qu[valid]; src=pu[valid]
            def errors(a):
                T=np.linalg.inv(pose_at(old['raw_zero_reference']+a/old['deg_per_raw'],old))@pose_at(old['raw_zero_reference'],old)
                return np.linalg.norm(projector(K,D,X@T[:3,:3].T+T[:3,3])-targets,axis=1)
            def cost(a):
                r=errors(a);return np.mean(np.sort(r)[:max(5,int(.7*len(r)))]**2)
            a=minimize_scalar(cost,method='bounded',bounds=(-8,8)).x
            valid2=errors(a)<2.
            if valid2.sum()<10 or np.ptp(src[valid2],axis=0).min()<65:continue
            results.append(dict(ref=ref.name,frame=f.name,n_depth=len(X),n_inliers=int(valid2.sum()),yaw_deg=a,median_px=float(np.median(errors(a))),inlier_span_px=np.ptp(src[valid2],axis=0).tolist(),raw=row['raw']))
    if not results:raise ValueError('insufficient fixed-scene evidence')
    corrections=[r['raw']-r['yaw_deg']/old['deg_per_raw'] for r in results]
    out=dict(relative_to='previous A reference room image, old axis direction and metric depth; trimmed reprojection',pairs=results,median_yaw_deg=float(np.median([r['yaw_deg'] for r in results])),estimated_zero_raw=float(np.median(corrections)),paired_zero_raw_range=[min(corrections),max(corrections)])
    write(ROOT/label/'scene-yaw.json',out);print(out)
if __name__=='__main__':run(sys.argv[1])
