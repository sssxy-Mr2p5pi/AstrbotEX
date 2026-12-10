"""Estimate lens distortion on 16 distinct poses and evaluate eight independent poses."""
import argparse
from observe import *
CHECKER=Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-fixed-wrist-real/scripts/fixed_wrist')
sys.path.insert(0,str(CHECKER))
from checkerboard import detect
def parse(path):
    im=cv.imread(str(path))
    if im is None or im.shape[:2]!=(480,640):return None
    grid=detect(im,(0,0,640,480))
    if grid is None or min(grid.shape[:2])<3 or grid.shape[0]*grid.shape[1]<15:return None
    h,w=grid.shape[:2];xyz=np.c_[np.indices((h,w))[1].ravel()*20,np.indices((h,w))[0].ravel()*20,np.zeros(h*w)].astype(np.float32)
    uv=grid.reshape(-1,2).astype(np.float32)
    H,_=cv.findHomography(xyz[:,:2],uv);projected=cv.perspectiveTransform(xyz[None,:,:2],H)[0]
    if np.percentile(np.linalg.norm(projected-uv,axis=1),90)>4:return None
    roi=cv.boundingRect(uv);x,y,wi,he=roi;blur=cv.Laplacian(cv.cvtColor(im[y:y+he,x:x+wi],cv.COLOR_BGR2GRAY),cv.CV_64F).var()
    if blur<24:return None
    nominal=np.array([[380.,0,320],[0,380,240],[0,0,1]])
    ok,r,t=cv.solvePnP(xyz,uv,nominal,None)
    if not ok:return None
    normal=cv.Rodrigues(r)[0][:,2];normal*=np.sign(normal[2])
    feature=np.r_[uv.mean(0)/[640.,480.],normal[:2],np.log(t.ravel()[2])*.7]
    return (path,xyz,uv,feature)
def solve(folder):
    candidates=[]; last_stamp=0
    trace=folder/'frames.jsonl'; frames={}
    if trace.exists():
        frames={r['file']:r for r in map(json.loads,trace.read_text().splitlines())}
    # Space by pose geometry and by time so a stationary board never accumulates 24 views.
    for p in sorted(folder.glob('*.jpg')):
        meta=frames.get(p.name)
        if frames and (meta is None or meta['stamp_ns']<=last_stamp+1_000_000_000):continue
        if meta and hashlib.sha256(p.read_bytes()).hexdigest()!=meta['sha256']:raise ValueError('changed wrist image')
        item=parse(p)
        if item is None or any(np.linalg.norm(item[3]-row[3])<.145 for row in candidates):continue
        candidates.append(item)
        if meta:last_stamp=meta['stamp_ns']
        if len(candidates)==24:break
    if len(candidates)<24:return dict(accepted=len(candidates),state='need_more_distinct_poses',sources=[r[0].name for r in candidates])
    train=[r for i,r in enumerate(candidates) if i%3!=2]
    test=[r for i,r in enumerate(candidates) if i%3==2]
    def model(flags):
        _,K,D,_,_=cv.calibrateCamera([r[1] for r in train],[r[2] for r in train],(640,480),None,None,flags=flags)
        by_region={'center':[],'edge':[]};mmm={'center':[],'edge':[]}
        for path,X,uv,_ in test:
            _,r,t=cv.solvePnP(X,uv,K,D)
            proj=cv.projectPoints(X,r,t,K,D)[0].reshape(-1,2);err=np.linalg.norm(proj-uv,axis=1)
            R=cv.Rodrigues(r)[0];rays=np.c_[cv.undistortPoints(uv[:,None],K,D).reshape(-1,2),np.ones(len(uv))]
            hit=rays*((R[:,2]@t.ravel())/(rays@R[:,2]))[:,None]
            mm=np.linalg.norm((hit-t.ravel())@R-X,axis=1)
            edge=(abs((uv-[320,240])/[320,240]).max(1)>=.65)
            for name,mask in [('center',~edge),('edge',edge)]:
                by_region[name].extend(err[mask]);mmm[name].extend(mm[mask])
        def stats(x):return dict(n=len(x),p95=float(np.percentile(x,95))) if len(x) else dict(n=0)
        return dict(K=K.tolist(),D=D.ravel().tolist(),holdout_px={k:stats(x) for k,x in by_region.items()},holdout_board_plane_mm={k:stats(x) for k,x in mmm.items()})
    return dict(accepted=24,train=[r[0].name for r in train],holdout=[r[0].name for r in test],
        pinhole=model(cv.CALIB_FIX_K1|cv.CALIB_FIX_K2|cv.CALIB_FIX_K3|cv.CALIB_ZERO_TANGENT_DIST),
        brown=model(cv.CALIB_FIX_K3))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);a=p.parse_args()
    out=solve(a.folder);write(ROOT/'wrist-intrinsics.json',out);print(out['accepted'])
