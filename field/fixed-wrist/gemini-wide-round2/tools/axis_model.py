"""Fit one rotation axis to two independently registered checker positions in the old A datum."""
from observe import *
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
from fit_axis import ruler_reference
FIT={'outer','minus15','minus30','minus45','plus15','plus30','plus45'}
OVERLAP={'home','plus07'}
HOLD={'minus22','minus37','plus22','plus37','return'}
def V(R):return Rot.from_matrix(R).as_rotvec()
def R(v):return Rot.from_rotvec(v).as_matrix()
def unit(u):return u/np.linalg.norm(u)
def build():
    rows=[]; keys=set()
    for file in sorted(ROOT.glob('[AB]-*/observations.json')):
        board,tag=file.parent.name.split('-',1)
        if tag not in FIT|OVERLAP|HOLD:continue
        data=read(file)
        for f,r in zip(sorted((file.parent/'nano-rgbd').glob('frame-*')),data):
            meta=read(f/'capture.json')
            if r['frame_key']!=meta['frame_key'] or r['frame_key'] in keys:raise ValueError('frame identity')
            keys.add(r['frame_key'])
            k=meta['rgb_intrinsics'];K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0.,0.,1]])
            uv=np.array(r['pixels']);D=np.array(k['coeff']); obj=np.c_[(np.array(r['indices'])-ORIGIN)*20,np.zeros(len(uv))]
            z=np.load(f/'depth_m.npy')*1000; ds=[]
            for u,v in uv.round().astype(int):
                s=z[v-2:v+3,u-2:u+3];s=s[np.isfinite(s)&(s>0)]
                ds.append(float(np.median(s)) if len(s)>=5 else np.nan)
            rays=np.c_[cv.undistortPoints(uv[:,None],K,D).reshape(-1,2),np.ones(len(uv))]
            T=transform(r);T[:3,3]*=1000
            rows.append(dict(board=board,tag=tag,raw=r['raw'],label=r['group'],K=K,D=D,X=obj,uv=uv,measured=T,cloud=rays*np.array(ds)[:,None]))
    return rows
def M(rotation,translation):
    m=np.eye(4);m[:3,:3]=rotation;m[:3,3]=translation;return m
def points(T,X):return X@T[:3,:3].T+T[:3,3]
def rigid_average(T):
    return M(Rot.from_matrix([m[:3,:3] for m in T]).mean().as_matrix(),np.mean([m[:3,3] for m in T],axis=0))
def run(rows=None, use_synthetic_reference=False, visual_pose_fit=True):
    old=read(OLD/'gemini-extrinsics-candidate.json');raw0=old['raw_zero_reference']
    old_from_A=np.array(old['T_base_at_reference_from_board']);old_from_A[:3,3]*=1000
    n0=np.array(old['axis_unit_board']);a0=np.array(old['axis_at_base_datum_board_mm'])
    floor=np.array(old['table_normal_board'])
    oldT=np.array(old['T_turntable_rgb']);oldT[:3,3]*=1000
    old_home=np.linalg.inv(old_from_A)@oldT
    frozen=[r for r in read(OLD/'corners/observations.json') if r['group']=='.']
    observed_home=rigid_average([np.linalg.inv(M(np.array(r['native_rgb_from_board_R']),r['native_rgb_from_board_t_mm'])) for r in frozen])
    home=old_home if use_synthetic_reference else observed_home
    # Old reference photos and original board give the datum only. Fit data come from this sweep.
    def camera(x,raw,reference=home):
        n=unit(np.array([x[0],-1.,x[1]])); a=np.array([x[2],0.,x[3]])
        q=R(n*np.radians(x[4]*(raw-raw0)))
        return M(q@reference[:3,:3],a+q@(reference[:3,3]-a))
    a0=a0-n0*(a0[1]/n0[1]); x0=np.r_[n0[[0,2]]/-n0[1],a0[[0,2]],old['deg_per_raw']]
    rows=build() if rows is None else rows
    def registry(x,reference=home):
        mats={}
        for board in {r['board'] for r in rows}:
            ov=[r for r in rows if r['board']==board and r['tag'] in OVERLAP]
            if {r['tag'] for r in ov}!=OVERLAP:raise ValueError('missing overlapping poses')
            mats[board]=rigid_average([camera(x,r['raw'],reference)@r['measured'] for r in ov])
        return mats
    def residual(x,train):
        mats=registry(x); out=[]
        for r in train:
            pred=np.linalg.inv(camera(x,r['raw']))@mats[r['board']]
            out.append((projector(r['K'],r['D'],points(pred,r['X']))-r['uv']).ravel())
        return np.concatenate(out)
    def fit_visual(train,init):
        # Each target is rigid for its own scan. Allow fitted angles per settled stop,
        # then derive the encoder scale only from those fit stops, like the first calibration.
        # The measured encoder change *within* a settled triplet is preserved.
        overlaps=[r for r in rows if r['tag'] in OVERLAP]
        used=overlaps+train
        boards=sorted(set(r['board'] for r in used))
        labels=sorted(set(r['label'] for r in train))
        group_raw={k:np.mean([r['raw'] for r in train if r['label']==k]) for k in labels}
        mats=registry(init); seeds=[]
        for b in boards:seeds.extend([*V(mats[b][:3,:3]),*mats[b][:3,3]])
        start=np.r_[init,seeds,np.zeros(len(labels))]
        def pieces(x):
            return {b:M(R(x[5+6*i:8+6*i]),x[8+6*i:11+6*i]) for i,b in enumerate(boards)}
        def err(x):
            mats=pieces(x); shifts=dict(zip(labels,x[5+6*len(boards):]))
            out=[]
            for r in used:
                raw=r['raw']+shifts.get(r['label'],0.)/x[4]
                pred=np.linalg.inv(camera(x,raw))@mats[r['board']]
                out.extend((projector(r['K'],r['D'],points(pred,r['X']))-r['uv']).ravel())
            # Define the slope as the through-origin regression of per-pose angles
            # against raw change. This removes the slope/angle gauge freedom.
            reg=sum(shifts[k]*(group_raw[k]-raw0) for k in labels)
            out.append(reg)
            return np.array(out)
        opt=least_squares(err,start,loss='soft_l1',f_scale=.6,x_scale='jac',max_nfev=220)
        if not opt.success or not .1<opt.x[4]<.4:raise ValueError('invalid pose fit '+opt.message)
        return opt.x[:5]
    def fit(train,init):
        if visual_pose_fit:return fit_visual(train,init)
        opt=least_squares(residual,init,args=(train,),loss='soft_l1',f_scale=.6,x_scale='jac',max_nfev=160)
        if not opt.success or np.linalg.matrix_rank(opt.jac)!=5:raise ValueError('axis underdetermined')
        return opt.x
    train=[r for r in rows if r['tag'] in FIT]
    if len({r['label'] for r in train})<3:raise ValueError('need at least three independent fit poses')
    x=fit(train,x0)
    def geom(v):
        n=unit(np.array([v[0],-1.,v[1]]));a=np.array([v[2],0.,v[3]])
        return n,a+n*((-100.2-a@floor)/(n@floor))
    def stats(v):
        v=np.asarray(v);v=v[np.isfinite(v)]
        return dict(n=len(v),p95=float(np.percentile(v,95)),maximum=float(np.max(v))) if len(v) else dict(n=0)
    def evaluate(v,reference=home):
        mats=registry(v,reference);res={}
        for label in sorted({r['label'] for r in rows if r['tag'] in HOLD}):
            px=[];geo=[];cloud=[]
            for r in rows:
                if r['label']!=label:continue
                C=camera(v,r['raw'],reference); b=mats[r['board']];target=points(b,r['X'])
                px.extend(np.linalg.norm(projector(r['K'],r['D'],points(np.linalg.inv(C),target))-r['uv'],axis=1))
                geo.extend(np.linalg.norm(points(C@r['measured'],r['X'])-target,axis=1))
                cloud.extend(np.linalg.norm(points(C,r['cloud'])-target,axis=1))
            res[label]=dict(pixel=stats(px),rgb_mm=stats(geo),rgbd_mm=stats(cloud))
        return res
    n,a=geom(x);fw=np.array(old['phone_reference'][0]['direction_board'])
    left=unit(np.cross(n,fw));B=np.stack([np.cross(left,n),left,n]);T=M(B@home[:3,:3],B@(home[:3,3]-a)/1000)
    leave={}
    for key in sorted({r['label'] for r in train}):
        xx=fit([r for r in train if r['label']!=key],x)
        leave[key]=float(np.linalg.norm(geom(xx)[1]-a))
    result=dict(estimator='fit angles per settled pose and two independent board poses' if visual_pose_fit else 'single raw-to-angle curve',deployment_status='observe_only',datum='old A, table and long edge; reference camera pose independently averaged from original three RGB PnP frames; current placements registered only on home and plus07',raw_zero_reference=raw0,deg_per_raw=float(x[4]),T_turntable_rgb=T.tolist(),
        T_base_at_reference_from_board=M(B,-B@a/1000).tolist(),axis_unit_board=n.tolist(),axis_at_base_datum_board_mm=a.tolist(),
        fit_labels=sorted({r['label'] for r in train}),registration_oldA_from_placements_mm={k:v.tolist() for k,v in registry(x).items()},
        angular_range_deg=[float(min(x[4]*(r['raw']-raw0) for r in train)),float(max(x[4]*(r['raw']-raw0) for r in train))],
        old_on_new_holdouts=evaluate(x0,old_home),candidate_on_new_holdouts=evaluate(x),axis_delta_drop_group_mm=leave)
    return result
if __name__=='__main__':
    result=run();write(ROOT/'axis-candidate.json',result)
