"""Compare registered optical depth against RGB-only planes inside visibly verified checker squares."""
from observe import *
def score(label,profile=None):
    folder=ROOT/label; rows=read(folder/'observations.json')
    profile=profile or read(OLD/'gemini-extrinsics-candidate.json')
    frames=[]; dz=[]; dp=[]; measured_O=[]; reference_O=[]
    for f,r in zip(sorted((folder/'nano-rgbd').glob('frame-*')),rows):
        m=read(f/'capture.json')
        if m['frame_key']!=r['frame_key'] or m['depth_space']!='rgb_optical_z_m':raise ValueError('incompatible data')
        z=np.load(f/'depth_m.npy')*1000; mask=np.zeros(z.shape,np.uint8)
        points={tuple(k):v for k,v in zip(r['indices'],r['pixels'])}
        for i,j in points:
            quad=[(i,j),(i+1,j),(i+1,j+1),(i,j+1)]
            if all(k in points for k in quad):
                poly=np.rint([points[k] for k in quad]).astype('int32')
                cv.fillConvexPoly(mask,poly,255)
        mask=cv.erode(mask,np.ones((5,5),np.uint8)).astype(bool)
        valid=mask & np.isfinite(z) & (z>0)
        if valid.sum()<30:raise ValueError('insufficient visible metric board support')
        v,u=np.where(valid); k=m['rgb_intrinsics'];K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0.,0.,1]])
        rays=np.c_[cv.undistortPoints(np.float64(np.c_[u,v])[:,None],K,np.array(k['coeff'])).reshape(-1,2),np.ones(len(v))]
        R=np.array(r['R']);n=R[:,2];t=np.array(r['t_mm']);ref=(t@n)/(rays@n)
        delta=z[v,u]-ref; normal=(rays*z[v,u,None]-t)@n
        dz.extend(delta);dp.extend(normal)
        # Translate measured plane along its normal, intersect the RGB ray through O.
        offset=np.median(normal); o=t*(t@n+offset)/(t@n)
        base=pose_at(r['raw'],profile)
        measured_O.append(base[:3,:3]@o+base[:3,3]*1000)
        reference_O.append(base[:3,:3]@t+base[:3,3]*1000)
        frames.append(dict(frame=r['frame_key'],mask_pixels=int(mask.sum()),finite_pixels=int(valid.sum()),working_pixels=int((valid&(z>=40)&(z<=1000)).sum()),median_z_mm=float(np.median(z[v,u])),O_rgb_z_mm=float(t[2]),O_depth_z_mm=float(o[2]),registration=m['registration']['method']))
    def percentile(a,p):return float(np.percentile(a,p))
    return dict(label=label,frames=frames,valid_fraction=sum(f['finite_pixels'] for f in frames)/sum(f['mask_pixels'] for f in frames),working_fraction=sum(f['working_pixels'] for f in frames)/sum(f['mask_pixels'] for f in frames),
        rgb_O_base_mm=np.median(reference_O,axis=0).tolist(),depth_O_base_mm=np.median(measured_O,axis=0).tolist(),signed_z_bias_median_mm=percentile(dz,50),abs_z_p95_mm=percentile(np.abs(dz),95),abs_plane_p95_mm=percentile(np.abs(dp),95))
if __name__=='__main__':
    rows=[score(s) for s in sys.argv[1:]]
    for x in rows:
        x['depth_displacement_base_mm']=(np.array(x['depth_O_base_mm'])-rows[0]['depth_O_base_mm']).tolist()
        x['rgb_displacement_base_mm']=(np.array(x['rgb_O_base_mm'])-rows[0]['rgb_O_base_mm']).tolist()
    name='depth-'+'-'.join(sys.argv[1:])+'.json';write(ROOT/name,rows);print(name)
