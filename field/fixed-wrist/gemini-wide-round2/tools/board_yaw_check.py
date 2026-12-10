"""Estimate change of board attitude on shared corner IDs at similar raw values in A and B."""
from observe import *
def run():
    old=read(OLD/'gemini-extrinsics-candidate.json');ref=read(OLD/'corners/observations.json'); meta=read(OLD/'nano-rgbd/frame-001/capture.json');k=meta['rgb_intrinsics']
    K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0.,0.,1.]]);D=np.array(k['coeff'])
    derived={r['frame_key']:r for r in old['per_frame']}; out={}
    for a,b in [('.','B-home'),('fit-R1','B-plus07'),('holdout-L','B-minus07'),('fit-L2','B-minus15')]:
        if not (ROOT/b/'observations.json').exists():continue
        pairs=[]
        for ra in [r for r in ref if r['group']==a]:
            rawA=np.mean(derived[ra['frame_key']]['encoders']['arm_base']['bracketing_raw'])
            A=dict(zip(map(tuple,ra['indices']),ra['pixels_native']))
            for rb in read(ROOT/b/'observations.json'):
                B=dict(zip(map(tuple,rb['indices']),rb['pixels']))
                ids=sorted(A.keys()&B.keys())
                def compare(shared):
                    obj=np.c_[(np.array(shared)-ORIGIN)*20,np.zeros(len(shared))]
                    Ts=[]
                    for dataset,raw in [(A,rawA),(B,rb['raw'])]:
                        uv=np.array([dataset[i] for i in shared])
                        ok,r,t=cv.solvePnP(obj,uv,K,D)
                        if not ok:return None
                        m=np.eye(4);m[:3,:3]=cv.Rodrigues(r)[0];m[:3,3]=t.ravel()/1000
                        Ts.append(pose_at(raw,old)@m)
                    rot=Ts[1][:3,:3]@Ts[0][:3,:3].T
                    return float(np.degrees(np.arctan2(rot[1,0],rot[0,0])))
                if len(ids)<12:continue
                leave=[]
                for col in np.unique(np.array(ids)[:,0]):
                    subset=[p for p in ids if p[0]!=col]
                    if len(subset)>=12:leave.append(compare(subset))
                pairs.append(dict(raw_A=rawA,raw_B=rb['raw'],shared=len(ids),yaw_deg=compare(ids),leave_one_column_deg=leave))
        if pairs:
            values=[p['yaw_deg'] for p in pairs];leave=[v for p in pairs for v in p['leave_one_column_deg']]
            out[b]=dict(reference_group=a,median_deg=float(np.median(values)),range_deg=[min(values),max(values)],drop_column_range=[min(leave),max(leave)] if leave else None,pairs=pairs)
    write(ROOT/'board-yaw-shared-corners.json',out)
    for k,r in out.items():print(k,r['median_deg'],r['range_deg'],r['drop_column_range'])
if __name__=='__main__':run()
