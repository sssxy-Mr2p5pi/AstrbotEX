"""Check two-board registration and unseen-angle evaluation on known geometry."""
from axis_model import *
old=read(OLD/'gemini-extrinsics-candidate.json')
base_from_A=np.array(old['T_base_at_reference_from_board']);base_from_A[:3,3]*=1000
placements={'A':np.eye(4),'B':M(R(np.array([0,.06,0])),[145,4,1])}
rows=[];K=np.array([[375.,0,320],[0,375.,240],[0,0,1]]); X=np.c_[(GRID-ORIGIN)*20,np.zeros(len(GRID))]
for board,place in placements.items():
    sign=1 if board=='A' else -1
    for tag,yaw in [('home',0),('plus07',7.5),(('plus' if sign==1 else 'minus')+'15',sign*15),(('plus' if sign==1 else 'minus')+'30',sign*30),(('plus' if sign==1 else 'minus')+'45',sign*45),(('plus' if sign==1 else 'minus')+'22',sign*22)]:
        raw=old['raw_zero_reference']+yaw/old['deg_per_raw']
        pose=pose_at(raw,old);pose[:3,3]*=1000
        T=np.linalg.inv(pose)@base_from_A@place;cloud=points(T,X);uv=projector(K,None,cloud)
        rows.append(dict(board=board,tag=tag,label=board+'-'+tag,raw=raw,K=K,D=None,X=X,uv=uv,cloud=cloud,measured=T))
out=run(rows,use_synthetic_reference=True)
assert abs(out['deg_per_raw']-old['deg_per_raw'])<1e-8
assert max(x['rgbd_mm']['maximum'] for x in out['candidate_on_new_holdouts'].values())<.0001
assert max(out['axis_delta_drop_group_mm'].values())<.0001
print('known two-placement calibration and independent holdouts passed')
