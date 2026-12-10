"""Recover absolute link angles from 3-D translations of a level, fixed gripper."""
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parent
AXES = ('shoulder','elbow')
LENGTH = {'shoulder':128.4,'elbow':138.0}  # JetMax SDK pivot-to-pivot geometry, mm.
RAW_KEY = {'shoulder':'arm_shoulder','elbow':'arm_elbow'}


def load_pose(name):
    frames=json.loads((ROOT/name/'vision.json').read_text())['frames']
    coords=np.array([f['points_turntable_mm'] for f in frames])
    raw={axis:float(np.median([f['raw'][key] for f in frames])) for axis,key in RAW_KEY.items()}
    return dict(raw=raw, xyz=np.median(coords,axis=0),keys=[f['key'] for f in frames],
                max_skew_ms=max(f['skew_ms'] for f in frames),
                frame_spread_mm=float(np.max(np.linalg.norm(coords-np.median(coords,axis=0),axis=-1))))


def link_vector(axis, degrees):
    q=np.deg2rad(degrees)
    x,z=(np.sin(q),np.cos(q)) if axis=='shoulder' else (np.cos(q),-np.sin(q))
    return LENGTH[axis]*np.stack((x,np.zeros_like(x),z),axis=-1)


def angle(model, raw):
    return model['angle_at_reference_deg']+model['deg_per_raw']*(raw-model['reference_raw'])


def estimate(axis,raw,points):
    center=float(np.mean(raw))
    # A separate constant per landmark removes unknown tool offsets and translations.
    def err(params):
        deg=params[0]+params[1]*(raw-center)
        offset=points-link_vector(axis,deg)[:,None,:]
        return (offset-np.mean(offset,axis=0)).ravel()
    sign=-1 if axis=='shoulder' else 1
    sol=least_squares(err,[25,sign*.24],bounds=([-85,min(sign*.6,sign*.03)],[85,max(sign*.6,sign*.03)]))
    if not sol.success or np.any(sol.active_mask): raise ValueError('Unresolved geometry')
    deg0,scale=map(float,sol.x)
    model=dict(reference_raw=center,angle_at_reference_deg=deg0,deg_per_raw=scale,
               raw_at_zero=center-deg0/scale,raw_per_rad=float(np.rad2deg(1)/scale))
    offset=np.mean(points-link_vector(axis,angle(model,raw))[:,None,:],axis=0)
    return model,offset


def run():
    groups=json.loads((ROOT/'groups.json').read_text())
    names=list(dict.fromkeys(n for k,v in groups.items() if isinstance(v,list) for n in v))
    poses={n:load_pose(n) for n in names}
    keys=[key for p in poses.values() for key in p['keys']]
    if len(keys)!=len(set(keys)): raise ValueError('Repeated camera exposure')
    fits={}; results={}
    for axis in AXES:
        train, test=groups[axis+'_fit'], groups[axis+'_holdout']
        if set(train)&set(test): raise ValueError('Training/holdout overlap')
        def observed(n):
            points=poses[n]['xyz'].copy()
            if axis=='elbow':
                points-=link_vector('shoulder',angle(fits['shoulder'],poses[n]['raw']['shoulder']))
            return points
        raw=np.array([poses[n]['raw'][axis] for n in train])
        points=np.stack([observed(n) for n in train])
        if axis=='shoulder' and np.ptp([poses[n]['raw']['elbow'] for n in train+test])>2:
            raise ValueError('Elbow changed during shoulder sweep')
        model,offset=estimate(axis,raw,points)
        fits[axis]=model
        scores={}
        for n in train+test:
            measured=observed(n)-offset
            q=angle(model,poses[n]['raw'][axis])
            xyz_res=measured-link_vector(axis,q)
            x,_,z=np.mean(measured,axis=0)
            optical=np.rad2deg(np.arctan2(x,z) if axis=='shoulder' else np.arctan2(-z,x))
            scores[n]=dict(raw=poses[n]['raw'][axis],predicted_deg=q,measured_from_arc_deg=optical,
                measured_minus_predicted_deg=optical-q,
                centroid_error_mm=float(np.linalg.norm(np.mean(xyz_res,axis=0))),
                max_landmark_error_mm=float(np.max(np.linalg.norm(xyz_res,axis=-1))))
        checks=[]
        for i in range(len(train)):
            keep=np.arange(len(train))!=i
            alt,_=estimate(axis,raw[keep],points[keep])
            checks.append(float(np.max(abs(angle(alt,raw)-angle(model,raw)))))
        results[axis]=dict(**model,model_length_mm=LENGTH[axis],fit_raw_range=[min(raw),max(raw)],
            fit=train,holdout=test,poses=scores,
            max_holdout_angle_error_deg=max(abs(scores[n]['measured_minus_predicted_deg']) for n in test),
            max_holdout_centroid_error_mm=max(scores[n]['centroid_error_mm'] for n in test),
            leave_one_fit_pose_out_max_angle_change_deg=max(checks))
    def residual_offset(n):
        p=poses[n]
        return p['xyz']-sum(link_vector(a,angle(fits[a],p['raw'][a])) for a in AXES)
    combined=groups['combined_holdout']
    train=list(dict.fromkeys(groups['shoulder_fit']+groups['elbow_fit']))
    assert not set(combined)&set(train)
    offset=np.mean([residual_offset(n) for n in train],axis=0)
    combined_errors={}
    for n in combined:
        error=residual_offset(n)-offset
        combined_errors[n]=dict(raw=poses[n]['raw'],centroid_error_xyz_mm=error.mean(axis=0).tolist(),
            centroid_error_mm=float(np.linalg.norm(error.mean(axis=0))),
            max_landmark_error_mm=float(max(np.linalg.norm(error,axis=-1))))
    # A second elbow sweep at a different shoulder angle gives a chord direction
    # independent of the fitted elbow centre, tool offset and encoder zero.
    low,high=[poses[n] for n in ('se-mixed-elbow-low','se-mixed-elbow-high')]
    def minus_upper(p):
        return p['xyz'].mean(axis=0)-link_vector('shoulder',angle(fits['shoulder'],p['raw']['shoulder']))
    dx,dy,dz=minus_upper(high)-minus_upper(low)
    r0,r1=low['raw']['elbow'],high['raw']['elbow']
    if r1-r0<30: raise ValueError('Insufficient independent elbow chord')
    measured_mid=float(np.rad2deg(np.arctan2(-dx,-dz)))
    measured_span=float(2*np.rad2deg(np.arcsin(np.hypot(dx,dz)/(2*LENGTH['elbow']))))
    predicted_mid=angle(fits['elbow'],(r0+r1)/2)
    chord_check=dict(raw=[r0,r1],raw_midpoint=(r0+r1)/2,observed_midpoint_deg=measured_mid,
        predicted_midpoint_deg=predicted_mid,observed_minus_predicted_deg=measured_mid-predicted_mid,
        observed_span_deg=measured_span,predicted_span_deg=fits['elbow']['deg_per_raw']*(r1-r0),
        transverse_displacement_mm=dy)
    start,end=[poses[n] for n in groups['shoulder_holdout']]
    sx,sy,sz=(end['xyz']-start['xyz']).mean(axis=0)
    s0,s1=start['raw']['shoulder'],end['raw']['shoulder']
    if s1-s0<30 or start['raw']['elbow']!=end['raw']['elbow']:
        raise ValueError('Independent shoulder chord is not isolated')
    shoulder_mid=float(np.rad2deg(np.arctan2(sz,-sx)))
    shoulder_pred=angle(fits['shoulder'],(s0+s1)/2)
    shoulder_chord=dict(raw=[s0,s1],observed_midpoint_deg=shoulder_mid,predicted_midpoint_deg=shoulder_pred,
        observed_minus_predicted_deg=shoulder_mid-shoulder_pred,
        observed_span_deg=float(2*np.rad2deg(np.arcsin(np.hypot(sx,sz)/(2*LENGTH['shoulder'])))),
        predicted_span_deg=abs(fits['shoulder']['deg_per_raw']*(s1-s0)),transverse_displacement_mm=sy)
    bas=poses[groups['shoulder_fit'][0]]['xyz']
    max_rigid_error=max(np.max(np.linalg.norm((p['xyz']-bas)-(p['xyz']-bas).mean(axis=0),axis=-1)) for p in poses.values())
    repeat_a,repeat_b=[poses[n] for n in ('se-e555','se-e545-return')]
    delta=repeat_b['xyz']-repeat_a['xyz']
    repeat=dict(outbound_raw=repeat_a['raw'],return_raw=repeat_b['raw'],
                centroid_displacement_mm=float(np.linalg.norm(delta.mean(axis=0))),
                max_landmark_displacement_mm=float(max(np.linalg.norm(delta,axis=1))))
    result=dict(axis_results=results,combined_holdout=combined_errors,second_elbow_chord=chord_check,second_shoulder_chord=shoulder_chord,
        elbow_bidirectional_repeat=repeat,frame_count=len(keys),max_color_depth_skew_ms=max(p['max_skew_ms'] for p in poses.values()),
        pose_count=len(names),max_within_pose_point_deviation_mm=max(p['frame_spread_mm'] for p in poses.values()),
        max_landmark_translation_disagreement_mm=max_rigid_error)
    (ROOT/'fit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result

if __name__=='__main__':
    result=run()
    for axis,v in result['axis_results'].items():
        print(axis,v['deg_per_raw'],v['raw_at_zero'],v['max_holdout_angle_error_deg'],v['max_holdout_centroid_error_mm'])
    print(result['combined_holdout'])
