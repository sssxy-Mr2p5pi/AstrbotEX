import hashlib,json,sys,tarfile
from pathlib import Path
import numpy as np
from scipy.spatial.distance import cdist
from astrbot_ex.fixed_wrist.empty_route import EmptyView,WAYPOINTS,screw_motion_error
from astrbot_ex.fixed_wrist.planner import Planner
d=Path(sys.argv[1]);profile=json.loads((d/'route-profile.json').read_text())['fixed_wrist'];p=Planner(dict(profile,mode='commissioned'))
orig=json.loads((d/'waypoints/0003-baseline-0.json').read_text())['frame'];ref=EmptyView(orig,p).screws()
s={};out=[];ids=set();last=None
with tarfile.open(d/'completed-native.tar.gz') as tar:
 files={Path(f.name).stem:f for f in tar if f.isfile() and f.name.endswith('.json')}
 for folder,log,indices in [('final-route','final-route-segments.jsonl',(0,1)),('finish-route','finish-segments.jsonl',(2,))]:
  events=list(map(json.loads,(d/log).read_text().splitlines()))
  goals={r['submit']:r for r in events if 'submit' in r}
  for r in events:
   if 'goal_id' in r:
    g=goals[r['goal_id']];assert r['session']==orig['driver'] and r['outcome']=='target_observed' and 0<r['write_started_ns']<=r['write_finished_ns']
    assert abs(g['params']['target_raw']-r['final_raw'])<=(5 if g['joint']=='arm_base' else 7)
    s[r['goal_id']]=[g['joint'],g['params']['target_raw'],r['final_raw']]
  for i in indices:
   samples=[];xyz=[];frames=[]
   rows=[r for r in events if r.get('phase')=='arrival' and r['index']==i];assert len(rows)==3
   for f in sorted((d/folder).glob(f'*-arrival-{i}.json')):
    msg=json.loads(f.read_text());key=msg['native_sha256'];raw=tar.extractfile(files[key]).read();assert hashlib.sha256(raw).hexdigest()==key
    v=json.loads(raw);assert v['identity']==v['depth_key']==msg['frame']['identity'] and v['boot']==orig['boot'] and v['driver']==orig['driver'] and v['exposure_pwm_deg']==10
    stamp=v['identity']['frame_id'];assert stamp not in ids;ids.add(stamp)
    row=next(r for r in rows if r['identity']==v['identity']);assert 0<=row['reply_age_ms']<=1000
    view=EmptyView(v,p);m=view.screws();ix=cdist(ref,m).argmin(axis=1);e=screw_motion_error(ref,m,(view.tcp-WAYPOINTS[i])@view.turn[:3,:3])
    assert abs(e-row['marker_error_m'])<1e-8 and np.linalg.norm(p.checked(row['raw'])-WAYPOINTS[i])<=.008
    xyz.append((view.tcp+m[ix]@view.turn[:3,:3].T)*1000);samples.append(e*1000);frames.append(dict(raw=row['raw'],age_ms=row['reply_age_ms'],native_sha256=key))
   assert len(frames)==3
   cur=np.mean(xyz,axis=0);out.append(dict(z_mm=WAYPOINTS[i][2]*1000,errors_mm=samples,gemini_passed=all(e<=8 for e in samples),frames=frames,mean_screw_dz_mm=None if last is None else float(np.mean((cur-last)[:,2]))));last=cur
health=[json.loads(l) for l in (d/'completion-health.jsonl').read_text().splitlines()];final={r['joint']:r for r in health};assert len(final)==4 and all(r['phase']=='idle' and not r['error'] and r['session']==orig['driver'] for r in final.values())
report=dict(waypoints=out,goals=s,session=orig['driver'],final_raw={j:r['raw'] for j,r in final.items() if j!='gripper'},gripper_last_command_deg=10)
(d/'step3-complete.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False))
