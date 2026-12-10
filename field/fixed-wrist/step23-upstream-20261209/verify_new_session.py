from pathlib import Path
import hashlib,json
e=Path(__file__).resolve().parent
cfg=json.loads((e.parents[1]/'packages/nano/data/profiles/default/jetmax_real.json').read_text())['fixed_wrist']
states=[json.loads(s) for s in (e/'candidate-03-states.jsonl').read_text().splitlines()]
session,={r['session'] for r in states}
assert session and all(r['control_enabled'] and r['configured'] and not r['error'] and r['source']=='real' and r['phase']=='idle' for r in states)
assert len({r['joint'] for r in states})==4
rows=[json.loads(s)['joints'] for s in (e/'probe-ex.jsonl').read_text().splitlines()]
healthy=[x for x in rows if len(x)==4 and all(r.get('session_id')==session and r.get('abi_status')=='fields_valid'
    and r.get('phase')=='idle' and r.get('control_enabled') is True and r.get('motion_configured') is True
    and r.get('write_finished_ns')==0 and r.get('write_started_ns')==0 and not r.get('command_written')
    for r in x.values())]
assert len(healthy)>20
for j in ('arm_base','arm_shoulder','arm_elbow'):
    assert all(x[j]['tolerance_raw']==5 and x[j]['feedback_valid'] is True for x in healthy)
    assert healthy[-1][j]['feedback_seq']>healthy[0][j]['feedback_seq']
assert cfg['driver_config_sha256'] in (e/'live-version.txt').read_text()
data=[]
for f in sorted((e/'candidate-03-preflight/nano-rgbd').glob('frame-*')):
    m=json.loads((f/'capture.json').read_text())
    assert m['serial']==cfg['camera_serial'] and m['depth_space']=='rgb_optical_z_m' and m['stamp_source']=='system'
    for name,h in m['sha256'].items(): assert hashlib.sha256((f/name).read_bytes()).hexdigest()==h
    skew=abs(m['rgb_system_ns']-m['depth_system_ns'])/1e6
    assert skew<=20
    maxspan=0
    for j in ('arm_base','arm_shoulder','arm_elbow','gripper'):
        k='header_ns' if j=='gripper' else 'read_ns'
        hist=sorted((r[k], r['raw']) for r in states if r['joint']==j and (j=='gripper' or r['valid']))
        for t in (m['rgb_system_ns'],m['depth_system_ns']):
            a=max(r for r in hist if r[0]<=t); b=min(r for r in hist if r[0]>=t)
            assert b[0]-a[0]<=200e6 and abs(a[1]-b[1])<=5
            maxspan=max(maxspan,(b[0]-a[0])/1e6)
    data.append(dict(key=m['frame_key'],rgb_depth_skew_ms=skew,max_bracket_ms=maxspan))
assert len({r['key'] for r in data})==3
o=dict(session=session,ex_healthy=len(healthy),ex_snapshots=len(rows),frames=data,driver_sha256=cfg['driver_config_sha256'])
(e/'session-verification.json').write_text(json.dumps(o,indent=2)+'\n')
print(o)
