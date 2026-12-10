"""Replay the archived slow start and known truncated stall in both directions."""
import json
from pathlib import Path
from jetmax_joint_nodes.session import Operation
from jetmax_joint_nodes.arm_progress import arm_progress

root=Path(__file__).resolve().parent.parent/'pose-20261208-211638'
trial=json.loads((root/'elbow-holdout.json').read_text())
times=next(row for row in json.loads((root/'return-code-audit/board-file-times.json').read_text()) if row['run']=='elbow-holdout')
start=trial['samples'][-1][0]-(times['result_file_mtime_ns']-times['submit_file_mtime_ns'])/1e9
for sign in (-1,1):
    op=Operation('arm_elbow',522-sign*14,4000,1,10)
    op.sent_at,op.origin_raw=100,522
    for time,joint,raw in trial['samples']:
        dt=time-start
        if joint!='arm_elbow' or dt<0: continue
        assert arm_progress(op,522+sign*(raw-522),100+dt,5) is None
        if op.best_progress>=3: break
    assert 3.1<dt<3.4
    print('archived slow start',sign,round(dt,3),'s, write origin estimated from submit')
    history=[json.loads(s) for s in (root/'from600-to550-writes.jsonl').read_text().splitlines()]
    goal=json.loads((root/'from600-to550.json').read_text())['goal_id']
    rows=[r for r in history if r['goal_id']==goal and r['joint']=='arm_elbow' and r['phase']=='executing' and r['written']]
    op=Operation('arm_elbow',597-sign*47,8500,1,10)
    op.sent_at,op.origin_raw=100,597
    for row in rows:
        dt=(row['read_ns']-rows[0]['header_ns'])/1e9
        if dt>0: assert arm_progress(op,597+sign*(row['raw']-597),100+dt,5) is None
    assert arm_progress(op,597,103.61,5)=='No progress after confirmed write'
    print('archived stationary replies',len(rows),'simulated stationary continuation trips guard at 3.61 s')
