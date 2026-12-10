"""Supervised segmented sweep. Only the base client can submit a Goal."""
import argparse
import fcntl
import subprocess
import time
from capture_pose import ROOT, OLD, SSH, SOCK, ROS, capture
from observe import meanraw, observe, read
from scene_yaw import run as check_heading
OLD_REMOTE=(OLD/'nano-dir.txt').read_text().strip()
REMOTE=OLD_REMOTE+'/wide-round2'
ROUTES={'B':[('home',504),('plus07',532),('back',504),('minus07',472),('minus15',439),('minus22',407),('minus30',376),('minus37',344),('minus45',315),('return',508)],
        'A':[('home',504),('plus07',536),('plus15',569),('plus22',601),('plus30',632),('plus37',664),('plus45',692),('return',500)]}
def call(cmd,timeout=22):
    return subprocess.run(SSH+[cmd],text=True,capture_output=True,check=True,timeout=timeout).stdout
def move(board,tag,step,last,target,bounds):
    key=f'{board}-{tag}-s{step:02d}'; receipt=REMOTE+'/'+key+'.json'
    local=ROOT/(key+'.json'); lo,hi=bounds
    if not lo<=target<=hi or not 8<=abs(target-last)<=22:raise ValueError('segment outside range')
    status=call(f'if test -s {receipt}; then echo done; elif test -e {receipt}.submit; then echo pending; else echo fresh; fi').strip()
    if status=='pending':raise RuntimeError('unreconciled issued goal '+key)
    if status=='fresh':
        session=(ROOT/'exclusive-session.txt').read_text().strip()
        if len(session)!=32 or any(c not in '0123456789abcdef' for c in session):raise ValueError('unregistered EX session')
        try:
            call(f"{ROS} && cd {OLD_REMOTE} && python3 check_idle.py && export JETMAX_RANGE_FIXED='{{\"arm_shoulder\":431,\"arm_elbow\":472}}' && python3 {REMOTE}/guarded_base.py {session} {OLD_REMOTE}/base_step.py arm_base {target} 2000 {lo} {hi} {last} {receipt}",25)
        except subprocess.SubprocessError:
            if call(f'test -s {receipt} && echo yes || true').strip()!='yes':raise
    import json
    for attempt in range(3):
        try:
            archived=call('cat '+receipt,18)
            r=json.loads(archived)
            if 'status' not in r:raise ValueError('incomplete native receipt')
            tmp=local.with_suffix('.tmp')
            tmp.write_text(archived);tmp.replace(local)
            break
        except (subprocess.SubprocessError, ValueError):
            if attempt==2:raise
            time.sleep(1)
    if r['status']!='READBACK_PASS' or r['commanded_raw']!=target or r.get('outcome')!='target_observed':raise ValueError(r.get('error',key))
    print(key,last,'->',target,'observed',r['final']['arm_base'],flush=True)
    return r['final']['arm_base']
def sweep(board,previous,start,stop,bounds):
    last=round(meanraw(read(ROOT/previous/'observations.json')[-1]))
    if start=='return' and (ROOT/(board+'-interlock-state.yaml')).exists():
        import json, statistics, yaml
        status=yaml.safe_load((ROOT/(board+'-interlock-state.yaml')).read_text().split('---')[0])
        stopped=read(ROOT/(board+('-minus45' if board=='B' else '-plus45')+'-s00.json'))
        if status['goal_id']!=stopped['goal_id'] or status['phase']!='idle' or status['stop_state']!='stop_written_unconfirmed' or not status['feedback_valid'] or status['error']:
            raise ValueError('stop state is unresolved')
        states=[json.loads(line) for line in (ROOT/('after-interlock.jsonl' if board=='B' else 'A-after-interlock.jsonl')).read_text().splitlines()]
        if any(not r['valid'] or r['phase']!='idle' or r['error'] for r in states):raise ValueError('invalid recovery feedback')
        for joint in ('arm_base','arm_shoulder','arm_elbow'):
            ss=[r for r in states if r['joint']==joint]
            if len(ss)<60 or max(r['raw'] for r in ss)-min(r['raw'] for r in ss)>3:raise ValueError('unstable axis during stop')
        last=round(statistics.median(r['raw'] for r in states if r['joint']=='arm_base'))
    routes=ROUTES[board]; first=[x[0] for x in routes].index(start)
    for tag,target in routes[first:]:
        step=0
        while abs(target-last)>=8:
            delta=target-last
            n=abs(delta)
            size=min(22,n)
            if n>22 and n-size<8:size=n//2
            new=move(board,tag,step,last,last+(size if delta>0 else -size),bounds)
            if abs(target-new)>=abs(delta):raise ValueError('no progress')
            last=new;step+=1
            if step>32:raise ValueError('segment count')
        time.sleep(3);label=board+'-'+tag
        capture(label);observe(label,None if label=='A-home' else board+'-home' if tag=='return' else previous);previous=label
        last=round(meanraw(read(ROOT/label/'observations.json')[-1]))
        if tag in ('home','return'):check_heading(label)
        if tag==stop:break
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('board',choices=['A','B']);p.add_argument('previous');p.add_argument('start');p.add_argument('stop');p.add_argument('lo',type=int);p.add_argument('hi',type=int)
    a=p.parse_args()
    with (ROOT/'scan.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);sweep(a.board,a.previous,a.start,a.stop,(a.lo,a.hi))
