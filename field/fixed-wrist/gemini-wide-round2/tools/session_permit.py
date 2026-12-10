"""Pin a verified idle, disabled EX session after the operator grants exclusive use."""
import json
import pathlib
import sys
import time
import urllib.request
key=(pathlib.Path.home()/'astrex/data/secrets/admin.token').read_text().strip()
def req(path,body=None):
    headers={'Authorization':'Bearer '+key,'Content-Type':'application/json'}
    q=urllib.request.Request('http://127.0.0.1:8765/api/v1/ex/'+path,headers=headers,data=json.dumps(body).encode() if body else None)
    return json.load(urllib.request.urlopen(q,timeout=5))
def idle(a):
    return not (a['goals']['active_goal_id'] or a['goals']['pending_goal_id'] or any(r['held_resources'] for r in a['unresolved']))
def run():
    s=req('decision/status');session=s['ex_session'];a=req('status')['actions']
    if not idle(a) or a['gate_open'] or a['stop']['state']!='proven':raise RuntimeError('control in use')
    evidence=[]
    body=dict(ex_session=session,expected_revision=s['revision'])
    if a['mode']!='disabled':
        evidence.append(req('decision/mode',dict(body,mode='disabled')));time.sleep(1)
    for i in range(24):
        a=req('status')['actions']
        if a['goals']['ex_session']!=session or not idle(a):raise RuntimeError('control session changed')
        if a['mode']=='disabled' and not a['gate_open'] and a['stop']['state']=='proven':
            if not a['blocked']:
                print(json.dumps(dict(session=session,operations=evidence,stop=a['stop'])));return
            if len(evidence)<2 and not any(r.get('operation_type')=='review' for r in evidence):
                ans=req('decision/review-stop',body);evidence.append(dict(ans,operation_type='review'))
        time.sleep(.5)
    raise RuntimeError('exclusive permit unavailable')
if __name__=='__main__':run()
