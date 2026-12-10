"""Run the deployed single-step guard with an additional, continuously checked EX session permit."""
import json
import pathlib
import sys
import threading
import time
import urllib.request
expected=sys.argv.pop(1)
source=sys.argv.pop(1)
token=(pathlib.Path.home()/'astrex/data/secrets/admin.token').read_text().strip()
lock=threading.Lock()
last_good=0.
problem=None
def update():
    global last_good,problem
    q=urllib.request.Request('http://127.0.0.1:8765/api/v1/ex/status',headers={'Authorization':'Bearer '+token})
    r=json.load(urllib.request.urlopen(q,timeout=1))
    a=r['actions']
    good=(a['mode']=='disabled' and not a['gate_open'] and not a['blocked'] and a['stop']['state']=='proven'
          and a['goals']['ex_session']==expected and not a['goals']['active_goal_id'] and not a['goals']['pending_goal_id']
          and not any(v['held_resources'] for v in a['unresolved']) and not r['active_skill'] and not r['active_goal'])
    with lock:
        if not good:problem='EX session or authority changed'
        else:last_good=time.monotonic()
def monitor():
    global problem
    while True:
        try:update()
        except Exception:pass
        time.sleep(.25)
def check():
    with lock:
        if problem or time.monotonic()-last_good>1.5:raise RuntimeError(problem or 'EX permit heartbeat expired')
update();check()
threading.Thread(target=monitor,daemon=True).start()
# Use the installed joint client and all original limits. Its guard runs after every ROS spin.
code=pathlib.Path(source).read_text();needle='def guard():\n'
if code.count(needle)!=1:raise RuntimeError('unknown deployed guard')
code=code.replace(needle,needle+'    check_ex_session()\n')
sys.argv[0]=source
exec(compile(code,source,'exec'),dict(__name__='__main__',check_ex_session=check))
