import json,sys,time
from pathlib import Path
from astrbot_ex.fixed_wrist.empty_route import compact_exposure,EmptyView,WAYPOINTS
from astrbot_ex.fixed_wrist.planner import Planner
p=json.loads(Path('data/profiles/default/jetmax_real.json').read_text())['fixed_wrist']
p=Planner(dict(p,mode='commissioned'))
f=json.loads(Path(sys.argv[1]).read_text())[-1]['frame'];f['validated_exposure']=True
for i in range(4):
    a=time.monotonic();cc=compact_exposure(f);b=time.monotonic()
    v=EmptyView(cc,p);m=v.screws();c=time.monotonic()
    r=p.route(f['raw'],WAYPOINTS[0]);d=time.monotonic()
    print([(y-x)*1000 for x,y in [(a,b),(b,c),(c,d)]],flush=True)
