import json,sys,hashlib,tarfile
from pathlib import Path
import numpy as np
from astrbot_ex.fixed_wrist.empty_route import EmptyView,compact_exposure,check_screw_motion
from astrbot_ex.fixed_wrist.planner import Planner
d=Path(sys.argv[1]);p=Planner(dict(json.loads((d/'route-profile.json').read_text())['fixed_wrist'],mode='commissioned'))
old=json.loads((d/'waypoints/0003-baseline-0.json').read_text());ref=EmptyView(old['frame'],p).screws()
for f in sorted((d/'resumed-route').glob('*-baseline-0.json')):
 row=json.loads(f.read_text());key=row['native_sha256']
 with tarfile.open(d/'resume-native.tar') as t:
  raw=t.extractfile(next(x for x in t if key in x.name)).read()
 assert hashlib.sha256(raw).hexdigest()==key
 b=json.loads(raw);c=compact_exposure(b)
 a=EmptyView(b,p).screws();v=EmptyView(c,p).screws();np.testing.assert_equal(a,v)
 print(f.name,len(ref),check_screw_motion(ref,v,0)*1000)
