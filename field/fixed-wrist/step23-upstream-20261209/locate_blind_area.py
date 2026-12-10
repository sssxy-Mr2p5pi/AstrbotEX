"""Identify the offending world-space probes from the actual route geometry rejection."""
import json,sys
from pathlib import Path
import numpy as np
from astrbot_ex.fixed_wrist.empty_route import EmptyView,WAYPOINTS
from astrbot_ex.fixed_wrist.planner import Planner
e=Path(__file__).resolve().parent
packet=json.loads((e/'actual-step3-paired/0001-opening-0.json').read_text())
p=json.loads((e/'route-profile.json').read_text())['fixed_wrist']
planner=Planner(p);view=EmptyView(packet['frame'],planner)
try:
    view.clearance(planner.route(view.raw,WAYPOINTS[0]),opening=True)
except ValueError as exc:
    assert str(exc)=='empty_route_sweep_out_of_view'
    tb=exc.__traceback__
    while tb.tb_next: tb=tb.tb_next
    v=tb.tb_frame.f_locals
    bad=(v['z']<=0)|(v['u']<1)|(v['u']>=v['w']-1)|(v['v']<1)|(v['v']>=v['h']-1)
    pts=v['xyz'][bad]*1000
    o=dict(frame=packet['frame']['identity'],start_raw=view.raw.tolist(),frame_shape=[v['w'],v['h']],
           count=int(bad.sum()),probes_on_first_failing_cross_section=len(bad),
           xyz_min_mm=pts.min(axis=0).round(1).tolist(),xyz_max_mm=pts.max(axis=0).round(1).tolist(),
           example_xyz_mm=pts[len(pts)//2].round(1).tolist(),depth_nonpositive=int((v['z']<=0).sum()))
    (e/'blind-area.json').write_text(json.dumps(o,indent=2)+'\n')
    print(o)
else: raise RuntimeError('could not reproduce real preflight')
