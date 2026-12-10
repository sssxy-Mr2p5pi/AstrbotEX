"""Apply the station's optical gate to the actual preflight triplet, with no transport."""
import base64
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from astrbot_ex.fixed_wrist.planner import Planner
from astrbot_ex.fixed_wrist.empty_route import WAYPOINTS, EmptyView

root=Path(__file__).resolve().parent
p=json.loads(Path(sys.argv[1]).read_text())['fixed_wrist']
planner=Planner(dict(p,capture_timing_verified=True))
out=[]
for src, row in zip(sorted((root/'route-preflight-01/nano-rgbd').glob('frame-*')),json.loads((root/'preflight.json').read_text())):
    m=json.loads((src/'capture.json').read_text())
    assert m['frame_key']==row['key']
    z=np.load(src/'depth_m.npy')
    mm=np.rint(np.nan_to_num(z)*1000).astype(np.uint16)
    id=dict(camera_id='camera1',source_epoch=m['source_epoch'],frame_id=m['frame_key'])
    f=dict(identity=id,depth_key=id,device=m['serial'],intrinsics=m['rgb_intrinsics'],
           raw=row['raw'],validated_exposure=True, # replay with clock/session prerequisites assumed for geometry only
           jpeg=base64.b64encode((src/'rgb.jpg').read_bytes()),
           depth_png_mm=base64.b64encode(cv2.imencode('.png',mm)[1]))
    view=EmptyView(f,planner)
    record=dict(frame=m['frame_key'])
    try: record['potential_markers']=view.screws().tolist()
    except ValueError as exc: record['marker_error']=str(exc)
    try: view.clearance(planner.route(view.raw,WAYPOINTS[0]),opening=True)
    except ValueError as exc: record['clearance_error']=str(exc)
    out.append(record)
(root/'optical-gate.json').write_text(json.dumps(out,indent=2)+'\n')
print([(r.get('clearance_error'),len(r.get('potential_markers',[]))) for r in out])
