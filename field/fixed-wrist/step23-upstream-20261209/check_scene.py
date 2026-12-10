"""Replay current Gemini geometry against each sequential axis order, without ROS."""
import base64
import hashlib
import itertools
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from astrbot_ex.fixed_wrist.empty_route import EmptyView, WAYPOINTS
from astrbot_ex.fixed_wrist.kinematics import JOINT_NAMES
from astrbot_ex.fixed_wrist.planner import Planner

root = Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent/'gemini-wide-round2/tools'))
from observe import bracket
profile = json.loads(Path(sys.argv[1]).read_text())['fixed_wrist']
planner = Planner(dict(profile, capture_timing_verified=True))  # geometry replay only
folder = root/'upstream-preflight-01'
evidence = []
for path in sorted((folder/'nano-rgbd').glob('frame-*')):
    m = json.loads((path/'capture.json').read_text())
    assert m['serial']==profile['camera_serial'] and m['depth_space']=='rgb_optical_z_m'
    skew = abs(m['rgb_system_ns']-m['depth_system_ns'])/1e6
    assert skew <= 20
    for filename,sha in m['sha256'].items():
        assert hashlib.sha256((path/filename).read_bytes()).hexdigest()==sha
    endpoints = [bracket(folder,m[k]) for k in ('rgb_system_ns','depth_system_ns')]
    raw = [np.median([v for e in endpoints for _,v in e[j]]) for j in JOINT_NAMES]
    ident = dict(camera_id='camera1',frame_id=m['frame_key'],source_epoch=m['source_epoch'])
    z = np.load(path/'depth_m.npy')
    depth = np.rint(np.nan_to_num(z)*1000).astype(np.uint16)
    frame = dict(device=m['serial'],identity=ident,depth_key=ident,validated_exposure=True,
                 raw=raw,intrinsics=m['rgb_intrinsics'],jpeg=base64.b64encode((path/'rgb.jpg').read_bytes()),
                 depth_png_mm=base64.b64encode(cv2.imencode('.png',depth)[1]))
    view = EmptyView(frame,planner)
    route = planner.route(raw,WAYPOINTS[0])
    def gate(segments,opening):
        try:
            state=np.asarray(raw,dtype=float)
            for port, goal in segments:
                j=JOINT_NAMES.index(port.removesuffix('_move'))
                for tick in np.linspace(state[j],goal['target_raw'],max(2,int(np.ceil(abs(goal['target_raw']-state[j])))+1)):
                    state[j]=tick
                    planner.checked(state)
            view.clearance(segments,opening=opening)
            return 'pass'
        except ValueError as err:
            return str(err)
    row = dict(frame=m['frame_key'],raw=raw,skew_ms=skew,
               open_only=gate([],True),orders=[dict(order=[s[0] for s in seq],result=gate(seq,True))
               for seq in itertools.permutations(route)])
    try: row['markers']=len(view.screws())
    except ValueError as err: row['markers']=str(err)
    evidence.append(row)
assert len({r['frame'] for r in evidence})==3
(root/'fresh-optical.json').write_text(json.dumps(evidence,indent=2)+'\n')
for r in evidence:
    print(r['raw'],r['skew_ms'],r['markers'],r['open_only'],[(x['order'],x['result']) for x in r['orders']])
