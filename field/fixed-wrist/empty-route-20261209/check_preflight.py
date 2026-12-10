"""Project the nominal empty route into three registered Gemini depth frames."""
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from astrbot_ex.fixed_wrist.kinematics import JOINT_NAMES
from astrbot_ex.fixed_wrist.planner import Planner

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent / 'gemini-wide-round2/tools'))
from observe import bracket

profile = json.loads(Path(sys.argv[1]).read_text())['fixed_wrist']
# Offline IK only. This copy cannot enable or write to the real driver.
planner = Planner(dict(profile, capture_timing_verified=True))
folder = here / 'route-preflight-01'
transform = np.array(profile['T_turntable_rgb'])
result = []
volume_margins = []
for frame in sorted((folder / 'nano-rgbd').glob('frame-*')):
    meta = json.loads((frame / 'capture.json').read_text())
    assert meta['depth_space'] == 'rgb_optical_z_m' and meta['serial'] == profile['camera_serial']
    for name, checksum in meta['sha256'].items():
        assert hashlib.sha256((frame / name).read_bytes()).hexdigest() == checksum
    skew = abs(meta['depth_system_ns'] - meta['rgb_system_ns']) / 1e6
    assert skew <= 20
    enc = [bracket(folder, meta[k]) for k in ('rgb_system_ns', 'depth_system_ns')]
    raw = np.array([np.median([v for e in enc for _,v in e[j]]) for j in JOINT_NAMES])
    raw = np.rint(raw).astype(int)
    rgb = cv2.imread(str(frame / 'rgb.png'))
    depth = np.load(frame / 'depth_m.npy') - profile['depth_bias_m']
    k = meta['rgb_intrinsics']
    intr = np.array([[k['fx'],0,k['cx']], [0,k['fy'],k['cy']], [0,0,1]])
    coeff = np.array(k['coeff'])
    # Desk frame rotates into the camera's turntable frame using the exposure's yaw.
    yaw = (raw[0] - planner.zero[0]) / planner.scale[0]
    rot = np.array([[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]])
    def pixels(xyz):
        cam = (np.atleast_2d(xyz) @ rot - transform[:3,3]) @ transform[:3,:3]
        uv = cv2.projectPoints(cam, np.zeros(3), np.zeros(3), intr, coeff)[0][:,0]
        return cam, np.rint(uv).astype(int)
    def probe(xyz):
        cam, uv = pixels(xyz)
        samples = []
        for z,(u,v) in zip(cam[:,2],uv):
            if not (1 <= u < depth.shape[1]-1 and 1 <= v < depth.shape[0]-1 and z > 0):
                samples.append(None)
                continue
            values = depth[v-1:v+2,u-1:u+2].ravel()
            values = values[np.isfinite(values)]
            samples.append(round(float(np.median(values)-z)*1000,1) if len(values)>=5 else None)
        return samples
    start = raw.copy()
    # Use one stationary median for the shared 3-D grid. Use each exposure's
    # actual yaw above for optical projection; also verify its own initial route.
    planner.route(raw, [.2,0,.11])
    raw = np.array([504,324,536])
    routes, swept = [], []
    for z in (.110,.058,.088):
        xyz = [.2,0,z]
        segments = planner.route(raw, xyz)
        routes.append(dict(xyz=xyz, segments=segments))
        for port,goal in segments:
            i = JOINT_NAMES.index(port.removesuffix('_move'))
            target = goal['target_raw']
            for tick in range(int(raw[i]),target,1 if target>raw[i] else -1):
                raw[i] = tick
                swept.append(planner.checked(raw))
            raw[i] = target
        swept.append(planner.checked(raw))
    # Optical visibility of the TCP centreline is necessary, but on its own
    # cannot establish visibility of all the links or even the swept fingers.
    samples = probe(swept)
    # Samples inside the 152 mm opening test whether the future space between
    # the fingers can be seen, including either finger edge at full opening.
    # An occluding return alone does not identify an obstacle.
    probes = np.asarray(swept)[:,None,:] + np.array(
        [[0,y,z] for y in (-.076,-.038,0,.038,.076) for z in (-.012,0,.012)])
    gap_visibility = probe(probes.reshape(-1,3))
    # On the first pose test the two pad edges separately at the TCP height.
    volume_margins.append(np.array(gap_visibility,dtype=float))
    edges = probe(planner.tcp(start) + np.array([[0,-.076,0],[0,.076,0]]))
    plane = profile['table_plane']
    grid = np.array([[x,y,-(plane[0]*x+plane[1]*y+plane[3])/plane[2]]
                     for x in np.arange(.17,.261,.01) for y in np.arange(-.075,.076,.015)])
    dz = probe(grid)
    mask = np.isfinite(depth)
    v,u = np.nonzero(mask)
    uv = np.column_stack([u,v]).astype(float)
    rays = cv2.undistortPoints(uv[:,None],intr,coeff)[:,0]
    xyz = (np.column_stack([rays,np.ones(len(u))])*depth[v,u,None] @ transform[:3,:3].T + transform[:3,3]) @ rot.T
    green = rgb[v,u,1].astype(float) - (rgb[v,u,0].astype(float) + rgb[v,u,2]) / 2 > 16
    tcp = planner.tcp(start)
    tool = green & (np.abs(xyz[:,0]-tcp[0]) < .05) & (np.abs(xyz[:,1]-tcp[1]) < .10) & (xyz[:,2]<tcp[2]+.065)
    heights = (xyz[tool] @ np.asarray(plane[:3]) + plane[3])*1000
    result.append(dict(key=meta['frame_key'],skew_ms=skew,raw=start.tolist(),routes=routes,
                       swept_tcp_samples=len(samples),unobserved_tcp=sum(v is None for v in samples),
                       occluded_tcp=sum(v is not None and v < -8 for v in samples),
                       desk_samples=len(dz),desk_within_8mm_line_of_sight=sum(v is not None and abs(v)<=8 for v in dz),
                       visible_tool_height_p01_mm=round(float(np.percentile(heights,1)),1) if len(heights)>=50 else None,
                       visible_tool_pixels=int(tool.sum()),open_edges_at_start_margin_mm=edges,
                       open_volume_sample_count=len(gap_visibility),
                       open_volume_unknown=sum(v is None for v in gap_visibility),
                       open_volume_foreground=sum(v is not None and v < -8 for v in gap_visibility)))
assert len(result)==3 and len({r['key'] for r in result})==3
(here/'preflight.json').write_text(json.dumps(result,indent=2)+'\n')
for r in result: print({k:v for k,v in r.items() if k!='routes'})
print(result[-1]['routes'])

margins = np.array(volume_margins)
missing = np.all(~np.isfinite(margins),axis=0)
foreground = np.all(~np.isfinite(margins)|(margins < -8),axis=0) & ~missing
out = dict(shared_start_raw=[504,324,536], projections_per_view=margins.shape[1],
           missing_all_three=int(sum(missing)), only_foreground_or_missing=int(sum(foreground)),
           note="重复采样点按规划路径次序计数。前景可包含机械臂本身。")
(here/'three-view-coverage.json').write_text(json.dumps(out,indent=2,ensure_ascii=False)+'\n')
