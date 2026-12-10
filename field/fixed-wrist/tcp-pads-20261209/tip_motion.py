"""Track front fasteners independently of PWM. These points do not measure the pad gap."""
from pathlib import Path
import json,sys
import cv2 as cv
import numpy as np
from block_face import ROOT,T,rays
ref=cv.imread(str(ROOT/'tcp-object1-as-placed/nano-rgbd/frame-002/rgb.png'))
seeds=[(328,241),(426,196),(416,329)]
def green(im):
    b,g,r=cv.split(im.astype(np.float32))
    return np.clip((g-(b+r)*.5)*3,0,255).astype(np.uint8)
base=green(ref)
def measure(frame):
    im=cv.imread(str(frame/'rgb.png'));g=green(im);z=np.load(frame/'depth_m.npy')*1000
    k=json.loads((frame/'capture.json').read_text())['rgb_intrinsics']
    out=[]
    for x,y in seeds:
        block=base[y-9:y+10,x-9:x+10]
        search=g[y-28:y+29,x-28:x+29]
        _,s,_,(u,v)=cv.minMaxLoc(cv.matchTemplate(search,block,cv.TM_CCOEFF_NORMED))
        if s<.72:raise ValueError('Ambiguous bolt '+str((x,y,s)))
        u=x+u-19;v=y+v-19
        yy,xx=np.mgrid[v-7:v+8,u-7:u+8];rr=(yy-v)**2+(xx-u)**2
        valid=(rr<=49)&(rr>=9)&(g[yy,xx]>20)
        ds=z[yy[valid],xx[valid]];ds=ds[np.isfinite(ds)&(ds>120)&(ds<310)]
        if len(ds)<10:raise ValueError('Unreliable fastener surface')
        point=(rays([[u,v]],k)[0]*(np.median(ds)-3))@T[:3,:3].T+T[:3,3]*1000
        out.append(dict(uv=[u,v],score=s,xyz=point.tolist()))
    relative=np.array(out[1]['xyz'])-out[2]['xyz']
    return dict(bolts=out,tip_screw_span_mm=float(np.linalg.norm(relative)),lateral_span_mm=float(abs(relative[1])),image_span_px=float(np.linalg.norm(np.array(out[1]['uv'])-out[2]['uv'])))
for name in sys.argv[1:]:
    folder=ROOT/name
    rows=[measure(f) for f in sorted((folder/'nano-rgbd').glob('frame-*'))]
    (folder/'tip-motion.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
    print(name,[[p['uv'] for p in r['bolts'][1:]] for r in rows],np.median([r['lateral_span_mm'] for r in rows]).round(1))
