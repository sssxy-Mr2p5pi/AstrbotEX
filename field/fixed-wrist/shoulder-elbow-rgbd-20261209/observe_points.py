"""Measure the same five gripper screw centres in registered, unrotated Gemini RGB-D."""
from pathlib import Path
import hashlib
import json
import sys

import cv2 as cv
import numpy as np

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT.parent / 'gemini-wide-round2'
sys.path.insert(0, str(SOURCE / 'tools'))
from observe import bracket

BASELINE = ROOT / 'se-baseline-02/nano-rgbd/frame-001'
# First is the proximal silver pivot. The other four are dark circular fasteners.
POINTS = np.array([(316,239), (367,225), (422,246), (421,281), (362,296)])
X0, Y0, X1, Y1 = 291, 205, 439, 312


def green_channel(image):
    b, g, r = cv.split(image.astype('float32'))
    return np.clip(3 * (g - (b+r)/2), 0, 255).astype('uint8')


def locate(image, reference):
    signal = green_channel(image)
    ref = green_channel(reference)
    template = ref[Y0:Y1, X0:X1]
    best = (-1., None, None)
    # The green channel removes most of the desk/background texture.
    for scale in np.arange(.70, 1.71, .025):
        scaled = cv.resize(template, None, fx=scale, fy=scale)
        scores = cv.matchTemplate(signal, scaled, cv.TM_CCOEFF_NORMED)
        _, score, _, origin = cv.minMaxLoc(scores)
        if score > best[0]:
            best = score, origin, scale
    score, origin, scale = best
    if score < .60:
        raise ValueError(f'Gripper template not identifiable: score {score:.3f}')
    positions = []
    for x,y in POINTS:
        prediction = np.array(origin) + scale * (np.array((x,y))-[X0,Y0])
        cx,cy = np.rint(prediction).astype(int)
        half = 9
        mark = cv.resize(ref[y-half:y+half+1,x-half:x+half+1],None,fx=scale,fy=scale)
        radius = 9
        u0 = cx - mark.shape[1]//2 - radius
        v0 = cy - mark.shape[0]//2 - radius
        search = signal[v0:v0+mark.shape[0]+2*radius,u0:u0+mark.shape[1]+2*radius]
        matches = cv.matchTemplate(search,mark,cv.TM_CCOEFF_NORMED)
        _, strength, _, (u,v) = cv.minMaxLoc(matches)
        if strength < .63 or min(u,v)==0 or max(u,v)==2*radius:
            raise ValueError(f'Ambiguous screw {x,y}: local score {strength:.3f}, shift {u-radius,v-radius}')
        # Subpixel maximum along the two template translation axes.
        def shift(a,b,c):
            curvature=a-2*b+c
            return float((a-c)/(2*curvature)) if curvature < -1e-6 else 0.
        dx=shift(matches[v,u-1],matches[v,u],matches[v,u+1])
        dy=shift(matches[v-1,u],matches[v,u],matches[v+1,u])
        positions.append([u0+u+(mark.shape[1]-1)/2+dx,v0+v+(mark.shape[0]-1)/2+dy,strength])
    return score,scale,positions


def sample(folder, reference, transform):
    states = [json.loads(s) for s in (folder/'states.jsonl').read_text().splitlines()]
    frames = []
    for frame in sorted((folder/'nano-rgbd').glob('frame-*')):
        m=json.loads((frame/'capture.json').read_text())
        skew=abs(m['rgb_system_ns']-m['depth_system_ns'])/1e6
        if m['serial']!='CV2TC510009H' or skew>20 or m['depth_space']!='rgb_optical_z_m':
            raise ValueError('Incorrect camera identity, skew or depth convention')
        for name,digest in m['sha256'].items():
            if hashlib.sha256((frame/name).read_bytes()).hexdigest()!=digest:
                raise ValueError(f'Bad digest: {frame/name}')
        enc=bracket(folder,m['rgb_system_ns'])
        bracket(folder,m['depth_system_ns'])
        for timestamp in (m['rgb_system_ns'],m['depth_system_ns']):
            window=[s for s in states if abs(s['header_ns']-timestamp)<150e6]
            if any(not s['valid'] or s['source']!='real' or s['phase']!='idle' or s['error'] for s in window):
                raise ValueError('Invalid encoder state during exposure')
        image=cv.imread(str(frame/'rgb.png'))
        z=np.load(frame/'depth_m.npy')
        score,scale,locations=locate(image,reference)
        rgb=m['rgb_intrinsics']
        K=np.array([[rgb['fx'],0,rgb['cx']],[0,rgb['fy'],rgb['cy']],[0,0,1.]])
        D=np.array(rgb['coeff'])
        green=green_channel(image)
        xyz=[]
        diagnostics=[]
        for x,y,confidence in locations:
            col,row=round(x),round(y)
            radius=max(6,round(8*scale))
            ys,xs=np.mgrid[row-radius:row+radius+1,col-radius:col+radius+1]
            distances=(xs-x)**2+(ys-y)**2
            # Sample the surrounding painted face, clear of the recess in the screw.
            ring=(distances<radius**2)&(distances>(3*scale)**2)&(green[ys,xs]>28)
            values=z[ys[ring],xs[ring]]*1000
            values=values[np.isfinite(values)&(values>=40)&(values<=1000)]
            if len(values)<12: raise ValueError('Insufficient face depth at screw')
            med=float(np.median(values)); mad=float(np.median(abs(values-med)))
            inside=values[abs(values-med)<=max(2.5,3*1.4826*mad)]
            if len(inside)<.65*len(values) or mad>3: raise ValueError('Depth discontinuity at screw')
            axial=float(np.median(inside))-3.0
            direction=cv.undistortPoints(np.array([[[x,y]]]),K,D).ravel()
            camera=np.r_[direction,1.]*axial
            xyz.append((transform[:3,:3]@camera+transform[:3,3]*1000).tolist())
            diagnostics.append(dict(u=x,v=y,confidence=confidence,valid_pixels=len(inside),depth_median_mm=med,depth_mad_mm=mad))
        frames.append(dict(key=m['frame_key'],skew_ms=skew,raw={j:float(np.mean([v for _,v in pairs])) for j,pairs in enc.items()},points_turntable_mm=xyz,template_score=score,points=diagnostics))
    if len(frames)!=3 or len({f['key'] for f in frames})!=3: raise ValueError('Incomplete triplet')
    result=dict(pose=folder.name,frames=frames)
    (folder/'vision.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


if __name__=='__main__':
    cv.setNumThreads(2)
    ref=cv.imread(str(BASELINE/'rgb.png'))
    transform=np.array(json.loads((SOURCE/'axis-candidate.json').read_text())['T_turntable_rgb'])
    for name in sys.argv[1:]:
        out=sample(ROOT/name,ref,transform)
        print(name,[(round(f['template_score'],2),f['raw']) for f in out['frames']],flush=True)
