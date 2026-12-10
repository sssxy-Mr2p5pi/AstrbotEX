"""Run the frozen station heads on a real ROS wrist capture using its original exposure identifier."""
import argparse
import base64
import hashlib
import json
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
STATION=ROOT.parents[1]/'packages/station'
sys.path.insert(0,str(STATION/'plugins/vision/astrbotex_embedded_yolo_vision_plugin/worker'))
from fixed_wrist import StationDetector
def run(manifest):
    cfg=json.loads((STATION/'deploy/fixed_wrist/workstation.json').read_text())
    cfg['weights_dir']=STATION/'weights';detector=StationDetector(cfg)
    out=manifest.parent/'detections';out.mkdir(exist_ok=True)
    for line in manifest.read_text().splitlines():
        f=json.loads(line);jpeg=(manifest.parent/f['file']).read_bytes()
        if hashlib.sha256(jpeg).hexdigest()!=f['sha256']:raise ValueError('changed wrist JPEG')
        request=dict(jpeg=base64.b64encode(jpeg).decode(),sha256=f['sha256'],identity=dict(camera_id='camera2',source_epoch=f['source_epoch'],stream_id=f['frame'],frame_id=str(f['stamp_ns'])))
        ans=detector.detect(request)
        if (ans['width'],ans['height'])!=(640,480):raise ValueError('unexpected wrist stream')
        (out/(Path(f['file']).stem+'.json')).write_text(json.dumps(ans)+'\n')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('manifest',type=Path);a=p.parse_args();run(a.manifest)
