"""Verify native RGB and depth, and only attach raw positions bracketed by valid stationary encoder samples."""
import os,sys,hashlib,json,base64
from pathlib import Path
import cv2,numpy as np
e=Path(os.environ['E']); materials=Path(os.environ['MATERIAL'])
sys.path.insert(0,str(materials/'packages/nano/gemini'))
from capture_rgbd import factory_align
states=[json.loads(s) for s in (e/'states2.jsonl').read_text().splitlines()]
audit=[]
with (e/'replay-input.jsonl').open('w') as out:
 for folder in sorted((e/'frames2').glob('frame-*')):
  m=json.loads((folder/'capture.json').read_text())
  assert m['serial']=='CV2TC510009H'
  for name in ('rgb.jpg','depth16.png'):
   assert hashlib.sha256((folder/name).read_bytes()).hexdigest()==m['sha256'][name]
  stamp=m['rgb_system_ns'];skew=abs(m['depth_system_ns']-stamp)/1e6
  assert skew<=20
  raw=[]
  for joint in ('arm_base','arm_shoulder','arm_elbow'):
   rows=[s for s in states if s['joint']==joint and s['valid'] and s['phase']=='idle' and not s['error'] and s['source']=='real']
   before=[s for s in rows if s['read_ns']<=stamp];after=[s for s in rows if s['read_ns']>=stamp]
   if not before or not after:raw=None;break
   a,b=before[-1],after[0]
   if b['read_ns']-a['read_ns']>200_000_000 or abs(a['raw']-b['raw'])>5:raw=None;break
   raw.append(float(np.interp(stamp,[a['read_ns'],b['read_ns']],[a['raw'],b['raw']])))
  z=factory_align(cv2.imread(str(folder/'depth16.png'),-1),m['mm_per_count'],m['depth_intrinsics'],m['rgb_intrinsics'],np.array(m['depth_to_rgb']['rotation']),np.array(m['depth_to_rgb']['translation_mm']))
  np.save(folder/'depth_m.npy',z)
  assert hashlib.sha256((folder/'depth_m.npy').read_bytes()).hexdigest()==m['sha256']['depth_m.npy']
  ident=dict(camera_id='camera1',stream_id='gemini305',frame_id=m['frame_key'],source_epoch=m['source_epoch'])
  ok,encoded=cv2.imencode('.png',np.rint(np.nan_to_num(z)*1000).astype(np.uint16));assert ok
  row=dict(identity=ident,origin='replay',device=m['serial'],raw=raw,validated_exposure=False,sha256=m['sha256']['rgb.jpg'],jpeg=base64.b64encode((folder/'rgb.jpg').read_bytes()).decode(),depth_key=ident,depth_png_mm=base64.b64encode(encoded).decode(),intrinsics=m['rgb_intrinsics'],captured_ns=stamp)
  print(json.dumps(row,separators=(',',':')),file=out);audit.append(dict(frame=m['frame_key'],raw=raw,skew_ms=skew,depth_checksum_verified=True))
assert len(audit)==10
(e/'capture-audit.json').write_text(json.dumps(audit,indent=2)+'\n')
cfg=json.loads((Path(os.environ['REPO'])/'deploy/fixed_wrist/workstation.json').read_text());cfg['device']='cpu'
(e/'replay-cpu.json').write_text(json.dumps(cfg))
print('verified',len(audit),'RGB-D pairs')
