import json,threading,time,sys
from pathlib import Path
from collections import deque
import base64,hashlib
import rclpy
from scripts.fixed_wrist.nano_bridge import NanoCapture,stamp
from astrbot_ex.fixed_wrist.kinematics import JOINT_NAMES
root=Path(sys.argv[1]);p=json.loads(Path('data/profiles/default/jetmax_real.json').read_text())['fixed_wrist']
rclpy.init(); n=rclpy.create_node('read_only_post_stall')
c=NanoCapture(n,p,root/'install/jetmax_joint_nodes/share/jetmax_joint_nodes/config/fixed_wrist.yaml')
from jetmax_joint_interfaces.msg import JointState
h={name:deque(maxlen=100) for name in JOINT_NAMES}
def add(m):
 if m.backend=='real' and m.feedback_valid and m.joint in h:
  row=(stamp(m.received_at),m.position_raw,m.session_id,m.phase,m.goal_id,m.error)
  if not h[m.joint] or row[0]!=h[m.joint][-1][0]: h[m.joint].append(row)
for name in h: n.create_subscription(JointState,'/jetmax_hw/'+name+'/state',add,10)
t=threading.Thread(target=rclpy.spin,args=(n,),daemon=True);t.start();seen={};rows=[]
try:
 end=time.monotonic()+25
 while len(rows)<6 and time.monotonic()<end:
  time.sleep(.04)
  with c.lock:
   pairs=[q for q in c.colors.get('camera1',[]) if q[0] in c.depth and q[0] in c.info and q[0] not in seen]
   if not pairs:continue
   wall,tick,img,header,epoch=pairs[0];dep=c.depth[wall];intr=c.info[wall]
  age=(time.monotonic_ns()-tick+20_000_000)/1e6
  if not 0<=age<=1000:continue
  f=dict(boot=c.boot,device=p['camera_serial'],intrinsics=intr,jpeg=base64.b64encode(img).decode(),
         sha256=hashlib.sha256(img).hexdigest(),depth_png_mm=c._encode_depth(dep),identity=dict(frame_id=str(wall),source_epoch=epoch,stream_id=header))
  b={}
  for name in h:
   v=list(h[name]);before=[x for x in v if x[0]<=wall];after=[x for x in v if x[0]>=wall]
   if before and after and 0<=after[0][0]-before[-1][0]<=200000000:b[name]=[before[-1],after[0]]
  if len(b)!=3:continue
  seen[wall]=True
  rows.append(dict(frame=f,age_ms=age,brackets=b))
 print("frames",len(rows),"joints",{k:len(v) for k,v in h.items()},"colors",c.last,"depth",len(c.depth),"info",len(c.info),flush=True)
 Path(sys.argv[2]).write_text(json.dumps(rows))
finally:
 rclpy.shutdown();t.join(2);n.destroy_node()
