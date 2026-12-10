from pathlib import Path
import json,sys,threading,time
import rclpy
from scripts.fixed_wrist.nano_bridge import NanoCapture
p=json.loads(Path('data/profiles/default/jetmax_real.json').read_text())['fixed_wrist']
rclpy.init();node=rclpy.create_node('stationary_marker_probe')
c=NanoCapture(node,p,Path(sys.argv[1])/'install/jetmax_joint_nodes/share/jetmax_joint_nodes/config/fixed_wrist.yaml')
t=threading.Thread(target=rclpy.spin,args=(node,),daemon=True);t.start()
frames=[];seen={};end=time.monotonic()+40
try:
    while len(frames)<6:
        f=c.next_frame(seen,deadline=end,paired_only=True)
        age=(time.monotonic_ns()-f['captured_ns'])/1e6
        if (0<=age<=1000 and f['device']==p['camera_serial'] and f['depth_key']==f['identity']
                and f['exposure_pwm_deg']==10 and f['raw'] is not None and f['driver']):
            frames.append(dict(frame=f,age_ms=age))
    Path(sys.argv[2]).write_text(json.dumps(frames))
finally:
    rclpy.shutdown();t.join(2);node.destroy_node()
