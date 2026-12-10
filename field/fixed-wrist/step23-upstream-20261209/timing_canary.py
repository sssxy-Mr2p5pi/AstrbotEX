"""Read only. Check delivery latency, physical session and gripper-state brackets before route staging."""
import hashlib,json,sys,threading,time
from pathlib import Path
import rclpy
from scripts.fixed_wrist.nano_bridge import NanoCapture
r=Path(sys.argv[1]); base=Path(sys.argv[2]); out=Path(sys.argv[3])
cfg=json.loads((base/'data/profiles/default/jetmax_real.json').read_text())
p=cfg['fixed_wrist']
driver=r/'install/jetmax_joint_nodes/share/jetmax_joint_nodes/config/fixed_wrist.yaml'
assert hashlib.sha256(driver.read_bytes()).hexdigest()==p['driver_config_sha256']
rclpy.init(); n=rclpy.create_node('step23_optical_clock_probe'); capture=NanoCapture(n,p,driver)
t=threading.Thread(target=rclpy.spin,args=(n,),daemon=True);t.start()
def status():
    while rclpy.ok():
        time.sleep(3)
        with capture.lock:
            now=time.time_ns()
            print("topics",[(k,n.count_publishers(p[k])) for k in ('base_rgb_topic','base_info_topic','aligned_depth_topic')], "latest ages ms", {k:(now-stamp)/1e6 for k,stamp in capture.last.items()}, "depth count",len(capture.depth),"info count",len(capture.info),"joints",{k:len(h) for k,h in capture.joints.items()}, "gripper",list(capture.gripper)[-1:], flush=True)
threading.Thread(target=status,daemon=True).start()
frames=[];seen={};deadline=time.monotonic()+30
try:
    while len(frames)<3 and time.monotonic()<deadline:
        f=capture.next_frame(seen,deadline=deadline)
        age=(time.monotonic_ns()-f['captured_ns'])/1e6
        if len(seen)>0 and len(frames)==0 and not globals().get('reported'):
            print('first candidate',f['driver'],f['raw'],f['exposure_pwm_unwritten'],f['depth_key']==f['identity'],bool(f['intrinsics']),age,flush=True); reported=True
        if (f['driver']!=sys.argv[4] or f['device']!=p['camera_serial'] or f['raw'] is None or
            f['depth_key']!=f['identity'] or not f['depth_png_mm'] or not f['intrinsics'] or not 0<=age<=1000 or
            not(f.get('exposure_pwm_unwritten') or f.get('exposure_pwm_deg') is not None)): continue
        frames.append(dict(identity=f['identity'],driver=f['driver'],age_ms=age,raw=f['raw']))
finally:
    rclpy.shutdown();t.join(2);n.destroy_node()
assert len({f['identity']['frame_id'] for f in frames})==3
out.write_text(json.dumps(frames,indent=2)+'\n')
