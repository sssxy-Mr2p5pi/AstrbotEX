from pathlib import Path
import sys,time,json,threading,rclpy
from scripts.fixed_wrist.nano_bridge import NanoCapture
p=json.loads(Path('data/profiles/default/jetmax_real.json').read_text())['fixed_wrist']
rclpy.init();n=rclpy.create_node('step3_monitor_validation')
c=NanoCapture(n,p,Path(sys.argv[1])/'install/jetmax_joint_nodes/share/jetmax_joint_nodes/config/fixed_wrist.yaml')
t=threading.Thread(target=rclpy.spin,args=(n,),daemon=True);t.start()
rows=[]; histories={};start=time.monotonic()
while time.monotonic()-start<26:
    with c.lock:
        last=c.last.get('camera1')
        if last and time.monotonic()-start>2:
            rows.append([round(time.monotonic()-start,3),round((time.time_ns()-last)/1e6,1),c.epochs['camera1'],last])
        for j,m in c.latest_joint_state.items():
            histories.setdefault(j,[]).append([m.phase,m.position_raw,m.feedback_valid,m.goal_id,m.stop_state,m.last_written_deg if j=='gripper' else None])
    time.sleep(.025)
rclpy.shutdown();t.join(2);n.destroy_node()
print(json.dumps(dict(rows=rows,joints={k:dict(last=v[-1],min=min(a[1] for a in v),max=max(a[1] for a in v),phases=sorted({a[0] for a in v})) for k,v in histories.items()})))
