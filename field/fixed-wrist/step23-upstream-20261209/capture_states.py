import json,time,sys
from pathlib import Path
import rclpy
from jetmax_joint_interfaces.msg import JointState
rclpy.init()
n=rclpy.create_node('step23_verified_timing')
stop=Path(sys.argv[1])
def receive(m):
    t=lambda a:a.sec*10**9+a.nanosec
    print(json.dumps(dict(joint=m.joint,raw=m.position_raw,valid=m.feedback_valid,phase=m.phase,source=m.backend,
                          read_ns=t(m.received_at),header_ns=t(m.published_at),received_ns=time.time_ns(),
                          session=m.session_id,control_enabled=m.control_enabled,configured=m.motion_configured,
                          tolerance=m.tolerance_raw,write_start=m.write_started_ns,write_end=m.write_finished_ns,
                          goal_id=m.goal_id,error=m.error)),flush=True)
for j in ('arm_base','arm_shoulder','arm_elbow','gripper'):
    n.create_subscription(JointState,'/jetmax_hw/'+j+'/state',receive,10)
end=time.monotonic()+100
while time.monotonic()<end and not stop.exists():rclpy.spin_once(n,timeout_sec=.1)
n.destroy_node();rclpy.shutdown()
