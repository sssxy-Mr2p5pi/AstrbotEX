"""Send one explicitly requested calibration angle through the running native gripper driver."""
import sys,os,math,time,json
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from jetmax_joint_interfaces.msg import JointState
from jetmax_joint_interfaces.action import SetGripperAngle
sys.path.insert(0,os.path.expanduser('~/gripper-control'))
from gripper_action import send
angle=int(sys.argv[1])
previous=None if sys.argv[2]=='initial' else int(sys.argv[2])
if not 45<=angle<=75 or (previous is None and angle!=45) or (previous is not None and not 0<angle-previous<=4):
    raise SystemExit('Angle outside this one-step closure')
rclpy.init()
node=rclpy.create_node('tcp_object_one_pwm_'+str(os.getpid()))
joints=('arm_base','arm_shoulder','arm_elbow','gripper')
rows={j:[] for j in joints}
def cb(m):
    now=time.time_ns();pub=m.published_at.sec*10**9+m.published_at.nanosec
    rows[m.joint].append((now,pub,m))
for j in joints:
    node.create_subscription(JointState,'/jetmax_hw/'+j+'/state',cb,qos_profile_sensor_data)
client=ActionClient(node,SetGripperAngle,'/jetmax_hw/gripper/set_angle')
try:
    t=time.monotonic()
    while time.monotonic()-t<1.5:rclpy.spin_once(node,timeout_sec=.04)
    for j,seen in rows.items():
        if len(seen)<5 or node.count_publishers('/jetmax_hw/'+j+'/state')!=1:raise SystemExit('Missing state '+j)
        tail=seen[-6:]
        if time.time_ns()-tail[-1][1]>250000000: raise SystemExit('Stale '+j)
        if any(m.backend!='real' or m.phase!='idle' or m.error or not 0<=wall-pub<250000000 for wall,pub,m in tail): raise SystemExit('Non-idle or invalid '+j)
        if j!='gripper' and (not all(m.feedback_valid for _,_,m in tail) or max(m.position_raw for _,_,m in tail)-min(m.position_raw for _,_,m in tail)>6): raise SystemExit('Unstable '+j)
    m=rows['gripper'][-1][2]
    if not m.control_enabled or not m.motion_configured: raise SystemExit('Gripper controller disabled')
    if previous is not None and (not m.command_written or m.last_written_deg!=previous):raise SystemExit('Unexpected prior PWM write')
    if not client.wait_for_server(timeout_sec=4):raise SystemExit('No Action server')
    if not send(node,client,angle): raise SystemExit('Write failed or unconfirmed')
finally:
    client.destroy();node.destroy_node();rclpy.shutdown()
