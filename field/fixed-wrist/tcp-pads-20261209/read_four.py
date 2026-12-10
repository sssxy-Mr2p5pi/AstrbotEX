"""Read the four current driver states without sending commands."""
import json
import math
import statistics
import time
import rclpy
from jetmax_joint_interfaces.msg import JointState
from rclpy.qos import qos_profile_sensor_data

axes=('arm_base','arm_shoulder','arm_elbow','gripper')
rclpy.init()
node=rclpy.create_node('tcp_calibration_four_states')
rows={j:[] for j in axes}
def receive(msg):
    stamp=msg.published_at.sec*10**9+msg.published_at.nanosec
    if not 0<=time.time_ns()-stamp<500000000: return
    keys=('joint','phase','backend','goal_id','error','position_raw','feedback_valid','command_written','last_written_deg','control_enabled','motion_configured')
    v={k:getattr(msg,k) for k in keys}
    if not math.isfinite(v['last_written_deg']): v['last_written_deg']=None
    v['stamp_ns']=stamp
    rows[msg.joint].append(v)
for j in axes:
    node.create_subscription(JointState,'/jetmax_hw/'+j+'/state',receive,qos_profile_sensor_data)
t=time.monotonic()
while time.monotonic()-t<4:rclpy.spin_once(node,timeout_sec=.1)
out={}
for j,values in rows.items():
    valid=[v['position_raw'] for v in values if v['feedback_valid']]
    out[j]=dict(count=len(values),publishers=node.count_publishers('/jetmax_hw/'+j+'/state'),latest=values[-1] if values else None,
                range_raw=[min(valid),max(valid)] if valid else None)
print(json.dumps(out,indent=2,allow_nan=False))
node.destroy_node()
rclpy.shutdown()
