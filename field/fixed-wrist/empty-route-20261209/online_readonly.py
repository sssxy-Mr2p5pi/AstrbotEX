"""Ten-second read-only inventory of the service that currently owns the bus."""
import json, time
import rclpy
from jetmax_joint_interfaces.msg import JointState
from collections import defaultdict

rclpy.init()
node=rclpy.create_node('step3_readonly_inventory')
names=('arm_base','arm_shoulder','arm_elbow','gripper')
rows=defaultdict(list)
def callback(m):
    row={k:getattr(m,k,None) for k in ('backend','control_enabled','feedback_valid','target_raw','position_raw','phase','error','goal_id','session_id','tolerance_raw','write_started_ns','write_finished_ns')}
    row['read_ns']=m.received_at.sec*10**9+m.received_at.nanosec
    rows[m.joint].append(row)
for j in names:
    node.create_subscription(JointState,'/jetmax_hw/'+j+'/state',callback,10)
end=time.monotonic()+10
while time.monotonic()<end:
    rclpy.spin_once(node,timeout_sec=.05)
result={}
for j in names:
    a=rows[j]; valid=[r for r in a if r['feedback_valid']]
    result[j]=dict(messages=len(a),distinct_reads=len({r['read_ns'] for r in valid}),
                   raw_range=[min(r['position_raw'] for r in valid),max(r['position_raw'] for r in valid)] if valid else None,
                   last=a[-1] if a else None)
print(json.dumps(result,indent=2))
node.destroy_node()
rclpy.shutdown()
