import math,time,rclpy
from jetmax_joint_interfaces.msg import JointState
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node=rclpy.create_node("gripper_check_starting_command")
seen=[]
def observe(m):
    stamp=m.published_at.sec*10**9+m.published_at.nanosec
    if (m.phase=="idle" and m.backend=="real" and not m.error and m.control_enabled and m.motion_configured
            and 0<=time.time_ns()-stamp<500_000_000 and m.command_written and m.last_written_deg==75):
        seen.append(stamp)
topic="/jetmax_hw/gripper/state"
node.create_subscription(JointState,topic,observe,qos_profile_sensor_data)
end=time.monotonic()+5
while not seen and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
ok=bool(seen) and node.count_publishers(topic)==1
node.destroy_node();rclpy.shutdown()
if not ok:raise SystemExit("不能确认当前驱动最后一次写入 75°，已停止。")
