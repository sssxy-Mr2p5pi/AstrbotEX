import argparse,json,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from jetmax_joint_interfaces.msg import JointState
def main():
 p=argparse.ArgumentParser();p.add_argument('dest',type=Path);p.add_argument('duration',type=float);a=p.parse_args()
 rclpy.init();node=rclpy.create_node('gemini_calibration_read_encoders')
 with a.dest.open('x',buffering=1) as log:
  def cb(m):
   print(json.dumps({'joint':m.joint,'raw':m.position_raw,'valid':m.feedback_valid,'phase':m.phase,'source':m.backend,'header_ns':m.published_at.sec*10**9+m.published_at.nanosec,'read_ns':m.received_at.sec*10**9+m.received_at.nanosec,'received_ns':time.time_ns(),'goal_id':m.goal_id,'error':m.error}),file=log)
  for j in ('arm_base','arm_shoulder','arm_elbow'):node.create_subscription(JointState,'/jetmax_hw/'+j+'/state',cb,qos_profile_sensor_data)
  end=time.monotonic()+a.duration
  while time.monotonic()<end and not a.dest.with_suffix(".stop").exists():rclpy.spin_once(node,timeout_sec=.1)
 node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
