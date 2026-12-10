"""Read the live icSpring RGB stream and real arm state during a manually arranged calibration."""
import argparse
import hashlib
import uuid
import json
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from jetmax_joint_interfaces.msg import JointState
def run(folder,seconds):
    folder.mkdir(exist_ok=False);rclpy.init();node=rclpy.create_node('wrist_calibration_record')
    epoch=uuid.uuid4().hex;last=-1; index=0
    with (folder/'frames.jsonl').open('x',buffering=1) as frames,(folder/'joint-states.jsonl').open('x',buffering=1) as states:
        def image(m):
            nonlocal index,last
            stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            if stamp<=0 or stamp-last<350_000_000:return
            last=stamp;data=bytes(m.data);name=f'icSpring-{index:04d}.jpg';index+=1
            (folder/name).write_bytes(data)
            frames.write(json.dumps(dict(file=name,source_epoch=epoch,topic='/camera/color/image_raw/compressed',frame=m.header.frame_id,stamp_ns=stamp,recv_ns=time.time_ns(),sha256=hashlib.sha256(data).hexdigest()))+'\n')
        def state(m):
            states.write(json.dumps(dict(joint=m.joint,raw=m.position_raw,at_ns=time.time_ns(),valid=m.feedback_valid,phase=m.phase,goal=m.goal_id))+'\n')
        subs=[node.create_subscription(CompressedImage,'/camera/color/image_raw/compressed',image,qos_profile_sensor_data)]
        subs.extend(node.create_subscription(JointState,'/jetmax_hw/'+j+'/state',state,qos_profile_sensor_data) for j in ('arm_base','arm_shoulder','arm_elbow','gripper'))
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.2)
    node.destroy_node();rclpy.shutdown()
    if not index:raise ValueError('no wrist images')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('seconds',type=int);a=p.parse_args();run(a.folder,a.seconds)
