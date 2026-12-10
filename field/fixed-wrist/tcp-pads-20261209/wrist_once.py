"""Read one newly published wrist image from the existing ROS camera bridge."""
import hashlib,json,time,sys
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

def capture(path):
    rclpy.init(args=[])
    node=rclpy.create_node('tcp_wrist_snap')
    start=time.time_ns(); data=[]
    def cb(msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        age=time.time_ns()-stamp
        if msg.header.frame_id=='astrex_usb_camera_optical' and stamp>=start and 0<=age<1_000_000_000 and 'jpeg' in msg.format.lower():
            data.append((stamp, bytes(msg.data), age))
    node.create_subscription(CompressedImage,'/camera/color/image_raw/compressed',cb,qos_profile_sensor_data)
    try:
        end=time.monotonic()+7
        while not data and time.monotonic()<end: rclpy.spin_once(node,timeout_sec=.15)
        if not data: raise RuntimeError('No fresh icSpring JPEG from wrist topic')
        t,b,age=data[0]
        path.write_bytes(b)
        info=dict(stamp_ns=t,age_ms=age/1e6,frame='astrex_usb_camera_optical',sha256=hashlib.sha256(b).hexdigest())
        path.with_suffix('.json').write_text(json.dumps(info)+'\n')
        print(json.dumps(info))
    finally:
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__': capture(Path(sys.argv[1]))
