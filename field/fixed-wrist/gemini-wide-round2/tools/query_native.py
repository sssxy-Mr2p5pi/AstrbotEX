"""Read a native ROS action result by its original UUID without submitting a new Goal."""
import json, sys
import rclpy
from jetmax_joint_interfaces.action import MoveServoRaw
from unique_identifier_msgs.msg import UUID
rclpy.init();n=rclpy.create_node('axis_cal_result_read')
typ=MoveServoRaw.Impl.GetResultService
cli=n.create_client(typ,'/jetmax_hw/arm_base/move/_action/get_result')
if not cli.wait_for_service(timeout_sec=3):raise RuntimeError('no native result service')
req=typ.Request();req.goal_id=UUID(uuid=list(bytes.fromhex(sys.argv[1])));f=cli.call_async(req)
rclpy.spin_until_future_complete(n,f,timeout_sec=5)
if not f.done():raise RuntimeError('no result reply')
s=f.result();print(json.dumps(dict(goal_id=sys.argv[1],status=s.status,result={k:getattr(s.result,k) for k in s.result.get_fields_and_field_types() if isinstance(getattr(s.result,k),(float,bool,int,str))})))
n.destroy_node();rclpy.shutdown()
