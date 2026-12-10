"""Run the 10 then 0 degree gripper trial against the native JetMax Action."""
import json
import os
import sys
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from jetmax_joint_interfaces.action import SetGripperAngle
from rclpy.action import ActionClient
from unique_identifier_msgs.msg import UUID


def record(event, **fields):
    print(json.dumps(dict(event=event, nano_monotonic_ns=time.monotonic_ns(),
                          wall_ns=time.time_ns(), **fields)), flush=True)


def wait(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=6)
    if not future.done():
        raise TimeoutError("no reply within 6 s; command outcome unknown")
    return future.result()


def send(node, client, degrees):
    goal = SetGripperAngle.Goal()
    goal.target_deg = float(degrees)
    ident = uuid.uuid4()
    record("submit", target_deg=degrees, goal_id=ident.hex)
    handle = wait(node, client.send_goal_async(goal, goal_uuid=UUID(uuid=list(ident.bytes))))
    record("acknowledgement", target_deg=degrees, accepted=handle.accepted)
    if not handle.accepted:
        return False
    reply = wait(node, handle.get_result_async())
    state = reply.result.final_state
    record("result", target_deg=degrees, outcome=reply.result.outcome,
           status=reply.status, command_written=state.command_written,
           last_written_deg=state.last_written_deg if state.command_written else None)
    return (reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.outcome == "command_written"
            and state.command_written and state.last_written_deg == degrees)


def main():
    rclpy.init()
    node = rclpy.create_node("gripper_direct_trial_" + str(os.getpid()))
    client = ActionClient(node, SetGripperAngle, "/jetmax_hw/gripper/set_angle")
    try:
        if not client.wait_for_server(timeout_sec=5):
            raise RuntimeError("gripper Action server unavailable")
        if not send(node, client, 10):
            return 1
        time.sleep(1)
        return 0 if send(node, client, 0) else 1
    except (TimeoutError, RuntimeError) as exc:
        record("stopped", reason=str(exc))
        return 2
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
