"""Single operator, explicit closing steps from the measured 75-degree position."""
import contextlib, json, math, os, subprocess, sys, termios, time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from jetmax_joint_interfaces.action import SetGripperAngle
sys.path.insert(0,"/home/jetmax/gripper-control")
from gripper_action import send

def main():
    if not sys.stdin.isatty():
        raise SystemExit("Interactive console required")
    rclpy.init()
    node=rclpy.create_node("gripper_closing_survey")
    client=ActionClient(node,SetGripperAngle,"/jetmax_hw/gripper/set_angle")
    try:
        with open("events.jsonl","x",buffering=1) as log:
            def event(name,**fields):
                print(json.dumps(dict(event=name,wall_ns=time.time_ns(),**fields)),file=log,flush=True)
                os.fsync(log.fileno())
            if not client.wait_for_server(timeout_sec=5):
                raise SystemExit("Gripper server unavailable")
            angle=75
            event("starting_measurement",command_deg=angle,gap_mm=36.0,source="operator")
            print("当前 75°。刚好接触时输入 closed；m 0 也会记录闭合并结束。")
            while True:
                termios.tcflush(sys.stdin.fileno(),termios.TCIFLUSH)
                step=(f"移开量具，键入 {angle+1} 内收 1°；" if angle<90 else "已到 90°；")
                try:
                    answer=input(step+"m 毫米数、closed 或 q：").strip().lower()
                except EOFError:
                    event("operator_stop",last_written_deg=angle);return
                if answer in ("q","stop"):
                    event("operator_stop",last_written_deg=angle);return
                if answer=="closed":
                    event("observed_closed",command_deg=angle,source="operator");return
                if answer.startswith("m "):
                    try:
                        mm=float(answer[2:])
                        if not math.isfinite(mm) or mm<0:raise ValueError()
                    except ValueError:
                        print("请输入非负的毫米数。");continue
                    event("measured_gap",command_deg=angle,gap_mm=mm)
                    if mm==0:
                        event("observed_closed",command_deg=angle,source="operator_zero_gap");return
                    print("已保存净距。");continue
                if angle>=90 or answer!=str(angle+1):
                    print("保持当前档位。");continue
                angle+=1
                subprocess.run([sys.executable,"check_idle.py"],check=True)
                subprocess.run([sys.executable,"check_states.py","writable",f"state-before-{angle}.json"],check=True,stdout=subprocess.DEVNULL)
                event("requested",target_deg=angle)
                with contextlib.redirect_stdout(log):
                    ok=send(node,client,angle)
                os.fsync(log.fileno())
                if not ok:
                    raise SystemExit("Refused or unconfirmed. No further goals.")
                print(f"PWM2 已写入 {angle}°。停手即可量尺。",flush=True)
    finally:
        client.destroy();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":main()
