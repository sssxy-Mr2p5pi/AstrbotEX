#!/bin/bash
set -eo pipefail
here=$(cd -- "$(dirname "$0")" && pwd -P)
cd "$here"
svc=astrex-jetmax-joints-readonly.service
unit=jetmax-${here##*/}
proj=/home/jetmax/astrex/jetmax-joints-20261127
cfg="$proj/src/jetmax_joint_nodes/config/real.yaml"
source /opt/ros/humble/setup.bash
source "$proj/install/setup.bash"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$proj/deps:$PYTHONPATH"
if [[ $# == 0 ]]; then
    [[ ! -e attempted ]] || { echo "Already attempted. See $here/events.jsonl"; exit 1; }
    /usr/bin/python3 check_idle.py
    export ROS_DOMAIN_ID=0
    /usr/bin/python3 check_states.py restored before.json
    /usr/bin/python3 check_start.py
    systemctl is-active --quiet "$svc"
    pid=$(systemctl show "$svc" -p MainPID --value)
    tr '\0' '\n' < "/proc/$pid/cmdline" | grep -Fxq -- "$cfg"
    tr '\0' '\n' < "/proc/$pid/cmdline" | grep -Fxq -- '--enable-control'
    sha256sum -c --quiet trial.sha256
    echo "已进入逐度内收标定。移开手和卡尺后，在提示处键入 76 才会发出第一步。"
    sudo /usr/bin/systemd-run --quiet --pty --wait --collect --unit="$unit" \
      --property=User=jetmax --property=RuntimeMaxSec=30min --property=TimeoutStopSec=8s \
      --property="Conflicts=$svc" --property="After=$svc" \
      --property="ExecStartPre=+/usr/bin/setfacl -m u:jetmax:rw /dev/gpiochip0 /tmp/jetmax-uart-3f8deea0d6b6a2c7.lock" \
      --property="ExecStopPost=+/usr/bin/systemctl --no-block start $svc" \
      /bin/bash "$here/run-trial.sh" --isolated || trial_rc=$?
    for i in {1..40}; do systemctl is-active --quiet "$svc" && break; sleep .25; done
    systemctl is-active --quiet "$svc" || sudo /usr/bin/systemctl start "$svc"
    /usr/bin/python3 check_states.py restored restored.json
    if [[ -f events.jsonl ]]; then cat events.jsonl; fi
    exit "${trial_rc:-0}"
fi
[[ $# == 1 && $1 == --isolated && $(id -un) == jetmax && -n ${INVOCATION_ID:-} ]]
[[ -t 0 && -t 1 ]] || { echo "Interactive Nano terminal required"; exit 1; }
[[ $(systemctl show "$svc" -p ActiveState --value) == inactive ]]
sha256sum -c --quiet trial.sha256
export ROS_DOMAIN_ID=87
"$proj/install/jetmax_joint_nodes/lib/jetmax_joint_nodes/joint_nodes" \
    --backend real --config "$here/gripper-only.yaml" --enable-control > node.log 2>&1 &
node_pid=$!
trap 'kill -TERM "$node_pid" 2>/dev/null || true; wait "$node_pid" 2>/dev/null || true' EXIT
/usr/bin/python3 check_states.py writable writable.json
kill -0 "$node_pid"
/usr/bin/python3 check_idle.py
mkdir attempted
/usr/bin/python3 -u walk.py
