#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
label=${1:?wrist survey label}
seconds=${2:?recording duration}
[[ "$label" =~ ^wrist-[a-z0-9-]+$ && "$seconds" =~ ^[0-9]+$ ]] && (( seconds>0 && seconds<=300 )) || exit 2
remote=$(cat B-zero/nano-dir.txt)
remote=${remote%/*}
sock=$(cat /tmp/jm-axis-ssh-sock)
options=(-o BatchMode=yes -o ProxyCommand=none -o "ControlPath=$sock" -o ConnectTimeout=6)
[[ ! -e "$label" ]] || exit 3
mkdir "$label"
ssh "${options[@]}" jetmax "cd $remote && python3 ../check_idle.py && source /opt/ros/humble/setup.bash && source ~/astrex/jetmax-joints-20261127/install/setup.bash && export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && python3 wrist_record.py $remote/$label $seconds"
rsync -a --timeout=40 -e "ssh -o BatchMode=yes -o ProxyCommand=none -o ControlPath=$sock" "jetmax:$remote/$label/" "$label/"
