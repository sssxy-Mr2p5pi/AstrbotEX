"""Station-side calibration series. Each issued hardware goal is fenced on the Nano."""
import json, os, shlex, subprocess, sys, time
from pathlib import Path
d=Path(__file__).resolve().parent; remote=(d/'nano-dir.txt').read_text().strip()
sock=Path('/tmp/jm-axis-ssh-sock').read_text().strip()
ssh=['ssh','-T','-o','BatchMode=yes','-o','ProxyCommand=none','-o','ConnectTimeout=5','-S',sock,'jetmax']
scp=['scp','-q','-o','BatchMode=yes','-o','ProxyCommand=none','-o','ConnectTimeout=5','-o','ControlPath='+sock]
env='source /opt/ros/humble/setup.bash && source ~/astrex/jetmax-joints-20261127/install/setup.bash && export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
nominal_home=503
poses=[(-16,'holdout-L'),(-32,'fit-L1'),(-48,'fit-L2'),(-32,None),(-16,None),(0,None),(16,'holdout-R'),(32,'fit-R1'),(48,'fit-R2'),(32,None),(16,None),(0,'return-home')]
import fcntl
lock=(d/'station.lock').open('a');fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
state_file='scan-states-'+str(time.time_ns())
def run(command,tm=20):
 return subprocess.run(ssh+[command],check=True,timeout=tm,capture_output=True,text=True).stdout
def pull(name):
 for attempt in range(4):
  try: subprocess.run(scp+['jetmax:'+remote+'/'+name,str(d/name)],timeout=40,check=True);return
  except subprocess.SubprocessError:
   if attempt==3:raise
   time.sleep(1)
samps=subprocess.Popen(ssh+[env+" && python3 "+remote+"/sample_joints.py "+remote+"/"+state_file+".jsonl 1100"],stdout=subprocess.DEVNULL)
try:
 last=503
 for i,(offset,pose) in enumerate(poses,1):
    target=nominal_home+offset
    if not (455<=target<=551 and 8<=abs(target-last)<=23):raise RuntimeError('unexpected step')
    receipt=f'move-{i:02d}.json';file=remote+'/'+receipt
    print('step',i,'target',target,pose,flush=True)
    command=env+" && cd "+shlex.quote(remote)+" && python3 check_idle.py && export JETMAX_RANGE_FIXED="+shlex.quote(json.dumps(dict(arm_shoulder=431,arm_elbow=472)))+f" && test ! -e {receipt}.submit && python3 base_step.py arm_base {target} 2000 450 556 {last} {receipt}"
    existing=run("cd "+shlex.quote(remote)+"; if test -s "+receipt+"; then echo receipt; elif test -e "+receipt+".submit; then echo pending; else echo fresh; fi").strip()
    if existing=="pending":raise RuntimeError("Native goal lacks terminal evidence")
    if existing=="fresh":print(run(command,25),flush=True)
    pull(receipt)
    info=json.loads((d/receipt).read_text())
    if info['status']!='READBACK_PASS':raise RuntimeError('base action not confirmed')
    last=info['final']['arm_base']
    if pose:
        time.sleep(3.0)
        dest=d/pose
        if (dest/'nano-rgbd/frame-003/capture.json').is_file():continue
        dest.mkdir(exist_ok=True)
        run('mkdir -p '+shlex.quote(remote+'/'+pose))
        (dest/'nano-dir.txt').write_text(remote+'/'+pose)
        rgb=remote+'/'+pose+'/rgbd-home'
        def remote_complete():
            return run('if test -s '+shlex.quote(rgb+'/frame-003/capture.json')+'; then echo yes; fi').strip()=='yes'
        if not remote_complete():
            try:subprocess.run([sys.executable,str(d/'static_capture.py'),str(dest)],check=True,timeout=145)
            except subprocess.SubprocessError:
                if not remote_complete():raise
        if not (dest/'nano-rgbd/frame-003/capture.json').is_file():
            subprocess.run(['rsync','-a','--timeout=25','-e','ssh -o BatchMode=yes -o ProxyCommand=none -o ConnectTimeout=6','jetmax:'+rgb+'/',str(dest/'nano-rgbd')+'/'],check=True,timeout=70)

        if any(not (dest/'nano-rgbd'/f'frame-{j:03d}'/'capture.json').exists() for j in range(1,4)):raise RuntimeError('incomplete RGB-D pose')
        print('captured',pose,flush=True)
finally:
 try:
    run('touch '+shlex.quote(remote+'/'+state_file+'.stop'))
    samps.wait(8)
 except subprocess.SubprocessError:samps.terminate()
 pull(state_file+'.jsonl')
