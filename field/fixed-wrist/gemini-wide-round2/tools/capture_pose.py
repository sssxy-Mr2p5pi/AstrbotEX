"""Capture one settled RGB-D triplet and the Nano joint-state stream spanning it."""
import re
import subprocess
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
OLD = ROOT.parent / 'gemini-turntable-20261208-heodul'
SOCK=Path('/tmp/jm-axis-ssh-sock').read_text().strip()
SSH = ['ssh','-S',SOCK,'-o','ProxyCommand=none','-o','BatchMode=yes','-o','ConnectTimeout=5','jetmax']
ROS = 'source /opt/ros/humble/setup.bash && source ~/astrex/jetmax-joints-20261127/install/setup.bash && export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
def capture(label):
    if not re.fullmatch(r'[A-Za-z0-9_-]+', label):
        raise ValueError('invalid pose label')
    base = (OLD/'nano-dir.txt').read_text().strip()
    dest = base + '/wide-round2/' + label
    folder = ROOT / label
    folder.mkdir(exist_ok=False)
    (folder/'nano-dir.txt').write_text(dest+'\n')
    subprocess.run(SSH+[f'mkdir -p {base}/wide-round2 && mkdir {dest}'],check=True)
    with (folder/'encoder-process.log').open('w') as log:
        sampler = subprocess.Popen(SSH+[f'{ROS} && python3 {base}/sample_joints.py {dest}/states.jsonl 150'],stdout=log,stderr=subprocess.STDOUT)
        try:
            subprocess.run([sys.executable,str(OLD/'static_capture.py'),str(folder)],check=True,timeout=150)
        finally:
            subprocess.run(SSH+[f'touch {dest}/states.stop'],check=True,timeout=10)
            sampler.wait(timeout=12)
            subprocess.run(['scp','-o','ControlPath='+SOCK,'-o','ProxyCommand=none','-o','BatchMode=yes','jetmax:'+dest+'/states.jsonl',str(folder)],check=True,timeout=20)
    if sampler.returncode or len(list((folder/'nano-rgbd').glob('frame-*/capture.json'))) != 3:
        raise RuntimeError('incomplete capture')
if __name__ == '__main__':
    capture(sys.argv[1])
