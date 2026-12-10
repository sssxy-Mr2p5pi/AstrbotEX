import os, signal, subprocess, time
from pathlib import Path
import sys
evidence=Path(sys.argv[1])
remote=Path('/tmp/jetmax-fw-active-sampling').read_text().strip()
dest=(evidence/'nano-dir.txt').read_text().strip()
sock=Path('/tmp/jm-axis-ssh-sock').read_text().strip()
preview=Path('/tmp/jetmax-gemini-preview-3y1nrd4u/compact_view.py')
def command(pid):
    try:return (Path('/proc')/str(pid)/'cmdline').read_bytes().split(b'\0')
    except FileNotFoundError:return []
parents=[int(p.name) for p in Path('/proc').glob('[0-9]*') if os.fsencode(preview) in command(p.name)[:3]]
if len(parents)!=1: raise RuntimeError('preview_parent_changed')
parent=parents[0]
saved=Path.home()/'图片/JetMax/Gemini305-live.jpg'
ssh=['ssh','-o','BatchMode=yes','-o','ConnectTimeout=5','-S',sock,'jetmax']
def remote_cmd(text,timeout=40):return subprocess.run(ssh+[text],timeout=timeout,check=True)
with (evidence/'gemini-window2.log').open('x',buffering=1) as log:
    begin=time.time_ns()
    os.kill(parent,signal.SIGSTOP)
    try:
        children=subprocess.run(['pgrep','-P',str(parent)],stdout=subprocess.PIPE,text=True).stdout.split()
        active=[int(c) for c in children if command(c) and os.path.basename(command(c)[0])==b'ssh' and b'jetmax' in command(c)]
        if len(active)>1: raise RuntimeError('unexpected_preview_children')
        for child in active: os.kill(child,signal.SIGTERM)
        print('preview paused',begin,file=log)
        time.sleep(8)
        with (evidence/'gemini-window2-capture.log').open('w') as caplog:
            proc=subprocess.run(ssh+[f'cd {remote} && export PYTHONPATH=$HOME/astrex/deployment-evidence/gemini305-sdk-20261201-yt8Ebq/sdk:$PWD OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 && timeout 29s ~/astrex/vision/yolo11n/.venv/bin/python -B capture_rgbd.py {dest}/rgbd-home --serial CV2TC510009H --timeout 15'],stdout=caplog,stderr=subprocess.STDOUT,timeout=36)
            print('SDK process exit',proc.returncode,file=log)
    finally:
        os.kill(parent,signal.SIGCONT)
        resumed=time.time_ns()
        print('preview resumed',resumed,file=log)
    end=time.monotonic()+90
    while time.monotonic()<end and saved.stat().st_mtime_ns<=resumed:
        time.sleep(.25)
    print('new preview image after resume',saved.stat().st_mtime_ns>resumed,'mtime_ns',saved.stat().st_mtime_ns,file=log)
    if proc.returncode: sys.exit(proc.returncode)
subprocess.run(['scp','-r','-o','ControlPath='+sock,'jetmax:'+dest+'/rgbd-home',str(evidence/'nano-rgbd')],check=True)
