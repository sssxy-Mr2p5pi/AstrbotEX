import hashlib,time,threading,tempfile
from pathlib import Path
from unittest.mock import patch
from scripts.fixed_wrist.nano_bridge import NanoCapture
with tempfile.TemporaryDirectory() as temp:
    f=Path(temp)/'driver';f.write_bytes(b'profile')
    c=NanoCapture.__new__(NanoCapture)
    c.lock=threading.Condition()
    c.epochs={'camera1':'epoch'}
    c.boot='fake-host'
    c.driver_config=f
    c.p=dict(settle_raw=5,base_header_frame='rgb',camera_serial='dev',capture_timing_verified=True,
             driver_config_sha256=hashlib.sha256(f.read_bytes()).hexdigest())
    c.colors={'camera1':[(123,time.monotonic_ns()-210000000,b'jpeg','rgb','epoch')]}
    c.depth={};c.info={123:{'fx':1}}
    c.pose=lambda wall: ([500]*3,'driver')
    c.exposure_pwm=lambda wall,session:(10,False)
    with patch('scripts.fixed_wrist.nano_bridge.rclpy.ok',return_value=True):
        row=c.next_frame({})
        assert not row['validated_exposure'] and row['depth_key'] is None
        seen={}
        try:c.next_frame(seen,deadline=time.monotonic()+.04,paired_only=True)
        except TimeoutError:pass
        else:raise AssertionError('unpaired frame delivered')
        assert not seen
        c.depth[123]='depth'
        row=c.next_frame(seen,deadline=time.monotonic()+.1,paired_only=True)
        assert row['validated_exposure'] and row['identity']==row['depth_key']
print('passed: unpaired diagnostic, timeout without consuming exposure, verified late-arriving depth')
