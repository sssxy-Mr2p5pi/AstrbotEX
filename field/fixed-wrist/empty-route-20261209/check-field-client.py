"""Check the staged telemetry adapter without opening a ROS node or a bus."""
from types import SimpleNamespace
from arm_step_guard import ArmStepGuard
def stamp(t):
    n=round((t+1)*1e9)
    return SimpleNamespace(sec=n//10**9,nanosec=n%10**9)
def msg(now,raw,goal='a',session='s',read=None):
    return SimpleNamespace(session_id=session,goal_id=goal,target_raw=530,backend='real',
                           error='',feedback_valid=True,command_written=True,position_raw=raw,
                           received_at=stamp(now if read is None else read),published_at=stamp(now))
for origin in (500,560):
    guard=ArmStepGuard('a',origin,530,4000,0,'s')
    guard.observe(.1,msg(.1,530,goal='old')); assert guard.written is None
    guard.observe(.2,msg(.2,origin));guard.check(3.3,origin)
    step=3 if origin<530 else -3
    guard.observe(3.4,msg(3.4,origin+step))
    guard.observe(3.7,msg(3.7,530,read=3.4))
    assert guard.progress==3 and guard.progress_at==3.4
    guard.observe(3.8,msg(3.8,530,session='other'))
    try: guard.check(3.8,530)
    except RuntimeError as exc: assert 'session changed' in str(exc)
    else: raise AssertionError('foreign session accepted')
print('both directions passed: wrong goal, late start, repeated read and session replacement')
