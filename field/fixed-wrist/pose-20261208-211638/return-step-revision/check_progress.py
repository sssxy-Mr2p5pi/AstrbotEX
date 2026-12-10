"""Offline checks, including the archived slow-start return."""
import json
from pathlib import Path
from types import SimpleNamespace
from elbow_return_guard import ElbowReturnGuard

def stamp(t):
    ns = 10**9 + round(t * 10**9)
    return SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)

def state(t, raw, goal='goal', written=True, read=None):
    return SimpleNamespace(goal_id=goal, command_written=written, target_raw=508,
                           backend='real', feedback_valid=True, error='', position_raw=raw,
                           received_at=stamp(t if read is None else read), published_at=stamp(t))

def rejected(g, t, raw, reason):
    try:
        g.check(t, raw)
    except RuntimeError as exc:
        assert reason in str(exc)
    else:
        raise AssertionError(reason)

def fresh():
    return ElbowReturnGuard('goal', 522, 508, 4000, 0)

g = fresh()
g.observe(.1, state(.1, 516, goal='old'))
g.observe(.2, state(.2, 516, written=False))
assert g.written is None
rejected(g, 1.31, 522, 'confirmation')

g = fresh()
g.observe(1., state(1., 516, read=.9))
assert g.progress == 0
g.check(4.59, 522)
rejected(g, 4.61, 522, 'did not start')

g = fresh()
g.observe(0, state(0, 522))
g.observe(3.2, state(3.2, 519))
g.observe(4.4, state(4.4, 516, read=3.2))
assert g.progress == 3
rejected(g, 4.51, 519, 'stopped progressing')
g.check(4.51, 512)  # driver evaluates final tolerance and settling

# No board write timestamp was logged for this run. Use the earlier submit
# estimate as the replay origin and inject a write there (conservative startup).
root = Path(__file__).resolve().parent.parent
trial = json.loads((root/'elbow-holdout.json').read_text())
times = next(x for x in json.loads((root/'return-code-audit/board-file-times.json').read_text())
             if x['run'] == 'elbow-holdout')
start = trial['samples'][-1][0] - (times['result_file_mtime_ns']-times['submit_file_mtime_ns'])/1e9
g = fresh()
g.observe(0, state(0, 522))
first_motion = None
for t, joint, raw in trial['samples']:
    t -= start
    if joint != 'arm_elbow' or t < 0:
        continue
    g.observe(t, state(t,raw))
    if g.progress_at is not None:
        first_motion = t
        break
    g.check(t,raw)
assert first_motion is not None and 3.1 < first_motion < 3.4

# Replay measured stationary pre-STOP samples; then simulate continued stall.
rows = list(map(json.loads,(root/'from600-to550-writes.jsonl').read_text().splitlines()))
goal = json.loads((root/'from600-to550.json').read_text())['goal_id']
written = [x for x in rows if x['goal_id']==goal and x['joint']=='arm_elbow'
           and x['phase']=='executing' and x['written']]
assert len(written) > 10
g = ElbowReturnGuard('goal', 597, 550, 8500, 0)
for x in written:
    t = (x['header_ns']-written[0]['header_ns'])/1e9
    m = state(t,x['raw'],read=(x['read_ns']-written[0]['header_ns'])/1e9)
    m.target_raw=550
    g.observe(t,m)
    g.check(t,x['raw'])
rejected(g,3.61,597,'did not start')
print(f'PASS: write identity, missing write, stale/repeated feedback, bounded startup, running stall, final tolerance, archived return startup {first_motion:.2f}s, stationary trace + simulated stall')
