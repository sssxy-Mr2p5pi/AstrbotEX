"""Run the deployed progress guard against archived samples. No ROS or hardware."""
import ast
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

audit = Path(__file__).resolve().parent
run_dir = audit.parent
source = run_dir.parent / 'gemini-turntable-20261208-heodul' / 'base_step.py'
assert hashlib.sha256(source.read_bytes()).hexdigest() == '168187575b7cc3a124c0f2aef3f325f3bd0e9154c9951df9d402435e4e250478'
tree = ast.parse(source.read_text())
guard = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'guard')
code = compile(ast.Module(body=[guard], type_ignores=[]), str(source), 'exec')


def replay(samples, start, target, mirror):
    # Replay the progress check in the local client clock, holding other axes static.
    # Mirroring position AND target keeps the trajectory identical apart from sign.
    sign = -1 if mirror else 1
    clock = SimpleNamespace(now=0.0)
    env = dict(arm=['arm_elbow'], joint='arm_elbow', origin={'arm_elbow': start},
               target=start + sign*(target-start), move_since=0.,
               latest={}, time=SimpleNamespace(monotonic=lambda: clock.now),
               progress=None, progress_at=None)
    exec(code, env)
    for clock.now, pos in samples:
        env['latest']['arm_elbow'] = (clock.now, start + sign*(pos-start))
        try:
            env['guard']()
        except RuntimeError as exc:
            return {'stop_s': round(clock.now, 3), 'reason': str(exc)}
    return {'stop_s': None}


output = {}
for times in json.loads((audit / 'board-file-times.json').read_bytes()):
    run = times['run']
    g = json.loads((run_dir / (run + '.json')).read_bytes())
    trace = g['samples']
    # These two files were created immediately around submission and the end of
    # the trace. This anchor is an estimate, not a measured actuation timestamp.
    start_s = trace[-1][0] - (times['result_file_mtime_ns'] - times['submit_file_mtime_ns']) / 1e9
    origin, target = g['origin'][g['joint']], g['commanded_raw']
    pos = origin
    samples = []
    for t, joint, value in trace:
        if joint == g['joint']:
            assert value is not None
            pos = value
        if t >= start_s:
            if not samples:
                # Baseline in the call immediately before the action was sent.
                latest = [v for tt, jj, v in trace if tt < start_s and jj == g['joint']][-1]
                samples.append((0, latest))
            samples.append((t - start_s, pos))
    positive, mirrored = (replay(samples, origin, target, m) for m in (False, True))
    assert positive['stop_s'] == mirrored['stop_s']
    delta_sign = 1 if target > origin else -1
    first_three = next((round(t, 3) for t, pos in samples if (pos-origin)*delta_sign >= 3), None)
    summary = dict(origin=origin, target=target, duration_ms=g['duration_ms'],
                   nominal_raw_per_s=abs(target-origin)/(g['duration_ms']/1000),
                   actual_result=g.get('outcome', g.get('error')),
                   first_3_raw_after_submit_approx_s=first_three,
                   static_guard_replay_stop_s=positive['stop_s'],
                   mirror_guard_replay_stop_s=mirrored['stop_s'])
    telemetry = run_dir / (run + '-writes.jsonl')
    if telemetry.exists():
        rows = [x for x in map(json.loads, telemetry.read_text().splitlines())
                if x['joint'] == g['joint'] and x['goal_id'] == g['goal_id']]
        first = next(x for x in rows if x['written'])
        stop = next((x for x in rows if x['stop_state']=='stop_written_unconfirmed'), None)
        executing = {x['read_ns']: x['raw'] for x in rows if x['phase']=='executing'
                     and x['written'] and x['valid'] and x['read_ns'] >= first['header_ns']}
        summary.update(seconds_first_written_to_first_stop=None if stop is None else
                       round((stop['header_ns']-first['header_ns'])/1e9,3),
                       executing_distinct_reads=len(executing),
                       executing_min_max=[min(executing.values()),max(executing.values())])
    output[run] = summary
print(json.dumps(output, indent=2))
