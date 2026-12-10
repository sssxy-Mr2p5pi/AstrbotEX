import json, pathlib, urllib.request
root=pathlib.Path.home()/'astrex/data'
token=(root/'secrets/admin.token').read_text().strip()
q=urllib.request.Request('http://127.0.0.1:8765/api/v1/ex/status',headers={'Authorization':'Bearer '+token})
app=json.load(urllib.request.urlopen(q,timeout=5))
a=app['actions']
ok=(a['mode']=='disabled' and not a['gate_open'] and not a['blocked'] and a['stop']['state']=='proven' and not a['goals']['active_goal_id'] and not a['goals']['pending_goal_id'] and not any(r['held_resources'] for r in a['unresolved']) and not app['active_skill'] and not app['active_goal'])
if not ok: raise SystemExit('EX busy or stop not proven')
