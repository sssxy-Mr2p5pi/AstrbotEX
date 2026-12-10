"""Audit identities, timestamps, file hashes and nearby hardware states for every scored triplet."""
from observe import *
def run():
    keys=set();out=[]
    for p in sorted(ROOT.glob('*/observations.json')):
        rows=read(p);frames=sorted((p.parent/'nano-rgbd').glob('frame-*'))
        meta=[read(f/'capture.json') for f in frames]
        if len(frames)!=3 or len({m['source_epoch'] for m in meta})!=1:raise ValueError('epoch change or incomplete capture '+p.parent.name)
        if any(meta[i]['rgb_frame']<=meta[i-1]['rgb_frame'] or meta[i]['depth_frame']<=meta[i-1]['depth_frame'] or meta[i]['rgb_system_ns']<=meta[i-1]['rgb_system_ns'] for i in (1,2)):raise ValueError('out of order')
        for f,r,m in zip(frames,rows,meta):
            if r['frame_key']!=m['frame_key'] or m['frame_key'] in keys:raise ValueError('duplicate or unpaired')
            keys.add(m['frame_key'])
            for name,digest in m['sha256'].items():
                if hashlib.sha256((f/name).read_bytes()).hexdigest()!=digest:raise ValueError(f)
            if not np.isfinite(m['mm_per_count']) or m['mm_per_count']<=0:raise ValueError('missing scale')
            if any(abs((t-m['rgb_system_ns'])/1e6)>200 for j in r['encoders'].values() for t,_ in j):raise ValueError('unsynchronised')
        out.append(dict(label=p.parent.name,n=len(rows),epoch=meta[0]['source_epoch'],rgb_frames=[m['rgb_frame'] for m in meta],max_skew_ms=max(r['skew_ms'] for r in rows)))
    write(ROOT/'capture-audit.json',dict(triplets=out,total=len(keys)))
if __name__=='__main__':run()
