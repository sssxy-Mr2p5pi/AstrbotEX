from pathlib import Path
import sys,time,json,cv2,numpy as np
from gemini_registration import FactoryRegistration
from capture_rgbd import factory_align
fn=FactoryRegistration()
for path in sorted(Path(sys.argv[1]).rglob('depth16.png')):
    m=json.loads((path.parent/'capture.json').read_text()); ext=m['depth_to_rgb']
    args=(cv2.imread(str(path),-1),m['mm_per_count'],m['depth_intrinsics'],m['rgb_intrinsics'],np.array(ext['rotation'],dtype=np.float32),np.array(ext['translation_mm'],dtype=np.float32))
    a=time.monotonic(); ref=factory_align(*args); b=time.monotonic(); got=fn(*args); c=time.monotonic()
    assert fn.cached, 'not equivalent on startup'
    assert np.array_equal(ref,got,equal_nan=True),str(path)
    print(path.parent.name,round((b-a)*1000,2),round((c-b)*1000,2),flush=True)
