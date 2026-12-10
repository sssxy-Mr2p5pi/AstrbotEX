"""Locate mixed-depth samples without removing them from the reported errors."""
from axis_model import *
def report():
    bad=[]
    for r in build():
        pred=points(r['measured'],r['X'])
        for j in np.flatnonzero(abs(r['cloud'][:,2]-pred[:,2])>25):
            u,v=r['uv'][j];bad.append(dict(label=r['label'],raw=r['raw'],corner=(r['X'][j,:2]/20+ORIGIN).tolist(),native_uv=[round(u),round(v)],predicted_z_mm=round(pred[j,2],1),measured_mm=round(r['cloud'][j,2],1),residual=round(r['cloud'][j,2]-pred[j,2],1)))
    write(ROOT/'depth-corner-outliers.json',bad)
if __name__=='__main__':report()
