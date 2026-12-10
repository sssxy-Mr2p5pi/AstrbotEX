"""Keep depth-only holdouts separate; compare measured desk offsets and optical-axis increments."""
from depth_check import *
def report():
    manifest=read(ROOT/'depth-stops.json')
    profile=read(ROOT/'axis-candidate.json')
    records=[score(row['label'],profile) for row in manifest]
    lines=['# 棋盘后移独立测深','','正前回程为 0 mm 组。后移数据不参与转轴拟合。深度统计只用四角都已确认的格子内部像素。RGB 单独用 20 mm 格距求棋盘平面。','','| 尺量后移 mm | 原帧 | 基座 X 位移 RGB / RGB-D mm | O 光轴 Z 增量 RGB / RGB-D mm | 有读数 | Z 偏差中位数 mm | Z 绝对误差 P95 mm | 点面距离 P95 mm |','|---|---|---:|---:|---:|---:|---:|---:|']
    ref=records[0]
    for m,x in zip(manifest,records):
        x['ruler_mm']=m['mm']
        x['base_displacement_rgb_mm']=(np.array(x['rgb_O_base_mm'])-ref['rgb_O_base_mm']).tolist()
        x['base_displacement_depth_mm']=(np.array(x['depth_O_base_mm'])-ref['depth_O_base_mm']).tolist()
        x['X_displacement_depth_error_mm']=x['base_displacement_depth_mm'][0]-m['mm']
        dz=[]
        for k in ('O_rgb_z_mm','O_depth_z_mm'):
            dz.append(np.median([f[k] for f in x['frames']])-np.median([f[k] for f in ref['frames']]))
        x['optical_displacement_rgb_depth_mm']=list(dz)
        lines.append(f"| {m['mm']} | {x['label']} | {x['base_displacement_rgb_mm'][0]:.1f} / {x['base_displacement_depth_mm'][0]:.1f} | {dz[0]:.1f} / {dz[1]:.1f} | {x['valid_fraction']:.2%} | {x['signed_z_bias_median_mm']:+.2f} | {x['abs_z_p95_mm']:.2f} | {x['abs_plane_p95_mm']:.2f} |")
    raw=[r['raw'] for m in manifest for r in read(ROOT/m['label']/'observations.json')]
    lines+=['',f'曝光期转台回读范围 {min(raw):.1f}–{max(raw):.1f} raw。基座位移逐帧使用对应回读。']
    write(ROOT/'depth-results.json',records);(ROOT/'DEPTH.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':report()
