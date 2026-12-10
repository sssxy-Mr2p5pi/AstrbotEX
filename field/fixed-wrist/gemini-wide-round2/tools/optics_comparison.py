"""Report per-pose paired holdout scores and the board displacement used in registration."""
from axis_model import *
def run_comparison():
    candidate=run();write(ROOT/'axis-candidate.json',candidate)
    linear=run(visual_pose_fit=False);write(ROOT/'axis-linear-diagnostic.json',linear)
    old=read(OLD/'gemini-extrinsics-candidate.json');mats=candidate['registration_oldA_from_placements_mm']
    a,b=[np.array(mats[k]) for k in ('A','B')];W=np.array(candidate['T_base_at_reference_from_board'])[:3,:3]
    delta=W@(a[:3,3]-b[:3,3]);rot=W@a[:3,:3]@b[:3,:3].T@W.T
    angles=candidate['angular_range_deg'];crit=candidate['axis_delta_drop_group_mm'];oldcrit=max(r['axis_origin_delta_mm'] for r in old['refit_without_one_pose'].values())
    vals=candidate['candidate_on_new_holdouts'];before=candidate['old_on_new_holdouts']
    lines=['# 第二轮转台拟合与盲验','',f"拟合使用 {', '.join(candidate['fit_labels'])}，角度模型估计跨度 {angles[1]-angles[0]:.1f}°（{angles[0]:+.1f}° 至 {angles[1]:+.1f}°）。A-outer 是反馈保护停机后重新验证静止并拍摄的独立姿态。原 45° 动作仍计中止。",'',
        f"逐一去掉一个拟合姿态，转轴与承托面交点最大变化 {max(crit.values()):.2f} mm，上轮记录为 {oldcrit:.2f} mm。它衡量解对采样的敏感程度，绝对轴心误差仍需独立机械基准。",'',
        f"B 移回 A 的估计位移（前、左、上）为 {delta[0]:+.1f}、{delta[1]:+.1f}、{delta[2]:+.1f} mm，棋盘自身偏航变化 {np.degrees(np.arctan2(rot[1,0],rot[0,0])):+.2f}°。相机和编码器正方向通过固定场景单独核验。",'',
        f"拟合比例 {candidate['deg_per_raw']:.5f} °/raw。坐标系仍取旧 A 的 100.2 mm 高度、承托面和固定三角板前向。候选仅用于只读对位。",'',
        '| 留出位置 | RGB 三维 P95 旧 → 新 (mm) | RGB-D 三维 P95 旧 → 新 (mm) | RGB-D 最大 旧 → 新 (mm) | 有深度 / RGB 角点 |','|---|---:|---:|---:|---:|']
    for k,v in vals.items():
        o=before[k];lines.append(f"| {k} | {o['rgb_mm']['p95']:.2f} → {v['rgb_mm']['p95']:.2f} | {o['rgbd_mm']['p95']:.2f} → {v['rgbd_mm']['p95']:.2f} | {o['rgbd_mm']['maximum']:.2f} → {v['rgbd_mm']['maximum']:.2f} | {v['rgbd_mm']['n']} / {v['rgb_mm']['n']} |")
    lines+=['','两版共用留出帧和角点，各用同一组 home、plus07 帧注册 A、B。新模型用拟合姿态单独求相对转角，再标定回读比例；留出角只用编码器预测。固定比例直接拟合的诊断结果另存 axis-linear-diagnostic.json。']
    if (ROOT/'depth-corner-outliers.json').exists():
        lines+=['','B-minus22 中两帧的同编号 (6,3) 在夹指边缘。窗口内同时有约 171 mm 和 387–391 mm 的有效值；5×5 中值选到了前景。约 228 mm 的三维误差保留在最大值中。[原图标记](B-minus22-depth-outlier.jpg) · [逐点残差](depth-corner-outliers.json)']
    (ROOT/'AXIS.md').write_text('\n'.join(lines)+'\n')
if __name__=='__main__':run_comparison()
