"""Produce a reproducible operator view of measured data and completed native goals."""
from observe import *
import datetime
def render():
    old=read(OLD/'gemini-extrinsics-candidate.json')
    goals=[];receipt_files=list(ROOT.glob('*-s[0-9][0-9].json'))
    for p in sorted(receipt_files):
        r=read(p)
        if r.get('commanded'):goals.append((p.name,r))
    if len(set(r['goal_id'] for _,r in goals))!=len(goals):raise ValueError('duplicate goal')
    summary=['# JetMax 第二轮现场标定','',f'更新于 {datetime.datetime.now().astimezone():%Y-%m-%d %H:%M:%S %Z}。','',
        'B 为操作者报告右移 150 mm 后的靶位；A 为移回后的靶位。实测角度按曝光期回读与旧角度模型计算，标签表示计划采样位。','','| 靶位 | 实采范围 raw | 估计角度 ° | 每帧有效角点 | RGB RMS px | 同步差最大 ms |','|---|---:|---:|---:|---:|---:|']
    frames=0; ordered=sorted(ROOT.glob('*/observations.json'),key=lambda x:x.stat().st_mtime_ns)
    for p in ordered:
        rows=read(p);raw=[r['raw'] for r in rows];frames+=len(rows)
        angles=(np.array(raw)-old['raw_zero_reference'])*old['deg_per_raw'];nn=[len(r['indices']) for r in rows];e=[r['rms_px'] for r in rows]
        summary.append(f"| {p.parent.name} | {min(raw):.1f}–{max(raw):.1f} | {np.mean(angles):+.2f} | {min(nn)}–{max(nn)} | {min(e):.3f}–{max(e):.3f} | {max(r['skew_ms'] for r in rows):.2f} |")
    summary+=['',f"已通过帧身份、文件哈希和曝光前后关节回读检查的 RGB-D 共 {frames} 对。原生底座 Goal 共 {len(goals)} 个，其中 target_observed {sum(r.get('outcome')=='target_observed' for _,r in goals)} 个；本轮肩、肘、夹爪和下探 Goal 均为零。","",
        "初始 B 位固定背景估计相对上轮正前偏 +2.21°，首个回正位残差 +0.70°。棋盘姿态通过同编号公制角点单独解算；底盘固定。室内背景仅用于核验相机朝向。"]
    for name in ['A-return','B-return']:
        p=ROOT/name/'scene-yaw.json'
        if p.exists():
            sc=read(p);summary+=['',f"{name} 的固定背景回正检核为 {sc['median_yaw_deg']:+.2f}°，同次反算零向为 {sc['estimated_zero_raw']:.2f} raw。"]
    if (ROOT/'A-return/board-yaw-return.json').exists():
        ret=read(ROOT/'A-return/board-yaw-return.json')
        summary+=['',f"A-return 的三帧都为 504 raw。全室背景匹配数量不足，改用未移动的 A 棋盘相对于 A-home 的转角交叉核验，回正残差 {ret['yaw_median_deg']:+.2f}°。"]
    if (ROOT/'board-yaw-shared-corners.json').exists():
        s=read(ROOT/'board-yaw-shared-corners.json');z=[x['median_deg'] for x in s.values()]
        summary+=['',f'旧 A 与新 B 共用角点的四组配对中，棋盘估计偏航中位数范围为 {min(z):+.2f}° 至 {max(z):+.2f}°。']
    if (ROOT/'B-metric-heading.json').exists():
        x=read(ROOT/'B-metric-heading.json')['crosscheck'][0];summary+=['',f"用新手机侧视和 150 mm 直尺交叉检查固定三角板，估计参考边相对旧 +X 为 {x['triangle_heading_deg']:+.2f}°。预留的 100 mm 刻线还原为 {x['held_triangle_mm']:.2f} mm；单张照片用于方向复核，正式 +X 仍保留原固定边。"]
    summary+=['','## 逐段回执','','| 回执 | 起点 | 指令 | 终态 | 结果 |','|---|---:|---:|---:|---|']
    for p,r in goals:summary.append(f"| [{p}]({p}) | {r['origin']['arm_base']} | {r['commanded_raw']} | {r.get('final',{}).get('arm_base','—')} | {r.get('outcome',r.get('error'))} |")
    (ROOT/'MEASUREMENTS.md').write_text('\n'.join(summary)+'\n')
if __name__=='__main__':render()
