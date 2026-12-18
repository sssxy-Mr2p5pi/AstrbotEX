# JetMax 固定腕现场工具

各目录保存对应测量或点动阶段的原始脚本。相机图像、深度帧、关节回读和运行日志需从对应场次的本地归档提供。部分脚本依赖当时 Nano 的 ROS 环境、绝对路径和服务名称。夹爪闭合试验的 `trial.sha256` 记录了源文件及当时驱动配置的摘要，配套的 `gripper_action.py` 原部署于 Nano 的 `/home/jetmax/gripper-control/`。

Step 3 空载执行入口位于仓库根目录下的 `scripts/fixed_wrist/empty_route.py`。已验收配置见本仓库的 `real/fixed-wrist` 分支。

## Gemini 305 相机参数

[第二轮采集参数](gemini-wide-round2/gemini305-calibration.json)来自设备 `CV2TC510009H` 的原生 640 × 480 数据。文件保留 SDK 返回的 RGB 和深度内参、畸变系数顺序、深度比例及深度到 RGB 的变换。原始记录的相对路径和 SHA-256 见 `source`。

- 焦距和主点单位为像素。使用原生图像坐标，预览旋转不参与计算。
- 原始深度计数乘以 `mm_per_count` 得到毫米。按列向量计算 `P_rgb = rotation @ P_depth + translation_mm`，两侧坐标均用毫米。此采集模式记录的平移为零，按原值归档。
- 配准后的深度为 RGB 光学坐标系的 Z 值，单位为米，使用 RGB 内参反投影。相机到转台的外参另见 [真机配置](https://github.com/sssxy-Mr2p5pi/AstrbotEX/blob/real/fixed-wrist/deploy/fixed_wrist/real.json) 中的 `T_turntable_rgb`。

此文件用于离线核对。真机运行时继续读取当前设备和流模式对应的参数。
