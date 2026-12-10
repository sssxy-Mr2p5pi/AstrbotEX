# JetMax 固定腕现场工具

各目录保存对应测量或点动阶段的原始脚本。相机图像、深度帧、关节回读和运行日志需从对应场次的本地归档提供。部分脚本依赖当时 Nano 的 ROS 环境、绝对路径和服务名称。夹爪闭合试验的 `trial.sha256` 记录了源文件及当时驱动配置的摘要，配套的 `gripper_action.py` 原部署于 Nano 的 `/home/jetmax/gripper-control/`。

Step 3 空载执行入口位于仓库根目录下的 `scripts/fixed_wrist/empty_route.py`。已验收配置见本仓库的 `real/fixed-wrist` 分支。
