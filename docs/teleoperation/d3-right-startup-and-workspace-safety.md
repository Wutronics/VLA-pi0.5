# D3 右臂前向启动位姿与后方禁区

`teleoperator/config/config_d3_right_live_test.yaml` 现为右臂配置了人工验证的初始化轨迹与后方工作区边界。

## 启动初始化轨迹

不再直接从任意姿态移动到单个目标点。程序只会从人工确认的 `P0_park` 起点，依次低速经过：

```text
P0_park → P1_rear_clear → P2_raise_forward → P3_ready
```

四个路点来自上位机的单关节人工操作。程序会先确认当前各关节距 `P0_park` 均不超过 `3°`；不满足就拒绝启动，绝不从未知姿态直达第一个路点。

若上一次初始化或采集在 P2/P3 阶段中断，程序按上位机滑条位置判断恢复走廊：**J1 在 40%–60%，且 J4 小于 20%**。这两个条件是恢复分支的全部判定条件；J2/J3/J5/J6/J7 不参与判定。满足时跳过 `P0→P2`，改用 `move_right_joint()` 位置目标控制在 `3 s` 内回到 P3；这样不会再次经过人工验证路径中唯一的后摆段 P1。其余姿态仍一律拒绝自动运动。

恢复使用的点到点目标单独允许最大 `35°` 反馈误差，以覆盖已人工验证的 P2→P3 中约 `30°` 的 J1 变化；高频 `track_right_joint()` 仍维持 `10°` 的反馈窗口。此阈值不是恢复判定条件，恢复判定仍只取决于 J1/J4 两个滑条条件。

它不会因为误启动而自行执行。真机运行前，操作者必须确认工作区无人、腕部 USB 线无拉扯并显式设置两个环境变量：

```bash
cd /home/ubuntu/wt
export D3_CONTROLLER_ADDRESS=10.42.0.101
export D3_TELEOP_EXECUTE=I_UNDERSTAND_D3_RIGHT_ARM_ONLY
export D3_STARTUP_TRAJECTORY_EXECUTE=I_CONFIRM_D3_RIGHT_STARTUP_TRAJECTORY
scripts/collect/run_d3_right_dashboard.sh teleoperator/config/config_d3_right_live_test.yaml
```

运动参数为最大 `10°/s`、最大 `30°/s²`、每次最多 `1°`，每一段到位容差 `3°`、超时 `15 s` 会发送 `task_stop` 并退出。到位后程序会等待红键重新捕获外骨骼参考姿态，不会直接进入遥操作。

## 后方禁区

每次右臂 `track_right_joint()` 或 `move_right_joint()` 命令发送前，安全层都调用厂商 `forward_kine_right(tool=0, ...)` 计算**右腕法兰**位置。D3 基坐标系中 `+X` 为本体前方，配置规定：

人工验证路径中最靠后的 `P1_rear_clear` 的真机 FK 为 `x=-0.340336 m`。因此边界设置为：

```text
flange_x >= -0.345 m
```

任一目标的 `x < -0.345` 会被拒绝，命令不会发往控制器，同时在命令日志中记录 `right_workspace_target_rejected`。检查的是法兰而不是夹爪工具点，因此即使更换夹爪，腕部相机 USB 线的保护边界仍有效。

这不是碰撞检测：它只限制“腕部不得到本体后面”，不取代现场障碍物清理、实体急停或关节限位。首次真机运行时应让人员站在急停旁，观察完整启动轨迹；若前方方向与现场坐标显示不一致，应立即急停，并在配置中禁用 `startup_pose` 和 `workspace_guard` 后再核对厂商坐标系。
