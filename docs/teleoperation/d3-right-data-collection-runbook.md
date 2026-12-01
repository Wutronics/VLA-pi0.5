# D3 右臂双视角数采操作手册

本文对应首次可用的真机数采配置：右臂外骨骼遥操作、右夹爪和两路 USB 相机。默认配置 `config_d3_right.yaml` 仍是 dry-run；真机采集只使用 `config_d3_right_live_test.yaml`。

## 已固定的数据契约

| 项目 | 内容 |
| --- | --- |
| 视角 1 | `first_person`：第一人称本体相机，`usb-WebCamera_WebCamera_202509021958-video-index0` |
| 视角 2 | `right_wrist`：右腕相机，`usb-icSpring_WebCamera_20240603201703-video-index0` |
| 图像规格 | 两路均为 640 × 480，30 FPS |
| 状态 | 右臂 7 关节位置 + `gripper_right_opening_m`，共 8 维 |
| 动作 | 右臂 7 关节目标 + `gripper_right_target_m`，共 8 维 |
| 夹爪控制 | 外骨骼右扳机（`R_trigger`）控制；按下闭合、完全松开打开 |

相机使用 `/dev/v4l/by-id/` 的稳定设备路径，重启后即使 `/dev/videoN` 编号改变也不会误录。任一路配置相机不能出帧时，蓝键开始录制会被拒绝，避免生成缺图像的 episode。

## 启动

1. 清空右臂工作空间、确认急停可达；在上位机使能右臂。
2. 将夹爪手动置于本条轨迹希望的初始开度（首次建议空载、较大开度）。
3. 在开发机执行：

```bash
cd /home/ubuntu/wt
export D3_CONTROLLER_ADDRESS=10.42.0.101
export D3_TELEOP_EXECUTE=I_UNDERSTAND_D3_RIGHT_ARM_ONLY
scripts/collect/run_d3_right_dashboard.sh \
  teleoperator/config/config_d3_right_live_test.yaml
```

浏览器打开 <http://127.0.0.1:8765>。页面只显示遥操作状态、两路预览和录制状态，不提供任何机器人控制接口。

## 每条轨迹的操作顺序

1. 确认网页同时出现 `first_person` 和 `right_wrist` 预览，且状态为已连接。
2. **完全松开右扳机**，按一次外骨骼红键：程序只捕获外骨骼、机器人和夹爪参考值，此动作本身不会使机器人或夹爪运动。
3. 在空载状态小幅摆动外骨骼；先轻按右扳机，确认夹爪向闭合方向移动。红键可退出遥操作并停止后续指令；实体急停用于紧急情况。
4. 确认跟随正常后，按蓝键开始录制；控制台会显示创建的数据集目录和 `开始录制 Episode`。
5. 完成动作后再按蓝键保存当前 episode，程序保持遥操作；按红键则保存当前 episode（如有）并退出遥操作。
6. 全部结束后按 `Ctrl+C`。程序会完成当前 episode 的保存并 finalize 数据集。

数据集会写入 `data/datasets_v3/d3_right_<时间戳>/`。每条合格 episode 应同时包含 `observation.images.first_person`、`observation.images.right_wrist`、8 维 `observation.state` 与 8 维 `action`。

## 首次受控验收

右扳机静止值已在设备上观测为约 `512`；当前按绝对开度将 `512–3584` 映射为 `0.077–0 m`，与进入遥操作时夹爪原本的位置无关。因此首次正式采集前必须进行一条 5–10 秒、无物体的短轨迹，确认以下事项：

- 两路画面均实时、无错位或黑屏；
- 轻按扳机时夹爪闭合，完全松开后夹爪打开；
- 关节和夹爪动作均与状态记录一致；
- 保存后目录内存在本次 episode，且控制台没有“摄像头未就绪”或安全限制错误。

当前夹爪开度范围限制为 `0–0.077 m`、初始力为 `3 N`；这些是首轮空载采集的保守值。若实际夹爪行程或扳机满量程不一致，应先修改 `robot.gripper` 中对应参数并重新做短轨迹验证，而不要直接开始有物体抓取采集。

## 故障处理

- 网页没有画面：先退出程序，检查两条 `/dev/v4l/by-id/` 路径是否仍存在，再重启采集脚本。
- 蓝键被拒绝：说明至少一路配置相机未就绪；不要绕过该检查。
- 夹爪方向不符、动作过大或异常：立即按红键退出遥操作；必要时使用实体急停。确认扳机范围和 `close_on_trigger` 后再试。
- 控制器未使能或夹爪状态异常：先在上位机恢复设备状态；采集程序不会尝试修改控制器的工具拓扑配置。
