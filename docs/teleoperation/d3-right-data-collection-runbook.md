# D3 右臂三视角数采操作手册

本文对应真机数采配置：右臂外骨骼遥操作、右夹爪和三路 USB 相机。默认配置 `config_d3_right.yaml` 仍是 dry-run；真机采集只使用 `config_d3_right_live_test.yaml`。

## 已固定的数据契约

| 项目 | 内容 |
| --- | --- |
| 视角 1 | `first_person`：新增 Orbbec Gemini 336 本体第一人称 RGB，相机 USB 接口 `1.4-video-index0` |
| 视角 2 | `right_wrist`：右腕相机，`usb-icSpring_WebCamera_20240603201703-video-index0` |
| 视角 3 | `auxiliary`：原 WebCamera，`usb-WebCamera_WebCamera_202509021958-video-index0`；目前镜头朝向室内上方，正式采集前需调整或决定是否保留此视角 |
| 图像规格 | 三路均为 640 × 480；采集目标 30 FPS |
| 状态 | 右臂 7 关节位置 + `gripper_right_opening_m`，共 8 维 |
| 动作 | 右臂 7 关节目标 + `gripper_right_target_m`，共 8 维 |
| 夹爪控制 | 外骨骼右扳机（`R_trigger`）控制；按下闭合、完全松开打开 |

原两台相机使用 `/dev/v4l/by-id/`，Orbbec 彩色接口使用 `/dev/v4l/by-path/`（当前为 `pci-0000:00:14.0-usb-0:8:1.4-video-index0`）。它不依赖易变的 `/dev/videoN` 编号，但如果换 USB 端口，须更新配置路径。任一路配置相机不能持续出帧时，蓝键开始录制会被拒绝；录制中若图像超过 1 秒未更新，该采样帧会被跳过。

## 启动

1. 清空右臂工作空间、确认急停可达；在上位机使能右臂。
2. 将夹爪手动置于本条轨迹希望的初始开度（首次建议空载、较大开度）。
3. 在开发机执行：

```bash
cd /home/ubuntu/wt
export D3_CONTROLLER_ADDRESS=10.42.0.101
export D3_TELEOP_EXECUTE=I_UNDERSTAND_D3_RIGHT_ARM_ONLY
export D3_STARTUP_TRAJECTORY_EXECUTE=I_CONFIRM_D3_RIGHT_STARTUP_TRAJECTORY
export D3_CARTESIAN_TEST_EXECUTE=I_CONFIRM_D3_CARTESIAN_SIM_VALIDATED
scripts/collect/run_d3_right_dashboard.sh \
  teleoperator/config/config_d3_right_live_test.yaml
```

浏览器打开 <http://127.0.0.1:8765>。页面显示遥操作状态、三路预览和录制状态，不提供机器人控制接口。

## 每条轨迹的操作顺序

1. 确认网页同时出现 `first_person`、`right_wrist` 和 `auxiliary` 预览，三路都在更新；若保留辅助视角，先调整其镜头方向。
2. 启动后先等待机器人按人工验证的路径进入 `P3_ready`，网页显示 `HOME`；完全松开右扳机，穿戴外骨骼并摆出准备姿态。
3. 按任一手的**蓝键**：程序检查机器人实测关节仍在 `P3_ready` 容差内并确认相机健康，重新捕获外骨骼/夹爪参考姿态，先写入一帧准备位状态，然后**交还遥操控制权并开始连续录制**。网页应显示 `RECORDING`，帧数持续增长；首帧尚未写入时不会发送遥操运动命令。
4. **先将物体放稳、完全松开扳机并确认夹爪已张开**，再按蓝键结束：先停止机器人遥操任务，再保存本段 Episode；夹爪实测开度须至少为 70 mm，随后检查从当前关节姿态直达 `P3_ready` 的完整路径是否避开桌面与后方禁区。通过后以初始化轨迹的低速、小步控制回位；此期间网页显示 `RETURNING`，不记录回位帧，也不接受遥操目标。
5. 网页再次显示 `HOME` 才能按蓝键开始下一段；每段都会重新捕获参考，外骨骼在两段之间可以调整穿戴姿态。回位过程中按键事件会被丢弃，不会意外触发下一段。
6. 红键是中止键：正在录制时保存已录帧并停止，但**不自动回位**；程序转入 `IDLE` 并锁定蓝键。夹爪未张开、回位路径不安全或回位故障同样锁定。此时检查现场，人工安全恢复到 `P3_ready` 后重启采集程序。紧急情况始终使用实体急停。
7. 全部结束后按 `Ctrl+C`。若当时正在录制，程序会先停止、保存当前 Episode，然后 finalize 数据集；不会在退出时自动回位。

红键与蓝键在外骨骼遥测回调中按“按下沿”锁存：即使按压时间短于主循环的一个周期，也会被消费一次，不会因为短按漏掉。按住不放不会反复切换状态；必须先松开再按下一次。

数据集会写入 `data/datasets_v3/d3_right_<时间戳>/`。每条合格 episode 应同时包含 `observation.images.first_person`、`observation.images.right_wrist`、`observation.images.auxiliary`、8 维 `observation.state` 与 8 维 `action`。旧数据集中的 `first_person` 对应原 WebCamera；新旧数据集训练时需按视角身份区分。

### 在本机网页回看 Episode

结束采集并等待数据集 finalize 后，在新终端运行：

```bash
cd /home/ubuntu/wt
scripts/evaluate/view_d3_dataset_web.sh --episode-index 0
```

脚本默认选择最新完成的 `data/datasets_v3/d3_right_*` 目录，随后在**这台电脑**的浏览器打开 `http://127.0.0.1:9090`。指定旧会话可加 `--dataset-root /home/ubuntu/wt/data/datasets_v3/d3_right_<时间戳>`；查看另一段可改 `--episode-index`。网页显示三路相机、关节状态和动作曲线；它仅读取本地数据，不连接机械臂或上传 Hugging Face。网页读取使用 PyAV，因为当前环境的默认 TorchCodec 解码依赖不可用。检查而不启动网页可加 `--check-only`。完成观看后在脚本终端按 `Ctrl+C`。

## 首次受控验收

右扳机静止值已在设备上观测为约 `512`；当前按绝对开度将 `512–3584` 映射为 `0.077–0 m`，与进入遥操作时夹爪原本的位置无关。因此首次正式采集前必须进行一条 5–10 秒、无物体的短轨迹，确认以下事项：

- 三路画面均实时、无错位或黑屏；
- 轻按扳机时夹爪闭合，完全松开后夹爪打开；
- 关节和夹爪动作均与状态记录一致；
- 保存后目录内存在本次 episode，且控制台没有“摄像头未就绪”或安全限制错误。

当前夹爪开度范围限制为 `0–0.077 m`、夹持力命令和软件上限均为 `15 N`。控制器实测会把满开反馈为约 `0.0770004 m`，因此配置额外允许 `0.0001 m` 的只读反馈公差，但发出的开度目标仍严格限制在 `0–0.077 m`。交付 SDK 对线性夹爪的 `tau` 参数标注为 N，但未给出软件最大值；因此该上限仅适用于已确认可承受 15 N 的当前夹爪。若实际夹爪行程、额定夹持力或扳机满量程不一致，应先修改 `robot.gripper` 中对应参数并重新做短轨迹验证，而不要直接开始有物体抓取采集。

## 故障处理

- 蓝键没有反应：看 Dashboard 的 `HOME`/`IDLE` 状态与最近事件。USB 外骨骼遥测超时后，`HOME` 会尝试通过 `/dev/serial/by-id/` 自动重新连接，收到新数据才接受蓝键；遥操或录制期间断流会停止运动、保存已录帧并锁定为 `IDLE`，需要检查现场后重启程序。重连期间按住的蓝键不会自动触发新 Episode。
- 内核出现 `disabled by hub (EMI?)`：优先检查外骨骼 USB 接头、转接器/集线器与供电，尽量使用短而可靠的直连线，并让 USB 线远离电机和电源线；这类物理断连无法仅靠软件根治。
- 网页没有画面：先退出程序，检查两条 `/dev/v4l/by-id/` 路径及 Orbbec 的 `/dev/v4l/by-path/` 路径是否仍存在，再重启采集脚本。
- 蓝键被拒绝：说明至少一路配置相机未就绪；不要绕过该检查。
- 夹爪方向不符、动作过大或异常：立即按红键停止遥操作；必要时使用实体急停。红键不会触发自动回位。确认扳机范围和 `close_on_trigger` 后再试。
- 控制器未使能或夹爪状态异常：先在上位机恢复设备状态；采集程序不会尝试修改控制器的工具拓扑配置。
