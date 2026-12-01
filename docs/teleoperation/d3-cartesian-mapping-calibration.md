# D3 右臂笛卡尔映射标定

## 目的

当前真机采用外骨骼到 D3 的逐关节相对映射。人体执行末端平移时，肩、肘、腕的
协调动作被复制到几何尺寸和关节轴不同的 D3，因而会产生末端弧线和附带旋转。
第二阶段先量化这种耦合，再建立末端位置与姿态映射；不直接把未经验证的 IK 接入
真机控制。

`scripts/evaluate/d3_cartesian_teleop_probe.py` 只读取本机 Dashboard，不导入 `carm`
SDK、不占用外骨骼串口，也没有任何运动接口。

## 准备

更新代码后，需要退出并重新启动采集程序，新增的外骨骼原始 IMU 字段才会出现：

```bash
cd /home/ubuntu/wt
scripts/collect/run_d3_right_dashboard.sh \
  teleoperator/config/config_d3_right_live_test.yaml
```

确认网页显示 D3、外骨骼和两路相机正常。进入遥操作但不要开启 Episode 录制；标定
探针会写入独立的 JSONL，不会污染训练数据。

## 单轴动作采集

先保持外骨骼和机器人静止 5 秒：

```bash
/home/ubuntu/miniconda3/envs/lerobot/bin/python \
  scripts/evaluate/d3_cartesian_teleop_probe.py \
  --duration-s 5 --label idle
```

然后依次执行六组动作。每条命令启动后，在 10 秒内缓慢往返 3 次；一次只表达一个
末端自由度，幅度保持在当前已验证的安全工作区内：

```bash
for label in x y z rx ry rz; do
  /home/ubuntu/miniconda3/envs/lerobot/bin/python \
    scripts/evaluate/d3_cartesian_teleop_probe.py \
    --duration-s 10 --label "$label"
done
```

不要直接整段复制后无人值守运行。每次只运行当前准备测试的标签，并按以下含义操作：

| 标签 | 操作者意图 | 应尽量保持不变 |
| --- | --- | --- |
| `x` | 末端前后平移 | 左右、高度、手腕姿态 |
| `y` | 末端左右平移 | 前后、高度、手腕姿态 |
| `z` | 末端上下平移 | 前后、左右、手腕姿态 |
| `rx` | 末端绕 X 轴旋转 | 末端位置、其他旋转轴 |
| `ry` | 末端绕 Y 轴旋转 | 末端位置、其他旋转轴 |
| `rz` | 末端绕 Z 轴旋转 | 末端位置、其他旋转轴 |

输出保存在 `artifacts/calibration/d3-cartesian-<label>-<时间>.jsonl`，包含：

- 外骨骼右臂 7 个关节；
- 外骨骼源时间戳、遥测格式版本和两路原始 IMU 四元数；
- D3 指令关节角和反馈关节角；
- D3 实际末端 `xyz + quaternion`；
- 当前采集状态和动作标签。

IMU 四元数的分量顺序及 `extra` IMU 的安装位置尚未由厂商文档确认，因此当前只记录
原始值，严禁直接用于控制。

## 外骨骼 FK 候选模型

现场测量的右臂尺寸为：上臂 `315 mm`、前臂 `230 mm`、腕部旋转中心到
把手中心 `65 mm`，总直线臂展为 `610 mm`。这些参数记录在
`config_d3_right_live_test.yaml` 的 `exo.kinematics` 中。

运行以下命令可对已有七组日志进行纯离线 FK 分析：

```bash
/home/ubuntu/miniconda3/envs/lerobot/bin/python \
  scripts/evaluate/d3_exoskeleton_fk_report.py \
  --output artifacts/calibration/d3-exoskeleton-fk-report.json
```

该模型目前**不得用于真机控制**。长度已经实测，但编码器机械零位、七个轴的
正方向以及腕部轴定义仍未完成静态验证，配置中的
`encoder_frame_verified: false` 是有意设置的安全门。下一步只需完成一次已知
姿态静态标定，不需要重复 X/Y/Z/RX/RY/RZ 六组动态采集。

FK 主轴检查通过后，在安装了 D3 MuJoCo 的 `.venv-sim` 中运行 IK 连续性回放：

```bash
/home/ubuntu/wt/.venv-sim/bin/python \
  scripts/evaluate/d3_cartesian_fk_ik_replay.py
```

当前候选参数为平移 `0.7x`、旋转 `0.5x`，每个约 9 Hz 的日志采样点插入 5 个
小步以模拟 50 Hz 实时控制。验收要求是六组轨迹 IK 成功率均为 100%，相邻小步
最大关节变化不超过 6°，且 FK 重建误差满足配置阈值。通过该离线门槛仍不等于允许
真机运行；`control_enabled` 与 `encoder_frame_verified` 必须继续保持 `false`，
直到静态轴向验证完成。

## 实时 MuJoCo 方向验证

在真机保持待机的情况下运行：

```bash
cd /home/ubuntu/wt
.venv-sim/bin/python \
  scripts/simulation/d3_cartesian_exoskeleton_visualizer.py \
  --config teleoperator/config/config_d3_right_live_test.yaml
```

该程序只打开外骨骼 USB 和 MuJoCo，明确不导入真机 SDK。按任意一侧红键捕获当前
参考并开始跟随，再按一次暂停。启动后 MuJoCo 会先回放与真机一致的
`P0_park → P1_rear_clear → P2_raise_forward → P3_ready` 路径；到达向前预备位后
才进入红键等待状态。终端持续显示候选目标相对捕获点的
`[X, Y, Z] mm`、仿真跟踪误差和累计 IK 失败数。

依次做小幅动作并观察：前后主要改变 X，左右主要改变 Y，上下主要改变 Z；手腕
旋转时应以姿态变化为主。任一方向相反、机械臂突然换解、IK 失败数增长，立即按
红键暂停并保留 `artifacts/calibration/d3-cartesian-sim-*.jsonl`。蓝键在此程序中
没有录制作用。

无外骨骼时可执行安全冒烟测试：

```bash
.venv-sim/bin/python \
  scripts/simulation/d3_cartesian_exoskeleton_visualizer.py \
  --synthetic --no-render --duration-s 2
```

## 第二阶段验收顺序

1. 检查静止段漂移、Dashboard 采样率和 IMU 是否真实更新。
2. 计算每个单轴动作的主轴位移、横向偏移、姿态耦合和往返滞后。
3. 根据六组动作拟合外骨骼局部运动基，并在 MuJoCo 中验证阻尼 IK 的连续性。
4. 只有 IK 成功率、解分支跳变、工作空间和关节限位全部通过后，才增加显式开关进行
   低速真机验证；原逐关节模式保留为回退路径。
