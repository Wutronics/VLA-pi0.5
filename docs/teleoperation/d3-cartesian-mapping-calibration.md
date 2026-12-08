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

## 外骨骼 FK 模型与实测伸缩量

外骨骼已由 SDK 的 `device_type=0x0101` 确认为 Qnbot Exo Std。FK 采用厂商公开
`qnbot-exo-std-demo` Xacro 中的右臂安装变换、7 个关节原点、局部转轴和把手固定
变换，不再使用三段共线机械臂近似。现场在 2026-12-07 测得两处伸缩机构均比
最小刻度长 `12 mm`，因此配置为：

```yaml
exo:
  kinematics:
    model: qnbot_exo_std_official
    upper_arm_extension_m: 0.012
    forearm_extension_m: 0.012
```

这两个值分别加在厂商模型的 J3→J4 与 J5→J6 结构段上；不会替换关节间其他
非共线偏置。原始外骨骼编码器角由 Dashboard 的 `right_joint_raw_rad` 单独发布，
FK 不再误用已经施加机器人零偏和符号映射的 `right_action_rad`。历史探针日志没有
原始字段时，离线脚本会按当时配置逆变换回原始编码器坐标。

运行以下命令可对已有七组日志进行纯离线 FK 分析：

```bash
/home/ubuntu/miniconda3/envs/lerobot/bin/python \
  scripts/evaluate/d3_exoskeleton_fk_report.py \
  --output artifacts/calibration/d3-exoskeleton-fk-report.json
```

厂商关节轴和几何已经进入模型，但编码器机械零位/符号以及外骨骼躯干坐标系到
D3 基坐标系的拟合仍需验证。因此该模型目前**不得用于真机控制**，配置中的
`encoder_frame_verified: false` 和 `control_enabled: false` 是有意保留的双重
安全门。

已有六组探针可用下面的纯离线命令拟合两个基坐标系之间的 proper rotation：

```bash
/home/ubuntu/miniconda3/envs/lerobot/bin/python \
  scripts/evaluate/d3_exo_frame_alignment.py \
  --output artifacts/calibration/d3-exo-frame-alignment.json
```

脚本分别对 X/Y/Z 位移和 RX/RY/RZ 旋转向量做 PCA，再通过 Kabsch 投影到最近的
正交旋转矩阵。当前结果已经写入 `shoulder_to_robot_rotation`，但旧 `rx` 试验的
带符号相关系数只有约 `0.325`，应在下一轮用更纯净的腕部绕 X 往返动作重采并
重新拟合；这也是暂不开放真机笛卡尔控制的主要原因。

FK 主轴检查通过后，在安装了 D3 MuJoCo 的 `.venv-sim` 中运行 IK 连续性回放：

```bash
/home/ubuntu/wt/.venv-sim/bin/python \
  scripts/evaluate/d3_cartesian_fk_ik_replay.py
```

当前候选参数为平移 `0.7x`、旋转 `0.45x`，每个约 9 Hz 的日志采样点插入 6 个
小步以模拟 50 Hz 实时控制。验收要求是六组轨迹 IK 成功率均为 100%，相邻小步
最大关节变化不超过 6°，且 FK 重建误差满足配置阈值。通过该离线门槛仍不等于允许
真机运行；`control_enabled` 与 `encoder_frame_verified` 必须继续保持 `false`，
直到静态轴向验证和重新采集的 RX 试验都通过。

2026-12-07 的离线回放结果：六组轨迹共 `3270` 次 IK 全部成功，最大相邻关节
步长 `5.912°`，最大位置重建误差约 `20.0 mm`，最大姿态重建误差约 `1.145°`，
全部满足当前验收阈值。结果保存在
`artifacts/calibration/d3-cartesian-fk-ik-replay.json`；该文件是本地生成物，不进入
训练数据。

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
