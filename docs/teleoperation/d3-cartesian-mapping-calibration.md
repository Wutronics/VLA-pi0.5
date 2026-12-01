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

## 第二阶段验收顺序

1. 检查静止段漂移、Dashboard 采样率和 IMU 是否真实更新。
2. 计算每个单轴动作的主轴位移、横向偏移、姿态耦合和往返滞后。
3. 根据六组动作拟合外骨骼局部运动基，并在 MuJoCo 中验证阻尼 IK 的连续性。
4. 只有 IK 成功率、解分支跳变、工作空间和关节限位全部通过后，才增加显式开关进行
   低速真机验证；原逐关节模式保留为回退路径。
