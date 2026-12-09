# D3 右臂 π0.5 保守策略测试

入口：`scripts/evaluate/d3_pi05_safe_rollout.py`。这是第一阶段的**低速单步真机验证**，不是正式自主抓取评测。默认 `--mode check` 不连接设备；`shadow` 只接相机、使用合成的 P3 状态检查推理管线；只有显式 `execute` 才连接并运动右臂。不要在训练仍写入的 `checkpoints/last` 上做真机试验，使用编号且已固定的检查点。

## 动作和安全边界

1. 真机启动复用现有数采配置的人工核验 P0→P3 初始化轨迹及其中断恢复流程。需要现场确认起始位置、夹爪和工作区，并满足现有环境变量授权；脚本不自动使能伺服或切换控制模式。
2. 模型每次只用一帧新观测重新推理；不执行默认 50 步开放环动作块。输出为七关节绝对目标（rad）和夹爪开口（m），严格校验 8 维、有限值和物理范围。初次测试每次最多走 1°，沿用安全适配器的至少 3 秒同步点到点命令。
3. 在下发前，使用比硬保护额外扩大 2 cm 的桌面模型，检查从**实测关节位姿**到完整策略目标以及到本次小步目标的路径；同时检查关节软限位和腕部线缆后边界。真正发命令时仍由 `D3RightArmSafetyAdapter` 的桌面碰撞锁存、状态和反馈限位作最终拦截。
4. 提前触及桌面/线缆/关节边界时，立即停止读取策略动作。只有夹爪已释放，且从实测位置到 P3 的**整条同步关节回归路径**通过更大预警边界预检，才调用已有低速回位方法；否则 `task_stop` 并保持伺服当前状态，不自动断电、不发其它运动命令。已有回位方法会再次用硬边界预检路径，并在执行中逐步检查。
5. 相机缺帧、模型异常、SDK 异常或 Ctrl+C 均停止本次试验，不自动假设“回 P3 一定安全”。操作员必须在实体急停旁。桌面模型若与实物位置有变化，应先重新测量/仿真验证。

## 使用顺序

训练结束后选一个编号检查点（以下以 `005000` 为例；以实际保存的目录名为准）：

```bash
cd /home/ubuntu/wt
python_bin=/home/ubuntu/miniconda3/envs/lerobot/bin/python
checkpoint=outputs/train/pi05_d3_right_lora_formal_20261209_1546/checkpoints/005000/pretrained_model
$python_bin scripts/evaluate/d3_pi05_safe_rollout.py --checkpoint "$checkpoint"
```

下一步可运行 `--mode shadow --max-steps 3` 检查相机与模型输出。此模式没有真实关节反馈，不能当作闭环效果评估。真机测试前应人工核对相机画面、训练与推理相机名称/朝向、桌面及夹爪实际位置；确认位置模式、右臂使能、工作区无人、实体急停可达。首次建议不加 `--allow-gripper`，先验证臂部 1–3 个小步。

```bash
export D3_CONTROLLER_ADDRESS=10.42.0.101
export D3_TELEOP_EXECUTE=I_UNDERSTAND_D3_RIGHT_ARM_ONLY
export D3_STARTUP_TRAJECTORY_EXECUTE=I_CONFIRM_D3_RIGHT_STARTUP_TRAJECTORY
export D3_CARTESIAN_TEST_EXECUTE=I_CONFIRM_D3_CARTESIAN_SIM_VALIDATED
export D3_POLICY_EXECUTE=I_CONFIRM_D3_PI05_POLICY_TRIAL
$python_bin scripts/evaluate/d3_pi05_safe_rollout.py \
  --checkpoint "$checkpoint" --mode execute --max-steps 3
```

以上仅说明命令，不代表已经批准上机。`--allow-gripper` 是后续单独测试开闭时才使用的显式选项；自动回位始终要求夹爪反馈和命令均已充分张开，防止抓着杯子回 P3。每次结束或中断都撤销本进程的运动权限，并保留安全日志；若触发持久桌面锁存，遵循既有人工恢复 SOP，**不能仅删除锁存文件重新运行**。

## 已知限制

- 额外桌面边界来自现有测量/仿真模型，不是独立的实时测距或力觉碰撞检测，不能保证覆盖移动的杯子、人手、线缆和桌面位置变化。
- 点到点低速试验不能评价最终 VLA 的跟随速度、闭环推理频率或抓放成功率。扩大速度和执行步数需要单独的延迟、稳定性和安全验证。
- `shadow` 的关节状态是合成的；只有 `execute` 使用真实关节与夹爪反馈。本脚本没有执行过真机验证。
