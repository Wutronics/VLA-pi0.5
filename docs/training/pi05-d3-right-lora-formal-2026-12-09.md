# D3 右臂 π0.5 LoRA 正式训练安排（2026-12-09）

## 目标与边界

在 RTX 4090 上训练一个纸杯放入左侧篮子的右臂 π0.5 LoRA 候选策略。训练只读取本地两相机 LeRobot v3 数据集，不接入真机、不将数据集或权重上传 Hub/GitHub。当前训练完成也只表示得到候选权重，不能自动获准真机执行。

## 数据与划分

- 输入：`data/data129_2_annotated_2cam`，114 episodes、36,125 帧、30 FPS；第一人称与右腕相机、8 维右臂关节及夹爪状态/动作。
- 使用 LeRobot 内建 `dataset.eval_split=0.1`，按任务将最后 `ceil(114×0.1)=12` 个 episode 留作验证，前 102 个用于训练。固定随机种子 1000。
- 验证损失每 2,000 步计算一次；当前 LeRobot `max_eval_samples=512` 选择验证集的前 512 帧，因此是低成本趋势指标，不代表所有 12 段的表现。最终评估需覆盖全部留出 episode 并检查任务成功率。
- 数据集 `meta/stats.json` 来源于完整数据集，归一化统计包含留出集，存在轻微统计泄漏；正式对比实验前应重算仅训练集统计。

## 训练配置

| 项目 | 设定 |
| --- | --- |
| 基座 | `lerobot/pi05_base` |
| 方法 | LoRA rank 8、alpha 8；bf16；梯度检查点 |
| 批量与步数 | batch 2，30,000 步（约 60,000 次采样，约 1.9 个训练集帧数） |
| 优化器 | π0.5 配置默认优化器，峰值学习率 1e-4，100 步预热，30,000 步衰减 |
| 记录与检查点 | 每 100 步日志；每 5,000 步及结束保存 |
| 验证 | 每 2,000 步，最多 512 帧 |
| 输出 | `outputs/train/pi05_d3_right_lora_formal_*`（Git 忽略） |

## 执行和验收

1. 短预检：同一脚本运行 10 步，确认 batch 2 的显存、前向/反向及保存正常。
2. 正式运行：`bash scripts/train/run_pi05_d3_right_lora_formal.sh`；保留完整日志和配置。
3. 监控训练与验证损失、有限梯度、显存、检查点。出现 NaN、OOM 或验证损失持续上升时暂停并分析，不将其解释为成功。
4. 完成后验证 LoRA 检查点可加载，再做独立离线回放和有安全约束的真机评估。真实成功率、碰撞和急停情况必须单独记录。

恢复中断训练应使用 LeRobot `--resume=true --config_path=<checkpoints/last/pretrained_model/train_config.json>`，不要直接重运行同一输出目录的脚本（脚本拒绝覆盖）。

## 本次运行

- 10 步预检完成，输出在 `outputs/train/pi05_d3_right_lora_formal_preflight_20261209`。
- 正式运行由用户级 systemd 服务 `pi05-d3-lora-20261209.service` 托管；输出目录为 `outputs/train/pi05_d3_right_lora_formal_20261209_1546`，日志为同名 `.log` 文件。服务运行在本机，不依赖当前终端窗口。
- 查询状态：`systemctl --user status pi05-d3-lora-20261209.service`。
- 跟踪日志：`tail -f outputs/train/pi05_d3_right_lora_formal_20261209_1546.log`。
- 如需主动中止训练：`systemctl --user stop pi05-d3-lora-20261209.service`。这不会删除已保存的检查点，但未到保存步数的更新不会保留。

## SwanLab 跟踪

训练开始后才增加 SwanLab，因此使用独立日志桥接进程回放并跟踪 LeRobot 标量日志，**不重启训练或读取图像**。桥接器记录 `train/loss`、梯度范数、学习率、吞吐、显存及 `eval/loss`，步数与原训练日志对齐。它只镜像现有日志，不改变优化过程。运行服务为 `pi05-d3-swanlab-20261209.service`，输出目录为本次训练目录下的 `swanlog/`。目前使用 SwanLab `local` 模式，不向云端上传；需要云端查看时先登录 SwanLab，再同步这份本地记录。

本机安装在独立环境 `.venv-swanlab`，不改动正在运行的 LeRobot 环境。SwanLab 0.10.6 的本地面板由 `pi05-d3-swanlab-watch-20261209.service` 托管，地址为 `http://127.0.0.1:5092`；有效实验 ID 为 `k0thl5er`。首次桥接启动时因 SDK 属性变化生成过一个空的失败实验，查看时请选择此有效实验。

```bash
systemctl --user status pi05-d3-swanlab-20261209.service
tail -f outputs/train/pi05_d3_right_lora_formal_20261209_1546/swanlab_bridge.log
```

云端连接由机器持有人在本机终端完成，不要把 API Key 放进仓库、命令参数或聊天消息：

```bash
cd /home/ubuntu/wt
.venv-swanlab/bin/swanlab login
.venv-swanlab/bin/swanlab verify
```

API Key 在 SwanLab 账号的 Settings 页面获取。登录成功后，可用 `.venv-swanlab/bin/swanlab sync outputs/train/pi05_d3_right_lora_formal_20261209_1546/swanlog/run-20261209_160505-k0thl5er` 将本地标量记录上传至云端。同步仅包含 SwanLab 运行记录，不含训练图像数据或模型权重；请在同步前确认项目和账号归属。

已于 2026-12-09 确认本机登录账号为 `Wutronics`，首轮同步到 SwanLab 云端 `Wutronics/d3-pi05` 项目，实验 ID 为 `tc0yoomr`，首轮上传 607 条记录。云端实验地址：<https://swanlab.cn/@Wutronics/d3-pi05/runs/tc0yoomr>。`pi05-d3-swanlab-sync-20261209.service` 每 60 秒使用该 ID 增量同步，训练结束后再执行最后一次同步；这与训练进程和本地桥接器相互独立。
