# D3 右臂 π0.5 LoRA 本地试训记录（2026-12-09）

## 结论

RTX 4090 24 GB 已完成 `lerobot/pi05_base` 的 5 步 LoRA 试训，并成功保存、重新加载适配器。此结果证明当前两相机数据和本机软件链路可以运行 π0.5 LoRA；5 步损失不能代表抓取成功率或模型收敛。

## 输入与配置

| 项目 | 实测配置 |
| --- | --- |
| 数据集 | 本地 `data/data129_2_annotated_2cam`；LeRobot v3，114 episodes，36,125 帧，30 FPS |
| 任务文本 | `Place the paper cup in the basket on the left.` |
| 视觉 | `observation.images.first_person` 与 `observation.images.right_wrist`，均为 640×480 |
| 状态与动作 | 7 个右臂关节加 1 个夹爪开度/目标，8 维；关节为 rad，夹爪为 m |
| 基础模型 | `lerobot/pi05_base`，快照 `22c30e5b34f9e7ab738b1b34fc2fc5ecfe2d28f0` |
| 训练 | LoRA rank 8、alpha 8；batch 1；bf16；梯度检查点；5 步；学习率峰值 1e-4 |
| 归一化 | π0.5 对状态、动作使用数据集的 1%/99% 分位数；夹爪与关节分别按各自维度统计量缩放 |
| 设备 | NVIDIA RTX 4090 24,564 MiB；驱动 580.173.02 |
| 软件 | LeRobot 0.6.1、PyTorch 2.11.0+cu130、Transformers 5.5.4、PEFT 0.19.1 |

运行命令：

```bash
bash scripts/train/run_pi05_d3_right_lora_smoke.sh
```

## 实测结果

训练日志报告 643,584 个可训练参数 / 4,144,048,400 个总参数（约 0.0155%）。5 步损失依次为 `0.253、0.532、0.379、0.218、0.528`，梯度范数均为有限值。日志中的 GPU 最大已分配显存为约 8.98 GiB。首次基础权重下载约 13.47 GiB；下载完成后，5 步优化与保存约 2 秒。

本机检查点：`outputs/train/pi05_d3_right_lora_smoke_20261209_112757/checkpoints/last/pretrained_model/`。其中 `adapter_model.safetensors` 为 2,587,184 字节，含 76 个有限值张量；`adapter_config.json` 指向 `lerobot/pi05_base`，并记录 LoRA rank 8、alpha 8。目录还包含策略配置、预处理/后处理统计和可续训状态。已从该目录重新加载为 `PeftModel`，确认实际使用两路相机，仍有 643,584 个可训练参数。

模型初始化时 LeRobot 输出两条 vision patch embedding key 提示，但紧接着报告 812 个键重映射成功、所有键加载成功；5 步训练和重载均未报错。

保存的策略配置还列出了数据集中的 `observation.joystick` 和 `observation.button`。π0.5 实际使用的视觉键只有上述两路相机，状态输入键为 `observation.state`；服务端正式训练前宜把非策略输入从数据集契约中清理，避免部署配置留下多余字段。

## 后续使用边界

这轮没有保留验证集，也没有真机部署，因此不能据此判断策略质量。下一步应按 episode 划分训练/验证集，进行更长的 LoRA 训练并观察验证损失，再在仿真与真机安全约束下评估抓取成功率。当前本地数据、基础权重和检查点不上传 GitHub；仓库只保留运行脚本和本记录。
