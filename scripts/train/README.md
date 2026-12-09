# Training scripts

## D3 右臂 π0.5 LoRA 本地试训

使用本地 `data/data129_2_annotated_2cam` 数据集（两路相机、8 维关节/夹爪状态和动作）。脚本只在本机保存检查点，不上传数据或权重。

```bash
cd /home/ubuntu/wt
bash scripts/train/run_pi05_d3_right_lora_smoke.sh
```

默认运行 5 个优化步，批量大小 1，LoRA rank 8，bf16，启用梯度检查点。可选参数是步数和输出目录：

```bash
bash scripts/train/run_pi05_d3_right_lora_smoke.sh 5 /home/ubuntu/wt/outputs/train/my_smoke_run
```

脚本固定使用 Hugging Face 官方端点读取 `lerobot/pi05_base` 和 PaliGemma tokenizer；运行前可用 `HF_ENDPOINT=https://huggingface.co hf auth whoami` 确认账号。首次下载基础权重约 14 GB。检查点保存在输出目录的 `checkpoints/last/pretrained_model/`。短程试训只验证训练链路、显存和检查点，不用于评价策略成功率。实测结果见 [试训记录](../../docs/training/pi05-d3-right-lora-smoke-2026-12-09.md)。

## D3 右臂 π0.5 LoRA 正式训练

在本机运行 30,000 步、batch 2、LoRA rank 8。按 episode 留出约 10% 做离线验证，每 2,000 步计算一次验证损失，每 5,000 步保存一次检查点。只在本机保存，不上传数据或模型，也不连接 D3 控制器。

```bash
cd /home/ubuntu/wt
bash scripts/train/run_pi05_d3_right_lora_formal.sh
```

第一个参数可覆盖步数，第二个参数可指定一个尚不存在的输出目录。训练状态见输出目录中的检查点和终端日志。该离线验证损失不等于真实抓取成功率；验证采样上限为 512 帧，最终仍需独立回放/真机评估。训练安排见 [正式训练方案](../../docs/training/pi05-d3-right-lora-formal-2026-12-09.md)。
