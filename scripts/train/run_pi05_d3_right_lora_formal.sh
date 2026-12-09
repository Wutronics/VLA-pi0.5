#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
python_bin="${LEROBOT_PYTHON:-/home/ubuntu/miniconda3/envs/lerobot/bin/python}"
dataset_root="$project_root/data/data129_2_annotated_2cam"
steps="${1:-30000}"
run_dir="${2:-$project_root/outputs/train/pi05_d3_right_lora_formal_$(date +%Y%m%d_%H%M%S)}"

if [[ ! "$steps" =~ ^[1-9][0-9]*$ ]]; then
  echo "steps must be a positive integer" >&2
  exit 2
fi
if [[ -e "$run_dir" ]]; then
  echo "Output directory already exists; refusing to overwrite: $run_dir" >&2
  exit 2
fi
if [[ ! -f "$dataset_root/meta/info.json" || ! -f "$dataset_root/meta/stats.json" ]]; then
  echo "Missing local annotated dataset: $dataset_root" >&2
  exit 1
fi
if [[ ! -x "$python_bin" ]]; then
  echo "Missing LeRobot Python: $python_bin" >&2
  exit 1
fi

cd "$project_root"
export HF_ENDPOINT=https://huggingface.co

"$python_bin" -m lerobot.scripts.lerobot_train \
  --dataset.repo_id=Wutronics/data129_2_annotated_2cam \
  --dataset.root="$dataset_root" \
  --dataset.video_backend=pyav \
  --dataset.use_imagenet_stats=false \
  --dataset.eval_split=0.1 \
  --policy.path=lerobot/pi05_base \
  --policy.input_features=null \
  --policy.dtype=bfloat16 \
  --policy.device=cuda \
  --policy.gradient_checkpointing=true \
  --policy.push_to_hub=false \
  --policy.use_relative_actions=false \
  --policy.optimizer_lr=0.0001 \
  --policy.scheduler_warmup_steps=100 \
  --policy.scheduler_decay_steps="$steps" \
  --peft.method_type=LORA \
  --peft.r=8 \
  --peft.lora_alpha=8 \
  --batch_size=2 \
  --num_workers=2 \
  --steps="$steps" \
  --seed=1000 \
  --log_freq=100 \
  --eval_steps=2000 \
  --max_eval_samples=512 \
  --save_freq=5000 \
  --env_eval_freq=0 \
  --output_dir="$run_dir" \
  --job_name=pi05_d3_right_lora_formal
