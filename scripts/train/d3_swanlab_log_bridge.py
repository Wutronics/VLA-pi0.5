#!/usr/bin/env python3
"""Mirror an already-running LeRobot training log into a SwanLab experiment.

This sidecar never imports LeRobot or touches the model/robot. It replays existing
scalar lines and then follows appended lines. It is intentionally independent of
the training process so tracking can be added without restarting optimization.
"""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

TRAIN_RE = re.compile(r"\bstep:(\d+)([KMB]?)\s")
PROGRESS_RE = re.compile(r"Training:.*?(\d+)/(\d+)")
EVAL_RE = re.compile(r"\bstep\s+(\d+):\s+eval_loss=([0-9.eE+-]+)")
METRIC_RE = re.compile(r"\b(loss|grdn|lr|updt_s|data_s|smp/s|mem_gb|epch):([0-9.eE+-]+)")
SCALES = {"": 1, "K": 1_000, "M": 1_000_000, "B": 1_000_000_000}
NAMES = {
    "loss": "train/loss",
    "grdn": "train/grad_norm",
    "lr": "train/learning_rate",
    "updt_s": "train/update_seconds",
    "data_s": "train/dataload_seconds",
    "smp/s": "train/samples_per_second",
    "mem_gb": "system/gpu_allocated_gb",
    "epch": "train/epochs",
}


def parse_line(line: str) -> tuple[str, int, dict[str, float]] | None:
    """Return a SwanLab point, preserving the exact step from tqdm progress."""
    eval_match = EVAL_RE.search(line)
    if eval_match:
        return "eval", int(eval_match.group(1)), {"eval/loss": float(eval_match.group(2))}

    train_match = TRAIN_RE.search(line)
    if not train_match:
        return None
    progress = list(PROGRESS_RE.finditer(line))
    if progress:
        step = int(progress[-1].group(1))
    else:
        step = int(train_match.group(1)) * SCALES[train_match.group(2)]
        # LeRobot abbreviates steps (e.g. 2K) after 1,000. Without the
        # adjacent tqdm counter this is ambiguous, so do not misplot it.
        if train_match.group(2):
            return None
    values = {NAMES[key]: float(value) for key, value in METRIC_RE.findall(line)}
    return ("train", step, values) if "train/loss" in values else None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log-path", required=True, type=Path)
    parser.add_argument("--run-dir", required=True, type=Path)
    parser.add_argument("--mode", choices=("local", "offline", "cloud"), default="local")
    parser.add_argument("--project", default="d3-pi05")
    parser.add_argument("--experiment-name", default="d3-right-lora-formal-20261209")
    parser.add_argument("--poll-seconds", type=float, default=2.0)
    args = parser.parse_args()
    if args.poll_seconds <= 0:
        parser.error("--poll-seconds must be positive")
    if not args.log_path.is_file():
        parser.error(f"training log not found: {args.log_path}")

    import swanlab

    run = swanlab.init(
        project=args.project,
        experiment_name=args.experiment_name,
        description="Live scalar mirror of the existing LeRobot run; no trainer restart.",
        mode=args.mode,
        logdir=str(args.run_dir / "swanlog"),
        config={
            "source_log": str(args.log_path),
            "source_run_dir": str(args.run_dir),
            "base_model": "lerobot/pi05_base",
            "dataset": "data129_2_annotated_2cam",
            "train_episodes": 102,
            "eval_episodes": 12,
            "steps": 30000,
            "batch_size": 2,
            "lora_rank": 8,
            "mirror_of_existing_process": True,
        },
    )
    print(f"SwanLab run: {run.id}", flush=True)
    print(f"SwanLab logdir: {args.run_dir / 'swanlog'}", flush=True)
    position = 0
    pending = ""
    last_step = {"train": -1, "eval": -1}
    finished = False
    try:
        while not finished:
            with args.log_path.open("r", encoding="utf-8", errors="replace") as source:
                source.seek(position)
                chunk = source.read()
                position = source.tell()
            if not chunk:
                time.sleep(args.poll_seconds)
                continue
            pieces = re.split(r"[\r\n]", pending + chunk)
            pending = pieces.pop()
            for line in pieces:
                point = parse_line(line)
                if point is not None:
                    kind, step, values = point
                    if step > last_step[kind]:
                        run.log(values, step=step)
                        last_step[kind] = step
                        print(f"{kind} step={step}: {values}", flush=True)
                if "End of training" in line:
                    finished = True
                    break
    except KeyboardInterrupt:
        print("SwanLab bridge stopped; training is unchanged.", flush=True)
    finally:
        run.finish()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
