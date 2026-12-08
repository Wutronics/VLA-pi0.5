#!/usr/bin/env python3
"""View a completed local D3 LeRobot episode in Rerun's browser viewer.

This script only reads dataset files. It does not import the D3 controller SDK,
open cameras, or connect to the exoskeleton.
"""

import argparse
from pathlib import Path
import socket


PROJECT_ROOT = Path(__file__).resolve().parents[2]
DATASET_PARENT = PROJECT_ROOT / "data/datasets_v3"
REPO_ID = "d3_right_exo_teleop"


def latest_dataset() -> Path:
    candidates = sorted(DATASET_PARENT.glob("d3_right_*"), reverse=True)
    for candidate in candidates:
        if (candidate / "meta/info.json").is_file() and (
            candidate / "meta/stats.json"
        ).is_file():
            return candidate
    raise FileNotFoundError(f"No completed D3 dataset found under {DATASET_PARENT}")


def require_free_port(port: int) -> None:
    with socket.socket() as sock:
        try:
            sock.bind(("127.0.0.1", port))
        except OSError as exc:
            raise RuntimeError(f"Port {port} is in use; stop the old viewer or choose another port") from exc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset-root", type=Path, help="Local dataset directory; defaults to latest completed D3 session")
    parser.add_argument("--episode-index", type=int, default=0)
    parser.add_argument("--web-port", type=int, default=9090)
    parser.add_argument("--grpc-port", type=int, default=9876)
    parser.add_argument("--check-only", action="store_true", help="Validate local data without starting a web server")
    args = parser.parse_args()

    root = (args.dataset_root or latest_dataset()).expanduser().resolve()
    if args.episode_index < 0:
        parser.error("--episode-index must be nonnegative")
    if not args.check_only:
        for port in (args.web_port, args.grpc_port):
            require_free_port(port)

    from lerobot.datasets import LeRobotDataset

    dataset = LeRobotDataset(
        repo_id=REPO_ID,
        root=root,
        episodes=[args.episode_index],
        video_backend="pyav",  # torchcodec is broken in the current lerobot env.
    )
    if not len(dataset):
        parser.error(f"Episode {args.episode_index} contains no frames")
    # Check one synchronized sample and all configured video streams before
    # opening a browser viewer, so decoder failures surface immediately.
    sample = dataset[0]
    camera_keys = list(dataset.meta.camera_keys)
    missing = [key for key in camera_keys if key not in sample]
    if missing:
        parser.error(f"Missing camera frames: {missing}")

    print(f"Dataset: {root}", flush=True)
    print(f"Episode: {args.episode_index}/{dataset.meta.total_episodes - 1} ({len(dataset)} frames)", flush=True)
    print(f"Cameras: {', '.join(camera_keys)}", flush=True)
    if args.check_only:
        print("PASS: LeRobot dataset and first synchronized frame are readable", flush=True)
        return 0

    from lerobot.scripts.lerobot_dataset_viz import visualize_dataset

    print(f"Open in this computer's browser: http://127.0.0.1:{args.web_port}", flush=True)
    print("Press Ctrl+C in this terminal to stop the viewer; collection is unaffected.", flush=True)
    try:
        visualize_dataset(
            dataset,
            episode_index=args.episode_index,
            mode="distant",
            web_port=args.web_port,
            grpc_port=args.grpc_port,
            batch_size=8,
            num_workers=0,
            display_compressed_images=True,
        )
    except KeyboardInterrupt:
        print("Viewer stopped", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
