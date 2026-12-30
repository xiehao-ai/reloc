#!/usr/bin/env python3

import argparse
from pathlib import Path
import subprocess
import sys


DATA_ROOT = Path("/home/xiehao/data/60suo")


def run_tool(executable, **parameters):
    command = ["ros2", "run", "tools", executable, "--ros-args"]
    for name, value in parameters.items():
        command.extend(["-p", f"{name}:={value}"])
    print(f"\n[Pipeline] Running: {' '.join(command)}", flush=True)
    result = subprocess.run(command)
    if result.returncode != 0:
        sys.exit(f"[Pipeline] {executable} exited with status {result.returncode}")


def main():
    parser = argparse.ArgumentParser(description="准备离线重定位需要的地图分块和采样点")
    parser.add_argument("--map-pcd", type=Path, default=DATA_ROOT / "cloud_03.pcd")
    parser.add_argument("--output-root", type=Path, default=Path("/home/xiehao/global_reloc_ws/offline_build_h050"))
    parser.add_argument("--has-intensity", choices=("true", "false"), default="false")
    parser.add_argument("--lidar-height", type=float, default=0.5, help="LiDAR height above local ground in metres")
    args = parser.parse_args()

    root = args.output_root.resolve()
    blocks = root / "map_blocks"
    index = blocks / "blocks_index.csv"
    ground = root / "ground"
    viewpoints = root / "viewpoint_results"
    if index.exists():
        sys.exit(f"[Pipeline] Block index already exists: {index}")
    run_tool("outdoor_map_sampler", input_pcd=args.map_pcd.resolve(), output_dir=blocks,
             overlap=0.0, has_intensity=args.has_intensity)
    if not index.is_file():
        sys.exit(f"[Pipeline] Missing block index: {index}")
    run_tool("ground_extractor", input=blocks / "blocks", output_dir=ground)
    run_tool("viewpoint_sampler", ground_dir=ground, blocks_index=index,
             blocks_dir=blocks / "blocks", output_dir=viewpoints,
             lidar_height=args.lidar_height, ground_search_radius=1.0, min_ground_confidence=0.5, scan_radius=30.0)
    print("\n[Pipeline] Map blocks, ground and viewpoints prepared.")


if __name__ == "__main__":
    main()
