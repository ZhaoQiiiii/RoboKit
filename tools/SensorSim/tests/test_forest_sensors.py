#!/usr/bin/env python3
"""Forest-map SensorSim acceptance: geometry, timing and validity metrics.

Usage:
  test_forest_sensors.py --binary PATH --map PATH --output-dir PATH

The script selects free-space poses from the map itself (never assumes the
origin is safe), then exercises the lidar/depth/both modes through the
ROS-free SensorClient. It records per-mode frame latency P50/P95, measured
frame rate and the finite-depth pixel ratio. It never treats the configured
rate as an achieved rate.
"""

import argparse
import hashlib
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
ROBOKIT_ROOT = ROOT.parent.parent
RUNTIME = ROOT / "runtime"
DEFAULT_BINARY = ROOT / "build" / "sensor_sim_tcp"
DEFAULT_CONFIG = ROBOKIT_ROOT / "logs" / "configs" / "sensorsim.yaml"
if not DEFAULT_CONFIG.is_file():
    subprocess.run(
        [sys.executable,
         str(ROBOKIT_ROOT / "scripts" / "lib" / "render_default_configs.py"),
         str(ROBOKIT_ROOT / "configs" / "base.yaml"),
         str(DEFAULT_CONFIG.parent), "--tool", "sensorsim"],
        check=True)

sys.path.insert(0, str(RUNTIME))

from scene_reader import load_scene_xyz_i  # noqa: E402
from sensor_client import SensorClient  # noqa: E402


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def percentile(values, fraction):
    if not values:
        return None
    return float(np.percentile(np.asarray(values, dtype=np.float64),
                               fraction * 100.0))


class ForestServer:
    def __init__(self, binary, config, scene):
        self.binary = Path(binary)
        self.config = Path(config)
        self.scene = Path(scene)
        self.mode = yaml.safe_load(self.config.read_text(encoding="utf-8"))["mode"]
        self.pose_port = free_port()
        self.cloud_port = free_port()
        self.depth_port = free_port()
        self.process = None
        self.output = []
        self.output_lock = threading.Lock()
        self.reader = None

    def start(self, timeout=180.0):
        self.process = subprocess.Popen(
            [
                str(self.binary),
                "--pcd_file", str(self.scene),
                "--config_file", str(self.config),
                "--host", "127.0.0.1",
                "--pose_port", str(self.pose_port),
                "--cloud_port", str(self.cloud_port),
                "--depth_port", str(self.depth_port),
            ],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        self.wait_for("pose listening", timeout)
        if self.mode in ("lidar", "both"):
            self.wait_for("cloud listening", timeout)
        if self.mode in ("depth", "both"):
            self.wait_for("depth listening", timeout)
        return self

    def _read(self):
        for line in self.process.stdout:
            with self.output_lock:
                self.output.append(line)

    def text(self):
        with self.output_lock:
            return "".join(self.output)

    def wait_for(self, marker, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if marker in self.text():
                return
            if self.process.poll() is not None:
                raise RuntimeError("server exited:\n" + self.text())
            time.sleep(0.05)
        raise RuntimeError("timeout waiting for %r:\n%s" % (marker, self.text()))

    def stop(self):
        if self.process is None:
            return
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        if self.reader is not None and self.reader.is_alive():
            self.reader.join(timeout=2)
        if self.process.stdout is not None:
            self.process.stdout.close()

    def __enter__(self):
        return self.start()

    def __exit__(self, exc_type, exc, traceback):
        self.stop()


def select_poses(points, count=6, seed=20261206):
    xyz = np.asarray(points[:, :3], dtype=np.float64)
    rng = np.random.default_rng(seed)
    resolution = 0.25
    voxels = np.floor(xyz / resolution).astype(np.int64)
    occupied = set(map(tuple, np.unique(voxels, axis=0)))
    low = np.percentile(xyz, 5, axis=0)
    high = np.percentile(xyz, 95, axis=0)
    x_low, x_high = max(low[0], -40.0), min(high[0], 25.0)
    y_low, y_high = max(low[1], -12.0), min(high[1], 52.0)
    z_low, z_high = 1.5, min(high[2], 3.2)
    if z_high <= z_low:
        z_low, z_high = float(low[2]) + 0.5, float(low[2]) + 2.0

    for clearance in (0.9, 0.7, 0.5):
        radius_cells = int(math.ceil(clearance / resolution))
        poses = []
        attempts = 0
        while len(poses) < count and attempts < 50000:
            attempts += 1
            x = float(rng.uniform(x_low, x_high))
            y = float(rng.uniform(y_low, y_high))
            z = float(rng.uniform(z_low, z_high))
            center = np.floor(np.array([x, y, z]) / resolution).astype(int)
            free = True
            for dx in range(-radius_cells, radius_cells + 1):
                for dy in range(-radius_cells, radius_cells + 1):
                    for dz in range(-radius_cells, radius_cells + 1):
                        if tuple(center + np.array([dx, dy, dz])) in occupied:
                            free = False
                            break
                    if not free:
                        break
                if not free:
                    break
            if free:
                yaw = float(rng.uniform(-math.pi, math.pi))
                poses.append({
                    "position": [x, y, z],
                    "yaw": yaw,
                    "orientation_xyzw": [0.0, 0.0, math.sin(yaw / 2.0),
                                         math.cos(yaw / 2.0)],
                })
        if len(poses) >= 3:
            return poses
    raise RuntimeError("无法从地图中找到足够的自由位姿")


def make_config(directory, mode):
    data = yaml.safe_load(DEFAULT_CONFIG.read_text(encoding="utf-8"))
    data["mode"] = mode
    path = Path(directory) / ("sensors_%s.yaml" % mode)
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return path


def receive_one(client, kind, sequence, timeout=30.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if kind == "depth":
            header, array = client.receive_depth(1.0)
        else:
            header, array = client.receive_cloud(1.0)
        if header["pose_seq"] == sequence:
            return header, array
    raise RuntimeError("timeout waiting for %s pose_seq=%d" % (kind, sequence))


def measure_rate(client, kind, sequence, window=3.0):
    deadline = time.monotonic() + window
    count = 0
    latencies = []
    while time.monotonic() < deadline:
        started = time.monotonic()
        try:
            if kind == "depth":
                header, _ = client.receive_depth(0.5)
            else:
                header, _ = client.receive_cloud(0.5)
        except TimeoutError:
            continue
        if header["pose_seq"] != sequence:
            continue
        latencies.append(time.monotonic() - started)
        count += 1
    return {
        "frames": count,
        "measured_hz": count / window,
        "latency_ms_p50": percentile(latencies, 0.50),
        "latency_ms_p95": percentile(latencies, 0.95),
    }


def run_mode(binary, map_path, config_path, mode, poses, output_dir):
    """Run one sensor mode; return its report dictionary."""
    positions = [pose["position"] for pose in poses]
    orientations = [pose["orientation_xyzw"] for pose in poses]
    report = {"mode": mode, "poses": len(poses)}
    finite_ratios = []
    depth_latencies = []
    cloud_latencies = []
    depth_frames = 0
    cloud_frames = 0
    cloud_non_empty = 0
    depth_has_valid_frame = False
    cloud_has_valid_frame = False

    with ForestServer(binary, config_path, map_path) as server:
        client = SensorClient(
            "127.0.0.1", server.pose_port,
            cloud_port=server.cloud_port if mode in ("lidar", "both") else None,
            depth_port=server.depth_port if mode in ("depth", "both") else None)
        try:
            for index, (position, orientation) in enumerate(
                    zip(positions, orientations)):
                sequence = index + 1
                stamp_sec = 1000 + sequence
                started = time.monotonic()
                client.send_pose(position, orientation, stamp_sec, 0)
                if mode in ("depth", "both"):
                    header, depth = receive_one(client, "depth", sequence)
                    depth_latencies.append((time.monotonic() - started) * 1000.0)
                    depth_frames += 1
                    if header["stamp_sec"] != stamp_sec or header["stamp_nsec"] != 0:
                        raise RuntimeError("depth stamp mismatch")
                    if header["frame_id"] != "depth_optical":
                        raise RuntimeError("depth frame_id mismatch")
                    if depth.shape != (int(header["height"]),
                                       int(header["width"])):
                        raise RuntimeError("depth shape mismatch")
                    finite = np.isfinite(depth)
                    ratio = float(finite.mean())
                    finite_ratios.append(ratio)
                    if finite.any():
                        depth_has_valid_frame = True
                        values = depth[finite]
                        if values.min() < float(header["near_m"]) - 0.01 or \
                                values.max() > float(header["far_m"]) + 0.01:
                            raise RuntimeError("depth outside near/far")
                if mode in ("lidar", "both"):
                    cloud_started = time.monotonic()
                    header, points = receive_one(client, "cloud", sequence)
                    cloud_latencies.append(
                        (time.monotonic() - cloud_started) * 1000.0)
                    cloud_frames += 1
                    if header["stamp_sec"] != stamp_sec or header["stamp_nsec"] != 0:
                        raise RuntimeError("cloud stamp mismatch")
                    if header["frame_id"] != "world":
                        raise RuntimeError("cloud frame_id mismatch")
                    if points.shape[1] != 4:
                        raise RuntimeError("cloud shape mismatch")
                    if not np.isfinite(points).all():
                        raise RuntimeError("cloud contains non-finite values")
                    if len(points) > 0:
                        cloud_non_empty += 1
                        distances = np.linalg.norm(
                            points[:, :3] - np.asarray(position, dtype=np.float32),
                            axis=1)
                        if distances.max() > 10.5:
                            raise RuntimeError("cloud outside sensing horizon")
                        if distances.min() < 0.05:
                            raise RuntimeError("cloud inside sensing blind")
                        cloud_has_valid_frame = True

            # Measure achieved rates separately; configured rates are not assumed.
            if mode in ("depth", "both"):
                client.send_pose(positions[0], orientations[0],
                                 int(time.time()), 0)
                report["depth_rate"] = measure_rate(
                    client, "depth", client.pose_seq)
            if mode in ("lidar", "both"):
                client.send_pose(positions[0], orientations[0],
                                 int(time.time()), 0)
                report["cloud_rate"] = measure_rate(
                    client, "cloud", client.pose_seq)
        finally:
            client.close()

    if depth_frames:
        report["depth_frames"] = depth_frames
        report["depth_has_valid_frame"] = bool(depth_has_valid_frame)
        report["finite_ratio_mean"] = float(np.mean(finite_ratios))
        report["finite_ratio_min"] = float(np.min(finite_ratios))
        report["finite_ratio_max"] = float(np.max(finite_ratios))
        report["depth_latency_ms_p50"] = percentile(depth_latencies, 0.50)
        report["depth_latency_ms_p95"] = percentile(depth_latencies, 0.95)
        if not depth_has_valid_frame:
            raise RuntimeError("深度模式没有任何有限有效像素")
    if cloud_frames:
        report["cloud_frames"] = cloud_frames
        report["cloud_non_empty_frames"] = cloud_non_empty
        report["cloud_has_valid_frame"] = bool(cloud_has_valid_frame)
        report["cloud_latency_ms_p50"] = percentile(cloud_latencies, 0.50)
        report["cloud_latency_ms_p95"] = percentile(cloud_latencies, 0.95)
        if not cloud_has_valid_frame:
            raise RuntimeError("点云模式没有任何有效帧")
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", default=os.environ.get(
        "SENSOR_SIM_BINARY", str(DEFAULT_BINARY)))
    parser.add_argument("--map", required=True)
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args(argv)

    binary = Path(args.binary)
    map_path = Path(args.map)
    output_dir = Path(args.output_dir)
    if not binary.is_file():
        raise SystemExit("缺少 binary: %s" % binary)
    if not map_path.is_file():
        raise SystemExit("缺少地图: %s" % map_path)
    output_dir.mkdir(parents=True, exist_ok=True)

    xvfb = None
    if not os.environ.get("DISPLAY"):
        xvfb = subprocess.Popen(
            ["Xvfb", ":96", "-screen", "0", "1280x1024x24", "-ac"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)
        os.environ["DISPLAY"] = ":96"
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")

    digest_before = sha256(map_path)
    try:
        points = load_scene_xyz_i(str(map_path))
        poses = select_poses(points)
        config_dir = output_dir / "configs"
        if config_dir.exists():
            shutil.rmtree(config_dir)
        config_dir.mkdir()
        reports = {}
        for mode in ("lidar", "depth", "both"):
            config_path = make_config(config_dir, mode)
            print("running %s on %s ..." % (mode, map_path.name), flush=True)
            reports[mode] = run_mode(binary, map_path, config_path, mode,
                                     poses, output_dir)
        digest_after = sha256(map_path)
        report = {
            "map": str(map_path),
            "sha256_before": digest_before,
            "sha256_after": digest_after,
            "poses": poses,
            "modes": reports,
        }
        report_path = output_dir / ("%s_report.json" % map_path.stem)
        report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps({mode: reports[mode] for mode in reports}, indent=2))
        if digest_before != digest_after:
            raise SystemExit("PCD SHA256 发生变化")
        print("FOREST_OK %s -> %s" % (map_path, report_path))
        return 0
    finally:
        if xvfb is not None:
            xvfb.terminate()
            try:
                xvfb.wait(timeout=5)
            except subprocess.TimeoutExpired:
                xvfb.kill()


if __name__ == "__main__":
    sys.exit(main())
