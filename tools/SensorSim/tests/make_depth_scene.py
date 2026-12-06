#!/usr/bin/env python3
"""Generate deterministic PCD scenes for the SensorSim depth renderer tests."""

from pathlib import Path

import numpy as np

OUTPUT = Path(__file__).resolve().parent / "data" / "depth_scenes"


def write_pcd(path, points):
    points = np.asarray(points, dtype="<f4")
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    xyz_i = np.empty((points.shape[0], 4), dtype="<f4")
    xyz_i[:, :3] = points
    xyz_i[:, 3] = 0.0
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {xyz_i.shape[0]}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {xyz_i.shape[0]}\n"
        "DATA binary\n"
    )
    with path.open("wb") as handle:
        handle.write(header.encode("ascii"))
        xyz_i.tofile(handle)


def write_ply(path, points):
    points = np.asarray(points, dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    header = (
        "ply\n"
        "format ascii 1.0\n"
        f"element vertex {points.shape[0]}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "end_header\n"
    )
    with path.open("w", encoding="ascii") as handle:
        handle.write(header)
        np.savetxt(handle, points, fmt="%.6f")


def grid(x_range, y_range, step, z):
    x = np.arange(x_range[0], x_range[1] + step * 0.5, step, dtype=np.float32)
    y = np.arange(y_range[0], y_range[1] + step * 0.5, step, dtype=np.float32)
    x_grid, y_grid = np.meshgrid(x, y, indexing="xy")
    points = np.column_stack((
        x_grid.reshape(-1), y_grid.reshape(-1),
        np.full(x_grid.size, z, dtype=np.float32)))
    return points


def wall(x, y_range, z_range, step):
    y = np.arange(y_range[0], y_range[1] + step * 0.5, step, dtype=np.float32)
    z = np.arange(z_range[0], z_range[1] + step * 0.5, step, dtype=np.float32)
    y_grid, z_grid = np.meshgrid(y, z, indexing="xy")
    return np.column_stack((
        np.full(y_grid.size, x, dtype=np.float32),
        y_grid.reshape(-1), z_grid.reshape(-1)))


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)

    write_pcd(OUTPUT / "plane_z5.pcd", grid((-5.0, 5.0), (-3.0, 3.0), 0.02, 5.0))
    write_pcd(OUTPUT / "offaxis.pcd", [[3.0, 0.0, 4.0]])
    write_pcd(OUTPUT / "offaxis_offset.pcd", [[3.025, 0.025, 4.0]])
    write_pcd(OUTPUT / "occlusion.pcd", np.vstack((
        grid((-0.5, 0.5), (-0.5, 0.5), 0.01, 3.0),
        grid((-5.0, 5.0), (-3.0, 3.0), 0.02, 5.0),
    )))
    write_pcd(OUTPUT / "quadrants.pcd", [
        [-2.0, -1.5, 4.0],
        [2.0, -1.5, 4.0],
        [-2.0, 1.5, 4.0],
        [2.0, 1.5, 4.0],
    ])
    write_pcd(OUTPUT / "range.pcd", [
        [0.02, 0.0, 0.05],
        [0.0, 0.0, 5.0],
        [2.0, 0.0, 25.0],
    ])
    write_pcd(OUTPUT / "splat_point.pcd", [[3.0, 0.0, 4.0]])
    write_pcd(OUTPUT / "splat_near.pcd", [[0.0, 0.0, 1.0]])
    write_pcd(OUTPUT / "splat_far.pcd", [[0.0, 0.0, 10.0]])
    write_pcd(OUTPUT / "gap.pcd", [[-0.3, 0.0, 5.0], [0.3, 0.0, 5.0]])
    server_wall_points = np.vstack((
        wall(3.0, (-0.5, 0.5), (-0.5, 0.5), 0.01),
        wall(5.0, (-5.0, 5.0), (-1.0, 1.0), 0.02),
    ))
    write_pcd(OUTPUT / "server_wall.pcd", server_wall_points)
    write_ply(OUTPUT / "server_wall.ply", server_wall_points)

    for path in sorted(OUTPUT.glob("*.pcd")):
        print("wrote %s" % path)


if __name__ == "__main__":
    main()
