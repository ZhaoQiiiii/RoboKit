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


def lidar_direction(distance, azimuth_deg, elevation_deg):
    azimuth = np.deg2rad(azimuth_deg)
    elevation = np.deg2rad(elevation_deg)
    return [
        distance * np.cos(elevation) * np.cos(azimuth),
        distance * np.cos(elevation) * np.sin(azimuth),
        distance * np.sin(elevation),
    ]


def lidar_pixel_grid(width, height, polar_resolution_deg, vertical_fov_deg,
                     distance):
    """One point per LiDAR pixel centre, in the sensor body frame.

    The old LiDAR renderer projects a body point with
    u_ndc = -atan2(y, x) / pi * 360 / yaw_fov and
    v_ndc = atan2(z, hypot(x, y)) / pi * 360 / vertical_fov.  This grid
    places a point exactly on each pixel centre so the active scan pattern
    is observable in the rendered point list.
    """
    del polar_resolution_deg  # width already encodes the 360° / resolution split
    points = []
    for row in range(height):
        elevation = np.pi * (height - 2 * row - 1) / height
        elevation *= vertical_fov_deg / 360.0
        for col in range(width):
            azimuth = -np.pi * (2 * col + 1 - width) / width
            points.append(lidar_direction(
                distance, np.rad2deg(azimuth), np.rad2deg(elevation)))
    return points


def lidar_pixel_point(width, height, col, row, distance, vertical_fov_deg=105.0):
    """Body-frame point projecting to a (possibly fractional) pixel position."""
    azimuth = -np.pi * (2.0 * col + 1.0 - width) / width
    elevation = np.pi * (height - 2.0 * row - 1.0) / height
    elevation *= vertical_fov_deg / 360.0
    return lidar_direction(distance, np.rad2deg(azimuth), np.rad2deg(elevation))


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

    # Depth pixel-centre and clip-boundary probes. Default camera:
    # 160x96, fx=fy=80, cx=79.5, cy=47.5, near=0.1, far=20.
    write_pcd(OUTPUT / "pixel_center.pcd", [[0.0, 0.0, 5.0]])
    # u = 79.5 + 80*0.03125/5 = 80.0 and v = 47.5 + 80*0.03125/5 = 48.0:
    # exactly on the corner shared by pixels (79,47) and (80,48).
    write_pcd(OUTPUT / "pixel_boundary.pcd", [[0.03125, 0.03125, 5.0]])
    # u = 80.0 on the vertical pixel boundary, v = 47.5 at the row centre:
    # llvmpipe assigns it to the lower column (79).
    write_pcd(OUTPUT / "pixel_boundary_x.pcd", [[0.03125, 0.0, 5.0]])
    write_pcd(OUTPUT / "clip_near_exact.pcd", [[0.0, 0.0, 0.1]])
    write_pcd(OUTPUT / "clip_near_inside.pcd", [[0.0, 0.0, 0.100001]])
    write_pcd(OUTPUT / "clip_near_outside.pcd", [[0.0, 0.0, 0.099999]])
    write_pcd(OUTPUT / "clip_far_exact.pcd", [[0.0, 0.0, 20.0]])
    write_pcd(OUTPUT / "clip_far_inside.pcd", [[0.0, 0.0, 19.999]])
    # 1 um inside far is below the D24 depth quantum on llvmpipe and is
    # therefore indistinguishable from the cleared 1.0 depth value.
    write_pcd(OUTPUT / "clip_far_quantized.pcd", [[0.0, 0.0, 19.999999]])
    write_pcd(OUTPUT / "clip_far_outside.pcd", [[0.0, 0.0, 20.000001]])

    # LiDAR reference scenes. Body frame: x forward, y left, z up.
    write_pcd(OUTPUT / "lidar_seam.pcd", [
        lidar_direction(5.0, 179.9, 0.0),
        lidar_direction(5.0, 180.0, 0.0),
        lidar_direction(5.0, -179.9, 0.0),
        lidar_direction(5.0, 0.0, 0.0),
    ])
    # Equal ranges inside one pixel must collapse to one point, and a nearer
    # point must win regardless of input order.
    equal_pixel = lidar_direction(5.0, -1.0, 0.0)
    write_pcd(OUTPUT / "lidar_equal_range.pcd", [
        equal_pixel,
        equal_pixel,
        [6.0 * equal_pixel[0] / 5.0, 6.0 * equal_pixel[1] / 5.0, 0.0],
        lidar_direction(4.9, -1.0, 0.0),
    ])
    write_pcd(OUTPUT / "lidar_range_boundary.pcd", [
        lidar_direction(0.1, -1.0, 0.0),
        lidar_direction(0.1001, 15.0, 0.0),
        lidar_direction(9.999, -31.0, 0.0),
        lidar_direction(10.0, 45.0, 0.0),
    ])
    write_pcd(OUTPUT / "lidar_pattern_grid.pcd",
              lidar_pixel_grid(180, 53, 2.0, 105.0, 5.0))
    # Sparse points at fractional pixel offsets so no splat edge lies on a
    # pixel boundary; used for the strict CPU/GL comparison.
    write_pcd(OUTPUT / "lidar_compare.pcd", [
        lidar_pixel_point(180, 53, 70.37, 15.63, 2.3),
        lidar_pixel_point(180, 53, 110.71, 40.29, 3.7),
        lidar_pixel_point(180, 53, 20.13, 48.77, 5.1),
        lidar_pixel_point(180, 53, 160.41, 8.31, 7.9),
        lidar_pixel_point(180, 53, 90.23, 26.41, 6.2),
    ])

    for path in sorted(OUTPUT.glob("*.pcd")):
        print("wrote %s" % path)


if __name__ == "__main__":
    main()
