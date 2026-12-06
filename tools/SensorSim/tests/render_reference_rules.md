# Legacy renderer boundary rules

`render_reference` (`tests/render_reference.cpp`) captures the behaviour of the
legacy OpenGL `DepthRenderer` and `MarsimRender` paths as JSON.  The CPU and
CUDA backends must reproduce these rules; the small inputs and observed values
below are the baseline recorded by
`tests/data/render_reference.json`.

Environment used for the recorded values: Mesa llvmpipe (LLVM 12.0.0),
OpenGL 4.5 Core, run under `xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1`.
Each report carries `gl.renderer`, `gl.version` and the aliased point-size
range so driver differences are attributable.

Regenerate:

```bash
xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1 \
  SENSOR_REFERENCE_BINARY="$PWD/build-reference/render_reference" \
  python3 tests/test_render_reference.py --write-golden
```

## Depth renderer

Default camera for the tables: `160x96`, `fx=fy=80`, `cx=79.5`, `cy=47.5`,
`near=0.1 m`, `far=20 m`.  Points are projected with
`u = fx*X/Z + cx`, `v = fy*Y/Z + cy`, splatted as a disc
(`discard when length(gl_PointCoord-0.5) > 0.5`) with
`gl_PointSize = max(1, 2*fy*point_radius_m/Z)`, and the nearest optical-axis Z
wins.  The output is top-down row-major; invalid pixels are NaN.

The rules config (`tests/data/sensor_depth_rules.yaml`) uses
`point_radius_m: 0` so every probe is a one-pixel point.

| Scene | Input (X,Y,Z) | Projected centre | Observed | Rule |
|---|---|---|---|---|
| `pixel_center.pcd` | (0, 0, 5) | (79.5, 47.5) | mask `[7599]`, value 5.0 | pixel centres are inclusive |
| `pixel_boundary_x.pcd` | (0.03125, 0, 5) | (80.0, 47.5) | mask `[7599]`, value 5.0 | exact vertical boundary goes to the lower column |
| `pixel_boundary.pcd` | (0.03125, 0.03125, 5) | (80.0, 48.0) | mask `[]` | llvmpipe drops a point exactly on a pixel corner |
| `clip_near_exact.pcd` | (0, 0, 0.1) | (79.5, 47.5) | mask `[7599]`, value 0.1 | `Z == near` is inside the frustum |
| `clip_near_outside.pcd` | (0, 0, 0.099999) | — | mask `[]` | `Z < near` is clipped before rasterisation |
| `clip_far_exact.pcd` | (0, 0, 20) | — | mask `[]` | `Z == far` maps to window depth 1.0 and loses `GL_LESS` against the cleared depth buffer |
| `clip_far_inside.pcd` | (0, 0, 19.999) | (79.5, 47.5) | mask `[7599]`, value ≈19.999 | any value that quantises below 1.0 is visible |
| `clip_far_quantized.pcd` | (0, 0, 19.999999) | — | mask `[]` | 1 µm inside far is below the D24 quantum and compares equal to 1.0 |
| `clip_far_outside.pcd` | (0, 0, 20.000001) | — | mask `[]` | `Z > far` is clipped |

CPU/CUDA convention (documented difference): near/far are exact closed
`[near, far]` comparisons without D24 quantisation.  Splat coverage is a
strict disc of radius `max(0.5, fy*point_radius_m/z)` (`distance < radius`),
so fragments exactly on the radius are excluded and GL includes or excludes
them depending on float rounding.  A minimal-size point exactly on a pixel
boundary therefore covers neither adjacent pixel centre and is dropped;
llvmpipe keeps the lower column on a vertical boundary and drops exact
corners.  These differences are confined to exact boundaries; the
non-boundary comparison threshold stays at `0.02 m`.

Measured on the non-boundary comparison scenes
(`tests/depth_backend_compare_test.cpp`):

| Scene | Config | Mask differences | Max depth error |
|---|---|---|---|
| `offaxis.pcd` | radius 0 | 0 | 0 |
| `offaxis_offset.pcd` | radius 0, cx=60, cy=30 | 0 | 0 |
| `plane_z5.pcd` | radius 0.1 | 0 | 0 |
| `occlusion.pcd` | radius 0.1 | 0 | 0 |
| `quadrants.pcd` | radius 0.1 | 8 (exact radius 2.0 px) | 0 |

The eight `quadrants.pcd` differences are the exact-radius pixels of points
placed on pixel centres at z=4: GL keeps them, the strict-disc CPU rule does
not.  Every pixel where both images are finite agrees exactly.

## LiDAR renderer

The legacy `MarsimRender` uses a spherical projection:

```text
u_ndc = -atan2(y, x) / pi * 360 / yaw_fov        (yaw_fov = 360 for is_360lidar)
v_ndc =  atan2(z, hypot(x, y)) / pi * 360 / vertical_fov
width  = ceil(360 / polar_resolution)
height = ceil(vertical_fov / polar_resolution)
```

Image row `v` is top-down.  The generation code stores the pattern at
`pattern_matrix(u, height-1-v)`, i.e. the pattern matrix is bottom-up while
the reconstructed point cache is top-down.  Coverage is a square GL point
sprite of size `2*ceil(asin(cover_dis/depth)/(pi*polar_resolution_rad))`
with `cover_dis = 0.55*1.7321*downsample_res`.

Range rules in the reconstructed cloud (`depth_to_pointcloud`):

| Recovered pixel depth `d` | Result |
|---|---|
| `d <= sensing_blind` | no point (shader also clips `d < blind`) |
| `blind < d < horizon - 0.1` | real point at the pixel-centre direction |
| `d >= horizon - 0.1` | direction-normalised point at `2*horizon` when `inf_point_en`, otherwise no point |
| `d > horizon` | shader clips the map point; the cleared pixel recovers `d == horizon` and therefore follows the inf rule |

Static map intensity is not used: the red colour attachment is cleared to 0
and no static fragment writes it, so every output intensity is 0.

### Small inputs and observed values

`tests/data/lidar_full_2deg.yaml` (`lidar_type: 0`, 180x53, full pattern):

| Scene | Inputs | Observed |
|---|---|---|
| `lidar_seam.pcd` | 5 m at azimuths 179.9°, 180°, -179.9°, 0° | 72 points, all range 5.000; azimuths include +180° and -178° at the seam columns; row-major `v` then `u` order |
| `lidar_equal_range.pcd` | same pixel: 5 m (twice), 6 m, 4.9 m | 36 points, all range 4.900: nearest range wins, equal ranges keep the first GL fragment and the output is identical across runs |

`tests/data/lidar_full_10deg_inf.yaml` (12x4, `inf_point_en: true`):

| Scene | Inputs | Observed |
|---|---|---|
| `lidar_range_boundary.pcd` | 0.1 m, 0.1001 m, 9.999 m, 10 m | one real point at 0.1001 m; blind-exact 0.1 m and everything at/after `horizon-0.1` become 20 m inf points |

`tests/data/lidar_mid360_2deg.yaml` with `lidar_pattern_grid.pcd`
(180x53, one point at every pixel centre, 5 m) makes the active pattern
observable: every active cell emits one 5 m point and inactive cells emit
none.  Pattern times `0.0, 0.1, 0.2` produce distinct point counts, repeat
identically in a second process, and pin the RNG/phase evolution for the
`ScanPatternGenerator` (seed 419).

CPU/CUDA convention: splat ownership is resolved by nearest Euclidean range;
equal ranges are broken by the lowest input index (the GL `GL_LESS` result
for equal depths is order-dependent, and the legacy draw order is input
order).  The reconstructed point is always the legacy pixel-centre direction,
never the original map point.  Square coverage uses half-open
`[p - half_px, p + half_px)` intervals on bottom-up window centres; point
centres that land exactly on a half-pixel tie are resolved by the shared
double-precision rule, which can shift a splat block by one cell relative to
a driver-specific GL rounding.

Measured CPU vs GL on `lidar_compare.pcd` (fractional pixel offsets so no
splat edge lies on a boundary; identical seed and pattern time):

| Config | Pattern time | GL points | CPU points | Differing points | Max XYZ error |
|---|---|---|---|---|---|
| `lidar_full_2deg.yaml` | 0.0 | 296 | 296 | 0 | 4.8e-7 m |
| `lidar_mid360_2deg.yaml` | 0.0 | 157 | 157 | 0 | 4.8e-7 m |
| `lidar_mid360_2deg.yaml` | 0.1 | 142 | 142 | 0 | 4.8e-7 m |
| `lidar_mid360_2deg.yaml` | 0.2 | 167 | 167 | 0 | 4.8e-7 m |

Dense scenes can differ only at exact splat borders: on `server_wall.pcd`
with MID_360 at t=0, GL produced 455 points and the CPU 447; the differences
are one-cell shifts at half-pixel ties, not pattern or range differences.
The strict comparison therefore uses the sparse off-boundary scene, as the
plan requires.

## CUDA depth

`tests/cuda_depth_renderer_test.cpp` compares CUDA against the CPU backend
with the global tolerance `abs(cpu-cuda) <= 1e-4 + 1e-5*abs(cuda)` and exact
mask equality.  On the RTX 3060 Ti (sm_86, CUDA 12.8) the dense collision,
plain plane, near/far boundary and pixel-centre cases all match, and
`compute-sanitizer --tool memcheck` reports 0 errors.  The CUDA side receives
only POD values and buffers through `cuda_bridge.hpp`: nvcc's host compiler
lays out Eigen-bearing structs differently from g++ (`sizeof(BackendOptions)`
424 vs 464 bytes), so no Eigen/STL type crosses the nvcc boundary.

## CUDA LiDAR

`tests/cuda_lidar_renderer_test.cpp` drives the CUDA backend with the same
CPU-generated `LidarPattern` and compares against the CPU backend.  Covered:
UNDEFINED (full pattern), MID_360 at 0.0/0.1/0.2, seam columns 0/179, blind
and horizon boundaries, and equal ranges repeated 100 times.  GPU point
counts, order and XYZI all match the CPU within the global tolerance, the
100 repetitions are byte-identical, and `compute-sanitizer --tool memcheck`
reports 0 errors.

Distance reduction uses a 64-bit key `(float bits << 32) | input index` with
`atomicMin`, so equal ranges have a stable lowest-index owner; a separate
pixel-ordered phase emits points, and CUB `DeviceScan::ExclusiveSum` performs
the stable compaction.  Depth and LiDAR share one device scene upload per
backend, and the scene is never re-uploaded per frame.
