# SensorSim

从一张 PCD 或点云 PLY 世界地图和机器人位姿模拟传感器观测。当前提供两种输出：

- 原有 LiDAR：`lidar_render_tcp` 渲染扫描点云，经 TCP 交给 `lidar_ros_bridge.py`
  发布 ROS 1 `PointCloud2`；
- 针孔深度相机：`sensor_sim_tcp` 以 version 2 协议输出深度与点云，
  `sensor_client.py` 是 ROS 无关客户端，`sensor_ros_bridge.py` 发布 ROS 图像、
  CameraInfo、点云和静态外参 TF。

## 架构

```
ROS odom ──► lidar_ros_bridge.py ──TCP pose──► lidar_render_tcp (C++)
                    ▲                                │
                    │                          MarsimRender
                    │                                │
                    └──TCP cloud frame───────────────┘
                    │
                    ├─► /super/sim/cloud_registered  (local, world)
                    └─► /super/sim/global_pc         (full scene, on subscriber)
```

SensorSim v2 使用同一场景（PCD/PLY）与 pose 输入：

```
ROS odom ──► sensor_ros_bridge.py ──TCP pose v2──► sensor_sim_tcp
                    ▲                                  │
                    │                    ┌─────────────┴─────────────┐
                    │                    │ MarsimRender (LiDAR)      │
                    │                    │ DepthRenderer (FBO 深度)  │
                    │                    └─────────────┬─────────────┘
                    │                                  │
                    └──TCP cloud/depth v2──────────────┘
                    │
                    ├─► /super/sim/cloud_registered
                    ├─► /sensor_sim/depth/image_raw
                    └─► /sensor_sim/depth/camera_info
```

### SensorSim v2

- `sensor_sim_tcp --pcd_file PATH --config_file logs/configs/sensorsim.yaml`
  （PATH 为 PCD 或点云 PLY；配置由 `configs/base.yaml` 的 `sensorsim.params`
  生成）[--host 127.0.0.1] [--pose_port 19100] [--cloud_port 19101]
  [--depth_port 19102]`，`mode` 从该配置读取
  （`lidar` / `depth` / `both`）。
- PLY 只接受点云 PLY（`x/y/z`，可选 `intensity`）；3DGS 高斯 PLY 默认会被拒绝，
  legacy `lidar_render_tcp --allow-gaussian` 会按高斯中心位置直接读取。
- 深度默认 `160x96`、`fx=fy=80`、`cx=79.5`、`cy=47.5`、`near=0.1`、`far=20`，
  输出 `float32[height,width]` 米制光轴 Z；无命中/超量程/盲区为 NaN。
- version 2 消息复用 `LDSM` 封包；pose/cloud/depth 的消息头显式携带
  `sensor_id` 与 frame，depth 头含 `encoding=32FC1`、`depth_kind=z`、`unit=m`、
  K、near/far、`step` 与 `payload_bytes`。
- `SensorClient(host, pose_port, cloud_port=None, depth_port=None,
  world_frame="world", body_frame="base_link")` 提供 `send_pose`、
  `receive_depth`、`receive_cloud`、`close`，不依赖 ROS，也不创建后台线程。
- `sensor_ros_bridge.py --config_file logs/configs/sensorsim.yaml` 订阅
  `/super/sim/lidar_slam/odom`，校验 `header.frame_id` / `child_frame_id`，
  发布 `body_frame -> depth_optical` 静态 TF；不重复发布上游动态 TF。
  默认话题为 `/sensor_sim/depth/image_raw`、`/sensor_sim/depth/camera_info`、
  `/super/sim/cloud_registered` 与 `/super/sim/global_pc`。

## 端口与话题

| 方向 | 默认 | 说明 |
|---|---|---|
| TCP | `19082` | pose（bridge → renderer） |
| TCP | `19083` | cloud（renderer → bridge） |
| 订阅 | `/super/sim/lidar_slam/odom` | `nav_msgs/Odometry` |
| 发布 | `/super/sim/cloud_registered` | 局部扫描，`frame_id=world` |
| 发布 | `/super/sim/global_pc` | 整张场景（PCD/PLY），订阅者出现时发布一次 |

点云字段固定 `x/y/z/intensity`，`FLOAT32`，`point_step=16`，`height=1`；wire format 仍为
`LDSM` version 1。

## 构建与运行

镜像由 `docker/Dockerfile` 统一构建为 `robokit:agent`：

```bash
bash tools/SensorSim/scripts/build.sh
```

手动运行（CPU/CUDA 后端不需要 DISPLAY；ROS master 由外部提供）：

```bash
bash tools/SensorSim/scripts/run.sh /path/to/scene.pcd
```

SensorSim v2（深度/双传感器）：

```bash
bash tools/SensorSim/scripts/run.sh --sensor-config logs/configs/sensorsim.yaml /path/to/scene.pcd
```

RoboKit 统一入口下可用 `tools: [sensorsim]` 与
`sensorsim.{pcd,config,use_xvfb}`；容器内入口为
`sensorsim <pcd> <sensor-config>`。端口通过 `SENSOR_POSE_PORT` /
`SENSOR_CLOUD_PORT` / `SENSOR_DEPTH_PORT` 透传，默认从 `19100` 起按 mode 预留。
`sensorsim` 与 `lidar` 同时启用时，传感器配置必须是 `depth` 模式且两者使用同一场景文件。

## 计算后端（auto / cuda / cpu）

`configs/base.yaml` 中 `sensorsim.params.compute` 选择后端：

```yaml
compute:
  backend: auto   # auto | cuda | cpu
  device_id: 0
```

- `auto`：优先 CUDA；启动探测失败（无设备、驱动/工具链不足、资源不足、未编译 CUDA）
  时整体选 CPU。运行中只有明确的资源错误会触发一次同请求重试并永久切到 CPU；
  `FatalExecution` 和地图/配置错误不会回退。
- `cuda`：严格 CUDA，失败退出，不回退。
- `cpu`：完全不碰 CUDA API，不需要 DISPLAY/X11/Xvfb。
- 两个入口都支持 `--backend auto|cuda|cpu` 与 `--cuda-device ID`；显式 CLI 高于
  YAML，高于默认 `auto/0`。非法值在启动前报错。
- 日志包含 `requested=... selected=... device=... stage=startup|render reason=...`，
  每次回退只打印一次，不逐帧刷屏。
- 旧的 `use_xvfb` / `SENSOR_USE_XVFB` / `LIDAR_USE_XVFB` 仅保留参数兼容，独立后端
  不会启动 Xvfb；旧 OpenGL 实现只在 reference 构建中作为对照。

构建开关：

```bash
cmake -S . -B build-cpu -DCMAKE_BUILD_TYPE=Release \
  -DSENSOR_SIM_ENABLE_CUDA=OFF -DSENSOR_SIM_BUILD_OPENGL_REFERENCE=OFF
cmake --build build-cpu -j
env -u DISPLAY ctest --test-dir build-cpu --output-on-failure  # CMake >= 3.24

cmake -S . -B build-cuda -DCMAKE_BUILD_TYPE=Release \
  -DSENSOR_SIM_ENABLE_CUDA=ON -DSENSOR_SIM_BUILD_OPENGL_REFERENCE=OFF \
  '-DCMAKE_CUDA_ARCHITECTURES=75-real;80-real;86-real;89-real;90'
cmake --build build-cuda -j
env -u DISPLAY build-cuda/cuda_depth_renderer_test --require-cuda
env -u DISPLAY build-cuda/cuda_lidar_renderer_test --require-cuda
```

`SENSOR_SIM_ENABLE_CUDA=ON` 但缺少 Toolkit 时自动降级为 CPU 构建/stub；CUDA 构建
支持 sm_75 及以上，CUDA 设备首次初始化会做 device count / 选择 / 小额分配 / 最小
kernel / 同步探测。CPU-only 二进制不链接 cudart/GLFW/GLAD。

无显示冒烟：

```bash
bash tests/smoke_backends.sh --backend auto --map PATH
bash tests/smoke_backends.sh --backend cpu  --map PATH
# 无 GPU 时强制 cuda 会明确失败
bash tests/smoke_backends.sh --backend cuda --map PATH
```

基准与回归结果见主仓库
`docs/experiments/sensorsim-cuda-cpu-benchmark.md`。

## 配置

`configs/base.yaml` 的 `sensorsim.params` 是唯一的传感器配置来源（运行时可
生成到 `logs/configs/sensorsim.yaml`），`lidar.marsim` 内联原来的
`marsim_render` 感知参数；默认 `lidar_type: 3`（MID_360）、`polar_resolution: 0.2`、
`vertical_fov: 105`、`sensing_rate: 10`。legacy `lidar.config` 路径仍可指向一份扁平
params YAML，与 `lidar.marsim` 二选一。

## 测试

```bash
# C++ protocol
cd build && ctest --output-on-failure

# 纯 Python
PYTHONPATH=runtime python3 -m unittest discover -s tests -p 'test_tcp_protocol.py' -v

# ROS / 图形（容器内）
source /opt/ros/noetic/setup.bash
PYTHONPATH=runtime:${PYTHONPATH:-} /usr/bin/python3 -m unittest discover -s tests -p 'test_cloud2.py' -v
PYTHONPATH=runtime python3 -m unittest discover -s tests -p 'test_renderer_tcp.py' -v

# SensorSim v2（客户端无需 ROS）
PYTHONPATH=runtime python3 -m unittest discover -s tests -p 'test_sensor_client.py' -v
# ROS 消息与 bridge（需要 ros-noetic-tf2-ros）
PYTHONPATH=runtime:${PYTHONPATH:-} /usr/bin/python3 -m unittest discover -s tests -p 'test_sensor_messages.py' -v
PYTHONPATH=runtime:${PYTHONPATH:-} /usr/bin/python3 -m unittest discover -s tests -p 'test_sensor_ros_bridge.py' -v
```

## 许可

`marsim_render/` 复制自 SUPER，保留 LGPL-3.0；见 `README-SOURCE.md`。RoboKit 自有代码
沿用仓库根目录的 MIT。
