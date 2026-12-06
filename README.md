# RoboKit

RoboKit 是本地机器人仿真工具集：`tools/3D-Toolbox` 是三维场景 Web 编辑器；
`tools/GsplatRender` 与 `tools/SensorSim` 是传感器渲染工具，
共用 `robokit:latest` 镜像，由 `scripts/run.sh` 分发到
`scripts/runtime/` 下的独立启动脚本。

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](./LICENSE)

## 仓库组成

| 路径 | 说明 |
|---|---|
| `tools/3D-Toolbox/` | 三维 Web 编辑器（React + Vite + 内置后端 API） |
| `tools/GsplatRender/` | 3DGS 相机仿真：PLY → RGB/深度图（TCP + ROS bridge） |
| `tools/SensorSim/` | SensorSim：LiDAR、针孔深度相机或两者；auto/cuda/cpu 后端，无显示运行；version 2 TCP + ROS bridge |
| `tools/RerunBridge/` | 可选：把 Gsplat/Lidar 的 ROS 图像与点云转发到 Rerun |
| `configs/` | 唯一用户配置目录：`base.yaml` + `overlays/` |
| `scripts/build.sh` | 构建统一镜像 `robokit:latest` |
| `scripts/run.sh` | 调度总脚本：解析参数并调用 `scripts/runtime/*.sh` |
| `scripts/runtime/` | 各工具的独立启动脚本：`run_gsplat.sh` / `run_lidar.sh` / `run_sensorsim.sh` / `run_rerun_bridge.sh` / `run_3d_toolbox.sh` |
| `docker/` | Dockerfile 与 dispatcher entrypoint |
| `tools/3D-Toolbox/scenes/` | Web 编辑器场景数据桶（gitignore，仅保留 `.gitkeep`） |
| `logs/` | 运行日志（gitignore） |

## 快速开始

### 传感器工具（Docker）

```bash
sudo apt install python3-yaml python3-jsonschema   # host 侧配置校验依赖
bash scripts/build.sh                               # 从 base.yaml 生成镜像内默认工具配置
# 编辑 configs/base.yaml：场景路径、tools、各工具 params
bash scripts/run.sh --config configs/base.yaml
```

- 命令行入口是 `--config FILE`，可选 `--overlay FILE`（可重复）和
  `--resolved-out DIR`；工具和路径全部写在 YAML 里；
- `--config` 可以是完整配置，也可以是只写差异的 `extends: base.yaml` 覆盖文件；
- `tools` 缺省为 `[gsplat, lidar, rerun]`（三个全开）；只想要部分工具时显式列出；
- `gsplat.ply`：3DGS 场景；`lidar.pcd`：`.pcd` 或点云 `.ply`（启动时转成 binary PCD）；
  启用对应工具时必填；
- 工具内部参数放在各 section 的 `params:` 下，例如 `gsplat.params.render`、
  `sensorsim.params.mode`、`rerun.params.streams`；`lidar` 未写 `params`/`config`
  时复用 `sensorsim.params` 的 `lidar.marsim`；
- `sensorsim.pcd` 启用 `sensorsim` 时必填；传感器配置用 `sensorsim.params`
  （推荐）或 `sensorsim.config` 指向宿主 YAML；
- `sensorsim` 与 `lidar` 同时启用时，传感器配置必须是 `depth` 模式且两者使用同一场景文件；
  否则会重复发布 `/super/sim/cloud_registered`，`read_config.py` 直接拒绝；
- 相对路径按**配置文件所在目录**解析，也接受绝对路径；
- 一次调用只起一个容器，容器名取自 `name`（默认 `robokit`）；镜像内的 dispatcher
  负责启动、等待和回收所选工具；
- `detach: false`（默认）前台运行，Ctrl-C 或任一工具退出后容器随 `--rm` 删除；
  `detach: true` 后台运行，`docker logs -f <容器名>` 查看日志；`log_dir` 下的文件仍分别写到
  `gsplat_renderer.log`、`lidar_render.log`、`rerun_bridge.log`、`3d_toolbox.log`；
- `toolbox: true` 在宿主机同时启动 3D Toolbox（需要先 `bun install`），它不进入容器；
- 需要外部 ROS master 与 odom 源；ZeroAgent 主链路由仓库根目录的 `scripts/run.sh` 负责启动它们并调用本目录的脚本。

配置字段见 `configs/base.yaml`。

### 配置布局

所有用户可编辑参数集中在 `configs/`：一份基础配置 + 可选的 `extends` 覆盖文件。

| 文件 | 内容 |
|---|---|
| `configs/base.yaml` | 运行组合 + 各工具 `params`（Gsplat/SensorSim/Rerun） |
| `configs/example.yaml` | 基于 `base.yaml` 的覆盖示例（`extends`） |

`configs/gsplat.yaml`、`configs/sensorsim.yaml`、`configs/rerun.yaml` 已删除。
镜像构建和独立工具入口需要的派生文件由 `scripts/lib/render_default_configs.py`
从 `configs/base.yaml` 生成：

- 镜像：`scripts/build.sh` 生成到 `docker/generated-configs/`（gitignore）；
- 独立入口：生成到 `logs/configs/`（gitignore）。

### 配置覆盖与校验

```bash
# 基础配置
bash scripts/run.sh --config configs/base.yaml

# 覆盖文件直接作为 --config（extends: base.yaml）
bash scripts/run.sh --config configs/example.yaml

# 还可以再叠加临时 overlay
bash scripts/run.sh --config configs/example.yaml \
    --overlay path/to/extra.yaml --resolved-out logs/robokit
```

- 覆盖文件用 `extends: base.yaml` 声明父配置，路径相对当前文件解析；
  支持多层继承，循环继承会报错。
- `--overlay FILE` 可重复；在 extends 链之后按出现顺序合并。map 深合并，
  list/scalar 整体替换。
- run 配置链底部必须包含 `profile: robokit`；覆盖文件和 overlay 不能修改该字段。
- 未知字段、重复 YAML key、非法类型或端口都会在启动前报错；形如
  `api_key`/`token`/`password` 的 secret 字段会被拒绝，请改用环境变量。
- `--resolved-out DIR` 写入 `run_config.resolved.json` 和
  `run_config.sources.json`（每个来源的 path + sha256）；未指定时若配置了
  `log_dir` 则写到该目录，否则不落盘。
- 工具节的 `overlays:` 在宿主侧合并为 `<tool>.resolved.yaml`，再把 resolved
  路径挂载进容器；已知路径字段（`pcd`、`pcd_path`、`ply`、`config`、`scene`）
  必须是绝对路径。`rerun.config` 使用镜像内置 profile 名时不能叠加 overlays。
- 端口字段要么全部显式给出，要么全部留空/`auto`；只给一部分时，gsplat/lidar
  会重新自动分配，sensorsim 会报缺少端口。
- `extra_args` 目前仅 gsplat-only 模式生效；lidar/sensorsim 暂未接入容器入口。
- 旧配置迁移：在文件顶部补上 `profile: robokit`，其余字段不变。

```yaml
profile: robokit
```

- 每个工具 section 三选一：`params:`（内嵌，推荐）、`config:`（宿主 YAML 路径）、
  `overlays:`（对 `config` 做宿主侧合并）；`params` 不能与 `config`/`overlays` 同用。
- `params` 会在宿主侧写成 `<tool>.resolved.yaml`，再把 resolved 文件挂进容器；
  overlay 对 `params` 的修改直接通过 run 配置 overlay 完成。
- legacy `lidar` 与 SensorSim 共用 `sensorsim.params` 的 `lidar.marsim`；
  需要单独覆盖时设置 `lidar.params` 或 `lidar.config`。
- `rerun.config` 仍可指向宿主文件或镜像内置 profile 名（如 `example`）；
  用 `rerun.params` 时不能同时给 `config`/`overlays`。

### Rerun 可视化（可选）

`tools/RerunBridge` 在 RoboKit 容器内启动一个 Python 3.10 的 Rerun sink 和一个
Python 3.8 的 ROS tee，把渲染结果实时转发到 Rerun（单独调试时仍可直接运行
`scripts/runtime/run_rerun_bridge.sh`，它会起自己的容器）：

在运行配置里设置 `rerun.config`（内置名称或宿主 YAML 路径）即可；`tools` 里保留
`rerun` 就会启动 bridge：

```yaml
tools: [gsplat, lidar, rerun]
rerun:
  params:
    version: 1
    streams: []
```

- 话题配置使用 `version` + `rerun` + `ros` + `streams`；完整字段、8 种流类型见
  `tools/RerunBridge/README.md`；旧平铺配置和环境变量仍支持 `topic@实体路径`；
- `rerun.params` 是内嵌配置；也可用 `rerun.config` 指向内置名称（`example`）或
  宿主任意 YAML 路径；`rerun.*` 下的 `url`、`serve`、`port`、`app`、话题与频率等
  字段可逐项覆盖；
- 默认模板来自 `configs/base.yaml` 的 `rerun.params`，镜像内同时安装为
  `example.yaml` 与 `rerun.yaml`；
  ZeroAgent 的 `drone` / `quadruped` profile 在仓库根 `configs/rerun/`，不再放在
  RoboKit 子模块里；
- 有配置时默认 `app=rerun-bridge`、`entity_prefix=/world`、`world_root=/world`；
  连接 `rerun+http://127.0.0.1:9876/proxy`，可用 `rerun.url` / `rerun.serve` 改；
- 不传配置时保留旧默认：`ZeroAgent`、`/world/robokit`、9877，只转发彩色图
  （`/gsplat_render/camera0/color/image/compressed`）和默认点云
  `/super/sim/cloud_registered`；深度和 odom 默认关闭；直接启动用
  `bash scripts/runtime/run_rerun_bridge.sh`（不带 `--config`）；
- 实体路径：图像在 `<entity>/perception/camera/{color,depth}`，相机 Pinhole 在
  `<entity>/perception/camera`；点云/路径/Marker 按 `streams[].entity` 指定；
- standalone 使用：先启动自己的 Rerun viewer，再给 `rerun.config` 或 `rerun.url`；
  需要 RoboKit 自己起 gRPC server 时用 `rerun.serve: true` + `rerun.port: 9880`，然后用
  `rerun rerun+http://127.0.0.1:9880/proxy` 连接；
- 布局修改：viewer 里调好的布局由 `--persist-state` 跨运行保留；要固定或共享时用
  **Save blueprint** 导出 `.rbl`，并通过 `DIMOS_VIEWER_BLUEPRINTS`（`:` 分隔）在
  `dimos-viewer` 启动时加载。sink 发送 blueprint 时不会覆盖已保存的布局；
- 版本约定：镜像内固定 `rerun-sdk==0.32.0`（独立 venv，不影响 gsplat 的 numpy 1.x），
  viewer/server 需要用同版本；
- bridge 需要 ROS master 已启动；tee 会在 master 不可达时每 2 秒重试，sink 在 Rerun
  server 不可达时也会持续重试。Rerun bridge 默认关闭，不影响四旋翼链路。

### 三维编辑器

3D Toolbox 始终在宿主机运行：

```bash
cd tools/3D-Toolbox
bun install
bun run dev      # http://localhost:5173
```

也可以在运行配置里设置 `toolbox: true`，让 `scripts/run.sh --config` 顺带启动它（与渲染容器并行）。

| 命令 | 说明 |
|---|---|
| `bun run dev` | 启动 Vite 开发服务器与内置后端 API（端口占用时自动回退） |
| `bun run build` | 类型检查并构建生产产物到 `frontend/dist/` |
| `bun run preview` | 预览已构建的产物 |
| `bunx tsc -p frontend --noEmit` | 仅类型检查 |
| `bun test` | 运行 `bun:test` 测试 |

## 场景数据

Web 编辑器后端固定读取 **`tools/3D-Toolbox/scenes/`**：

```ts
const APP_ROOT = join(import.meta.dirname, "..");
const SCENES_ROOT = join(APP_ROOT, "scenes");
```

```text
tools/3D-Toolbox/scenes/<scene>/
  <asset>.pcd / <asset>.ply / <asset>.splat   # 点云/高斯资产（扁平存放）
  bboxes/<asset>.json                          # 包围框标注
  scene_graph_saved/<snapshot>/                # 场景图快照（只读来源）
  scene_graph_exported/<snapshot>/             # 场景图导出结果
  trajectories/                                # 轨迹（*.json 或 flight_* / step_*）
```

`tools/3D-Toolbox/scenes/` 默认被 `.gitignore` 忽略，只保留 `.gitkeep`。

## 传感器工具

### GsplatRender

- 输入：3DGS PLY（高斯泼溅）；
- TCP：`19080`（位姿）、`19081`（图像）；
- ROS bridge：发布 `/gsplat_render/camera0/color/image`、`/gsplat_render/camera0/depth/image`
  等，订阅 odom（默认 `/super/sim/lidar_slam/odom`）；
- 渲染参数在 `configs/base.yaml` 的 `gsplat.params.render`（分辨率、频率、内参）；
- 单独运行：`bash tools/GsplatRender/scripts/run.sh /path/scene.ply`。

### Legacy LiDAR（SensorSim lidar 模式）

旧的 LidarRender 兼容入口已删除；需要旧 LiDAR 行为时使用 SensorSim 的 lidar 模式。

- 输入：PCD 或点云 PLY（`x y z` 必需，`intensity` 可选）；PLY 在容器启动时由
  `runtime/ply_to_pcd.py` 转成 binary PCD；
- TCP：`19082`（位姿）、`19083`（点云）；
- ROS bridge：发布 `/super/sim/cloud_registered`（局部扫描）与 `/super/sim/global_pc`
  （整图，首个订阅者出现时发布一次），订阅 odom；
- 默认参数：来自 `configs/base.yaml` 的 `sensorsim.params.lidar.marsim`，
  `lidar_type=3`（MID_360）、`sensing_rate=10`、`sensing_horizon=10`；
- 单独运行：`bash tools/SensorSim/scripts/run.sh /path/scene.pcd`；
- 3DGS PLY 也能转换，但只取高斯中心点、`intensity=0`，不是真正的表面地图；优先使用
  专用 PCD 或点云 PLY。

两个启动入口（`tools/*/scripts/run.sh` 与 `scripts/runtime/*.sh`）在启动前探测
`127.0.0.1` 并用 `flock` 预留端口：空闲主机沿用 `19080-19083`；默认端口被占用时自动
向上顺延，并打印 `[ports] ...` 实际端口。显式 `--pose-port` / `--frame-port` /
`--cloud-port` 严格使用，被占用即报错。锁文件位于
`${TMPDIR:-/tmp}/robokit-port-locks`，随启动进程或容器退出释放；`detach: true` 模式由等待
容器退出的后台进程保持。跨栈（例如宿主进程与容器内 launcher）只靠端口探测协调，同时
冷启动仍可能竞争，会在 renderer bind 时明确失败。

### SensorSim

- 输入：PCD 世界地图或点云 PLY + `sensorsim.params`；`mode: lidar|depth|both`；
- TCP：`19100`（pose）、`19101`（cloud）、`19102`（depth）；
- 深度默认 `160x96`、`fx=fy=80`、`cx=79.5`、`cy=47.5`、`near/far=0.1/20`，
  `float32` 米制光轴 Z，NaN 表示无命中/盲区/超量程；
- ROS bridge：`/sensor_sim/depth/image_raw`、`/sensor_sim/depth/camera_info`，
  以及原 SUPER 点云话题；发布 `body_frame -> depth_optical` 静态 TF；
- 单独运行：`bash tools/SensorSim/scripts/run.sh --sensor-config
  logs/configs/sensorsim.yaml /path/scene.pcd`（该文件由 base.yaml 生成）；

SensorSim 与 legacy LiDAR 同时启用时，传感器配置必须是 `mode: depth`，且两者使用同一张
PCD；`read_config.py` 会在检测到重复的 `/super/sim/cloud_registered` 发布时拒绝启动。

### 容器入口与单工具调试

`scripts/run.sh --config` 读取配置、分配端口后只发起一条 `docker run`；容器内由
`docker/entrypoint.sh` 统一启动所选工具：

| 容器内入口 | 作用 |
|---|---|
| `gsplat <ply>` | 启动 GsplatRender（TCP renderer + ROS bridge） |
| `lidar <pcd>` | 启动 SensorSim legacy LiDAR（C++ renderer + ROS bridge） |
| `both <ply> <pcd>` | 两个渲染器同时启动 |
| `sensorsim <pcd> <sensor-config>` | 启动 SensorSim（LiDAR/深度/两者 + ROS bridge） |
| `rerun` | 只启动 Rerun bridge；`ROBOKIT_RERUN=1` 可叠加到任一工具模式 |

任一工具退出（或入口收到 INT/TERM/HUP）时，入口停止其余工具并传回退出状态。
3D Toolbox 不在容器内：配置里 `toolbox: true` 时由 `run.sh` 在宿主机并行启动 `scripts/runtime/run_3d_toolbox.sh`。

### 脚本职责

| 脚本 | 职责 |
|---|---|
| `scripts/run.sh` | 唯一入口：`--config`/`--overlay`/`--resolved-out` 读 YAML，按 Rerun→Gsplat→Lidar/SensorSim 调用各工具的参数构建函数，发**一条** `docker run` |
| `run_common.sh` | 公共函数：`ROBOKIT_ROOT`、端口库、docker/镜像检查、DISPLAY/`ROS_MASTER_URI`、日志挂载 |
| `run_gsplat.sh` | `gsplat_prepare_args`（场景挂载、端口、odom）；单独运行时自己起一个容器 |
| `run_lidar.sh` | `lidar_prepare_args`（场景挂载、端口、话题、Xvfb）；单独运行时自己起一个容器 |
| `run_sensorsim.sh` | `sensorsim_prepare_args`（场景/传感器配置挂载、19100 端口组、话题、Xvfb）；单独运行时自己起一个容器 |
| `run_rerun_bridge.sh` | `rerun_prepare_args`（配置解析、`ROBOKIT_RERUN_*`、预留 19084）；单独运行时自己起一个容器 |
| `run_3d_toolbox.sh` | 在宿主机运行编辑器（`bun run dev`），不参与容器参数 |
| `configs/` | 唯一基础配置 `base.yaml` + `overlays/`；工具派生文件由 `render_default_configs.py` 生成 |

**最终容器效果**：`bash scripts/run.sh --config base.yaml` 只创建一个名为 `name`
（默认 `robokit`）的容器；容器内 dispatcher 按 `tools` 启动 `gsplat` / `lidar` / `both` /
`sensorsim` / `rerun`，启用 Rerun 时通过 `ROBOKIT_RERUN=1` 叠加。日志写到 `log_dir` 下的
`gsplat_renderer.log`、`lidar_render.log`、`sensorsim_render.log`、
`sensorsim_bridge.log`、`rerun_bridge.log`。3D Toolbox 是宿主进程，与容器并行，不占容器名额。

宿主 `tools/*/runtime`、`configs/base.yaml` 与 `docker/entrypoint.sh` 在单工具
调试入口中仍会挂载进容器，修改后重启容器即可生效，不需要重新构建镜像。

## 镜像构建

`bash scripts/build.sh` 先从 `configs/base.yaml` 生成
`docker/generated-configs/{gsplat,sensorsim,rerun}.yaml`，再执行
`docker build -f docker/Dockerfile -t robokit:latest .`，并处理构建代理与镜像源。
Dockerfile 分四个阶段：

| 阶段 | 基础镜像 | 作用 |
|---|---|---|
| `gsplat-builder` | CUDA 12.8.1 devel（Ubuntu 20.04） | 编译 gsplat 并生成 `/opt/gsplat-venv` |
| `lidar-builder` | Ubuntu 20.04 | 编译 C++ `lidar_render_tcp` 与 `sensor_sim_tcp` |
| `robokit-runtime-base` | CUDA 12.8.1 runtime（Ubuntu 20.04） | ROS Noetic + tf2_ros + PCL/OpenCV/GL 等运行依赖 |
| `robokit` | 上述 runtime base | 复制两个工具的产物与 dispatcher，生成最终镜像 |

## 三维编辑器功能

- **三种懒加载模式**：`3D-BBox Annotator`（包围框标注）、`SceneGraph Editor`（场景图编辑）、
  `3D-Trajectory Viewer`（轨迹查看），通过右上角按钮或 URL hash `#mode=bbox|scenegraph|traj`
  切换。
- **持久 WebGL Canvas**：三个模式共用一个画布，切换模式不重新加载场景，保留高斯泼溅 GPU
  资源与点云缓冲。
- **点云 / 高斯泼溅渲染**：基于 `@mkkellogg/gaussian-splats-3d`，支持 `.pcd` / `.ply` /
  `.splat` 等资产格式。
- **点云按高度着色**：Flat / Rainbow / Cool-Warm / Grayscale / X-Ray / Y-Ray 等配色方案。
- **共享可视化参数**：点大小、栅格尺度、坐标系显示、配色与不透明度跨模式一致、跨会话持久化。
- **场景图编辑**：节点、区域、多面体与对象的增删改，撤销/重做、连接等快捷键，可导出为新的
  场景图快照。
- **轨迹可视化**：只读浏览 `scenes/<scene>/trajectories/` 下的 `*.json` 与 worldmodel
  `flight_*` / `step_*` 目录。
- **内置后端 API**：Vite 开发服务器的插件直接提供场景 / 包围框 / 场景图 / 轨迹相关 REST 接口。

## 项目结构

```text
tools/3D-Toolbox/
  backend/            # Vite 插件形式的 REST API
    api-plugin.ts
  frontend/           # React + Vite（Vite root）
    src/
      App.tsx         # 持久 WebGL <Canvas> 与模式切换
      modes/          # bbox / scenegraph / traj
      shared/         # 跨模式组件、hook 与工具
  scenes/             # 场景数据桶
  package.json
  bun.lock

tools/GsplatRender/   # 相机渲染 + ROS bridge
tools/SensorSim/      # LiDAR/深度仿真 + ROS bridge
scripts/              # build.sh / run.sh（调度）
scripts/runtime/      # run_gsplat.sh / run_lidar.sh / run_sensorsim.sh / run_rerun_bridge.sh / run_3d_toolbox.sh
docker/               # Dockerfile / entrypoint.sh
logs/                 # 运行日志
```

## 测试与验证

```bash
# YAML 配置层（loader / schema / overlay / resolved 输出）
python3 -m unittest discover -s scripts/tests -v

# run.sh 启动契约（fake docker）
bash tools/RerunBridge/tests/test_launch.sh

# 编辑器
cd tools/3D-Toolbox
bunx tsc -p frontend --noEmit
bun test

# legacy LiDAR（容器内，需要 numpy / rospy）
cd tools/SensorSim
PYTHONPATH=runtime /usr/bin/python3 -m unittest discover -s tests -p 'test_tcp_protocol.py'
PYTHONPATH=runtime /usr/bin/python3 -m unittest discover -s tests -p 'test_ply_to_pcd.py'
# SensorSim（客户端无需 ROS；ROS 测试需要 tf2_ros）
PYTHONPATH=runtime /usr/bin/python3 -m unittest discover -s tests -p 'test_sensor_protocol.py'
PYTHONPATH=runtime /usr/bin/python3 -m unittest discover -s tests -p 'test_sensor_client.py'
source /opt/ros/noetic/setup.bash
PYTHONPATH=runtime:${PYTHONPATH:-} /usr/bin/python3 -m unittest discover -s tests -p 'test_sensor_ros_bridge.py'

# Dockerfile 静态检查
docker build --check -f docker/Dockerfile .
```

## 许可

RoboKit 自有代码沿用根目录的 MIT。`tools/SensorSim/marsim_render/` 复制自 SUPER，
保留 LGPL-3.0；见 `tools/SensorSim/README-SOURCE.md`。
