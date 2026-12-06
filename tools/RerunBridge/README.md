# RerunBridge

把 ROS 1 话题转发到 Rerun 的通用桥：

```text
ROS 话题 ──> ros_tee.py（Python 3.8 + rospy）
                 │  RBK1 帧协议，本地 TCP 127.0.0.1:19084
                 ▼
            rerun_sink.py（Python 3.10 + rerun-sdk 0.32）
                 │  gRPC
                 ▼
               Rerun viewer / server
```

- `ros_tee.py` 运行在 ROS 自带 Python 3.8，负责订阅和抽稀；
- `rerun_sink.py` 运行在独立 venv（Python 3.10），只依赖 rerun-sdk 和 numpy；
- 两边只通过 JSON header + 二进制 payload 通信，不共享 ROS 类型以外的代码。

## 快速开始

```bash
# 在 RoboKit 仓库内
bash scripts/runtime/run_rerun_bridge.sh --config /path/to/bridge.yaml

# 同时启动 renderer 和 bridge（bridge 也可以单独启动）
bash scripts/run.sh --rerun-config /path/to/bridge.yaml
```

`--config` 接受内置名称（`example` / `example.yaml`）或宿主任意路径；宿主文件会被挂载到
容器 `/opt/rerun-bridge/config/_user.yaml`。默认模板来自仓库根
`configs/base.yaml` 的 `rerun.params`，镜像内同时安装为 `example.yaml` 与
`rerun.yaml`；ZeroAgent 的两个 profile 在仓库根
`configs/rerun/`。

## 配置 schema

```yaml
version: 1

rerun:
  url: rerun+http://127.0.0.1:9876/proxy
  serve: false
  port: 9880
  app: rerun-bridge
  recording_id: ""
  entity_prefix: /world
  world_root: /world
  blueprint: auto

ros:
  node_name: rerun_bridge_tee
  sink: 127.0.0.1:19084

streams:
  - topic: /camera/color/image/compressed
    type: compressed_image
    entity: /world/robot/camera/color
    hz: 15

  - topic: /lidar/points
    type: point_cloud2
    entity: /world/robot/lidar
    hz: 5
    max_points: 20000
```

### `rerun`

| 字段 | 默认值 | 说明 |
|---|---|---|
| `url` | `rerun+http://127.0.0.1:9876/proxy` | Rerun gRPC server；`serve: true` 时忽略 |
| `serve` | `false` | bridge 自己起 gRPC server |
| `port` | `9880` | 自起 server 的端口 |
| `app` | `rerun-bridge` | Rerun application id |
| `recording_id` | 空 | 与其它 producer 共享 recording |
| `entity_prefix` | `/world` | 流未写 `entity` 时的默认根 |
| `world_root` | `/world` | blueprint 3D 视图原点 |
| `blueprint` | `auto` | `auto`：3D + 第一条相机流的 2D；`none`：不发送 |

`world_root` 与 `entity_prefix` 分开：例如 `entity_prefix` 可以是 `/world/drone`，
但 3D 视图仍应指向共享的 `/world`，否则看不到 `/world/common`。

### `ros`

| 字段 | 默认值 | 说明 |
|---|---|---|
| `node_name` | `rerun_bridge_tee` | tee 的 ROS 节点名 |
| `sink` | `127.0.0.1:19084` | tee → sink 的本地 TCP 端点，sink 也监听这里 |

### `streams`

| type | ROS 消息 | 默认实体后缀 | 专属字段 |
|---|---|---|---|
| `compressed_image` | `sensor_msgs/CompressedImage` | `perception/camera/color` | — |
| `depth` | `sensor_msgs/Image`（仅 `16UC1`） | `perception/camera/depth` | — |
| `camera_info` | `sensor_msgs/CameraInfo` | `perception/camera` | — |
| `point_cloud2` | `sensor_msgs/PointCloud2`（float32 x/y/z[/intensity]） | `perception/lidar/cloud` | `max_points` |
| `odometry` | `nav_msgs/Odometry` | `odom` | `trail`、`robot_body`、`robot_entity`、`max_trail_points` |
| `path` | `nav_msgs/Path` | `planning/path` | — |
| `marker` | `visualization_msgs/Marker` | `markers` | — |
| `marker_array` | `visualization_msgs/MarkerArray` | `markers` | — |

公共字段：

- `topic`（必填）：ROS 话题；
- `type`（必填）：上表之一；
- `entity`：Rerun 实体路径；缺省为 `entity_prefix` + 默认后缀；
- `hz`：上限频率，`0` 表示不限频；缺省按类型（图像 15、深度 5、CameraInfo 1、
  点云 5、odom 10、路径 5、Marker 5）；
- `enabled`：默认 `true`，`false` 时不订阅。

`odometry` 额外字段：

- `trail`：是否累积轨迹，默认 `true`；`false` 时会在 `<entity>/trail` 发一次 `Clear`；
- `robot_body`：是否从位姿画代理机体，默认 `false`；
- `robot_entity`：机体实体路径，默认 `<entity_prefix>/state/robot`；
- `max_trail_points`：轨迹最大点数，默认 10000。

`point_cloud2.max_points`：抽稀上限，默认 20000。

## 优先级

**CLI 参数 > 环境变量 > 配置文件 > 中立默认值。**

- 环境变量包括 `ROBOKIT_RERUN_URL`、`_APP`、`_ENTITY_PREFIX`、`_WORLD_ROOT`、
  `_BLUEPRINT`、`_NODE_NAME`、`_SINK`、各 `_*_TOPIC` 和 `_*_HZ`、`_MAX_POINTS`、
  `_ROBOT_BODY`；
- 话题级环境变量替换同类型第一条流的 `topic`，保留该流的 `entity`、`hz` 和类型参数；
  列表变量（`_CLOUD_TOPICS` 等）替换同类流列表，频率/参数继承旧列表第一条；
- `scripts/run.sh` 的 `--rerun-*` 参数最终也是通过这些环境变量生效。

## 旧平铺配置

旧格式（`image_topic`、`cloud_topics`、`odom_topic` 等）仍可直接读取，会转换为新
schema 并向 stderr 打印一次。旧格式的 topic 列表项和对应的
`ROBOKIT_RERUN_*_TOPICS` 环境变量仍支持 `topic@entity` 写法：

```text
bridge_config: flat config is deprecated; use version/rerun/ros/streams
```

旧格式的默认 `app` / `url` / `entity_prefix` 也改为中立值；需要旧行为时请显式写入。

## 启动方式

### RoboKit 入口

```bash
bash scripts/runtime/run_rerun_bridge.sh --config /path/to/bridge.yaml
bash scripts/run.sh --rerun-config /path/to/bridge.yaml
```

`scripts/runtime/run_rerun_bridge.sh` 支持 `--name`、`--log-dir`、`-d`；`run.sh` 还可以
同时启动 GsplatRender / SensorSim / 3D Toolbox。

### 直接 docker run

```bash
# 挂载配置目录，并用 ROBOKIT_RERUN_CONFIG 选择一个 profile
docker run --rm --net=host \
  -e ROBOKIT_RERUN=1 \
  -e ROBOKIT_RERUN_CONFIG=example \
  -v /path/to/config-dir:/opt/rerun-bridge/config:ro \
  --entrypoint /opt/robokit/docker/entrypoint.sh \
  robokit:latest rerun
# 或者只挂单个文件（挂载成 _user.yaml 并选择它）
docker run --rm --net=host \
  -e ROBOKIT_RERUN=1 \
  -e ROBOKIT_RERUN_CONFIG=_user.yaml \
  -v /path/to/bridge.yaml:/opt/rerun-bridge/config/_user.yaml:ro \
  --entrypoint /opt/robokit/docker/entrypoint.sh \
  robokit:latest rerun
```

目录挂载只让 `/opt/rerun-bridge/config/<name>.yaml` 可解析；必须用
`ROBOKIT_RERUN_CONFIG` 选择一个名称。`ROBOKIT_RERUN=1` 是 RoboKit 统一镜像的
启动 gate；直接使用本工具时也必须设置。

## 版本与限制

- 镜像内固定 `rerun-sdk==0.32.0`；viewer/server 需要同版本；
- ROS 1（Noetic）专用；tee 运行在 Python 3.8；
- 彩色图只支持 `sensor_msgs/CompressedImage`；
- 深度只支持 `16UC1`；
- 点云只支持 little-endian、float32 的 `x/y/z`（可选 `intensity`），没有 `rgb` 字段、
  TF 变换和 ROS 2 支持；
- Marker 支持 ARROW、CUBE、SPHERE、CUBE_LIST、SPHERE_LIST、LINE_STRIP、LINE_LIST、
  POINTS 和 DELETE/DELETEALL。

## 测试

```bash
# 配置解析（系统 Python + PyYAML）
cd runtime/RoboKit/tools/RerunBridge
PYTHONPATH=runtime /usr/bin/python3 -m unittest discover -s tests -p 'test_bridge_config.py' -v

# tee / sink（镜像内 rerun venv）
cd /home/wzq/workspace/ZeroAgent
docker run --rm \
  -v "$PWD/runtime/RoboKit/tools/RerunBridge:/opt/rerun-bridge:ro" \
  -e PYTHONPATH=/opt/rerun-bridge/runtime \
  --entrypoint /opt/rerun-venv/bin/python \
  robokit:latest -m unittest discover -s /opt/rerun-bridge/tests -p 'test_sink_frames.py' -v
```
