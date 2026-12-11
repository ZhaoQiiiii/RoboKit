# marsim_render 来源说明

本目录下的 `marsim_render/` 是从 SUPER 子模块原样复制的感知渲染核心，用于 SensorSim
legacy LiDAR 的 PCD → 激光点云仿真。

- 源路径：`runtime/ZeroOS/external/SUPER/src/mars_uav_sim/marsim_render/`
- SUPER commit：`93ab88904ca21bd61eb629832b5676600889ee1a`
- 复制日期：2026-11-27
- 复制范围：`include/`、`src/`、`config/`

`marsim_render/` 之下有两个本地补丁：

1. `src/marsim_render.cpp` 的 `load_pcd_file` 改为调用 SensorSim 的
   `CloudLoader`（PCD/PLY 共用读取），空场景日志改为 `PCD/PLY`。
2. `include/marsim_render/marsim_render.hpp` 增加只读的
   `MarsimRender::patternMatrix()` 访问器，仅供测试工具 `render_reference`
   捕获旧 pattern；不改变渲染、坐标或 version 1 协议。

其余文件保持与上游一致。这些补丁不改变 LiDAR 渲染算法、坐标或协议。

本轮新增的 CPU / CUDA 后端（`src/cpu_*`、`src/cuda_*`、`src/raster_rules.hpp`、
`src/lidar_pattern.*`、`src/render_engine.*`）是 RoboKit 自有代码，按仓库根目录
MIT 许可分发，不来自 SUPER。

SensorSim 迁移同样保持其余 `marsim_render/` 文件原样；除上述一个文件外，其余
387 个文件的 SHA256 与迁移前一致。
如果 SUPER 上游更新了 `marsim_render`，需要重新复制并重新执行
`diff -rq` 对比。

## License

SUPER 以 GNU Lesser General Public License v3.0（LGPL-3.0）发布，复制过来的
`marsim_render/` 文件保留原版权与许可；SensorSim 中与该部分代码结合分发的部分按
LGPL-3.0 处理。仓库根目录的 MIT LICENSE 仅覆盖 RoboKit 自有代码，不改变
`marsim_render/` 的许可。
