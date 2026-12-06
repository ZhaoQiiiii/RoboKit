# LidarRender（兼容入口）

LidarRender 已迁移为 [`tools/SensorSim`](../SensorSim/)。本目录只保留三个旧启动脚本，
它们原样转发到 SensorSim；旧命令、默认端口 `19082/19083`、话题
`/super/sim/cloud_registered`、`/super/sim/global_pc` 与 `LDSM` version 1 wire format
均保持不变。

```bash
bash tools/LidarRender/scripts/run.sh /path/to/scene.pcd
bash tools/LidarRender/scripts/stop.sh lidar-render
```

源码、配置、测试与许可说明见 `../SensorSim/`。
