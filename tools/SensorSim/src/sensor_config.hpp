#pragma once

#include <cstdint>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace sensorsim {

// The depth payload shares the 16 MiB limit of the LDSM framing.
constexpr uint64_t kMaxDepthPayloadBytes = 16ULL * 1024 * 1024;

enum class SensorMode { Lidar, Depth, Both };

struct SensorExtrinsics {
    // T_body_sensor: maps sensor-frame points into the body frame.
    Eigen::Vector3d translation_xyz = Eigen::Vector3d::Zero();
    Eigen::Quaterniond rotation_xyzw = Eigen::Quaterniond::Identity();
};

struct DepthCameraConfig {
    int width = 160;
    int height = 96;
    double fx = 80.0;
    double fy = 80.0;
    double cx = 79.5;
    double cy = 47.5;
    double near_m = 0.1;
    double far_m = 20.0;
    double point_radius_m = 0.1;
    double rate_hz = 30.0;
    std::string frame_id = "depth_optical";
    SensorExtrinsics extrinsics;
};

struct LidarConfig {
    // Path passed to MarsimConfigFile. For inline lidar.marsim this is the
    // SensorSim YAML itself; otherwise it is the resolved lidar.config file.
    std::string config_path;
    bool marsim_inline = false;
    double rate_hz = 10.0;
    SensorExtrinsics extrinsics;
};

// Resolves the file passed to MarsimRender. A merged SensorSim YAML with a
// lidar.marsim mapping is written to a temporary flat YAML; the file is
// removed when this object is destroyed. Flat legacy files are used as-is.
class MarsimConfigFile {
public:
    explicit MarsimConfigFile(const std::string &config_path);
    ~MarsimConfigFile();
    MarsimConfigFile(const MarsimConfigFile &) = delete;
    MarsimConfigFile &operator=(const MarsimConfigFile &) = delete;

    const std::string &path() const { return path_; }

private:
    std::string path_;
    bool temporary_ = false;
};

struct SensorConfig {
    SensorMode mode = SensorMode::Both;
    std::string world_frame = "world";
    std::string body_frame = "base_link";
    DepthCameraConfig depth;
    LidarConfig lidar;
};

SensorConfig load_sensor_config(const std::string &path);

const char *sensor_mode_name(SensorMode mode);
bool sensor_uses_lidar(SensorMode mode);
bool sensor_uses_depth(SensorMode mode);

}  // namespace sensorsim
