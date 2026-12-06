// Compares the CPU LiDAR backend with the legacy OpenGL renderer using the
// same scene, pose, pattern time and seed.  Requires an OpenGL context, so it
// is not registered with CTest; run it under Xvfb with software GL.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <marsim_render/marsim_render.hpp>

#include "cpu_backend.hpp"
#include "lidar_pattern.hpp"
#include "render_backend.hpp"
#include "render_scene.hpp"
#include "sensor_config.hpp"

namespace {

#define CHECK(condition)                                                        \
    do {                                                                        \
        if (!(condition)) {                                                     \
            std::cerr << "CHECK failed at line " << __LINE__ << ": " #condition \
                      << "\n";                                                  \
            return false;                                                       \
        }                                                                       \
    } while (0)

std::string data_path(const std::string &name) {
    return std::string(SENSOR_SIM_TEST_DATA_DIR) + "/" + name;
}

struct Result {
    std::vector<float> gl;
    std::vector<float> cpu;
    int differing_points = 0;
    float max_xyz_error = 0.0F;
};

Result compare(const std::string &config_name, const std::string &scene,
               double pattern_time) {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path(config_name));
    sensorsim::MarsimConfigFile marsim(data_path(config_name));
    marsim::MarsimRender gl(marsim.path(), data_path(scene));
    if (!gl.isReady()) {
        throw std::runtime_error("MarsimRender 未就绪");
    }
    pcl::PointCloud<marsim::PointType>::Ptr cloud(
        new pcl::PointCloud<marsim::PointType>);
    gl.renderOnceInWorld(Eigen::Vector3f(0.0F, 0.0F, 0.0F),
                         Eigen::Quaternionf::Identity(), pattern_time, cloud);

    sensorsim::ScanPatternGenerator generator(config);
    const sensorsim::LidarPattern pattern = generator.generate(pattern_time);
    sensorsim::BackendOptions options;
    options.sensors.mode = sensorsim::SensorMode::Lidar;
    options.lidar = config;
    std::shared_ptr<const sensorsim::ScenePoints> points =
        std::make_shared<const sensorsim::ScenePoints>(
            sensorsim::load_render_scene(data_path(scene)));
    const auto cpu = sensorsim::make_cpu_backend(points, options);
    const std::vector<float> cpu_points = cpu->render_lidar(
        Eigen::Isometry3d::Identity(), pattern);

    Result result;
    for (const auto &point : cloud->points) {
        result.gl.push_back(point.x);
        result.gl.push_back(point.y);
        result.gl.push_back(point.z);
        result.gl.push_back(point.intensity);
    }
    result.cpu = cpu_points;
    const size_t gl_count = result.gl.size() / 4;
    const size_t cpu_count = result.cpu.size() / 4;
    if (gl_count == cpu_count) {
        for (size_t index = 0; index < gl_count; ++index) {
            const float *left = result.gl.data() + index * 4;
            const float *right = result.cpu.data() + index * 4;
            const float error =
                std::max({std::fabs(left[0] - right[0]),
                          std::fabs(left[1] - right[1]),
                          std::fabs(left[2] - right[2])});
            if (error > 0.02F || left[3] != right[3]) {
                ++result.differing_points;
            }
            result.max_xyz_error = std::max(result.max_xyz_error, error);
        }
    }
    return result;
}

bool check_case(const std::string &config_name, const std::string &scene,
                double pattern_time) {
    const Result result = compare(config_name, scene, pattern_time);
    std::cout << config_name << " / " << scene << " t=" << pattern_time
              << ": gl_points=" << result.gl.size() / 4
              << " cpu_points=" << result.cpu.size() / 4
              << " differing=" << result.differing_points
              << " max_xyz_error=" << result.max_xyz_error << "\n";
    if (result.gl.size() != result.cpu.size()) {
        const sensorsim::LidarRenderConfig config =
            sensorsim::load_lidar_render_config(data_path(config_name));
        const double pol = config.polar_resolution * M_PI / 180.0;
        auto cells = [&](const std::vector<float> &points) {
            std::set<std::pair<int, int>> out;
            for (size_t i = 0; i < points.size() / 4; ++i) {
                const float *p = points.data() + i * 4;
                const double tu = std::atan2(-p[1], p[0]);
                const double tv = std::atan2(-p[2], std::hypot(p[0], p[1]));
                out.insert({static_cast<int>(std::lround(tu / pol + config.width * 0.5)),
                            static_cast<int>(std::lround(tv / pol + config.height * 0.5))});
            }
            return out;
        };
        const auto gl_cells = cells(result.gl);
        const auto cpu_cells = cells(result.cpu);
        std::cerr << "  gl_cells=" << gl_cells.size()
                  << " cpu_cells=" << cpu_cells.size() << "\n";
        int shown = 0;
        for (const auto &cell : gl_cells) {
            if (!cpu_cells.count(cell) && shown++ < 20) {
                std::cerr << "  gl-only " << cell.first << "," << cell.second << "\n";
            }
        }
        shown = 0;
        for (const auto &cell : cpu_cells) {
            if (!gl_cells.count(cell) && shown++ < 20) {
                std::cerr << "  cpu-only " << cell.first << "," << cell.second << "\n";
            }
        }
    }
    CHECK(result.gl.size() == result.cpu.size());
    CHECK(result.differing_points == 0);
    CHECK(result.max_xyz_error <= 0.02F);
    return true;
}

}  // namespace

int main() {
    const bool ok_full =
        check_case("lidar_full_2deg.yaml", "depth_scenes/lidar_compare.pcd", 0.0);
    const bool ok_pattern =
        check_case("lidar_mid360_2deg.yaml", "depth_scenes/lidar_compare.pcd", 0.0) &&
        check_case("lidar_mid360_2deg.yaml", "depth_scenes/lidar_compare.pcd", 0.1) &&
        check_case("lidar_mid360_2deg.yaml", "depth_scenes/lidar_compare.pcd", 0.2);
    if (!(ok_full && ok_pattern)) {
        return 1;
    }
    std::cout << "lidar_backend_compare_test: all checks passed\n";
    return 0;
}
