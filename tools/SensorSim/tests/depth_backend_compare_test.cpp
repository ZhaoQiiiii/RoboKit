// Compares the CPU depth backend with the legacy OpenGL renderer on
// non-boundary scenes.  Requires an OpenGL context, so it is not registered
// with CTest; run it under Xvfb with software GL.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "cpu_backend.hpp"
#include "depth_renderer.hpp"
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

std::string scene_path(const std::string &name) {
    return std::string(SENSOR_SIM_TEST_DATA_DIR) + "/depth_scenes/" + name;
}

struct Comparison {
    int mask_differences = 0;
    int value_pairs = 0;
    int large_errors = 0;
    float max_error = 0.0F;
};

Comparison compare(const std::string &scene,
                   const sensorsim::DepthCameraConfig &config) {
    sensorsim::DepthRenderer gl(scene_path(scene), config);
    const std::vector<float> gl_image =
        gl.render(Eigen::Isometry3d::Identity());

    sensorsim::BackendOptions options;
    options.sensors.mode = sensorsim::SensorMode::Depth;
    options.sensors.depth = config;
    std::shared_ptr<const sensorsim::ScenePoints> points =
        std::make_shared<const sensorsim::ScenePoints>(
            sensorsim::load_render_scene(scene_path(scene)));
    const auto cpu = sensorsim::make_cpu_backend(points, options);
    const std::vector<float> cpu_image =
        cpu->render_depth(Eigen::Isometry3d::Identity());

    Comparison result;
    for (size_t index = 0; index < gl_image.size(); ++index) {
        const bool gl_valid = std::isfinite(gl_image[index]);
        const bool cpu_valid = std::isfinite(cpu_image[index]);
        if (gl_valid != cpu_valid) {
            ++result.mask_differences;
            continue;
        }
        if (!gl_valid) {
            continue;
        }
        ++result.value_pairs;
        const float error = std::fabs(gl_image[index] - cpu_image[index]);
        if (error > 0.02F && result.large_errors < 10) {
            std::cerr << "  mismatch index=" << index
                      << " row=" << (index / static_cast<size_t>(config.width))
                      << " col=" << (index % static_cast<size_t>(config.width))
                      << " gl=" << gl_image[index]
                      << " cpu=" << cpu_image[index] << "\n";
            ++result.large_errors;
        }
        result.max_error = std::max(result.max_error, error);
    }
    return result;
}

bool check_scene(const std::string &scene,
                 const sensorsim::DepthCameraConfig &config,
                 int allowed_mask_differences = 0) {
    const Comparison result = compare(scene, config);
    std::cout << scene << ": mask_differences=" << result.mask_differences
              << " compared=" << result.value_pairs
              << " max_error=" << result.max_error << "\n";
    CHECK(result.mask_differences <= allowed_mask_differences);
    CHECK(result.value_pairs > 0);
    CHECK(result.max_error <= 0.02F);
    return true;
}

}  // namespace

int main() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    sensorsim::DepthCameraConfig offset = config;
    offset.cx = 60.0;
    offset.cy = 30.0;
    const bool ok_point = check_scene("offaxis.pcd", config) &&
                          check_scene("offaxis_offset.pcd", offset);
    config.point_radius_m = 0.1;
    // quadrants places points exactly on pixel centres with radius 2.0 px;
    // GL includes the eight exact-radius pixels, while the CPU/GL shared
    // strict-disc rule excludes them.  All shared values still agree exactly.
    const bool ok_splat = check_scene("plane_z5.pcd", config) &&
                          check_scene("occlusion.pcd", config) &&
                          check_scene("quadrants.pcd", config, 8);
    if (!(ok_point && ok_splat)) {
        return 1;
    }
    std::cout << "depth_backend_compare_test: all checks passed\n";
    return 0;
}
