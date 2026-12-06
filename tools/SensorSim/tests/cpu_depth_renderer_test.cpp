#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "cpu_backend.hpp"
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

sensorsim::ScenePoints shared_scene(const std::string &name) {
    return sensorsim::load_render_scene(scene_path(name));
}

std::unique_ptr<sensorsim::RenderBackend> make_backend(
    const std::string &scene, const sensorsim::DepthCameraConfig &depth,
    sensorsim::SensorMode mode = sensorsim::SensorMode::Depth) {
    sensorsim::BackendOptions options;
    options.sensors.mode = mode;
    options.sensors.depth = depth;
    std::shared_ptr<const sensorsim::ScenePoints> points =
        std::make_shared<const sensorsim::ScenePoints>(shared_scene(scene));
    return sensorsim::make_cpu_backend(points, options);
}

float pixel_at(const std::vector<float> &image,
               const sensorsim::DepthCameraConfig &config, int row, int col) {
    return image[static_cast<size_t>(row) * config.width + col];
}

int finite_count(const std::vector<float> &image) {
    int count = 0;
    for (float value : image) {
        if (std::isfinite(value)) {
            ++count;
        }
    }
    return count;
}

bool near_depth(float value, float expected, float tolerance = 1e-5f) {
    return std::isfinite(value) && std::fabs(value - expected) <= tolerance;
}

bool test_z_not_range() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    const auto backend = make_backend("offaxis.pcd", config);
    const std::vector<float> image =
        backend->render_depth(Eigen::Isometry3d::Identity());
    CHECK(image.size() ==
          static_cast<size_t>(config.width) * config.height);
    CHECK(finite_count(image) == 1);
    // The point is (3,0,4): optical-axis Z is 4, Euclidean range is 5.
    CHECK(near_depth(pixel_at(image, config, 47, 139), 4.0f));
    return true;
}

bool test_occlusion_and_nan_mask() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    const auto backend = make_backend("occlusion.pcd", config);
    const std::vector<float> image =
        backend->render_depth(Eigen::Isometry3d::Identity());
    CHECK(near_depth(pixel_at(image, config, 47, 79), 3.0f));
    CHECK(near_depth(pixel_at(image, config, 47, 111), 5.0f));
    CHECK(finite_count(image) > 100);
    return true;
}

bool test_offset_principal_point() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    config.cx = 60.0;
    config.cy = 30.0;
    const auto backend = make_backend("offaxis_offset.pcd", config);
    const std::vector<float> image =
        backend->render_depth(Eigen::Isometry3d::Identity());
    // u = 60 + 80*3.025/4 = 120.5, v = 30 + 80*0.025/4 = 30.5.
    CHECK(finite_count(image) == 1);
    CHECK(near_depth(pixel_at(image, config, 30, 120), 4.0f));
    CHECK(!std::isfinite(pixel_at(image, config, 47, 79)));
    return true;
}

bool test_splat_gap_and_image_edges() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.1;
    {
        const auto backend = make_backend("gap.pcd", config);
        const std::vector<float> image =
            backend->render_depth(Eigen::Isometry3d::Identity());
        // u = 74.7 and 84.3 at z=5; radius = 80*0.1/5 = 1.6 px.
        CHECK(near_depth(pixel_at(image, config, 47, 74), 5.0f));
        CHECK(near_depth(pixel_at(image, config, 47, 84), 5.0f));
        CHECK(!std::isfinite(pixel_at(image, config, 47, 79)));
        CHECK(!std::isfinite(pixel_at(image, config, 47, 82)));
    }
    {
        // A point at u=0.5 with a 1.6 px radius clips at the left edge
        // instead of wrapping.
        sensorsim::DepthCameraConfig edge = config;
        sensorsim::BackendOptions options;
        options.sensors.mode = sensorsim::SensorMode::Depth;
        options.sensors.depth = edge;
        sensorsim::ScenePoints scene;
        scene.push_back({-4.9375f, 0.0f, 5.0f, 0.0f});
        std::shared_ptr<const sensorsim::ScenePoints> points =
            std::make_shared<const sensorsim::ScenePoints>(std::move(scene));
        const auto edge_backend = sensorsim::make_cpu_backend(points, options);
        const std::vector<float> image =
            edge_backend->render_depth(Eigen::Isometry3d::Identity());
        CHECK(near_depth(pixel_at(image, edge, 47, 0), 5.0f));
        CHECK(near_depth(pixel_at(image, edge, 47, 1), 5.0f));
        CHECK(!std::isfinite(pixel_at(image, edge, 47, 159)));
    }
    return true;
}

bool test_near_far_exact_boundaries() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    auto visible = [&](const char *scene) {
        const auto backend = make_backend(scene, config);
        return backend->render_depth(Eigen::Isometry3d::Identity());
    };
    {
        const std::vector<float> image = visible("clip_near_exact.pcd");
        CHECK(near_depth(pixel_at(image, config, 47, 79), 0.1f, 1e-6f));
    }
    {
        const std::vector<float> image = visible("clip_near_outside.pcd");
        CHECK(finite_count(image) == 0);
    }
    {
        // CPU convention: [near, far] is a closed interval.
        const std::vector<float> image = visible("clip_far_exact.pcd");
        CHECK(near_depth(pixel_at(image, config, 47, 79), 20.0f, 1e-5f));
    }
    {
        const std::vector<float> image = visible("clip_far_outside.pcd");
        CHECK(finite_count(image) == 0);
    }
    {
        const std::vector<float> image = visible("clip_far_inside.pcd");
        CHECK(near_depth(pixel_at(image, config, 47, 79), 19.999f, 1e-4f));
    }
    return true;
}

bool test_unsupported_methods() {
    sensorsim::DepthCameraConfig config;
    {
        const auto backend =
            make_backend("offaxis.pcd", config, sensorsim::SensorMode::Lidar);
        bool threw = false;
        try {
            (void)backend->render_depth(Eigen::Isometry3d::Identity());
        } catch (const std::runtime_error &) {
            threw = true;
        }
        CHECK(threw);
    }
    {
        const auto backend = make_backend("offaxis.pcd", config);
        sensorsim::LidarPattern empty_pattern{};
        bool threw = false;
        try {
            (void)backend->render_lidar(Eigen::Isometry3d::Identity(),
                                        empty_pattern);
        } catch (const std::runtime_error &) {
            threw = true;
        }
        CHECK(threw);
    }
    return true;
}

bool test_checked_image_size() {
    sensorsim::DepthCameraConfig config;
    config.width = 0;
    bool threw = false;
    sensorsim::BackendOptions options;
    options.sensors.mode = sensorsim::SensorMode::Depth;
    options.sensors.depth = config;
    std::shared_ptr<const sensorsim::ScenePoints> points =
        std::make_shared<const sensorsim::ScenePoints>(
            shared_scene("offaxis.pcd"));
    try {
        (void)sensorsim::make_cpu_backend(points, options);
    } catch (const std::runtime_error &) {
        threw = true;
    }
    CHECK(threw);
    return true;
}

}  // namespace

int main() {
    const bool ok = test_z_not_range() && test_occlusion_and_nan_mask() &&
                    test_offset_principal_point() &&
                    test_splat_gap_and_image_edges() &&
                    test_near_far_exact_boundaries() &&
                    test_unsupported_methods() && test_checked_image_size();
    if (!ok) {
        return 1;
    }
    std::cout << "cpu_depth_renderer_test: all checks passed\n";
    return 0;
}
