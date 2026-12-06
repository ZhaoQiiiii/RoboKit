#include <cmath>
#include <cstddef>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "cpu_backend.hpp"
#include "cuda_backend.hpp"
#include "render_backend.hpp"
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

constexpr int kSkipCudaUnavailable = 77;

sensorsim::ScenePoints plane(float z, float x0, float x1, float y0, float y1,
                             float step) {
    sensorsim::ScenePoints points;
    for (float x = x0; x <= x1 + step * 0.5F; x += step) {
        for (float y = y0; y <= y1 + step * 0.5F; y += step) {
            points.push_back({x, y, z, 0.0F});
        }
    }
    return points;
}

struct Backends {
    std::unique_ptr<sensorsim::RenderBackend> cpu;
    std::unique_ptr<sensorsim::RenderBackend> cuda;
};

Backends make_backends(const sensorsim::ScenePoints &scene,
                       const sensorsim::DepthCameraConfig &config,
                       sensorsim::SensorMode mode =
                           sensorsim::SensorMode::Depth) {
    sensorsim::BackendOptions options;
    options.sensors.mode = mode;
    options.sensors.depth = config;
    auto shared = std::make_shared<const sensorsim::ScenePoints>(scene);
    Backends backends;
    backends.cpu = sensorsim::make_cpu_backend(shared, options);
    backends.cuda = sensorsim::make_cuda_backend(shared, options, 0);
    return backends;
}

bool compare_images(const std::vector<float> &cpu,
                    const std::vector<float> &cuda, int width) {
    CHECK(cpu.size() == cuda.size());
    for (size_t index = 0; index < cpu.size(); ++index) {
        const bool cpu_valid = std::isfinite(cpu[index]);
        const bool cuda_valid = std::isfinite(cuda[index]);
        if (cpu_valid != cuda_valid) {
            std::cerr << "mask mismatch index=" << index
                      << " row=" << (index / static_cast<size_t>(width))
                      << " col=" << (index % static_cast<size_t>(width))
                      << " cpu=" << cpu[index] << " cuda=" << cuda[index]
                      << "\n";
            return false;
        }
        if (cpu_valid &&
            std::fabs(cpu[index] - cuda[index]) >
                1e-4F + 1e-5F * std::fabs(cuda[index])) {
            std::cerr << "value mismatch index=" << index
                      << " cpu=" << cpu[index] << " cuda=" << cuda[index]
                      << "\n";
            return false;
        }
    }
    return true;
}

float pixel_at(const std::vector<float> &image,
               const sensorsim::DepthCameraConfig &config, int row, int col) {
    return image[static_cast<size_t>(row) * config.width + col];
}

bool test_cuda_depth_matches_cpu() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.1;
    sensorsim::ScenePoints scene =
        plane(5.0F, -5.0F, 5.0F, -3.0F, 3.0F, 0.05F);
    for (const auto &point : plane(3.0F, -0.5F, 0.5F, -0.5F, 0.5F, 0.02F)) {
        scene.push_back(point);
    }
    Backends backends = make_backends(scene, config);
    const std::vector<float> cpu =
        backends.cpu->render_depth(Eigen::Isometry3d::Identity());
    const std::vector<float> cuda =
        backends.cuda->render_depth(Eigen::Isometry3d::Identity());
    CHECK(cpu.size() ==
          static_cast<size_t>(config.width) * config.height);
    CHECK(compare_images(cpu, cuda, config.width));
    return true;
}

bool test_cuda_depth_dense_collision() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    sensorsim::ScenePoints scene;
    for (const auto &point : plane(3.0F, -0.5F, 0.5F, -0.5F, 0.5F, 0.01F)) {
        scene.push_back(point);
    }
    for (const auto &point : plane(5.0F, -5.0F, 5.0F, -3.0F, 3.0F, 0.02F)) {
        scene.push_back(point);
    }
    Backends backends = make_backends(scene, config);
    const std::vector<float> cuda =
        backends.cuda->render_depth(Eigen::Isometry3d::Identity());
    const std::vector<float> cpu =
        backends.cpu->render_depth(Eigen::Isometry3d::Identity());
    CHECK(compare_images(cpu, cuda, config.width));
    CHECK(std::fabs(pixel_at(cuda, config, 47, 79) - 3.0F) < 1.0e-4F);
    CHECK(std::fabs(pixel_at(cuda, config, 47, 111) - 5.0F) < 1.0e-4F);
    return true;
}

bool test_cuda_depth_boundary_rules() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    struct Case {
        sensorsim::ScenePoints scene;
        int row;
        int col;
        bool visible;
        float value;
    };
    std::vector<Case> cases = {
        {{{0.0F, 0.0F, 0.1F, 0.0F}}, 47, 79, true, 0.1F},
        {{{0.0F, 0.0F, 0.099999F, 0.0F}}, 47, 79, false, 0.0F},
        {{{0.0F, 0.0F, 20.0F, 0.0F}}, 47, 79, true, 20.0F},
        {{{0.0F, 0.0F, 20.000001F, 0.0F}}, 47, 79, false, 0.0F},
        {{{0.0F, 0.0F, 19.999F, 0.0F}}, 47, 79, true, 19.999F},
        {{{0.0F, 0.0F, 5.0F, 0.0F}}, 47, 79, true, 5.0F},
        // u = 80.0 on a vertical pixel boundary: the shared strict-disc rule
        // covers neither adjacent pixel centre (both are exactly at the
        // 0.5 px boundary), so the point is dropped.  GL keeps the lower
        // column; that boundary difference is documented.
        {{{0.03125F, 0.0F, 5.0F, 0.0F}}, 47, 80, false, 5.0F},
    };
    for (const Case &item : cases) {
        Backends backends = make_backends(item.scene, config);
        const std::vector<float> cpu =
            backends.cpu->render_depth(Eigen::Isometry3d::Identity());
        const std::vector<float> cuda =
            backends.cuda->render_depth(Eigen::Isometry3d::Identity());
        CHECK(compare_images(cpu, cuda, config.width));
        const float value = pixel_at(cuda, config, item.row, item.col);
        CHECK(std::isfinite(value) == item.visible);
        if (item.visible) {
            CHECK(std::fabs(value - item.value) < 1e-4F);
        }
    }
    return true;
}

bool test_cuda_scene_uploaded_once() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.1;
    const sensorsim::ScenePoints scene =
        plane(5.0F, -2.0F, 2.0F, -1.0F, 1.0F, 0.05F);
    Backends backends = make_backends(scene, config);
    CHECK(sensorsim::cuda_scene_upload_count(*backends.cuda) == 1);
    for (int frame = 0; frame < 3; ++frame) {
        (void)backends.cuda->render_depth(Eigen::Isometry3d::Identity());
        CHECK(sensorsim::cuda_scene_upload_count(*backends.cuda) == 1);
    }
    CHECK(sensorsim::cuda_scene_upload_count(*backends.cpu) == 0);
    return true;
}

sensorsim::LidarRenderConfig small_lidar_config() {
    sensorsim::LidarRenderConfig config;
    config.lidar_type = 0;
    config.polar_resolution = 30.0;
    config.vertical_fov = 105.0;
    config.downsample_res = 0.5;
    config.width = 12;
    config.height = 4;
    config.cover_dis = 0.55 * 1.7321 * config.downsample_res;
    config.effect_range = config.cover_dis /
                          std::sin(0.5 * config.polar_resolution * M_PI / 180.0);
    return config;
}

bool test_cuda_both_uses_one_scene_upload() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.1;
    const sensorsim::ScenePoints scene =
        plane(5.0F, -2.0F, 2.0F, -1.0F, 1.0F, 0.05F);
    sensorsim::BackendOptions options;
    options.sensors.mode = sensorsim::SensorMode::Both;
    options.sensors.depth = config;
    options.lidar = small_lidar_config();
    auto shared = std::make_shared<const sensorsim::ScenePoints>(scene);
    auto backend = sensorsim::make_cuda_backend(shared, options, 0);
    CHECK(sensorsim::cuda_scene_upload_count(*backend) == 1);
    const std::vector<float> depth =
        backend->render_depth(Eigen::Isometry3d::Identity());
    CHECK(depth.size() == static_cast<size_t>(config.width) * config.height);
    sensorsim::LidarPattern empty;
    empty.width = options.lidar.width;
    empty.height = options.lidar.height;
    empty.mask.assign(static_cast<size_t>(empty.width) * empty.height, 0);
    CHECK(backend->render_lidar(Eigen::Isometry3d::Identity(), empty).empty());
    CHECK(sensorsim::cuda_scene_upload_count(*backend) == 1);
    return true;
}

}  // namespace

int main(int argc, char **argv) {
    const bool require_cuda = argc > 1 && std::strcmp(argv[1], "--require-cuda") == 0;
    try {
        sensorsim::probe_cuda_device(0);
    } catch (const sensorsim::BackendError &error) {
        if (require_cuda) {
            std::cerr << "CUDA required but unavailable: " << error.what()
                      << "\n";
            return 1;
        }
        std::cout << "SKIP: CUDA unavailable: " << error.what() << "\n";
        return kSkipCudaUnavailable;
    }

    const bool ok = test_cuda_depth_matches_cpu() &&
                    test_cuda_depth_dense_collision() &&
                    test_cuda_depth_boundary_rules() &&
                    test_cuda_scene_uploaded_once() &&
                    test_cuda_both_uses_one_scene_upload();
    if (!ok) {
        return 1;
    }
    std::cout << "cuda_depth_renderer_test: all checks passed\n";
    return 0;
}
