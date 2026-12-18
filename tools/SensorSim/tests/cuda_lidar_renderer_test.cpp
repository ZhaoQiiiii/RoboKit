#include <cmath>
#include <cstddef>
#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "cpu_backend.hpp"
#include "cuda_backend.hpp"
#include "lidar_pattern.hpp"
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

std::string data_path(const std::string &name) {
    return std::string(SENSOR_SIM_TEST_DATA_DIR) + "/" + name;
}

sensorsim::ScenePoints wall(float x, float y0, float y1, float z0, float z1,
                            float step) {
    sensorsim::ScenePoints points;
    for (float y = y0; y <= y1 + step * 0.5F; y += step) {
        for (float z = z0; z <= z1 + step * 0.5F; z += step) {
            points.push_back({x, y, z, 0.0F});
        }
    }
    return points;
}

Eigen::Vector3d pixel_direction(int col, int row_topdown, double distance,
                                const sensorsim::LidarRenderConfig &config) {
    const double alpha =
        -M_PI * (2.0 * col + 1.0 - config.width) / config.width;
    const double beta = M_PI * (config.height - 2.0 * row_topdown - 1.0) /
                        config.height * config.vertical_fov / 360.0;
    return distance * Eigen::Vector3d(std::cos(beta) * std::cos(alpha),
                                      std::cos(beta) * std::sin(alpha),
                                      std::sin(beta));
}

struct Backends {
    std::unique_ptr<sensorsim::RenderBackend> cpu;
    std::unique_ptr<sensorsim::RenderBackend> cuda;
};

Backends make_backends(const sensorsim::ScenePoints &scene,
                       const sensorsim::LidarRenderConfig &config) {
    sensorsim::BackendOptions options;
    options.sensors.mode = sensorsim::SensorMode::Lidar;
    options.lidar = config;
    auto shared = std::make_shared<const sensorsim::ScenePoints>(scene);
    Backends backends;
    backends.cpu = sensorsim::make_cpu_backend(shared, options);
    backends.cuda = sensorsim::make_cuda_backend(shared, options, 0);
    return backends;
}

sensorsim::LidarPattern full_pattern(const sensorsim::LidarRenderConfig &config) {
    sensorsim::LidarPattern pattern;
    pattern.width = config.width;
    pattern.height = config.height;
    pattern.mask.assign(static_cast<size_t>(config.width) * config.height, 1);
    return pattern;
}

bool compare_points(const std::vector<float> &cpu,
                    const std::vector<float> &cuda) {
    CHECK(cpu.size() == cuda.size());
    for (size_t index = 0; index < cpu.size() / 4; ++index) {
        const float *left = cpu.data() + index * 4;
        const float *right = cuda.data() + index * 4;
        for (int axis = 0; axis < 3; ++axis) {
            if (std::fabs(left[axis] - right[axis]) >
                1e-4F + 1e-5F * std::fabs(right[axis])) {
                std::cerr << "point mismatch index=" << index
                          << " axis=" << axis << " cpu=" << left[axis]
                          << " cuda=" << right[axis] << "\n";
                return false;
            }
        }
        CHECK(left[3] == right[3]);
    }
    return true;
}

bool test_cuda_lidar_matches_cpu_all_patterns() {
    sensorsim::ScenePoints scene =
        wall(5.0F, -5.0F, 5.0F, -2.0F, 2.0F, 0.05F);
    for (const auto &point : wall(3.0F, -0.5F, 0.5F, -0.5F, 0.5F, 0.05F)) {
        scene.push_back(point);
    }

    for (const char *config_name : {"lidar_full_2deg.yaml",
                                    "lidar_mid360_2deg.yaml"}) {
        const sensorsim::LidarRenderConfig config =
            sensorsim::load_lidar_render_config(data_path(config_name));
        Backends backends = make_backends(scene, config);
        sensorsim::ScanPatternGenerator generator(config);
        std::vector<double> times = {0.0};
        if (config.lidar_type == 3) {
            times = {0.0, 0.1, 0.2};
        }
        for (double time : times) {
            const sensorsim::LidarPattern pattern = generator.generate(time);
            const std::vector<float> cpu =
                backends.cpu->render_lidar(Eigen::Isometry3d::Identity(),
                                           pattern);
            const std::vector<float> cuda =
                backends.cuda->render_lidar(Eigen::Isometry3d::Identity(),
                                            pattern);
            CHECK(compare_points(cpu, cuda));
            CHECK(!cpu.empty());
        }
        CHECK(sensorsim::cuda_scene_upload_count(*backends.cuda) == 1);
    }
    return true;
}

sensorsim::ScenePoint make_point(const Eigen::Vector3d &body) {
    return {static_cast<float>(body.x()), static_cast<float>(body.y()),
            static_cast<float>(body.z()), 0.0F};
}

bool test_cuda_lidar_seam_and_boundaries() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path("lidar_full_2deg.yaml"));
    struct Case {
        sensorsim::ScenePoints scene;
        int col;
        int row;
        bool visible;
        double range;
    };
    std::vector<Case> cases = {
        {{make_point(pixel_direction(0, 26, 5.0, config))}, 0, 26, true, 5.0},
        {{make_point(pixel_direction(179, 26, 5.0, config))}, 179, 26, true,
         5.0},
        // Exactly on the blind plane and just inside horizon-0.1 with
        // inf_point_en=false: no output.
        {{{0.0F, 0.0F, 0.1F, 0.0F}}, 90, 26, false, 0.0},
        {{{9.999F, 0.0F, 0.0F, 0.0F}}, 90, 26, false, 0.0},
        {{{0.1001F, 0.0F, 0.0F, 0.0F}}, 90, 26, true, 0.1001},
    };
    for (const Case &item : cases) {
        Backends backends = make_backends(item.scene, config);
        sensorsim::LidarPattern pattern;
        pattern.width = config.width;
        pattern.height = config.height;
        pattern.mask.assign(static_cast<size_t>(config.width) * config.height, 0);
        pattern.mask[static_cast<size_t>(item.row) * config.width + item.col] = 1;
        const std::vector<float> cpu =
            backends.cpu->render_lidar(Eigen::Isometry3d::Identity(), pattern);
        const std::vector<float> cuda =
            backends.cuda->render_lidar(Eigen::Isometry3d::Identity(), pattern);
        CHECK(compare_points(cpu, cuda));
        CHECK(cuda.size() == (item.visible ? 4u : 0u));
        if (item.visible) {
            const double range =
                std::sqrt(cuda[0] * cuda[0] + cuda[1] * cuda[1] +
                          cuda[2] * cuda[2]);
            CHECK(std::fabs(range - item.range) < 0.02);
        }
    }
    return true;
}

bool test_cuda_lidar_equal_ranges_deterministic() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path("lidar_full_2deg.yaml"));
    const Eigen::Vector3d centre = pixel_direction(90, 26, 5.0, config);
    sensorsim::ScenePoints scene;
    for (int repeat = 0; repeat < 3; ++repeat) {
        scene.push_back({static_cast<float>(centre.x()),
                         static_cast<float>(centre.y()),
                         static_cast<float>(centre.z()), 0.0F});
    }
    Backends backends = make_backends(scene, config);
    sensorsim::LidarPattern pattern;
    pattern.width = config.width;
    pattern.height = config.height;
    pattern.mask.assign(static_cast<size_t>(config.width) * config.height, 0);
    pattern.mask[26 * config.width + 90] = 1;
    const std::vector<float> first =
        backends.cuda->render_lidar(Eigen::Isometry3d::Identity(), pattern);
    CHECK(first.size() == 4);
    for (int repeat = 0; repeat < 100; ++repeat) {
        CHECK(backends.cuda->render_lidar(Eigen::Isometry3d::Identity(),
                                          pattern) == first);
    }
    const std::vector<float> cpu =
        backends.cpu->render_lidar(Eigen::Isometry3d::Identity(), pattern);
    CHECK(compare_points(cpu, first));
    return true;
}

}  // namespace

int main(int argc, char **argv) {
    const bool require_cuda =
        argc > 1 && std::strcmp(argv[1], "--require-cuda") == 0;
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

    const bool ok = test_cuda_lidar_matches_cpu_all_patterns() &&
                    test_cuda_lidar_seam_and_boundaries() &&
                    test_cuda_lidar_equal_ranges_deterministic();
    if (!ok) {
        return 1;
    }
    std::cout << "cuda_lidar_renderer_test: all checks passed\n";
    return 0;
}
