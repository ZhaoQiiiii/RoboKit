// CPU / CUDA (optionally legacy GL) renderer benchmark.
//
//   benchmark_backends --scene PATH --config PATH --backend cpu|cuda|gl \
//       [--warmup 30] [--frames 300] --output PATH
//
// The CSV records initialisation/upload, steady-state render, pattern
// generation and D2H copy timings (p50/p95), point counts, device memory,
// device name and driver version.  Initialisation is excluded from the
// steady-state samples by construction (warmup frames are discarded).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(SENSOR_SIM_BENCH_CUDA)
#include <cuda_runtime.h>
#endif

#include <yaml-cpp/yaml.h>

#include "cpu_backend.hpp"
#include "cuda_backend.hpp"
#include "lidar_pattern.hpp"
#include "render_backend.hpp"
#include "render_scene.hpp"
#include "sensor_config.hpp"

#if defined(SENSOR_SIM_BENCH_GL)
#include "depth_renderer.hpp"
#include <marsim_render/marsim_render.hpp>
#include <GLFW/glfw3.h>
#endif

namespace {

using Clock = std::chrono::steady_clock;

struct Options {
    std::string scene;
    std::string config;
    std::string backend;
    std::string output;
    int warmup = 30;
    int frames = 300;
};

[[noreturn]] void usage(const char *program) {
    std::cerr << "用法: " << program
              << " --scene PATH --config PATH --backend cpu|cuda|gl"
                 " [--warmup 30] [--frames 300] --output PATH\n";
    std::exit(2);
}

Options parse_args(int argc, char **argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string flag = argv[index];
        if (index + 1 >= argc) {
            usage(argv[0]);
        }
        const std::string value = argv[++index];
        if (flag == "--scene") {
            options.scene = value;
        } else if (flag == "--config") {
            options.config = value;
        } else if (flag == "--backend") {
            options.backend = value;
        } else if (flag == "--output") {
            options.output = value;
        } else if (flag == "--warmup") {
            options.warmup = std::stoi(value);
        } else if (flag == "--frames") {
            options.frames = std::stoi(value);
        } else {
            usage(argv[0]);
        }
    }
    if (options.scene.empty() || options.config.empty() ||
        options.backend.empty() || options.output.empty() ||
        options.warmup < 0 || options.frames <= 0) {
        usage(argv[0]);
    }
    return options;
}

sensorsim::SensorConfig load_benchmark_sensor_config(const std::string &path) {
    const YAML::Node root = YAML::LoadFile(path);
    if (root["mode"]) {
        return sensorsim::load_sensor_config(path);
    }
    sensorsim::SensorConfig config;
    config.mode = sensorsim::SensorMode::Lidar;
    config.world_frame = "world";
    config.body_frame = "base_link";
    config.lidar.config_path = path;
    config.lidar.rate_hz =
        sensorsim::load_lidar_render_config(path).sensing_rate;
    return config;
}

std::vector<double> percentiles(std::vector<double> samples) {
    std::sort(samples.begin(), samples.end());
    std::vector<double> result;
    if (samples.empty()) {
        return {0.0, 0.0};
    }
    const size_t p50 = samples.size() / 2;
    const size_t p95 = std::min(samples.size() - 1,
                                static_cast<size_t>(samples.size() * 0.95));
    result.push_back(samples[p50]);
    result.push_back(samples[p95]);
    return result;
}

double sample_mean(const std::vector<double> &samples) {
    if (samples.empty()) {
        return 0.0;
    }
    double sum = 0.0;
    for (double value : samples) {
        sum += value;
    }
    return sum / static_cast<double>(samples.size());
}

struct Metrics {
    std::string backend;
    std::string mode;
    double init_ms = 0.0;
    double points = 0.0;
    std::vector<double> render_ms;
    std::vector<double> pattern_ms;
    std::vector<double> copy_ms;
    double memory_mb = 0.0;
    std::string device = "cpu";
    std::string driver = "n/a";
};

void write_row(std::ostream &out, const Metrics &metrics,
               const std::string &scene) {
    const std::vector<double> render = percentiles(metrics.render_ms);
    const std::vector<double> pattern = percentiles(metrics.pattern_ms);
    const std::vector<double> copy = percentiles(metrics.copy_ms);
    out << metrics.backend << ',' << metrics.mode << ',' << scene << ','
        << metrics.init_ms << ',' << render[0] << ',' << render[1] << ','
        << pattern[0] << ',' << pattern[1] << ',' << copy[0] << ','
        << copy[1] << ',' << static_cast<uint64_t>(metrics.points) << ','
        << metrics.memory_mb << ',' << metrics.device << ','
        << metrics.driver << '\n';
}

Eigen::Isometry3d frame_pose(int frame) {
    const double t = static_cast<double>(frame) * 0.1;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(0.5 * std::sin(0.013 * t),
                                         0.3 * std::cos(0.017 * t),
                                         0.4 + 0.05 * std::sin(0.01 * t));
    return pose;
}

Metrics bench_cpu(const sensorsim::ScenePoints &scene,
                  const sensorsim::BackendOptions &backend_options,
                  const Options &options) {
    Metrics metrics;
    metrics.backend = "cpu";
    const auto start = Clock::now();
    sensorsim::CpuDepthRenderer depth(scene, backend_options.sensors.depth);
    sensorsim::CpuLidarRenderer lidar(scene, backend_options.lidar);
    metrics.init_ms = std::chrono::duration<double, std::milli>(
                          Clock::now() - start)
                          .count();
    const bool use_depth = sensorsim::sensor_uses_depth(
        backend_options.sensors.mode);
    const bool use_lidar = sensorsim::sensor_uses_lidar(
        backend_options.sensors.mode);
    metrics.mode = use_depth && use_lidar ? "both" : (use_depth ? "depth"
                                                                : "lidar");
    sensorsim::ScanPatternGenerator generator(backend_options.lidar);
    for (int frame = 0; frame < options.warmup + options.frames; ++frame) {
        const double pattern_time = frame * 0.1;
        const Eigen::Isometry3d pose = frame_pose(frame);
        const bool measured = frame >= options.warmup;
        if (use_depth) {
            const auto begin = Clock::now();
            const std::vector<float> image = depth.render(pose);
            if (measured) {
                metrics.render_ms.push_back(
                    std::chrono::duration<double, std::milli>(Clock::now() -
                                                              begin)
                        .count());
            }
            metrics.points = static_cast<double>(image.size());
        }
        if (use_lidar) {
            const auto pattern_begin = Clock::now();
            const sensorsim::LidarPattern pattern =
                generator.generate(pattern_time);
            if (measured) {
                metrics.pattern_ms.push_back(
                    std::chrono::duration<double, std::milli>(
                        Clock::now() - pattern_begin)
                        .count());
            }
            const auto begin = Clock::now();
            const std::vector<float> points =
                lidar.render(pose, pattern);
            if (measured) {
                metrics.render_ms.push_back(
                    std::chrono::duration<double, std::milli>(Clock::now() -
                                                              begin)
                        .count());
                metrics.copy_ms.push_back(0.0);
            }
            metrics.points = static_cast<double>(points.size() / 4);
        }
    }
    return metrics;
}

Metrics bench_cuda(const sensorsim::ScenePoints &scene,
                   const sensorsim::BackendOptions &backend_options,
                   const Options &options) {
    Metrics metrics;
    metrics.backend = "cuda";
    metrics.device = "unknown";
#if defined(SENSOR_SIM_BENCH_CUDA)
    cudaDeviceProp properties{};
    if (cudaGetDeviceProperties(&properties, 0) == cudaSuccess) {
        metrics.device = properties.name;
    }
    int driver = 0;
    if (cudaDriverGetVersion(&driver) == cudaSuccess) {
        std::ostringstream stream;
        stream << driver / 1000 << "." << (driver % 1000) / 10;
        metrics.driver = stream.str();
    }
    size_t free_before = 0;
    size_t total = 0;
    (void)cudaMemGetInfo(&free_before, &total);
    const auto start = Clock::now();
    sensorsim::CudaScene device_scene(scene, 0);
    std::unique_ptr<sensorsim::CudaDepthRenderer> depth;
    std::unique_ptr<sensorsim::CudaLidarRenderer> lidar;
    if (sensorsim::sensor_uses_depth(backend_options.sensors.mode)) {
        depth = std::make_unique<sensorsim::CudaDepthRenderer>(
            device_scene, backend_options.sensors.depth, 0);
    }
    if (sensorsim::sensor_uses_lidar(backend_options.sensors.mode)) {
        lidar = std::make_unique<sensorsim::CudaLidarRenderer>(
            device_scene, backend_options.lidar, 0);
    }
    metrics.init_ms = std::chrono::duration<double, std::milli>(
                          Clock::now() - start)
                          .count();
    size_t free_after = 0;
    (void)cudaMemGetInfo(&free_after, &total);
    metrics.memory_mb =
        static_cast<double>(free_before - free_after) / (1024.0 * 1024.0);
    const bool use_depth = depth != nullptr;
    const bool use_lidar = lidar != nullptr;
    metrics.mode = use_depth && use_lidar ? "both" : (use_depth ? "depth"
                                                                : "lidar");
    sensorsim::ScanPatternGenerator generator(backend_options.lidar);
    for (int frame = 0; frame < options.warmup + options.frames; ++frame) {
        const double pattern_time = frame * 0.1;
        const Eigen::Isometry3d pose = frame_pose(frame);
        const bool measured = frame >= options.warmup;
        if (use_depth) {
            const auto begin = Clock::now();
            const std::vector<float> image = depth->render(pose);
            if (measured) {
                metrics.render_ms.push_back(
                    std::chrono::duration<double, std::milli>(Clock::now() -
                                                              begin)
                        .count());
                metrics.copy_ms.push_back(depth->last_copy_ms());
            }
            metrics.points = static_cast<double>(image.size());
        }
        if (use_lidar) {
            const auto pattern_begin = Clock::now();
            const sensorsim::LidarPattern pattern =
                generator.generate(pattern_time);
            if (measured) {
                metrics.pattern_ms.push_back(
                    std::chrono::duration<double, std::milli>(
                        Clock::now() - pattern_begin)
                        .count());
            }
            const auto begin = Clock::now();
            const std::vector<float> points = lidar->render(pose, pattern);
            if (measured) {
                metrics.render_ms.push_back(
                    std::chrono::duration<double, std::milli>(Clock::now() -
                                                              begin)
                        .count());
                metrics.copy_ms.push_back(lidar->last_copy_ms());
            }
            metrics.points = static_cast<double>(points.size() / 4);
        }
    }
#else
    (void)scene;
    (void)backend_options;
    (void)options;
    throw std::runtime_error("该构建未启用 CUDA");
#endif
    return metrics;
}

Metrics bench_gl(const sensorsim::ScenePoints & /*scene*/,
                 const sensorsim::BackendOptions &backend_options,
                 const Options &options) {
    Metrics metrics;
    metrics.backend = "gl";
#if defined(SENSOR_SIM_BENCH_GL)
    const sensorsim::DepthCameraConfig &depth_config =
        backend_options.sensors.depth;
    sensorsim::MarsimConfigFile marsim(backend_options.sensors.lidar.config_path
                                           .empty()
                                       ? options.config
                                       : backend_options.sensors.lidar
                                             .config_path);
    const auto start = Clock::now();
    std::unique_ptr<sensorsim::DepthRenderer> depth;
    std::unique_ptr<marsim::MarsimRender> lidar;
    // Create the LiDAR context first; the depth renderer borrows it so both
    // use the same GL objects.
    if (sensorsim::sensor_uses_lidar(backend_options.sensors.mode)) {
        lidar = std::make_unique<marsim::MarsimRender>(marsim.path(),
                                                       options.scene);
    }
    if (sensorsim::sensor_uses_depth(backend_options.sensors.mode)) {
        depth = std::make_unique<sensorsim::DepthRenderer>(
            options.scene, depth_config,
            lidar ? glfwGetCurrentContext() : nullptr);
    }
    metrics.init_ms = std::chrono::duration<double, std::milli>(
                          Clock::now() - start)
                          .count();
    metrics.device = "legacy OpenGL";
    const bool use_depth = depth != nullptr;
    const bool use_lidar = lidar != nullptr;
    metrics.mode = use_depth && use_lidar ? "both" : (use_depth ? "depth"
                                                                : "lidar");
    for (int frame = 0; frame < options.warmup + options.frames; ++frame) {
        const double pattern_time = frame * 0.1;
        const Eigen::Isometry3d pose = frame_pose(frame);
        const bool measured = frame >= options.warmup;
        if (use_depth) {
            const auto begin = Clock::now();
            const std::vector<float> image = depth->render(pose);
            if (measured) {
                metrics.render_ms.push_back(
                    std::chrono::duration<double, std::milli>(Clock::now() -
                                                              begin)
                        .count());
            }
            metrics.points = static_cast<double>(image.size());
        }
        if (use_lidar) {
            pcl::PointCloud<marsim::PointType>::Ptr cloud(
                new pcl::PointCloud<marsim::PointType>);
            const auto begin = Clock::now();
            lidar->renderOnceInWorld(pose.translation().cast<float>(),
                                     Eigen::Quaternionf(
                                         pose.linear().cast<float>()),
                                     pattern_time, cloud);
            if (measured) {
                metrics.render_ms.push_back(
                    std::chrono::duration<double, std::milli>(Clock::now() -
                                                              begin)
                        .count());
            }
            metrics.points = static_cast<double>(cloud->points.size());
        }
    }
#else
    (void)backend_options;
    (void)options;
    throw std::runtime_error("该构建未启用 OpenGL reference");
#endif
    return metrics;
}

}  // namespace

int main(int argc, char **argv) {
    const Options options = parse_args(argc, argv);
    try {
        const sensorsim::SensorConfig config =
            load_benchmark_sensor_config(options.config);
        sensorsim::BackendOptions backend_options;
        backend_options.sensors = config;
        if (sensorsim::sensor_uses_lidar(config.mode)) {
            backend_options.lidar =
                sensorsim::load_lidar_render_config(config.lidar.config_path);
        }
        const sensorsim::ScenePoints scene =
            sensorsim::load_render_scene(options.scene);

        Metrics metrics;
        if (options.backend == "cpu") {
            metrics = bench_cpu(scene, backend_options, options);
        } else if (options.backend == "cuda") {
            metrics = bench_cuda(scene, backend_options, options);
        } else if (options.backend == "gl") {
            metrics = bench_gl(scene, backend_options, options);
        } else {
            usage(argv[0]);
        }

        std::ofstream output(options.output);
        if (!output) {
            throw std::runtime_error("无法写入 benchmark 输出: " +
                                     options.output);
        }
        output << "backend,mode,scene,init_ms,render_p50_ms,render_p95_ms,"
                  "pattern_p50_ms,pattern_p95_ms,d2h_p50_ms,d2h_p95_ms,"
                  "points,memory_mb,device,driver\n";
        write_row(output, metrics, options.scene);
        const std::vector<double> render = percentiles(metrics.render_ms);
        std::cout << "benchmark " << metrics.backend << " " << metrics.mode
                  << ": p50=" << render[0] << "ms p95=" << render[1]
                  << "ms points=" << static_cast<uint64_t>(metrics.points)
                  << " init=" << metrics.init_ms << "ms"
                  << " memory=" << metrics.memory_mb << "MB device="
                  << metrics.device << "\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "benchmark_backends: " << error.what() << "\n";
        return 1;
    }
}
