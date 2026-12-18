// Test-only server binary: the injected CUDA factory delegates to a real CPU
// backend and throws ResourceExhausted on its second LiDAR request.  The
// production binary has no fault-injection path.

#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "cpu_backend.hpp"
#include "render_backend.hpp"
#include "render_engine.hpp"
#include "render_scene.hpp"
#include "sensor_config.hpp"
#include "sensor_sim_server.hpp"

namespace {

class FaultCudaBackend : public sensorsim::RenderBackend {
public:
    FaultCudaBackend(std::unique_ptr<sensorsim::RenderBackend> delegate,
                     bool fatal)
        : delegate_(std::move(delegate)), fatal_(fatal) {}

    std::vector<float> render_depth(
        const Eigen::Isometry3d &pose) override {
        return delegate_->render_depth(pose);
    }

    std::vector<float> render_lidar(
        const Eigen::Isometry3d &pose,
        const sensorsim::LidarPattern &pattern) override {
        ++lidar_calls_;
        if (lidar_calls_ == 2) {
            throw sensorsim::BackendError(
                fatal_ ? sensorsim::BackendFailure::FatalExecution
                       : sensorsim::BackendFailure::ResourceExhausted,
                fatal_ ? "fake CUDA fatal error"
                       : "fake CUDA resource error");
        }
        return delegate_->render_lidar(pose, pattern);
    }

private:
    std::unique_ptr<sensorsim::RenderBackend> delegate_;
    bool fatal_ = false;
    int lidar_calls_ = 0;
};

struct Options {
    sensorsim::SensorSimServerOptions server;
    bool fatal = false;
};

[[noreturn]] void usage(const char *program) {
    std::cerr << "用法: " << program
              << " --pcd_file PATH --config_file PATH"
                 " [--host 127.0.0.1] [--pose_port PORT]"
                 " [--cloud_port PORT] [--depth_port PORT]"
                 " [--fault resource|fatal]\n";
    std::exit(2);
}

uint16_t parse_port(const std::string &value, const char *flag) {
    try {
        const int port = std::stoi(value);
        if (port < 1 || port > 65535) {
            throw std::out_of_range("port");
        }
        return static_cast<uint16_t>(port);
    } catch (const std::exception &) {
        std::cerr << flag << " 需要 1-65535 的端口: " << value << "\n";
        std::exit(2);
    }
}

Options parse_args(int argc, char **argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string flag = argv[index];
        if (index + 1 >= argc) {
            usage(argv[0]);
        }
        const std::string value = argv[++index];
        if (flag == "--pcd_file") {
            options.server.pcd_file = value;
        } else if (flag == "--config_file") {
            options.server.config_file = value;
        } else if (flag == "--host") {
            options.server.host = value;
        } else if (flag == "--pose_port") {
            options.server.pose_port = parse_port(value, "--pose_port");
        } else if (flag == "--cloud_port") {
            options.server.cloud_port = parse_port(value, "--cloud_port");
        } else if (flag == "--depth_port") {
            options.server.depth_port = parse_port(value, "--depth_port");
        } else if (flag == "--fault") {
            if (value == "fatal") {
                options.fatal = true;
            } else if (value == "resource") {
                options.fatal = false;
            } else {
                usage(argv[0]);
            }
        } else {
            usage(argv[0]);
        }
    }
    if (options.server.pcd_file.empty() || options.server.config_file.empty()) {
        usage(argv[0]);
    }
    return options;
}

}  // namespace

int main(int argc, char **argv) {
    const Options options = parse_args(argc, argv);
    try {
        const sensorsim::SensorConfig config =
            sensorsim::load_sensor_config(options.server.config_file);
        sensorsim::BackendOptions backend_options;
        backend_options.sensors = config;
        if (sensorsim::sensor_uses_lidar(config.mode)) {
            backend_options.lidar = sensorsim::load_lidar_render_config(
                config.lidar.config_path);
        }
        auto scene = std::make_shared<const sensorsim::ScenePoints>(
            sensorsim::load_render_scene(options.server.pcd_file));

        sensorsim::BackendFactories factories;
        factories.cpu = [scene, backend_options]() {
            return sensorsim::make_cpu_backend(scene, backend_options);
        };
        factories.cuda = [scene, backend_options, fatal = options.fatal]() {
            auto delegate =
                sensorsim::make_cpu_backend(scene, backend_options);
            return std::unique_ptr<sensorsim::RenderBackend>(
                new FaultCudaBackend(std::move(delegate), fatal));
        };

        sensorsim::ComputeConfig compute;
        compute.backend = sensorsim::ComputeBackend::Auto;
        compute.device_id = 0;
        sensorsim::SensorSimServer server(options.server, config, compute,
                                          std::move(factories));
        server.initialize();
        return server.run();
    } catch (const std::exception &error) {
        std::cerr << "fault server 启动失败: " << error.what() << "\n";
        return 1;
    }
}
