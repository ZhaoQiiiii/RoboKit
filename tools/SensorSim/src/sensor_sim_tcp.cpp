#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <marsim_render/marsim_render.hpp>

#include "depth_renderer.hpp"
#include "protocol.hpp"
#include "sensor_config.hpp"
#include "sensor_geometry.hpp"
#include "sensor_protocol.hpp"
#include "sensor_scheduler.hpp"

namespace {

volatile sig_atomic_t g_signal_stop = 0;

void handle_signal(int) {
    g_signal_stop = 1;
}

using sensorsim::DepthFrame;
using sensorsim::DepthRenderer;
using sensorsim::SensorCloudFrame;
using sensorsim::SensorConfig;
using sensorsim::SensorKind;
using sensorsim::SensorMode;
using sensorsim::SensorPose;
using sensorsim::SensorScheduler;

struct Options {
    std::string pcd_file;
    std::string config_file;
    std::string host = "127.0.0.1";
    uint16_t pose_port = 19100;
    uint16_t cloud_port = 19101;
    uint16_t depth_port = 19102;
};

[[noreturn]] void usage(const char *program) {
    std::cerr << "用法: " << program
              << " --pcd_file PATH --config_file PATH"  // PATH: PCD/PLY
                 " [--host 127.0.0.1] [--pose_port 19100]"
                 " [--cloud_port 19101] [--depth_port 19102]\n";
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
            options.pcd_file = value;
        } else if (flag == "--config_file") {
            options.config_file = value;
        } else if (flag == "--host") {
            options.host = value;
        } else if (flag == "--pose_port") {
            options.pose_port = parse_port(value, "--pose_port");
        } else if (flag == "--cloud_port") {
            options.cloud_port = parse_port(value, "--cloud_port");
        } else if (flag == "--depth_port") {
            options.depth_port = parse_port(value, "--depth_port");
        } else {
            usage(argv[0]);
        }
    }
    if (options.pcd_file.empty() || options.config_file.empty()) {
        usage(argv[0]);
    }
    return options;
}

int create_listener(const std::string &host, uint16_t port, std::string &error) {
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        error = std::string("socket failed: ") + std::strerror(errno);
        return -1;
    }
    int enabled = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    if (inet_pton(AF_INET, host.c_str(), &address.sin_addr) != 1) {
        error = "invalid host: " + host;
        close(fd);
        return -1;
    }
    if (bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
        error = std::string("bind failed: ") + std::strerror(errno);
        close(fd);
        return -1;
    }
    if (listen(fd, 1) != 0) {
        error = std::string("listen failed: ") + std::strerror(errno);
        close(fd);
        return -1;
    }
    const int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

int accept_client(int listener, const std::atomic<bool> &stop) {
    while (!stop.load() && g_signal_stop == 0) {
        pollfd descriptor{};
        descriptor.fd = listener;
        descriptor.events = POLLIN;
        const int result = poll(&descriptor, 1, 500);
        if (result <= 0) {
            continue;
        }
        const int client = accept(listener, nullptr, nullptr);
        if (client < 0) {
            continue;
        }
        const int flags = fcntl(client, F_GETFL, 0);
        fcntl(client, F_SETFL, flags & ~O_NONBLOCK);
        timeval timeout{2, 0};
        setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        return client;
    }
    return -1;
}

bool send_all(int fd, const std::vector<uint8_t> &data, std::string &error) {
    size_t offset = 0;
    while (offset < data.size()) {
        const ssize_t sent =
            send(fd, data.data() + offset, data.size() - offset, MSG_NOSIGNAL);
        if (sent > 0) {
            offset += static_cast<size_t>(sent);
            continue;
        }
        if (sent < 0 && errno == EINTR) {
            continue;
        }
        error = std::string("send failed: ") + std::strerror(errno);
        return false;
    }
    return true;
}

double monotonic_seconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

Eigen::Isometry3d pose_to_isometry(const SensorPose &pose) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.translation() = pose.position;
    transform.linear() = pose.orientation.toRotationMatrix();
    return transform;
}

template <typename Frame>
class FrameSlot {
public:
    void put(Frame frame) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = std::move(frame);
        condition_.notify_one();
    }

    std::optional<Frame> take(const std::atomic<bool> &stop) {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this, &stop] {
            return pending_.has_value() || stop.load() || g_signal_stop != 0;
        });
        if (!pending_.has_value()) {
            return std::nullopt;
        }
        Frame frame = std::move(*pending_);
        pending_.reset();
        return frame;
    }

    void clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.reset();
    }

    void wake() { condition_.notify_all(); }

private:
    std::mutex mutex_;
    std::condition_variable condition_;
    std::optional<Frame> pending_;
};

class SensorSimServer {
public:
    SensorSimServer(Options options, SensorConfig config)
        : options_(std::move(options)), config_(std::move(config)) {
        start_seconds_ = monotonic_seconds();
    }

    void initialize_renderers() {
        if (sensorsim::sensor_uses_lidar(config_.mode)) {
            sensorsim::MarsimConfigFile marsim_config(
                config_.lidar.config_path);
            lidar_.reset(new marsim::MarsimRender(marsim_config.path(),
                                                  options_.pcd_file));
            if (!lidar_->isReady()) {
                throw std::runtime_error(
                    "MarsimRender 未就绪（PCD/PLY 或 OpenGL 初始化失败）");
            }
        }
        if (sensorsim::sensor_uses_depth(config_.mode)) {
            GLFWwindow *borrowed = lidar_ ? glfwGetCurrentContext() : nullptr;
            depth_.reset(
                new DepthRenderer(options_.pcd_file, config_.depth, borrowed));
        }
    }

    int run() {
        std::string error;
        if (sensorsim::sensor_uses_lidar(config_.mode)) {
            cloud_listener_ = create_listener(options_.host, options_.cloud_port, error);
            if (cloud_listener_ < 0) {
                std::cerr << "cloud listener: " << error << "\n";
                return 1;
            }
        }
        if (sensorsim::sensor_uses_depth(config_.mode)) {
            depth_listener_ = create_listener(options_.host, options_.depth_port, error);
            if (depth_listener_ < 0) {
                std::cerr << "depth listener: " << error << "\n";
                close_listeners();
                return 1;
            }
        }
        pose_listener_ = create_listener(options_.host, options_.pose_port, error);
        if (pose_listener_ < 0) {
            std::cerr << "pose listener: " << error << "\n";
            close_listeners();
            return 1;
        }

        std::cout << "pose listening on " << options_.host << ":"
                  << options_.pose_port << std::endl;
        if (cloud_listener_ >= 0) {
            std::cout << "cloud listening on " << options_.host << ":"
                      << options_.cloud_port << std::endl;
        }
        if (depth_listener_ >= 0) {
            std::cout << "depth listening on " << options_.host << ":"
                      << options_.depth_port << std::endl;
        }

        std::thread pose_thread(&SensorSimServer::pose_loop, this);
        std::thread cloud_thread;
        std::thread depth_thread;
        if (cloud_listener_ >= 0) {
            cloud_thread = std::thread(&SensorSimServer::cloud_sender_loop, this);
        }
        if (depth_listener_ >= 0) {
            depth_thread = std::thread(&SensorSimServer::depth_sender_loop, this);
        }

        const double lidar_rate =
            sensorsim::sensor_uses_lidar(config_.mode) ? config_.lidar.rate_hz : 1.0;
        const double depth_rate =
            sensorsim::sensor_uses_depth(config_.mode) ? config_.depth.rate_hz : 1.0;
        SensorScheduler scheduler(lidar_rate, depth_rate, monotonic_seconds());

        while (!stop_.load() && g_signal_stop == 0) {
            const double now = monotonic_seconds();
            SensorPose pose;
            bool has_pose = false;
            {
                std::lock_guard<std::mutex> lock(pose_mutex_);
                has_pose = has_pose_;
                if (has_pose) {
                    pose = latest_pose_;
                }
            }
            if (has_pose) {
                if (lidar_ && cloud_connected_.load() &&
                    scheduler.due(SensorKind::Lidar, now)) {
                    SensorCloudFrame frame;
                    render_lidar(pose, now - start_seconds_, frame);
                    cloud_slot_.put(std::move(frame));
                    scheduler.mark_rendered(SensorKind::Lidar, now);
                }
                if (depth_ && depth_connected_.load() &&
                    scheduler.due(SensorKind::Depth, now)) {
                    DepthFrame frame;
                    render_depth(pose, frame);
                    depth_slot_.put(std::move(frame));
                    scheduler.mark_rendered(SensorKind::Depth, now);
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }

        stop_.store(true);
        close_listeners();
        cloud_slot_.wake();
        depth_slot_.wake();
        if (pose_thread.joinable()) {
            pose_thread.join();
        }
        if (cloud_thread.joinable()) {
            cloud_thread.join();
        }
        if (depth_thread.joinable()) {
            depth_thread.join();
        }

        // Camera resources must be released before the LiDAR context.
        depth_.reset();
        lidar_.reset();
        return 0;
    }

private:
    void close_listeners() {
        auto close_one = [](int &fd) {
            if (fd >= 0) {
                close(fd);
                fd = -1;
            }
        };
        close_one(pose_listener_);
        close_one(cloud_listener_);
        close_one(depth_listener_);
    }

    void pose_loop() {
        while (!stop_.load() && g_signal_stop == 0) {
            const int client = accept_client(pose_listener_, stop_);
            if (client < 0) {
                break;
            }
            std::cout << "pose client connected" << std::endl;
            while (!stop_.load() && g_signal_stop == 0) {
                lidarsim::ReceivedMessage message;
                std::string error;
                if (!lidarsim::read_message(client, message, error)) {
                    if (error == "timeout") {
                        continue;
                    }
                    break;
                }
                if (!message.payload.empty()) {
                    std::cerr << "pose payload must be empty\n";
                    break;
                }
                SensorPose pose;
                if (!sensorsim::parse_sensor_pose(message.header_json,
                                                  config_.world_frame,
                                                  config_.body_frame, pose, error)) {
                    std::cerr << "pose protocol error: " << error << "\n";
                    break;
                }
                {
                    std::lock_guard<std::mutex> lock(pose_mutex_);
                    latest_pose_ = pose;
                    has_pose_ = true;
                }
                // Frames waiting for a slow consumer belong to the previous pose.
                cloud_slot_.clear();
                depth_slot_.clear();
            }
            close(client);
            std::cout << "pose client disconnected" << std::endl;
        }
    }

    void cloud_sender_loop() {
        while (!stop_.load() && g_signal_stop == 0) {
            const int client = accept_client(cloud_listener_, stop_);
            if (client < 0) {
                break;
            }
            cloud_connected_.store(true);
            cloud_slot_.clear();
            std::cout << "cloud client connected" << std::endl;
            while (!stop_.load() && g_signal_stop == 0) {
                const std::optional<SensorCloudFrame> frame =
                    cloud_slot_.take(stop_);
                if (!frame.has_value()) {
                    break;
                }
                std::string error;
                const std::string header =
                    sensorsim::encode_sensor_cloud_header(*frame, error);
                if (header.empty()) {
                    std::cerr << "cloud header error: " << error << "\n";
                    continue;
                }
                std::vector<uint8_t> payload(frame->xyz_i.size() * sizeof(float));
                if (!payload.empty()) {
                    std::memcpy(payload.data(), frame->xyz_i.data(), payload.size());
                }
                const std::vector<uint8_t> message =
                    lidarsim::encode_message(header, payload);
                if (message.empty()) {
                    std::cerr << "cloud message too large\n";
                    continue;
                }
                if (!send_all(client, message, error)) {
                    std::cerr << "cloud send error: " << error << "\n";
                    break;
                }
            }
            cloud_connected_.store(false);
            cloud_slot_.clear();
            close(client);
            std::cout << "cloud client disconnected" << std::endl;
        }
    }

    void depth_sender_loop() {
        while (!stop_.load() && g_signal_stop == 0) {
            const int client = accept_client(depth_listener_, stop_);
            if (client < 0) {
                break;
            }
            depth_connected_.store(true);
            depth_slot_.clear();
            std::cout << "depth client connected" << std::endl;
            while (!stop_.load() && g_signal_stop == 0) {
                const std::optional<DepthFrame> frame = depth_slot_.take(stop_);
                if (!frame.has_value()) {
                    break;
                }
                std::string error;
                const std::string header =
                    sensorsim::encode_depth_header(*frame, error);
                if (header.empty()) {
                    std::cerr << "depth header error: " << error << "\n";
                    continue;
                }
                std::vector<uint8_t> payload(frame->depth_m.size() * sizeof(float));
                if (!payload.empty()) {
                    std::memcpy(payload.data(), frame->depth_m.data(),
                                payload.size());
                }
                const std::vector<uint8_t> message =
                    lidarsim::encode_message(header, payload);
                if (message.empty()) {
                    std::cerr << "depth message too large\n";
                    continue;
                }
                if (!send_all(client, message, error)) {
                    std::cerr << "depth send error: " << error << "\n";
                    break;
                }
            }
            depth_connected_.store(false);
            depth_slot_.clear();
            close(client);
            std::cout << "depth client disconnected" << std::endl;
        }
    }

    void render_lidar(const SensorPose &pose, double pattern_time,
                      SensorCloudFrame &frame) {
        const Eigen::Isometry3d world_from_body = pose_to_isometry(pose);
        const Eigen::Isometry3d world_from_lidar = sensorsim::compose_sensor_pose(
            world_from_body,
            sensorsim::transform_from_extrinsics(config_.lidar.extrinsics));
        pcl::PointCloud<marsim::PointType>::Ptr cloud(
            new pcl::PointCloud<marsim::PointType>);
        lidar_->renderOnceInWorld(
            world_from_lidar.translation().cast<float>(),
            Eigen::Quaternionf(world_from_lidar.linear().cast<float>()), pattern_time,
            cloud);

        frame = SensorCloudFrame();
        frame.frame_seq = ++cloud_frame_seq_;
        frame.pose_seq = pose.seq;
        frame.stamp_sec = pose.stamp_sec;
        frame.stamp_nsec = pose.stamp_nsec;
        frame.frame_id = config_.world_frame;
        frame.xyz_i.reserve(cloud->points.size() * 4);
        for (const auto &point : cloud->points) {
            frame.xyz_i.push_back(point.x);
            frame.xyz_i.push_back(point.y);
            frame.xyz_i.push_back(point.z);
            frame.xyz_i.push_back(point.intensity);
        }
    }

    void render_depth(const SensorPose &pose, DepthFrame &frame) {
        const Eigen::Isometry3d world_from_body = pose_to_isometry(pose);
        const Eigen::Isometry3d world_from_optical = sensorsim::compose_sensor_pose(
            world_from_body,
            sensorsim::transform_from_extrinsics(config_.depth.extrinsics));
        std::vector<float> depth_m = depth_->render(world_from_optical);

        frame = DepthFrame();
        frame.frame_seq = ++depth_frame_seq_;
        frame.pose_seq = pose.seq;
        frame.stamp_sec = pose.stamp_sec;
        frame.stamp_nsec = pose.stamp_nsec;
        frame.frame_id = config_.depth.frame_id;
        frame.width = config_.depth.width;
        frame.height = config_.depth.height;
        frame.fx = config_.depth.fx;
        frame.fy = config_.depth.fy;
        frame.cx = config_.depth.cx;
        frame.cy = config_.depth.cy;
        frame.near_m = config_.depth.near_m;
        frame.far_m = config_.depth.far_m;
        frame.depth_m = std::move(depth_m);
    }

    Options options_;
    SensorConfig config_;
    double start_seconds_ = 0.0;

    std::unique_ptr<marsim::MarsimRender> lidar_;
    std::unique_ptr<DepthRenderer> depth_;

    std::atomic<bool> stop_{false};
    std::atomic<bool> cloud_connected_{false};
    std::atomic<bool> depth_connected_{false};

    int pose_listener_ = -1;
    int cloud_listener_ = -1;
    int depth_listener_ = -1;

    std::mutex pose_mutex_;
    SensorPose latest_pose_;
    bool has_pose_ = false;

    FrameSlot<SensorCloudFrame> cloud_slot_;
    FrameSlot<DepthFrame> depth_slot_;
    uint64_t cloud_frame_seq_ = 0;
    uint64_t depth_frame_seq_ = 0;
};

}  // namespace

int main(int argc, char **argv) {
    const Options options = parse_args(argc, argv);
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    try {
        const SensorConfig config =
            sensorsim::load_sensor_config(options.config_file);
        SensorSimServer server(options, config);
        server.initialize_renderers();
        return server.run();
    } catch (const std::exception &error) {
        std::cerr << "SensorSim 启动失败: " << error.what() << "\n";
        return 1;
    }
}
