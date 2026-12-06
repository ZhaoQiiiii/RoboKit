// Test-only reference runner: captures the legacy OpenGL renderers'
// observable behaviour as deterministic JSON.  It is the baseline the CPU and
// CUDA backends are compared against; it never ships as a production server.
//
// Usage:
//   render_reference --sensor depth|lidar --scene PATH --config PATH \
//                    [--pattern-time SECONDS]... --output PATH

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <json/json.h>
#include <yaml-cpp/yaml.h>

#include <marsim_render/marsim_render.hpp>

#include "depth_renderer.hpp"
#include "render_backend.hpp"
#include "sensor_config.hpp"

namespace {

struct Options {
    std::string sensor;
    std::string scene;
    std::string config;
    std::string output;
    std::vector<double> pattern_times;
};

[[noreturn]] void usage(const char *program) {
    std::cerr
        << "用法: " << program
        << " --sensor depth|lidar --scene PATH --config PATH"
           " [--pattern-time SECONDS]... --output PATH\n";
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
        if (flag == "--sensor") {
            options.sensor = value;
        } else if (flag == "--scene") {
            options.scene = value;
        } else if (flag == "--config") {
            options.config = value;
        } else if (flag == "--output") {
            options.output = value;
        } else if (flag == "--pattern-time") {
            options.pattern_times.push_back(std::stod(value));
        } else {
            usage(argv[0]);
        }
    }
    if (options.sensor.empty() || options.scene.empty() ||
        options.config.empty() || options.output.empty()) {
        usage(argv[0]);
    }
    if (options.sensor != "depth" && options.sensor != "lidar") {
        usage(argv[0]);
    }
    if (options.pattern_times.empty()) {
        options.pattern_times.push_back(0.0);
    }
    return options;
}

std::string base_name(const std::string &path) {
    const size_t slash = path.find_last_of('/');
    return slash == std::string::npos ? path : path.substr(slash + 1);
}

std::string hex64(uint64_t value) {
    std::ostringstream stream;
    stream << std::hex << std::setw(16) << std::setfill('0') << value;
    return stream.str();
}

// FNV-1a over raw bytes; good enough to identify a fixture scene.
uint64_t fnv1a(const uint8_t *bytes, size_t size, uint64_t seed = 1469598103934665603ULL) {
    uint64_t hash = seed;
    for (size_t index = 0; index < size; ++index) {
        hash ^= bytes[index];
        hash *= 1099511628211ULL;
    }
    return hash;
}

std::string scene_fingerprint(const std::string &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("无法读取场景: " + path);
    }
    std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(input)),
                               std::istreambuf_iterator<char>());
    return hex64(fnv1a(bytes.data(), bytes.size()));
}

std::string points_fingerprint(const std::vector<float> &values) {
    return hex64(fnv1a(reinterpret_cast<const uint8_t *>(values.data()),
                       values.size() * sizeof(float)));
}

Json::Value gl_info() {
    Json::Value info;
    auto text = [](GLenum name) {
        const GLubyte *value = glGetString(name);
        return value ? std::string(reinterpret_cast<const char *>(value))
                     : std::string();
    };
    GLfloat range[2] = {0.0F, 0.0F};
    glGetFloatv(GL_ALIASED_POINT_SIZE_RANGE, range);
    info["vendor"] = text(GL_VENDOR);
    info["renderer"] = text(GL_RENDERER);
    info["version"] = text(GL_VERSION);
    info["glsl"] = text(GL_SHADING_LANGUAGE_VERSION);
    info["point_size_range"] = Json::Value(Json::arrayValue);
    info["point_size_range"].append(range[0]);
    info["point_size_range"].append(range[1]);
    return info;
}

Json::Value float_array(const std::vector<float> &values) {
    Json::Value array(Json::arrayValue);
    for (float value : values) {
        array.append(value);
    }
    return array;
}

Json::Value point_array(const std::vector<float> &points) {
    Json::Value array(Json::arrayValue);
    for (size_t index = 0; index + 3 < points.size(); index += 4) {
        Json::Value point(Json::arrayValue);
        point.append(points[index]);
        point.append(points[index + 1]);
        point.append(points[index + 2]);
        point.append(points[index + 3]);
        array.append(point);
    }
    return array;
}

Json::Value echo_scalar(const YAML::Node &root, const char *key,
                        const Json::Value &fallback = Json::Value()) {
    const YAML::Node node = root[key];
    if (!node || !node.IsScalar()) {
        return fallback;
    }
    try {
        if (node.as<std::string>() == "true" || node.as<std::string>() == "false") {
            return node.as<bool>();
        }
        return node.as<double>();
    } catch (const YAML::Exception &) {
        return node.as<std::string>();
    }
}

Json::Value lidar_config_echo(const std::string &path,
                              const std::string &marsim_path) {
    const YAML::Node root = YAML::LoadFile(marsim_path);
    Json::Value echo;
    for (const char *key : {"is_360lidar", "polar_resolution", "downsample_res",
                            "vertical_fov", "yaw_fov", "sensing_blind",
                            "sensing_horizon", "sensing_rate", "lidar_type",
                            "depth_image_en", "inf_point_en"}) {
        echo[key] = echo_scalar(root, key);
    }
    echo["source"] = base_name(path);
    return echo;
}

Json::Value depth_config_echo(const std::string &path,
                              const sensorsim::DepthCameraConfig &config) {
    Json::Value echo;
    echo["source"] = base_name(path);
    echo["width"] = config.width;
    echo["height"] = config.height;
    echo["fx"] = config.fx;
    echo["fy"] = config.fy;
    echo["cx"] = config.cx;
    echo["cy"] = config.cy;
    echo["near_m"] = config.near_m;
    echo["far_m"] = config.far_m;
    echo["point_radius_m"] = config.point_radius_m;
    echo["frame_id"] = config.frame_id;
    return echo;
}

Json::Value render_depth(const Options &options) {
    const sensorsim::SensorConfig sensor =
        sensorsim::load_sensor_config(options.config);
    if (!sensorsim::sensor_uses_depth(sensor.mode)) {
        throw std::runtime_error("depth 参考模式需要 depth/both 配置");
    }
    sensorsim::DepthRenderer renderer(options.scene, sensor.depth);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());

    Json::Value root;
    root["sensor"] = "depth";
    root["scene"] = base_name(options.scene);
    root["scene_fingerprint"] = scene_fingerprint(options.scene);
    root["config"] = depth_config_echo(options.config, sensor.depth);
    root["gl"] = gl_info();
    root["pattern_time"] = 0.0;

    Json::Value rules;
    rules["coverage"] =
        "circular disc: discard when length(gl_PointCoord - 0.5) > 0.5";
    rules["point_size_px"] =
        "depth > 0 ? max(1, 2*fy*point_radius_m/depth) : 1";
    rules["depth_output"] = "optical-axis Z in metres; invalid pixels NaN";
    rules["color_format"] = "GL_R32F";
    rules["depth_buffer"] = "GL_DEPTH_COMPONENT24";
    rules["row_order"] = "top-down row-major";
    rules["clip_rule"] =
        "near and far use a GL perspective matrix: z < near is clipped; "
        "z == near is inside; z == far maps to depth 1.0 and loses the "
        "GL_LESS test against the cleared depth buffer";
    rules["edge_rule"] =
        "GL point rasterisation assigns the projected centre to the pixel "
        "whose raster cell contains it; exact pixel corners resolve to the "
        "larger column/row";
    rules["intensity"] = "not part of the depth payload";
    root["rules"] = rules;

    root["width"] = sensor.depth.width;
    root["height"] = sensor.depth.height;
    Json::Value mask(Json::arrayValue);
    std::vector<float> values;
    for (size_t index = 0; index < image.size(); ++index) {
        if (std::isfinite(image[index])) {
            mask.append(static_cast<Json::UInt64>(index));
            values.push_back(image[index]);
        }
    }
    root["mask"] = mask;
    root["values"] = float_array(values);
    return root;
}

// Converts the legacy bottom-up pattern matrix to the top-down row-major
// layout used by LidarPattern.
std::vector<uint8_t> pattern_mask(const Eigen::MatrixXf &matrix, int width,
                                  int height) {
    if (matrix.rows() != width || matrix.cols() != height) {
        throw std::runtime_error("pattern matrix 尺寸与配置不一致");
    }
    std::vector<uint8_t> mask(static_cast<size_t>(width) * height, 0);
    for (int row = 0; row < height; ++row) {
        for (int col = 0; col < width; ++col) {
            const float value = matrix(col, height - 1 - row);
            mask[static_cast<size_t>(row) * width + static_cast<size_t>(col)] =
                value != 0.0F ? 1 : 0;
        }
    }
    return mask;
}

Json::Value render_lidar(const Options &options) {
    sensorsim::MarsimConfigFile marsim_config(options.config);
    const sensorsim::LidarRenderConfig lidar_config =
        sensorsim::load_lidar_render_config(options.config);
    marsim::MarsimRender renderer(marsim_config.path(), options.scene);
    if (!renderer.isReady()) {
        throw std::runtime_error("MarsimRender 未就绪（场景或 OpenGL 初始化失败）");
    }

    Json::Value root;
    root["sensor"] = "lidar";
    root["scene"] = base_name(options.scene);
    root["scene_fingerprint"] = scene_fingerprint(options.scene);
    root["config"] = lidar_config_echo(options.config, marsim_config.path());
    root["gl"] = gl_info();

    Json::Value rules;
    rules["coverage"] =
        "square GL point sprite; gl_PointSize = "
        "2*ceil(asin(cover_dis/depth)/(pi*polar_resolution_rad)), "
        "cover_dis = 0.55*1.7321*downsample_res";
    rules["projection"] =
        "u_ndc = -atan2(y,x)/pi*360/yaw_fov; "
        "v_ndc = atan2(z,hypot(x,y))/pi*360/vertical_fov";
    rules["range_rule"] =
        "points outside [sensing_blind, sensing_horizon] are clipped; "
        "a pixel with recovered depth in (blind, horizon-0.1) emits a real "
        "point; depth >= horizon-0.1 emits a 2*horizon inf point only when "
        "inf_point_en is true";
    rules["row_order"] = "top-down rows, u ascending; world XYZI";
    rules["intensity"] =
        "static map intensity is not used; density buffer is cleared to 0";
    root["rules"] = rules;

    Json::Value frames(Json::arrayValue);
    for (double pattern_time : options.pattern_times) {
        pcl::PointCloud<marsim::PointType>::Ptr cloud(
            new pcl::PointCloud<marsim::PointType>);
        renderer.renderOnceInWorld(Eigen::Vector3f(0.0F, 0.0F, 0.0F),
                                   Eigen::Quaternionf::Identity(), pattern_time,
                                   cloud);
        std::vector<float> flat;
        flat.reserve(cloud->points.size() * 4);
        for (const auto &point : cloud->points) {
            flat.push_back(point.x);
            flat.push_back(point.y);
            flat.push_back(point.z);
            flat.push_back(point.intensity);
        }
        Json::Value frame;
        frame["pattern_time"] = pattern_time;
        frame["point_count"] = static_cast<Json::UInt64>(cloud->points.size());
        frame["point_fingerprint"] = points_fingerprint(flat);
        const std::vector<uint8_t> mask = pattern_mask(
            renderer.patternMatrix(), lidar_config.width, lidar_config.height);
        size_t active = 0;
        for (uint8_t cell : mask) {
            active += cell != 0 ? 1 : 0;
        }
        frame["pattern_cells"] = static_cast<Json::UInt64>(active);
        frame["pattern_mask_fingerprint"] = hex64(
            fnv1a(mask.data(), mask.size()));
        if (cloud->points.size() <= 256) {
            frame["points"] = point_array(flat);
        } else {
            std::vector<float> head(flat.begin(), flat.begin() + 16);
            std::vector<float> tail(flat.end() - 16, flat.end());
            frame["first_points"] = point_array(head);
            frame["last_points"] = point_array(tail);
        }
        frames.append(frame);
    }
    root["frames"] = frames;
    return root;
}

}  // namespace

int main(int argc, char **argv) {
    const Options options = parse_args(argc, argv);
    try {
        Json::Value root =
            options.sensor == "depth" ? render_depth(options) : render_lidar(options);
        Json::StreamWriterBuilder builder;
        builder["indentation"] = "  ";
        builder["precision"] = 9;
        builder["precisionType"] = "significant";
        builder["emitUTF8"] = true;
        const std::string text = Json::writeString(builder, root);
        std::ofstream output(options.output);
        if (!output) {
            throw std::runtime_error("无法写入参考输出: " + options.output);
        }
        output << text << '\n';
        if (!output) {
            throw std::runtime_error("写入参考输出失败: " + options.output);
        }
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "render_reference: " << error.what() << "\n";
        return 1;
    }
}
