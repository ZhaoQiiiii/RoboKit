#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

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

bool load_fails(const std::string &name) {
    try {
        (void)sensorsim::load_sensor_config(data_path(name));
    } catch (const std::runtime_error &) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

bool compute_fails(const std::string &name) {
    try {
        (void)sensorsim::load_compute_config(data_path(name));
    } catch (const std::runtime_error &) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

bool lidar_render_fails(const std::string &name) {
    try {
        (void)sensorsim::load_lidar_render_config(data_path(name));
    } catch (const std::runtime_error &) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

bool test_both() {
    const sensorsim::SensorConfig config =
        sensorsim::load_sensor_config(data_path("sensors/both.yaml"));
    CHECK(config.mode == sensorsim::SensorMode::Both);
    CHECK(sensorsim::sensor_mode_name(config.mode) == std::string("both"));
    CHECK(config.world_frame == "world");
    CHECK(config.body_frame == "base_link");
    CHECK(config.depth.width == 160);
    CHECK(config.depth.height == 96);
    CHECK(std::abs(config.depth.fx - 80.0) < 1e-12);
    CHECK(std::abs(config.depth.cx - 79.5) < 1e-12);
    CHECK(std::abs(config.depth.near_m - 0.1) < 1e-12);
    CHECK(std::abs(config.depth.far_m - 20.0) < 1e-12);
    CHECK(std::abs(config.depth.rate_hz - 30.0) < 1e-12);
    CHECK(config.depth.frame_id == "depth_optical");
    CHECK(std::abs(config.depth.extrinsics.rotation_xyzw.norm() - 1.0) < 1e-12);
    CHECK(config.lidar.marsim_inline);
    CHECK(config.lidar.config_path.find("sensors/both.yaml") !=
          std::string::npos);
    std::ifstream sensor_yaml(config.lidar.config_path);
    CHECK(sensor_yaml.good());
    CHECK(std::abs(config.lidar.rate_hz - 10.0) < 1e-12);
    return true;
}

bool test_depth_only_ignores_lidar_config() {
    const sensorsim::SensorConfig config =
        sensorsim::load_sensor_config(data_path("sensors/depth_only.yaml"));
    CHECK(config.mode == sensorsim::SensorMode::Depth);
    CHECK(sensorsim::sensor_uses_depth(config.mode));
    CHECK(!sensorsim::sensor_uses_lidar(config.mode));
    CHECK(config.depth.width == 160);
    return true;
}

bool test_lidar_only_ignores_camera_fields() {
    const sensorsim::SensorConfig config =
        sensorsim::load_sensor_config(data_path("sensors/lidar_only.yaml"));
    CHECK(config.mode == sensorsim::SensorMode::Lidar);
    CHECK(sensorsim::sensor_uses_lidar(config.mode));
    CHECK(!sensorsim::sensor_uses_depth(config.mode));
    CHECK(config.depth.width == 160);  // defaults remain, but no validation needed
    CHECK(std::abs(config.lidar.rate_hz - 10.0) < 1e-12);
    return true;
}

bool test_invalid_configs() {
    CHECK(load_fails("sensors/invalid_zero_quaternion.yaml"));
    CHECK(load_fails("sensors/invalid_zero_lidar_quaternion.yaml"));
    CHECK(load_fails("sensors/invalid_negative_rate.yaml"));
    CHECK(load_fails("sensors/invalid_far_le_near.yaml"));
    CHECK(load_fails("sensors/invalid_bad_fx.yaml"));
    CHECK(load_fails("sensors/invalid_oversized_image.yaml"));
    CHECK(load_fails("sensors/invalid_overflow_image.yaml"));
    return true;
}

bool test_inline_marsim_config() {
    const sensorsim::SensorConfig config =
        sensorsim::load_sensor_config(data_path("sensors/both_inline.yaml"));
    CHECK(config.mode == sensorsim::SensorMode::Both);
    CHECK(config.lidar.marsim_inline);
    CHECK(config.lidar.config_path == data_path("sensors/both_inline.yaml"));
    CHECK(std::abs(config.lidar.rate_hz - 10.0) < 1e-12);
    return true;
}

bool test_legacy_path_config() {
    const sensorsim::SensorConfig config =
        sensorsim::load_sensor_config(data_path("sensors/legacy_path.yaml"));
    CHECK(!config.lidar.marsim_inline);
    CHECK(config.lidar.config_path.find("marsim_params.yaml") != std::string::npos);
    return true;
}

bool test_marsim_config_file_materializes_inline() {
    std::string temp_path;
    {
        sensorsim::MarsimConfigFile params(
            data_path("sensors/both_inline.yaml"));
        CHECK(params.path() != data_path("sensors/both_inline.yaml"));
        const YAML::Node flat = YAML::LoadFile(params.path());
        CHECK(flat["lidar_type"].as<int>() == 3);
        CHECK(std::abs(flat["sensing_horizon"].as<double>() - 10.0) < 1e-12);
        CHECK(flat["sensing_rate"].as<int>() == 10);
        temp_path = params.path();
        CHECK(std::ifstream(temp_path).good());
    }
    CHECK(!std::ifstream(temp_path).good());
    return true;
}

bool test_marsim_config_file_keeps_flat_path() {
    sensorsim::MarsimConfigFile params(data_path("marsim_params.yaml"));
    CHECK(params.path() == data_path("marsim_params.yaml"));
    return true;
}

bool test_invalid_lidar_config_forms() {
    CHECK(load_fails("sensors/invalid_both_lidar_forms.yaml"));
    CHECK(load_fails("sensors/invalid_inline_missing_lidar_type.yaml"));
    return true;
}

bool test_compute_defaults_and_invalid_values() {
    // Legacy flat YAML and merged SensorSim YAML without a compute block both
    // fall back to auto / device 0.
    const sensorsim::ComputeConfig legacy =
        sensorsim::load_compute_config(data_path("marsim_params.yaml"));
    CHECK(legacy.backend == sensorsim::ComputeBackend::Auto);
    CHECK(legacy.device_id == 0);
    const sensorsim::ComputeConfig merged =
        sensorsim::load_compute_config(data_path("sensors/both.yaml"));
    CHECK(merged.backend == sensorsim::ComputeBackend::Auto);
    CHECK(merged.device_id == 0);

    const sensorsim::ComputeConfig explicit_config =
        sensorsim::load_compute_config(data_path("sensors/compute_cpu.yaml"));
    CHECK(explicit_config.backend == sensorsim::ComputeBackend::Cpu);
    CHECK(explicit_config.device_id == 1);

    CHECK(compute_fails("sensors/compute_invalid_backend.yaml"));
    CHECK(compute_fails("sensors/compute_negative_device.yaml"));
    CHECK(compute_fails("sensors/compute_float_device.yaml"));
    CHECK(compute_fails("sensors/compute_overflow_device.yaml"));

    CHECK(sensorsim::parse_compute_backend("auto") ==
          sensorsim::ComputeBackend::Auto);
    CHECK(sensorsim::parse_compute_backend("cuda") ==
          sensorsim::ComputeBackend::Cuda);
    CHECK(sensorsim::parse_compute_backend("cpu") ==
          sensorsim::ComputeBackend::Cpu);
    bool backend_threw = false;
    try {
        (void)sensorsim::parse_compute_backend("gpu");
    } catch (const std::runtime_error &) {
        backend_threw = true;
    }
    CHECK(backend_threw);
    CHECK(sensorsim::parse_device_id("0") == 0);
    CHECK(sensorsim::parse_device_id("3") == 3);
    for (const char *value : {"-1", "0.5", "2147483648", "abc"}) {
        bool threw = false;
        try {
            (void)sensorsim::parse_device_id(value);
        } catch (const std::runtime_error &) {
            threw = true;
        }
        CHECK(threw);
    }
    return true;
}

bool test_lidar_render_config_merged_and_flat() {
    const sensorsim::LidarRenderConfig merged =
        sensorsim::load_lidar_render_config(data_path("sensors/both.yaml"));
    const sensorsim::LidarRenderConfig flat =
        sensorsim::load_lidar_render_config(data_path("marsim_params.yaml"));

    for (const sensorsim::LidarRenderConfig *config : {&merged, &flat}) {
        CHECK(config->lidar_type == 3);
        CHECK(std::abs(config->polar_resolution - 0.2) < 1e-12);
        CHECK(std::abs(config->downsample_res - 0.1) < 1e-12);
        CHECK(std::abs(config->vertical_fov - 105.0) < 1e-12);
        CHECK(std::abs(config->sensing_blind - 0.1) < 1e-12);
        CHECK(std::abs(config->sensing_horizon - 10.0) < 1e-12);
        CHECK(config->sensing_rate == 10);
        CHECK(config->is_360lidar);
        CHECK(!config->depth_image_en);
        CHECK(!config->inf_point_en);
        CHECK(config->width == 1800);
        CHECK(config->height == 525);
        CHECK(std::abs(config->cover_dis - 0.55 * 1.7321 * 0.1) < 1e-12);
        CHECK(std::abs(config->effect_range -
                       config->cover_dis /
                           std::sin(0.5 * config->polar_resolution *
                                    M_PI / 180.0)) < 1e-12);
    }

    sensorsim::LidarRenderConfig defaults;
    CHECK(defaults.lidar_type == 0);
    CHECK(defaults.width == 3600);
    CHECK(defaults.height == 774);
    CHECK(defaults.is_360lidar);

    CHECK(lidar_render_fails("sensors/invalid_lidar_depth_image_en.yaml"));
    return true;
}

}  // namespace

int main() {
    const bool ok = test_both() && test_depth_only_ignores_lidar_config() &&
                    test_lidar_only_ignores_camera_fields() &&
                    test_invalid_configs() && test_inline_marsim_config() &&
                    test_legacy_path_config() &&
                    test_marsim_config_file_materializes_inline() &&
                    test_marsim_config_file_keeps_flat_path() &&
                    test_invalid_lidar_config_forms() &&
                    test_compute_defaults_and_invalid_values() &&
                    test_lidar_render_config_merged_and_flat();
    if (!ok) {
        return 1;
    }
    std::cout << "sensor_config_test: all checks passed\n";
    return 0;
}
