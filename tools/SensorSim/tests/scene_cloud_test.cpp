#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "render_backend.hpp"
#include "render_scene.hpp"
#include "scene_cloud.hpp"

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
        pcl::PointCloud<pcl::PointXYZI> cloud;
        sensorsim::CloudLoader::load(data_path(name), cloud);
    } catch (const std::runtime_error &) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

bool test_loads_pcd() {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    sensorsim::CloudLoader::load(data_path("scene_cloud.pcd"), cloud);
    CHECK(cloud.size() == 2);
    CHECK(std::abs(cloud[0].x - 1.0f) < 1e-6);
    CHECK(std::abs(cloud[0].y - 2.0f) < 1e-6);
    CHECK(std::abs(cloud[0].z - 3.0f) < 1e-6);
    CHECK(std::abs(cloud[0].intensity - 4.0f) < 1e-6);
    return true;
}

bool test_loads_ply_with_intensity() {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    sensorsim::CloudLoader::load(data_path("scene_cloud.ply"), cloud);
    CHECK(cloud.size() == 2);
    CHECK(std::abs(cloud[1].x - 5.0f) < 1e-6);
    CHECK(std::abs(cloud[1].intensity - 8.0f) < 1e-6);
    return true;
}

bool test_loads_ply_without_intensity() {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    sensorsim::CloudLoader::load(
        data_path("scene_cloud_no_intensity.ply"), cloud);
    CHECK(cloud.size() == 2);
    CHECK(std::abs(cloud[0].intensity) < 1e-6);
    return true;
}

bool test_ply_content_with_pcd_extension() {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    sensorsim::CloudLoader::load(
        data_path("scene_cloud_ply_as_pcd.pcd"), cloud);
    CHECK(cloud.size() == 2);
    CHECK(std::abs(cloud[1].z - 7.0f) < 1e-6);
    return true;
}

bool test_rejects_gaussian_ply() {
    try {
        pcl::PointCloud<pcl::PointXYZI> cloud;
        sensorsim::CloudLoader::load(
            data_path("scene_cloud_gaussian.ply"), cloud);
    } catch (const std::runtime_error &error) {
        CHECK(std::string(error.what()).find("Gaussian") != std::string::npos);
        return true;
    }
    return false;
}

bool test_allows_gaussian_ply_when_requested() {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    sensorsim::CloudLoader::load(
        data_path("scene_cloud_gaussian.ply"), cloud, true);
    CHECK(cloud.size() == 1);
    CHECK(std::abs(cloud[0].x - 1.0f) < 1e-6);
    CHECK(std::abs(cloud[0].y - 2.0f) < 1e-6);
    CHECK(std::abs(cloud[0].z - 3.0f) < 1e-6);
    return true;
}

bool test_rejects_unknown_format() {
    CHECK(load_fails("scene_cloud.txt"));
    return true;
}

bool test_missing_file_throws() {
    CHECK(load_fails("does_not_exist.pcd"));
    return true;
}

bool test_render_scene_pcd_ply_equivalence() {
    const sensorsim::ScenePoints pcd =
        sensorsim::load_render_scene(data_path("scene_cloud.pcd"));
    const sensorsim::ScenePoints ply =
        sensorsim::load_render_scene(data_path("scene_cloud.ply"));
    CHECK(pcd.size() == 2);
    CHECK(ply.size() == 2);
    for (size_t index = 0; index < pcd.size(); ++index) {
        CHECK(std::abs(pcd[index].x - ply[index].x) < 1e-6f);
        CHECK(std::abs(pcd[index].y - ply[index].y) < 1e-6f);
        CHECK(std::abs(pcd[index].z - ply[index].z) < 1e-6f);
        CHECK(std::abs(pcd[index].intensity - ply[index].intensity) < 1e-6f);
    }
    return true;
}

bool test_render_scene_skips_nonfinite_in_input_order() {
    const sensorsim::ScenePoints points =
        sensorsim::load_render_scene(data_path("scene_cloud_nonfinite.pcd"));
    CHECK(points.size() == 2);
    CHECK(points[0].x == 1.0f);
    CHECK(points[0].y == 2.0f);
    CHECK(points[0].z == 3.0f);
    CHECK(points[0].intensity == 4.0f);
    CHECK(points[1].x == 5.0f);
    CHECK(points[1].y == 6.0f);
    CHECK(points[1].z == 7.0f);
    CHECK(points[1].intensity == 8.0f);
    return true;
}

bool test_render_scene_all_invalid_throws() {
    try {
        (void)sensorsim::load_render_scene(
            data_path("scene_cloud_all_invalid.pcd"));
    } catch (const std::runtime_error &error) {
        CHECK(std::string(error.what()).find("有效点") != std::string::npos);
        return true;
    }
    return false;
}

bool test_render_scene_load_error_is_not_backend_error() {
    try {
        (void)sensorsim::load_render_scene(data_path("does_not_exist.pcd"));
    } catch (const sensorsim::BackendError &) {
        return false;
    } catch (const std::runtime_error &) {
        return true;
    }
    return false;
}

}  // namespace

int main() {
    const bool ok = test_loads_pcd() && test_loads_ply_with_intensity() &&
                    test_loads_ply_without_intensity() &&
                    test_ply_content_with_pcd_extension() &&
                    test_rejects_gaussian_ply() &&
                    test_allows_gaussian_ply_when_requested() &&
                    test_rejects_unknown_format() &&
                    test_missing_file_throws() &&
                    test_render_scene_pcd_ply_equivalence() &&
                    test_render_scene_skips_nonfinite_in_input_order() &&
                    test_render_scene_all_invalid_throws() &&
                    test_render_scene_load_error_is_not_backend_error();
    if (!ok) {
        return 1;
    }
    std::cout << "scene_cloud_test: all checks passed\n";
    return 0;
}
