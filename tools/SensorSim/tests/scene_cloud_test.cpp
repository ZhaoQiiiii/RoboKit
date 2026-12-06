#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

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

bool test_rejects_unknown_format() {
    CHECK(load_fails("scene_cloud.txt"));
    return true;
}

bool test_missing_file_throws() {
    CHECK(load_fails("does_not_exist.pcd"));
    return true;
}

}  // namespace

int main() {
    const bool ok = test_loads_pcd() && test_loads_ply_with_intensity() &&
                    test_loads_ply_without_intensity() &&
                    test_ply_content_with_pcd_extension() &&
                    test_rejects_gaussian_ply() &&
                    test_rejects_unknown_format() &&
                    test_missing_file_throws();
    if (!ok) {
        return 1;
    }
    std::cout << "scene_cloud_test: all checks passed\n";
    return 0;
}
