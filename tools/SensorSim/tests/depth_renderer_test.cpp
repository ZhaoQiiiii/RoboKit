#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <marsim_render/marsim_render.hpp>

#include "depth_renderer.hpp"
#include "sensor_config.hpp"
#include "sensor_geometry.hpp"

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

bool near_depth(float value, float expected, float tolerance = 0.02f) {
    return std::isfinite(value) && std::fabs(value - expected) <= tolerance;
}

bool test_front_plane() {
    sensorsim::DepthCameraConfig config;
    sensorsim::DepthRenderer renderer(scene_path("plane_z5.pcd"), config);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());
    CHECK(image.size() == static_cast<size_t>(config.width * config.height));
    CHECK(near_depth(pixel_at(image, config, 47, 79), 5.0f));
    int valid = 0;
    for (float value : image) {
        if (!std::isfinite(value)) {
            continue;
        }
        ++valid;
        CHECK(std::fabs(value - 5.0f) <= 0.05f);
    }
    CHECK(valid > config.width * config.height * 9 / 10);
    return true;
}

bool test_offaxis_point_and_projection() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    sensorsim::DepthRenderer renderer(scene_path("offaxis.pcd"), config);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());

    const Eigen::Vector2d uv = sensorsim::project_optical_point(
        Eigen::Vector3d(3.0, 0.0, 4.0), config);
    CHECK(std::abs(uv.x() - 139.5) < 1e-9);
    CHECK(std::abs(uv.y() - 47.5) < 1e-9);
    const int col = static_cast<int>(std::floor(uv.x()));
    const int row = static_cast<int>(std::floor(uv.y()));
    CHECK(near_depth(pixel_at(image, config, row, col), 4.0f));
    CHECK(!near_depth(pixel_at(image, config, row, col), 5.0f));
    CHECK(finite_count(image) == 1);
    return true;
}

bool test_occlusion() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    sensorsim::DepthRenderer renderer(scene_path("occlusion.pcd"), config);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());
    CHECK(near_depth(pixel_at(image, config, 47, 79), 3.0f));
    CHECK(near_depth(pixel_at(image, config, 47, 111), 5.0f));
    return true;
}

bool test_image_orientation_quadrants() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    sensorsim::DepthRenderer renderer(scene_path("quadrants.pcd"), config);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());
    // x=-2 -> u=39.5, x=+2 -> u=119.5; y=-1.5 -> v=17.5, y=+1.5 -> v=77.5.
    CHECK(near_depth(pixel_at(image, config, 17, 39), 4.0f));   // top-left
    CHECK(near_depth(pixel_at(image, config, 17, 119), 4.0f));  // top-right
    CHECK(near_depth(pixel_at(image, config, 77, 39), 4.0f));   // bottom-left
    CHECK(near_depth(pixel_at(image, config, 77, 119), 4.0f));  // bottom-right
    CHECK(!std::isfinite(pixel_at(image, config, 47, 79)));
    return true;
}

bool test_non_center_principal_point() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    config.cx = 60.0;
    config.cy = 30.0;
    sensorsim::DepthRenderer renderer(scene_path("offaxis_offset.pcd"), config);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());
    // u=60+80*3.025/4=120.5, v=30+80*0.025/4=30.5 (pixel centers).
    CHECK(near_depth(pixel_at(image, config, 30, 120), 4.0f));
    CHECK(!std::isfinite(pixel_at(image, config, 47, 79)));
    return true;
}

bool test_near_and_far_clipping() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    sensorsim::DepthRenderer renderer(scene_path("range.pcd"), config);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());
    CHECK(!std::isfinite(pixel_at(image, config, 47, 111)));  // z=0.05 < near
    CHECK(!std::isfinite(pixel_at(image, config, 47, 85)));   // z=25 > far
    CHECK(near_depth(pixel_at(image, config, 47, 79), 5.0f));
    return true;
}

bool test_point_splat_coverage() {
    sensorsim::DepthCameraConfig zero_radius;
    zero_radius.point_radius_m = 0.0;
    {
        sensorsim::DepthRenderer renderer(scene_path("splat_point.pcd"), zero_radius);
        const std::vector<float> image =
            renderer.render(Eigen::Isometry3d::Identity());
        CHECK(finite_count(image) == 1);
        CHECK(near_depth(pixel_at(image, zero_radius, 47, 139), 4.0f));
    }

    sensorsim::DepthCameraConfig radius;
    radius.point_radius_m = 0.1;
    {
        sensorsim::DepthRenderer renderer(scene_path("splat_point.pcd"), radius);
        const std::vector<float> image =
            renderer.render(Eigen::Isometry3d::Identity());
        CHECK(finite_count(image) > 1);
        CHECK(near_depth(pixel_at(image, radius, 47, 139), 4.0f));
    }

    int near_count = 0;
    int far_count = 0;
    {
        sensorsim::DepthRenderer renderer(scene_path("splat_near.pcd"), radius);
        near_count = finite_count(renderer.render(Eigen::Isometry3d::Identity()));
    }
    {
        sensorsim::DepthRenderer renderer(scene_path("splat_far.pcd"), radius);
        far_count = finite_count(renderer.render(Eigen::Isometry3d::Identity()));
    }
    CHECK(near_count > far_count * 5);
    CHECK(near_count > 50);
    CHECK(far_count >= 1);
    return true;
}

bool test_splat_gap_is_not_filled() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.1;
    sensorsim::DepthRenderer renderer(scene_path("gap.pcd"), config);
    const std::vector<float> image =
        renderer.render(Eigen::Isometry3d::Identity());
    // x=+-0.3 at z=5 -> u=74.7/84.3; the middle pixel stays empty.
    CHECK(near_depth(pixel_at(image, config, 47, 75), 5.0f));
    CHECK(near_depth(pixel_at(image, config, 47, 84), 5.0f));
    CHECK(!std::isfinite(pixel_at(image, config, 47, 79)));
    return true;
}

bool test_point_size_hardware_limit() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 1000.0;
    bool threw = false;
    try {
        sensorsim::DepthRenderer renderer(scene_path("plane_z5.pcd"), config);
    } catch (const std::runtime_error &error) {
        threw = std::string(error.what()).find("点大小") != std::string::npos;
    }
    CHECK(threw);
    return true;
}

bool test_depth_pixel_centers_and_clip_boundaries() {
    sensorsim::DepthCameraConfig config;
    config.point_radius_m = 0.0;
    auto render_one = [&](const char *name) {
        sensorsim::DepthRenderer renderer(scene_path(name), config);
        return renderer.render(Eigen::Isometry3d::Identity());
    };

    {
        // [0,0,5] projects to (79.5, 47.5), the exact centre of pixel
        // (row 47, col 79).
        const std::vector<float> image = render_one("pixel_center.pcd");
        CHECK(finite_count(image) == 1);
        CHECK(near_depth(pixel_at(image, config, 47, 79), 5.0f));
    }

    {
        // [0.03125,0,5] projects to (80.0, 47.5): exactly on the vertical
        // boundary between columns 79 and 80.  llvmpipe assigns it to the
        // lower column.
        const std::vector<float> image = render_one("pixel_boundary_x.pcd");
        CHECK(finite_count(image) == 1);
        CHECK(near_depth(pixel_at(image, config, 47, 79), 5.0f));
    }

    {
        // [0.03125,0.03125,5] projects to (80.0, 48.0), the shared corner of
        // pixels (79,47) and (80,48).  llvmpipe drops the point entirely;
        // the CPU/CUDA rule (floor of the projected centre) keeps pixel
        // (48,80) instead, which the rules document records.
        const std::vector<float> image = render_one("pixel_boundary.pcd");
        CHECK(finite_count(image) == 0);
    }

    {
        // z == near is inside the frustum and wins the depth test.
        const std::vector<float> image = render_one("clip_near_exact.pcd");
        CHECK(finite_count(image) == 1);
        CHECK(near_depth(pixel_at(image, config, 47, 79), 0.1f, 0.001f));
    }
    {
        const std::vector<float> image = render_one("clip_near_inside.pcd");
        CHECK(finite_count(image) == 1);
        CHECK(near_depth(pixel_at(image, config, 47, 79), 0.100001f, 0.001f));
    }
    {
        // z < near is clipped before rasterisation.
        const std::vector<float> image = render_one("clip_near_outside.pcd");
        CHECK(finite_count(image) == 0);
    }

    {
        // z == far maps to window depth 1.0, which loses GL_LESS against the
        // cleared depth buffer (1.0).
        const std::vector<float> image = render_one("clip_far_exact.pcd");
        CHECK(finite_count(image) == 0);
    }
    {
        const std::vector<float> image = render_one("clip_far_inside.pcd");
        CHECK(finite_count(image) == 1);
        CHECK(near_depth(pixel_at(image, config, 47, 79), 19.999f, 0.01f));
    }
    {
        // 1 um inside far falls below the D24 depth quantum on llvmpipe, so
        // it is indistinguishable from the cleared 1.0 value.
        const std::vector<float> image = render_one("clip_far_quantized.pcd");
        CHECK(finite_count(image) == 0);
    }
    {
        const std::vector<float> image = render_one("clip_far_outside.pcd");
        CHECK(finite_count(image) == 0);
    }

    {
        // Repeated renders of the same scene and pose are identical.
        const std::vector<float> first = render_one("pixel_boundary.pcd");
        const std::vector<float> second = render_one("pixel_boundary.pcd");
        CHECK(first.size() == second.size());
        for (size_t index = 0; index < first.size(); ++index) {
            CHECK((std::isnan(first[index]) && std::isnan(second[index])) ||
                  first[index] == second[index]);
        }
    }
    return true;
}

bool test_borrowed_context() {
    const std::string params =
        std::string(SENSOR_SIM_TEST_DATA_DIR) + "/marsim_params.yaml";
    marsim::MarsimRender lidar(params,
                               std::string(SENSOR_SIM_TEST_DATA_DIR) +
                                   "/small_map.pcd");
    CHECK(lidar.isReady());
    {
        sensorsim::DepthCameraConfig config;
        sensorsim::DepthRenderer depth(scene_path("plane_z5.pcd"), config,
                                       glfwGetCurrentContext());
        const std::vector<float> image =
            depth.render(Eigen::Isometry3d::Identity());
        CHECK(near_depth(pixel_at(image, config, 47, 79), 5.0f));
    }
    pcl::PointCloud<marsim::PointType>::Ptr cloud(
        new pcl::PointCloud<marsim::PointType>);
    lidar.renderOnceInWorld(Eigen::Vector3f(0.0f, 0.0f, 0.5f),
                            Eigen::Quaternionf::Identity(), 0.0, cloud);
    CHECK(!cloud->points.empty());
    return true;
}

}  // namespace

int main() {
    try {
        const bool ok = test_front_plane() && test_offaxis_point_and_projection() &&
                        test_occlusion() && test_image_orientation_quadrants() &&
                        test_non_center_principal_point() &&
                        test_near_and_far_clipping() &&
                        test_point_splat_coverage() &&
                        test_splat_gap_is_not_filled() &&
                        test_point_size_hardware_limit() &&
                        test_depth_pixel_centers_and_clip_boundaries() &&
                        test_borrowed_context();
        if (!ok) {
            return 1;
        }
        std::cout << "depth_renderer_test: all checks passed\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << "depth_renderer_test: " << error.what() << "\n";
        return 1;
    }
}
