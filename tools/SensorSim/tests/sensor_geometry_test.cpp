#include <cmath>
#include <iostream>

#include <Eigen/Geometry>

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

bool near(const Eigen::Vector3d &actual, const Eigen::Vector3d &expected,
          double tolerance = 1e-9) {
    return (actual - expected).norm() < tolerance;
}

bool near(const Eigen::Vector2d &actual, const Eigen::Vector2d &expected,
          double tolerance = 1e-9) {
    return (actual - expected).norm() < tolerance;
}

sensorsim::SensorExtrinsics default_depth_extrinsics() {
    sensorsim::SensorExtrinsics extrinsics;
    // xyzw = [-0.5, 0.5, -0.5, 0.5]; Eigen's constructor is (w, x, y, z).
    extrinsics.rotation_xyzw = Eigen::Quaterniond(0.5, -0.5, 0.5, -0.5);
    return extrinsics;
}

bool test_default_rotation_maps_body_front_to_optical() {
    const Eigen::Isometry3d body_from_optical =
        sensorsim::transform_from_extrinsics(default_depth_extrinsics());
    const Eigen::Vector3d optical =
        body_from_optical.inverse() * Eigen::Vector3d(5.0, 0.0, 0.0);
    CHECK(near(optical, Eigen::Vector3d(0.0, 0.0, 5.0)));
    return true;
}

bool test_projection_default_intrinsics() {
    sensorsim::DepthCameraConfig config;
    const Eigen::Vector2d uv =
        sensorsim::project_optical_point(Eigen::Vector3d(0.0, 0.0, 5.0), config);
    CHECK(near(uv, Eigen::Vector2d(79.5, 47.5)));
    return true;
}

bool test_translated_extrinsics_depth() {
    sensorsim::SensorExtrinsics extrinsics = default_depth_extrinsics();
    extrinsics.translation_xyz = Eigen::Vector3d(1.0, 0.0, 0.0);
    const Eigen::Isometry3d body_from_optical =
        sensorsim::transform_from_extrinsics(extrinsics);
    const Eigen::Isometry3d world_from_optical =
        sensorsim::compose_sensor_pose(Eigen::Isometry3d::Identity(),
                                       body_from_optical);
    const Eigen::Vector3d optical =
        world_from_optical.inverse() * Eigen::Vector3d(5.0, 0.0, 0.0);
    CHECK(std::abs(optical.z() - 4.0) < 1e-9);
    return true;
}

bool test_quaternion_sign_equivalence() {
    sensorsim::SensorExtrinsics positive = default_depth_extrinsics();
    sensorsim::SensorExtrinsics negative = positive;
    negative.rotation_xyzw.coeffs() *= -1.0;
    const Eigen::Matrix3d positive_rotation =
        sensorsim::transform_from_extrinsics(positive).linear();
    const Eigen::Matrix3d negative_rotation =
        sensorsim::transform_from_extrinsics(negative).linear();
    CHECK((positive_rotation - negative_rotation).norm() < 1e-12);
    return true;
}

bool test_compose_world_body_sensor() {
    Eigen::Isometry3d world_from_body = Eigen::Isometry3d::Identity();
    world_from_body.translate(Eigen::Vector3d(1.0, 2.0, 3.0));
    world_from_body.rotate(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));

    Eigen::Isometry3d body_from_sensor = Eigen::Isometry3d::Identity();
    body_from_sensor.translate(Eigen::Vector3d(0.5, -0.25, 1.0));

    const Eigen::Isometry3d world_from_sensor =
        sensorsim::compose_sensor_pose(world_from_body, body_from_sensor);
    const Eigen::Vector3d expected =
        world_from_body * Eigen::Vector3d(0.5, -0.25, 1.0);
    CHECK(near(world_from_sensor.translation(), expected));
    CHECK((world_from_sensor.linear() - world_from_body.linear()).norm() < 1e-12);
    return true;
}

bool test_non_positive_depth_is_invalid() {
    sensorsim::DepthCameraConfig config;
    const Eigen::Vector2d behind =
        sensorsim::project_optical_point(Eigen::Vector3d(0.0, 0.0, -1.0), config);
    CHECK(!std::isfinite(behind.x()));
    CHECK(!std::isfinite(behind.y()));
    const Eigen::Vector2d zero =
        sensorsim::project_optical_point(Eigen::Vector3d(0.0, 0.0, 0.0), config);
    CHECK(!std::isfinite(zero.x()));
    CHECK(!std::isfinite(zero.y()));
    return true;
}

}  // namespace

int main() {
    const bool ok = test_default_rotation_maps_body_front_to_optical() &&
                    test_projection_default_intrinsics() &&
                    test_translated_extrinsics_depth() &&
                    test_quaternion_sign_equivalence() &&
                    test_compose_world_body_sensor() &&
                    test_non_positive_depth_is_invalid();
    if (!ok) {
        return 1;
    }
    std::cout << "sensor_geometry_test: all checks passed\n";
    return 0;
}
