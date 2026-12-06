#include <cmath>
#include <cstddef>
#include <iostream>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "cpu_backend.hpp"
#include "lidar_pattern.hpp"
#include "raster_rules.hpp"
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

std::string data_path(const std::string &name) {
    return std::string(SENSOR_SIM_TEST_DATA_DIR) + "/" + name;
}

struct Fixture {
    sensorsim::LidarRenderConfig config;
    sensorsim::BackendOptions options;
    std::shared_ptr<const sensorsim::ScenePoints> scene;
    std::unique_ptr<sensorsim::RenderBackend> backend;
};

Fixture make_fixture(const std::string &config_name,
                     sensorsim::ScenePoints scene, int mode) {
    Fixture fixture;
    fixture.config =
        sensorsim::load_lidar_render_config(data_path(config_name));
    fixture.options.sensors.mode = static_cast<sensorsim::SensorMode>(mode);
    fixture.options.lidar = fixture.config;
    fixture.scene = std::make_shared<const sensorsim::ScenePoints>(
        std::move(scene));
    fixture.backend =
        sensorsim::make_cpu_backend(fixture.scene, fixture.options);
    return fixture;
}

sensorsim::LidarPattern empty_pattern(const sensorsim::LidarRenderConfig &config) {
    sensorsim::LidarPattern pattern;
    pattern.width = config.width;
    pattern.height = config.height;
    pattern.mask.assign(static_cast<size_t>(config.width) * config.height, 0);
    return pattern;
}

void activate(sensorsim::LidarPattern &pattern, int col, int row) {
    pattern.mask[static_cast<size_t>(row) * pattern.width +
                 static_cast<size_t>(col)] = 1;
}

// Body-frame direction that the shader projects onto the centre of cell
// (col, row_topdown) at the requested distance.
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

std::pair<int, int> cell_of(const float *point,
                            const sensorsim::LidarRenderConfig &config) {
    const double x = point[0];
    const double y = point[1];
    const double z = point[2];
    const double polar_rad = config.polar_resolution * M_PI / 180.0;
    const double theta_u = std::atan2(-y, x);
    const double theta_v = std::atan2(-z, std::hypot(x, y));
    const int col = static_cast<int>(
        std::lround(theta_u / polar_rad + config.width * 0.5));
    const int row = static_cast<int>(
        std::lround(theta_v / polar_rad + config.height * 0.5));
    return {col, row};
}

std::vector<float> render(const Fixture &fixture,
                          const sensorsim::LidarPattern &pattern,
                          const Eigen::Isometry3d &pose) {
    return fixture.backend->render_lidar(pose, pattern);
}

double point_range(const std::vector<float> &points, size_t index) {
    const float *point = points.data() + index * 4;
    return std::sqrt(point[0] * point[0] + point[1] * point[1] +
                     point[2] * point[2]);
}

bool test_world_transform_and_pattern() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(
            data_path("lidar_full_2deg.yaml"));
    const Eigen::Vector3d body = pixel_direction(90, 26, 5.0, config);
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(10.0, 0.0, 0.0);
    const Eigen::Vector3d world = pose * body;

    Fixture data = make_fixture(
        "lidar_full_2deg.yaml",
        {{static_cast<float>(world.x()), static_cast<float>(world.y()),
          static_cast<float>(world.z()), 0.0F}},
        0);

    sensorsim::LidarPattern pattern = empty_pattern(data.config);
    activate(pattern, 90, 26);
    const std::vector<float> points = render(data, pattern, pose);
    CHECK(points.size() == 4);
    const Eigen::Vector3d expected =
        pose * (sensorsim::raster::lidar_reconstruct_direction(
                    90, 26, data.config) *
                5.0);
    for (int axis = 0; axis < 3; ++axis) {
        CHECK(std::fabs(points[static_cast<size_t>(axis)] -
                        expected[axis]) < 1e-3);
    }

    const sensorsim::LidarPattern empty = empty_pattern(data.config);
    CHECK(render(data, empty, pose).empty());

    sensorsim::LidarPattern full = empty_pattern(data.config);
    full.mask.assign(full.mask.size(), 1);
    CHECK(render(data, full, pose).size() == 36 * 4);
    return true;
}

bool test_square_coverage() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path("lidar_full_2deg.yaml"));
    const Eigen::Vector3d body = pixel_direction(90, 26, 5.0, config);
    Fixture fixture = make_fixture(
        "lidar_full_2deg.yaml",
        {{static_cast<float>(body.x()), static_cast<float>(body.y()),
          static_cast<float>(body.z()), 0.0F}},
        0);
    sensorsim::LidarPattern full = empty_pattern(fixture.config);
    full.mask.assign(full.mask.size(), 1);
    const std::vector<float> points =
        render(fixture, full, Eigen::Isometry3d::Identity());
    CHECK(points.size() == 36 * 4);
    std::set<std::pair<int, int>> cells;
    for (size_t index = 0; index < points.size() / 4; ++index) {
        cells.insert(cell_of(points.data() + index * 4, fixture.config));
    }
    CHECK(cells.size() == 36);
    // A 6x6 square around the projection of cell (90, 26).  Exact-pixel-centre
    // ties can shift the block by one cell, so assert the shape, not the
    // absolute borders.
    int col_min = 1000000;
    int col_max = -1000000;
    int row_min = 1000000;
    int row_max = -1000000;
    for (const auto &cell : cells) {
        col_min = std::min(col_min, cell.first);
        col_max = std::max(col_max, cell.first);
        row_min = std::min(row_min, cell.second);
        row_max = std::max(row_max, cell.second);
    }
    CHECK(col_max - col_min + 1 == 6);
    CHECK(row_max - row_min + 1 == 6);
    CHECK(col_min <= 90 && 90 <= col_max);
    CHECK(row_min <= 26 && 26 <= row_max);
    return true;
}

bool test_wrap_and_fov_clip() {
    {
        const sensorsim::LidarRenderConfig config =
            sensorsim::load_lidar_render_config(
                data_path("lidar_full_2deg.yaml"));
        for (int col : {0, 179}) {
            const Eigen::Vector3d body = pixel_direction(col, 26, 5.0, config);
            Fixture fixture = make_fixture(
                "lidar_full_2deg.yaml",
                {{static_cast<float>(body.x()), static_cast<float>(body.y()),
                  static_cast<float>(body.z()), 0.0F}},
                0);
            sensorsim::LidarPattern pattern = empty_pattern(fixture.config);
            activate(pattern, col, 26);
            const std::vector<float> points =
                render(fixture, pattern, Eigen::Isometry3d::Identity());
            CHECK(points.size() == 4);
            CHECK(cell_of(points.data(), fixture.config) ==
                  std::make_pair(col, 26));
        }
    }
    {
        const sensorsim::LidarRenderConfig config =
            sensorsim::load_lidar_render_config(
                data_path("lidar_full_2deg.yaml"));
        for (double elevation_deg : {60.0, -60.0}) {
            const double elevation = elevation_deg * M_PI / 180.0;
            sensorsim::ScenePoints scene;
            scene.push_back(
                {static_cast<float>(5.0 * std::cos(elevation)),
                 static_cast<float>(0.0),
                 static_cast<float>(5.0 * std::sin(elevation)), 0.0F});
            Fixture fixture =
                make_fixture("lidar_full_2deg.yaml", std::move(scene), 0);
            sensorsim::LidarPattern full = empty_pattern(fixture.config);
            full.mask.assign(full.mask.size(), 1);
            CHECK(render(fixture, full, Eigen::Isometry3d::Identity())
                      .empty());
        }
    }
    {
        // A splat at column 1 clips at column 0 instead of wrapping to 179.
        const sensorsim::LidarRenderConfig config =
            sensorsim::load_lidar_render_config(
                data_path("lidar_full_2deg.yaml"));
        const Eigen::Vector3d body = pixel_direction(1, 26, 5.0, config);
        Fixture fixture = make_fixture(
            "lidar_full_2deg.yaml",
            {{static_cast<float>(body.x()), static_cast<float>(body.y()),
              static_cast<float>(body.z()), 0.0F}},
            0);
        sensorsim::LidarPattern full = empty_pattern(fixture.config);
        full.mask.assign(full.mask.size(), 1);
        const std::vector<float> points =
            render(fixture, full, Eigen::Isometry3d::Identity());
        std::set<int> columns;
        for (size_t index = 0; index < points.size() / 4; ++index) {
            columns.insert(cell_of(points.data() + index * 4, fixture.config)
                               .first);
        }
        CHECK(columns.count(0) == 1);
        CHECK(columns.count(179) == 0);
    }
    return true;
}

bool test_blind_horizon_inf_points() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(
            data_path("lidar_full_2deg_inf.yaml"));
    CHECK(config.inf_point_en);
    auto render_probe = [&](int col, double distance) {
        const Eigen::Vector3d body =
            pixel_direction(col, 26, distance, config);
        Fixture fixture = make_fixture(
            "lidar_full_2deg_inf.yaml",
            {{static_cast<float>(body.x()), static_cast<float>(body.y()),
              static_cast<float>(body.z()), 0.0F}},
            0);
        sensorsim::LidarPattern pattern = empty_pattern(fixture.config);
        activate(pattern, col, 26);
        return render(fixture, pattern, Eigen::Isometry3d::Identity());
    };

    // Blind-exact is visible to the shader but fails the strict `>` output
    // test, so it emits no point at all.
    CHECK(render_probe(30, 0.1).empty());

    const std::vector<float> real = render_probe(60, 0.1001);
    CHECK(real.size() == 4);
    CHECK(std::fabs(point_range(real, 0) - 0.1001) < 0.01);

    // 9.999 m (>= horizon-0.1), 10.0 m (exactly horizon) and 10.01 m
    // (clipped, so the cleared pixel reads back as horizon) all become
    // 2*horizon inf points.
    for (double distance : {9.999, 10.0, 10.01}) {
        const std::vector<float> inf = render_probe(90, distance);
        CHECK(inf.size() == 4);
        CHECK(std::fabs(point_range(inf, 0) - 20.0) < 0.02);
    }
    return true;
}

bool test_static_intensity_compatibility() {
    const Eigen::Vector3d body = pixel_direction(
        90, 26, 5.0, sensorsim::load_lidar_render_config(
                         data_path("lidar_full_2deg.yaml")));
    Fixture fixture = make_fixture(
        "lidar_full_2deg.yaml",
        {{static_cast<float>(body.x()), static_cast<float>(body.y()),
          static_cast<float>(body.z()), 42.0F}},
        0);
    sensorsim::LidarPattern full = empty_pattern(fixture.config);
    full.mask.assign(full.mask.size(), 1);
    const std::vector<float> points =
        render(fixture, full, Eigen::Isometry3d::Identity());
    CHECK(!points.empty());
    for (size_t index = 0; index < points.size() / 4; ++index) {
        CHECK(points[index * 4 + 3] == 0.0F);
    }
    return true;
}

bool test_row_major_order_and_equal_range() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(
            data_path("lidar_full_2deg.yaml"));
    // Input order deliberately disagrees with scan order.
    sensorsim::ScenePoints scene;
    for (int row : {30, 10, 20}) {
        const Eigen::Vector3d body = pixel_direction(90, row, 5.0, config);
        scene.push_back({static_cast<float>(body.x()),
                         static_cast<float>(body.y()),
                         static_cast<float>(body.z()), 0.0F});
    }
    Fixture fixture =
        make_fixture("lidar_full_2deg.yaml", std::move(scene), 0);
    sensorsim::LidarPattern pattern = empty_pattern(fixture.config);
    for (int row : {10, 20, 30}) {
        activate(pattern, 90, row);
    }
    const std::vector<float> points =
        render(fixture, pattern, Eigen::Isometry3d::Identity());
    CHECK(points.size() == 3 * 4);
    for (size_t index = 0; index < 3; ++index) {
        CHECK(cell_of(points.data() + index * 4, fixture.config) ==
              std::make_pair(90, 10 + static_cast<int>(index) * 10));
    }

    // Equal ranges at one cell collapse to one deterministic point; a nearer
    // point at the same cell wins.
    sensorsim::ScenePoints equal;
    const Eigen::Vector3d centre = pixel_direction(90, 26, 5.0, config);
    equal.push_back({static_cast<float>(centre.x()),
                     static_cast<float>(centre.y()),
                     static_cast<float>(centre.z()), 0.0F});
    equal.push_back({static_cast<float>(centre.x()),
                     static_cast<float>(centre.y()),
                     static_cast<float>(centre.z()), 0.0F});
    Fixture equal_fixture =
        make_fixture("lidar_full_2deg.yaml", std::move(equal), 0);
    sensorsim::LidarPattern cell = empty_pattern(equal_fixture.config);
    activate(cell, 90, 26);
    const std::vector<float> first =
        render(equal_fixture, cell, Eigen::Isometry3d::Identity());
    CHECK(first.size() == 4);
    for (int attempt = 0; attempt < 5; ++attempt) {
        CHECK(render(equal_fixture, cell, Eigen::Isometry3d::Identity()) ==
              first);
    }

    sensorsim::ScenePoints nearer;
    nearer.push_back({static_cast<float>(centre.x()),
                      static_cast<float>(centre.y()),
                      static_cast<float>(centre.z()), 0.0F});
    const Eigen::Vector3d closer = pixel_direction(90, 26, 4.9, config);
    nearer.push_back({static_cast<float>(closer.x()),
                      static_cast<float>(closer.y()),
                      static_cast<float>(closer.z()), 0.0F});
    Fixture nearer_fixture =
        make_fixture("lidar_full_2deg.yaml", std::move(nearer), 0);
    const std::vector<float> nearest =
        render(nearer_fixture, cell, Eigen::Isometry3d::Identity());
    CHECK(nearest.size() == 4);
    CHECK(std::fabs(point_range(nearest, 0) - 4.9) < 0.02);
    return true;
}

}  // namespace

int main() {
    const bool ok = test_world_transform_and_pattern() &&
                    test_square_coverage() && test_wrap_and_fov_clip() &&
                    test_blind_horizon_inf_points() &&
                    test_static_intensity_compatibility() &&
                    test_row_major_order_and_equal_range();
    if (!ok) {
        return 1;
    }
    std::cout << "cpu_lidar_renderer_test: all checks passed\n";
    return 0;
}
