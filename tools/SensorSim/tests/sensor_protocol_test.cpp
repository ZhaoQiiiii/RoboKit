#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "protocol.hpp"
#include "sensor_protocol.hpp"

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

std::string read_text(const std::string &path) {
    std::ifstream stream(path);
    std::ostringstream buffer;
    buffer << stream.rdbuf();
    return buffer.str();
}

bool replace_once(std::string &text, const std::string &from,
                  const std::string &to) {
    const size_t position = text.find(from);
    if (position == std::string::npos) {
        return false;
    }
    text.replace(position, from.size(), to);
    return true;
}

std::vector<float> golden_payload() {
    std::vector<float> values(160 * 96);
    for (size_t index = 0; index < values.size(); ++index) {
        values[index] =
            static_cast<float>(0.25 + static_cast<double>(index % 1000) * 0.001);
        if (index % 97 == 0) {
            values[index] = std::numeric_limits<float>::quiet_NaN();
        }
    }
    return values;
}

std::vector<uint8_t> to_bytes(const std::vector<float> &values) {
    std::vector<uint8_t> bytes(values.size() * sizeof(float));
    std::memcpy(bytes.data(), values.data(), bytes.size());
    return bytes;
}

bool test_golden_depth_header_and_payload() {
    const std::string golden = read_text(data_path("golden_depth_header_v2.json"));
    CHECK(!golden.empty());
    sensorsim::DepthFrame frame;
    std::string error;
    CHECK(sensorsim::parse_depth_header(golden, 160 * 96 * 4, frame, error));
    CHECK(frame.sensor_id == "depth_camera");
    CHECK(frame.version == 2);  // set by parser for diagnostics
    CHECK(frame.frame_seq == 7);
    CHECK(frame.pose_seq == 6);
    CHECK(frame.stamp_sec == 5);
    CHECK(frame.stamp_nsec == 4);
    CHECK(frame.frame_id == "depth_optical");
    CHECK(frame.width == 160);
    CHECK(frame.height == 96);
    CHECK(std::abs(frame.fx - 80.0) < 1e-12);
    CHECK(std::abs(frame.cx - 79.5) < 1e-12);
    CHECK(std::abs(frame.near_m - 0.1) < 1e-12);
    CHECK(std::abs(frame.far_m - 20.0) < 1e-12);

    const std::vector<uint8_t> payload = to_bytes(golden_payload());
    CHECK(payload.size() == 61440);
    CHECK(sensorsim::decode_depth_payload(payload, frame, error));
    CHECK(frame.depth_m.size() == 160 * 96);
    CHECK(std::isnan(frame.depth_m[0]));
    CHECK(std::isnan(frame.depth_m[97]));
    CHECK(std::abs(frame.depth_m[1] - (0.25f + 0.001f)) < 1e-6f);
    return true;
}

bool test_encode_depth_header() {
    sensorsim::DepthFrame frame;
    frame.frame_seq = 9;
    frame.pose_seq = 8;
    frame.stamp_sec = 7;
    frame.stamp_nsec = 6;
    frame.width = 160;
    frame.height = 96;
    frame.fx = 80.0;
    frame.fy = 80.0;
    frame.cx = 79.5;
    frame.cy = 47.5;
    frame.near_m = 0.1;
    frame.far_m = 20.0;
    frame.depth_m = golden_payload();
    std::string error;
    const std::string header = sensorsim::encode_depth_header(frame, error);
    CHECK(!header.empty());

    sensorsim::DepthFrame parsed;
    CHECK(sensorsim::parse_depth_header(header, 61440, parsed, error));
    CHECK(parsed.version == 2);
    CHECK(parsed.sensor_id == "depth_camera");
    CHECK(parsed.width == 160);
    CHECK(parsed.height == 96);
    return true;
}

bool test_depth_header_rejections() {
    const std::string golden = read_text(data_path("golden_depth_header_v2.json"));
    CHECK(!golden.empty());
    std::string error;

    auto rejects = [&](const std::string &json, size_t payload_length) {
        sensorsim::DepthFrame frame;
        return !sensorsim::parse_depth_header(json, payload_length, frame, error);
    };

    CHECK(rejects(golden, 61396));  // truncated payload

    std::string version = golden;
    CHECK(replace_once(version, R"("version":2)", R"("version":1)"));
    CHECK(rejects(version, 61440));

    std::string no_kind = golden;
    CHECK(replace_once(no_kind, R"(,"depth_kind":"z")", ""));
    CHECK(rejects(no_kind, 61440));

    std::string no_unit = golden;
    CHECK(replace_once(no_unit, R"(,"unit":"m")", ""));
    CHECK(rejects(no_unit, 61440));

    std::string no_sensor = golden;
    CHECK(replace_once(no_sensor, R"("sensor_id":"depth_camera",)", ""));
    CHECK(rejects(no_sensor, 61440));

    std::string bad_encoding = golden;
    CHECK(replace_once(bad_encoding, R"("encoding":"32FC1")",
                       R"("encoding":"16UC1")"));
    CHECK(rejects(bad_encoding, 61440));

    std::string bad_step = golden;
    CHECK(replace_once(bad_step, R"("step":640)", R"("step":632)"));
    CHECK(rejects(bad_step, 61440));

    std::string bad_bytes = golden;
    CHECK(replace_once(bad_bytes, R"("payload_bytes":61440)",
                       R"("payload_bytes":61396)"));
    CHECK(rejects(bad_bytes, 61440));

    std::string infinite_fx = golden;
    CHECK(replace_once(infinite_fx, R"("fx":80)", R"("fx":1e999)"));
    CHECK(rejects(infinite_fx, 61440));

    std::string oversized = golden;
    CHECK(replace_once(oversized, R"("width":160)", R"("width":5000)"));
    CHECK(replace_once(oversized, R"("height":96)", R"("height":5000)"));
    CHECK(replace_once(oversized, R"("step":640)", R"("step":20000)"));
    CHECK(replace_once(oversized, R"("payload_bytes":61440)",
                       R"("payload_bytes":100000000)"));
    CHECK(rejects(oversized, 100000000));

    std::string overflow = golden;
    CHECK(replace_once(overflow, R"("width":160)", R"("width":2000000000)"));
    CHECK(replace_once(overflow, R"("height":96)", R"("height":2000000000)"));
    CHECK(replace_once(overflow, R"("step":640)", R"("step":8000000000)"));
    CHECK(replace_once(overflow, R"("payload_bytes":61440)",
                       R"("payload_bytes":8000000000)"));
    CHECK(rejects(overflow, 8000000000ULL));
    return true;
}

bool test_pose_frames() {
    sensorsim::SensorPose pose;
    pose.seq = 12;
    pose.stamp_sec = 3;
    pose.stamp_nsec = 4;
    pose.position = Eigen::Vector3d(1.0, 2.0, 3.0);
    pose.orientation = Eigen::Quaterniond(0.5, 0.5, 0.5, 0.5);
    pose.world_frame = "world";
    pose.body_frame = "base_link";
    std::string error;
    const std::string header = sensorsim::encode_sensor_pose_header(pose, error);
    CHECK(!header.empty());

    sensorsim::SensorPose parsed;
    CHECK(sensorsim::parse_sensor_pose(header, "world", "base_link", parsed, error));
    CHECK(parsed.seq == 12);
    CHECK(parsed.stamp_sec == 3);
    CHECK(parsed.stamp_nsec == 4);
    CHECK(std::abs(parsed.position.x() - 1.0) < 1e-12);
    CHECK(!sensorsim::parse_sensor_pose(header, "odom", "base_link", parsed, error));
    CHECK(!sensorsim::parse_sensor_pose(header, "world", "odom", parsed, error));

    const std::string v1_pose =
        R"({"version":1,"type":"pose","seq":1,"stamp_sec":1,"stamp_nsec":2,)"
        R"("position":[1,2,3],"orientation":[0,0,0,1]})";
    CHECK(!sensorsim::parse_sensor_pose(v1_pose, "world", "base_link", parsed, error));
    lidarsim::PoseMessage legacy;
    CHECK(lidarsim::parse_pose(v1_pose, legacy, error));
    CHECK(!lidarsim::parse_pose(header, legacy, error));
    return true;
}

bool test_cloud_v2() {
    sensorsim::SensorCloudFrame frame;
    frame.frame_seq = 3;
    frame.pose_seq = 2;
    frame.stamp_sec = 1;
    frame.stamp_nsec = 0;
    frame.frame_id = "world";
    frame.xyz_i = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f};
    std::string error;
    const std::string header = sensorsim::encode_sensor_cloud_header(frame, error);
    CHECK(!header.empty());

    sensorsim::SensorCloudFrame parsed;
    CHECK(sensorsim::parse_sensor_cloud_header(header, 32, parsed, error));
    CHECK(parsed.sensor_id == "lidar");
    CHECK(parsed.point_count == 2);
    CHECK(parsed.frame_seq == 3);
    CHECK(parsed.pose_seq == 2);
    CHECK(!sensorsim::parse_sensor_cloud_header(header, 16, parsed, error));

    std::string version_one = header;
    CHECK(replace_once(version_one, R"("version":2)", R"("version":1)"));
    CHECK(!sensorsim::parse_sensor_cloud_header(version_one, 32, parsed, error));

    frame.xyz_i = {1.0f, 2.0f, 3.0f};
    CHECK(sensorsim::encode_sensor_cloud_header(frame, error).empty());
    return true;
}

bool test_v1_cloud_header_unchanged() {
    lidarsim::CloudFrame frame;
    frame.frame_seq = 1;
    frame.pose_seq = 1;
    frame.stamp_sec = 0;
    frame.stamp_nsec = 0;
    frame.frame_id = "world";
    frame.xyz_i = {1.0f, 2.0f, 3.0f, 4.0f};
    std::string error;
    const std::string header = lidarsim::encode_cloud_header(frame, error);
    CHECK(!header.empty());
    CHECK(header.find(R"("version":1)") != std::string::npos);
    return true;
}

}  // namespace

int main() {
    const bool ok = test_golden_depth_header_and_payload() &&
                    test_encode_depth_header() && test_depth_header_rejections() &&
                    test_pose_frames() && test_cloud_v2() &&
                    test_v1_cloud_header_unchanged();
    if (!ok) {
        return 1;
    }
    std::cout << "sensor_protocol_test: all checks passed\n";
    return 0;
}
