#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <json/json.h>

#include "lidar_pattern.hpp"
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

uint64_t fnv1a(const uint8_t *bytes, size_t size) {
    uint64_t hash = 1469598103934665603ULL;
    for (size_t index = 0; index < size; ++index) {
        hash ^= bytes[index];
        hash *= 1099511628211ULL;
    }
    return hash;
}

std::string fingerprint(const sensorsim::LidarPattern &pattern) {
    std::ostringstream stream;
    stream << std::hex << std::setw(16) << std::setfill('0')
           << fnv1a(pattern.mask.data(), pattern.mask.size());
    return stream.str();
}

bool masks_equal(const sensorsim::LidarPattern &left,
                 const sensorsim::LidarPattern &right) {
    return left.width == right.width && left.height == right.height &&
           left.mask == right.mask;
}

int active_cells(const sensorsim::LidarPattern &pattern) {
    int count = 0;
    for (uint8_t cell : pattern.mask) {
        count += cell != 0 ? 1 : 0;
    }
    return count;
}

bool test_undefined_full_pattern() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path("lidar_full_2deg.yaml"));
    CHECK(config.lidar_type == 0);
    sensorsim::ScanPatternGenerator generator(config);
    const sensorsim::LidarPattern pattern = generator.generate(0.0);
    CHECK(pattern.width == 180);
    CHECK(pattern.height == 53);
    CHECK(pattern.mask.size() ==
          static_cast<size_t>(pattern.width) * pattern.height);
    CHECK(active_cells(pattern) == static_cast<int>(pattern.mask.size()));
    return true;
}

bool test_general360_seed419_sequence() {
    const sensorsim::LidarRenderConfig config = sensorsim::load_lidar_render_config(
        data_path("lidar_general360_02deg.yaml"));
    CHECK(config.lidar_type == 2);
    sensorsim::ScanPatternGenerator first(config);
    sensorsim::ScanPatternGenerator second(config);

    std::vector<sensorsim::LidarPattern> first_sequence;
    std::vector<sensorsim::LidarPattern> second_sequence;
    for (double time : {0.0, 0.1, 0.2}) {
        first_sequence.push_back(first.generate(time));
        second_sequence.push_back(second.generate(time));
    }
    for (size_t index = 0; index < first_sequence.size(); ++index) {
        CHECK(masks_equal(first_sequence[index], second_sequence[index]));
    }
    // The RNG advances once per request, so consecutive patterns differ.
    CHECK(fingerprint(first_sequence[0]) != fingerprint(first_sequence[1]));
    CHECK(fingerprint(first_sequence[1]) != fingerprint(first_sequence[2]));
    CHECK(active_cells(first_sequence[0]) > 0);
    return true;
}

bool test_mid360_relative_time() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path("lidar_mid360_2deg.yaml"));
    CHECK(config.lidar_type == 3);

    sensorsim::ScanPatternGenerator fresh(config);
    const sensorsim::LidarPattern direct = fresh.generate(0.1);

    sensorsim::ScanPatternGenerator advanced(config);
    (void)advanced.generate(0.0);
    const sensorsim::LidarPattern after_previous = advanced.generate(0.1);
    CHECK(masks_equal(direct, after_previous));

    const sensorsim::LidarPattern at_zero = fresh.generate(0.0);
    CHECK(fingerprint(at_zero) != fingerprint(direct));
    return true;
}

bool test_avia_bounds() {
    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path("lidar_avia_small.yaml"));
    CHECK(config.lidar_type == 1);
    CHECK(config.width == 36);
    CHECK(config.height == 3);
    sensorsim::ScanPatternGenerator generator(config);
    const sensorsim::LidarPattern pattern = generator.generate(0.0);
    CHECK(pattern.mask.size() == 36u * 3u);
    CHECK(active_cells(pattern) > 0);
    // Every active cell is inside the mask by construction; a write past the
    // image would have corrupted adjacent rows or thrown under bounds checks.
    for (size_t index = 0; index < pattern.mask.size(); ++index) {
        CHECK(pattern.mask[index] == 0 || pattern.mask[index] == 1);
    }
    return true;
}

bool test_mid360_matches_reference() {
    std::ifstream input(data_path("render_reference.json"));
    if (!input) {
        std::cerr << "缺少 render_reference.json\n";
        return false;
    }
    Json::Value root;
    input >> root;
    const Json::Value frames = root["pattern_sequence"]["frames"];
    CHECK(frames.isArray());
    CHECK(!frames.empty());

    const sensorsim::LidarRenderConfig config =
        sensorsim::load_lidar_render_config(data_path("lidar_mid360_2deg.yaml"));
    sensorsim::ScanPatternGenerator generator(config);
    for (const Json::Value &frame : frames) {
        const double time = frame["pattern_time"].asDouble();
        const sensorsim::LidarPattern pattern = generator.generate(time);
        if (frame["pattern_cells"].asInt() != active_cells(pattern)) {
            std::cerr << "time " << time << " golden_cells="
                      << frame["pattern_cells"].asInt()
                      << " generator_cells=" << active_cells(pattern) << "\n";
        }
        CHECK(frame["pattern_cells"].asInt() == active_cells(pattern));
        CHECK(frame["pattern_mask_fingerprint"].asString() ==
              fingerprint(pattern));
    }
    return true;
}

}  // namespace

int main() {
    const bool ok = test_undefined_full_pattern() &&
                    test_general360_seed419_sequence() &&
                    test_mid360_relative_time() && test_avia_bounds() &&
                    test_mid360_matches_reference();
    if (!ok) {
        return 1;
    }
    std::cout << "lidar_pattern_test: all checks passed\n";
    return 0;
}
