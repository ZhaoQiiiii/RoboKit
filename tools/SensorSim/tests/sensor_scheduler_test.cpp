#include <cmath>
#include <iostream>
#include <stdexcept>

#include "sensor_scheduler.hpp"

namespace {

#define CHECK(condition)                                                        \
    do {                                                                        \
        if (!(condition)) {                                                     \
            std::cerr << "CHECK failed at line " << __LINE__ << ": " #condition \
                      << "\n";                                                  \
            return false;                                                       \
        }                                                                       \
    } while (0)

constexpr double kEpsilon = 1e-9;

bool test_independent_rates() {
    sensorsim::SensorScheduler scheduler(10.0, 30.0, 0.0);
    CHECK(scheduler.due(sensorsim::SensorKind::Lidar, 0.0));
    CHECK(scheduler.due(sensorsim::SensorKind::Depth, 0.0));
    scheduler.mark_rendered(sensorsim::SensorKind::Lidar, 0.0);
    scheduler.mark_rendered(sensorsim::SensorKind::Depth, 0.0);

    CHECK(!scheduler.due(sensorsim::SensorKind::Lidar, 0.05));
    CHECK(scheduler.due(sensorsim::SensorKind::Depth, 1.0 / 30.0 + kEpsilon));
    scheduler.mark_rendered(sensorsim::SensorKind::Depth, 1.0 / 30.0);
    CHECK(!scheduler.due(sensorsim::SensorKind::Depth, 0.05));
    CHECK(scheduler.due(sensorsim::SensorKind::Depth, 2.0 / 30.0 + kEpsilon));
    CHECK(!scheduler.due(sensorsim::SensorKind::Lidar, 0.099));
    CHECK(scheduler.due(sensorsim::SensorKind::Lidar, 0.1 + kEpsilon));
    return true;
}

bool test_late_render_does_not_burst() {
    sensorsim::SensorScheduler scheduler(10.0, 10.0, 0.0);
    CHECK(scheduler.due(sensorsim::SensorKind::Depth, 0.0));
    scheduler.mark_rendered(sensorsim::SensorKind::Depth, 0.0);
    CHECK(scheduler.due(sensorsim::SensorKind::Depth, 1.0));
    scheduler.mark_rendered(sensorsim::SensorKind::Depth, 1.0);
    CHECK(!scheduler.due(sensorsim::SensorKind::Depth, 1.0));
    CHECK(!scheduler.due(sensorsim::SensorKind::Depth, 1.05));
    CHECK(scheduler.due(sensorsim::SensorKind::Depth, 1.1 + kEpsilon));
    return true;
}

bool test_sensor_independence() {
    sensorsim::SensorScheduler scheduler(10.0, 30.0, 0.0);
    scheduler.mark_rendered(sensorsim::SensorKind::Lidar, 0.0);
    CHECK(!scheduler.due(sensorsim::SensorKind::Lidar, 0.05));
    CHECK(scheduler.due(sensorsim::SensorKind::Depth, 0.0));
    return true;
}

bool test_invalid_rates() {
    bool threw = false;
    try {
        sensorsim::SensorScheduler scheduler(0.0, 30.0, 0.0);
    } catch (const std::invalid_argument &) {
        threw = true;
    }
    CHECK(threw);
    threw = false;
    try {
        sensorsim::SensorScheduler scheduler(10.0, -1.0, 0.0);
    } catch (const std::invalid_argument &) {
        threw = true;
    }
    CHECK(threw);
    return true;
}

}  // namespace

int main() {
    const bool ok = test_independent_rates() && test_late_render_does_not_burst() &&
                    test_sensor_independence() && test_invalid_rates();
    if (!ok) {
        return 1;
    }
    std::cout << "sensor_scheduler_test: all checks passed\n";
    return 0;
}
