#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "render_backend.hpp"
#include "render_engine.hpp"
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

struct CallCounters {
    int depth = 0;
    int lidar = 0;
};

class FakeBackend : public sensorsim::RenderBackend {
public:
    FakeBackend(std::shared_ptr<CallCounters> counters,
                std::function<void()> on_destroy,
                std::function<std::vector<float>(const Eigen::Isometry3d &)>
                    depth,
                std::function<std::vector<float>(const Eigen::Isometry3d &,
                                                 const sensorsim::LidarPattern &)>
                    lidar)
        : counters_(std::move(counters)),
          on_destroy_(std::move(on_destroy)),
          depth_(std::move(depth)),
          lidar_(std::move(lidar)) {}

    ~FakeBackend() override {
        if (on_destroy_) {
            on_destroy_();
        }
    }

    std::vector<float> render_depth(
        const Eigen::Isometry3d &pose) override {
        ++counters_->depth;
        return depth_ ? depth_(pose) : std::vector<float>{};
    }

    std::vector<float> render_lidar(
        const Eigen::Isometry3d &pose,
        const sensorsim::LidarPattern &pattern) override {
        ++counters_->lidar;
        return lidar_ ? lidar_(pose, pattern) : std::vector<float>{};
    }

private:
    std::shared_ptr<CallCounters> counters_;
    std::function<void()> on_destroy_;
    std::function<std::vector<float>(const Eigen::Isometry3d &)> depth_;
    std::function<std::vector<float>(const Eigen::Isometry3d &,
                                     const sensorsim::LidarPattern &)>
        lidar_;
};

struct State {
    int cuda_factory_calls = 0;
    int cpu_factory_calls = 0;
    int cuda_destroyed = 0;
    int cpu_destroyed = 0;
    int partial_parts_destroyed = 0;
    std::shared_ptr<CallCounters> cuda_calls;
    std::shared_ptr<CallCounters> cpu_calls;
    Eigen::Isometry3d last_cpu_pose = Eigen::Isometry3d::Identity();
};

sensorsim::ScenePoints one_point_scene() {
    return {{{0.0F, 0.0F, 5.0F, 0.0F}}};
}

std::shared_ptr<const sensorsim::ScenePoints> shared_scene() {
    return std::make_shared<const sensorsim::ScenePoints>(one_point_scene());
}

sensorsim::BackendOptions depth_options() {
    sensorsim::BackendOptions options;
    options.sensors.mode = sensorsim::SensorMode::Depth;
    return options;
}

struct TrackedPart {
    int *counter = nullptr;
    ~TrackedPart() {
        if (counter != nullptr) {
            ++*counter;
        }
    }
};

sensorsim::BackendFactories make_factories(
    State &state,
    std::function<std::unique_ptr<sensorsim::RenderBackend>()> cuda,
    std::function<std::unique_ptr<sensorsim::RenderBackend>()> cpu) {
    sensorsim::BackendFactories factories;
    factories.cuda = [&state, cuda]() {
        ++state.cuda_factory_calls;
        return cuda();
    };
    factories.cpu = [&state, cpu]() {
        ++state.cpu_factory_calls;
        return cpu();
    };
    return factories;
}

std::unique_ptr<sensorsim::RenderBackend> make_fake(
    State &state, bool is_cuda,
    std::function<std::vector<float>(const Eigen::Isometry3d &)> depth = {},
    std::function<std::vector<float>(const Eigen::Isometry3d &,
                                     const sensorsim::LidarPattern &)>
        lidar = {}) {
    auto counters = std::make_shared<CallCounters>();
    if (is_cuda) {
        state.cuda_calls = counters;
    } else {
        state.cpu_calls = counters;
    }
    auto backend = std::make_unique<FakeBackend>(
        counters,
        [&state, is_cuda]() {
            if (is_cuda) {
                ++state.cuda_destroyed;
            } else {
                ++state.cpu_destroyed;
            }
        },
        std::move(depth), std::move(lidar));
    return backend;
}

bool test_cpu_never_probes_cuda() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Cpu;
    sensorsim::RenderEngine engine(
        shared_scene(), depth_options(), compute,
        make_factories(
            state,
            [&state]() -> std::unique_ptr<sensorsim::RenderBackend> {
                auto part = std::make_unique<TrackedPart>();
                part->counter = &state.partial_parts_destroyed;
                throw sensorsim::BackendError(
                    sensorsim::BackendFailure::Unavailable, "should not run");
            },
            [&state]() { return make_fake(state, false); }));
    CHECK(state.cuda_factory_calls == 0);
    CHECK(state.cpu_factory_calls == 1);
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cpu);
    return true;
}

bool test_auto_startup_fallback() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Auto;
    sensorsim::RenderEngine engine(
        shared_scene(), depth_options(), compute,
        make_factories(
            state,
            []() -> std::unique_ptr<sensorsim::RenderBackend> {
                throw sensorsim::BackendError(
                    sensorsim::BackendFailure::Unavailable, "no device");
            },
            [&state]() { return make_fake(state, false); }));
    CHECK(state.cuda_factory_calls == 1);
    CHECK(state.cpu_factory_calls == 1);
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cpu);
    return true;
}

bool test_auto_startup_resource_exhausted_falls_back() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Auto;
    sensorsim::RenderEngine engine(
        shared_scene(), depth_options(), compute,
        make_factories(
            state,
            []() -> std::unique_ptr<sensorsim::RenderBackend> {
                throw sensorsim::BackendError(
                    sensorsim::BackendFailure::ResourceExhausted, "oom");
            },
            [&state]() { return make_fake(state, false); }));
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cpu);
    return true;
}

bool test_strict_cuda_fails() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Cuda;
    bool threw = false;
    try {
        sensorsim::RenderEngine engine(
            shared_scene(), depth_options(), compute,
            make_factories(
                state,
                []() -> std::unique_ptr<sensorsim::RenderBackend> {
                    throw sensorsim::BackendError(
                        sensorsim::BackendFailure::Unavailable, "no device");
                },
                [&state]() { return make_fake(state, false); }));
    } catch (const sensorsim::BackendError &) {
        threw = true;
    }
    CHECK(threw);
    CHECK(state.cpu_factory_calls == 0);
    return true;
}

bool test_both_partial_init_cleanup() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Auto;
    sensorsim::RenderEngine engine(
        shared_scene(), depth_options(), compute,
        make_factories(
            state,
            [&state]() -> std::unique_ptr<sensorsim::RenderBackend> {
                // Model a backend that initialised one sensor and then failed
                // on the second: both parts must be released by unwinding.
                auto depth = std::make_unique<TrackedPart>();
                depth->counter = &state.partial_parts_destroyed;
                auto lidar = std::make_unique<TrackedPart>();
                lidar->counter = &state.partial_parts_destroyed;
                throw sensorsim::BackendError(
                    sensorsim::BackendFailure::Unavailable,
                    "second sensor failed");
            },
            [&state]() { return make_fake(state, false); }));
    CHECK(state.partial_parts_destroyed == 2);
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cpu);
    return true;
}

bool test_resource_error_retries_identical_request_once() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Auto;
    const Eigen::Isometry3d pose =
        Eigen::Translation3d(1.0, 2.0, 3.0) * Eigen::Isometry3d::Identity();
    sensorsim::RenderEngine engine(
        shared_scene(), depth_options(), compute,
        make_factories(
            state,
            [&state]() {
                return make_fake(
                    state, true,
                    [](const Eigen::Isometry3d &) -> std::vector<float> {
                        throw sensorsim::BackendError(
                            sensorsim::BackendFailure::ResourceExhausted,
                            "device oom");
                    });
            },
            [&state]() {
                return make_fake(
                    state, false,
                    [&state](const Eigen::Isometry3d &requested) {
                        state.last_cpu_pose = requested;
                        return std::vector<float>{7.0F};
                    });
            }));
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cuda);
    CHECK(state.cpu_factory_calls == 0);

    const std::vector<float> result = engine.render_depth(pose);
    CHECK(result == std::vector<float>({7.0F}));
    CHECK(state.cuda_calls->depth == 1);
    CHECK(state.cuda_destroyed == 1);
    CHECK(state.cpu_factory_calls == 1);
    CHECK(state.cpu_calls->depth == 1);
    CHECK(state.last_cpu_pose.matrix() == pose.matrix());
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cpu);

    const std::vector<float> second = engine.render_depth(pose);
    CHECK(second == std::vector<float>({7.0F}));
    CHECK(state.cuda_calls->depth == 1);
    CHECK(state.cpu_calls->depth == 2);
    return true;
}

bool test_cpu_error_propagates() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Cpu;
    sensorsim::RenderEngine engine(
        shared_scene(), depth_options(), compute,
        make_factories(
            state, [&state]() { return make_fake(state, true); },
            [&state]() {
                return make_fake(
                    state, false,
                    [](const Eigen::Isometry3d &) -> std::vector<float> {
                        throw sensorsim::BackendError(
                            sensorsim::BackendFailure::FatalExecution,
                            "cpu fatal");
                    });
            }));
    bool threw = false;
    try {
        (void)engine.render_depth(Eigen::Isometry3d::Identity());
    } catch (const sensorsim::BackendError &error) {
        threw = error.failure() == sensorsim::BackendFailure::FatalExecution;
    }
    CHECK(threw);
    CHECK(state.cuda_factory_calls == 0);
    return true;
}

bool test_fatal_cuda_does_not_retry() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Auto;
    sensorsim::RenderEngine engine(
        shared_scene(), depth_options(), compute,
        make_factories(
            state,
            [&state]() {
                return make_fake(
                    state, true,
                    [](const Eigen::Isometry3d &) -> std::vector<float> {
                        throw sensorsim::BackendError(
                            sensorsim::BackendFailure::FatalExecution,
                            "illegal access");
                    });
            },
            [&state]() { return make_fake(state, false); }));
    bool threw = false;
    try {
        (void)engine.render_depth(Eigen::Isometry3d::Identity());
    } catch (const sensorsim::BackendError &error) {
        threw = error.failure() == sensorsim::BackendFailure::FatalExecution;
    }
    CHECK(threw);
    CHECK(state.cpu_factory_calls == 0);
    CHECK(state.cuda_destroyed == 0);
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cuda);
    return true;
}

bool test_invalid_scene_is_not_backend_unavailable() {
    State state;
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Auto;
    bool threw = false;
    try {
        sensorsim::RenderEngine engine(
            shared_scene(), depth_options(), compute,
            make_factories(
                state,
                []() -> std::unique_ptr<sensorsim::RenderBackend> {
                    throw std::runtime_error("无法读取场景");
                },
                [&state]() { return make_fake(state, false); }));
    } catch (const sensorsim::BackendError &) {
        threw = false;
    } catch (const std::runtime_error &) {
        threw = true;
    }
    CHECK(threw);
    CHECK(state.cpu_factory_calls == 0);
    return true;
}

bool test_production_cpu_engine_renders() {
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Cpu;
    sensorsim::RenderEngine engine(shared_scene(), depth_options(), compute);
    CHECK(engine.selected_backend() == sensorsim::ComputeBackend::Cpu);
    const std::vector<float> image =
        engine.render_depth(Eigen::Isometry3d::Identity());
    CHECK(image.size() == 160u * 96u);
    CHECK(std::isfinite(image[47 * 160 + 79]));
    return true;
}

bool test_production_auto_selects_available_backend() {
    sensorsim::ComputeConfig compute;
    compute.backend = sensorsim::ComputeBackend::Auto;
    sensorsim::RenderEngine engine(shared_scene(), depth_options(), compute);
    const sensorsim::ComputeBackend selected = engine.selected_backend();
    CHECK(selected == sensorsim::ComputeBackend::Cpu ||
          selected == sensorsim::ComputeBackend::Cuda);
    const std::vector<float> image =
        engine.render_depth(Eigen::Isometry3d::Identity());
    CHECK(image.size() == 160u * 96u);
    CHECK(std::isfinite(image[47 * 160 + 79]));
    return true;
}

}  // namespace

int main() {
    const bool ok =
        test_cpu_never_probes_cuda() && test_auto_startup_fallback() &&
        test_auto_startup_resource_exhausted_falls_back() &&
        test_strict_cuda_fails() && test_both_partial_init_cleanup() &&
        test_resource_error_retries_identical_request_once() &&
        test_cpu_error_propagates() && test_fatal_cuda_does_not_retry() &&
        test_invalid_scene_is_not_backend_unavailable() &&
        test_production_cpu_engine_renders() &&
        test_production_auto_selects_available_backend();
    if (!ok) {
        return 1;
    }
    std::cout << "render_engine_test: all checks passed\n";
    return 0;
}
