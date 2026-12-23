#include "hakoniwa/drone/control_adapter/adapter_plugin.hpp"
#include "hakoniwa/drone/control_adapter/ekf_adapter.hpp"
#include "hakoniwa/drone/control_adapter/rate_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/sensor_data_type.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>

using namespace hakoniwa::drone::control_adapter;

namespace {

class EkfWithoutRange final : public IEkfAdapter {
public:
    void reset() override {}
    void set_config(const EkfAdapterConfig&) override {}
    void set_armed_status(bool) override {}
    void set_in_air_status(bool) override {}
    void set_vehicle_at_rest(bool) override {}
    void push_imu(const EkfImuInput&, double) override {}
    void push_mag(const EkfMagInput&) override {}
    void push_baro(const EkfBaroInput&) override {}
    void push_gps(const EkfHilGpsInput&) override {}
    void update() override {}
    EkfEstimatedState get_estimated_state() const override { return {}; }
};

bool has_unsupported_range_defaults()
{
    EkfWithoutRange backend;
    IEkfAdapter& adapter = backend;
    if (adapter.supports_range()) {
        return false;
    }
    try {
        adapter.push_range({100000, 3.0, 100, 0.1, 10.0});
    } catch (const std::logic_error& error) {
        return std::string(error.what()).find("range") != std::string::npos;
    }
    return false;
}

}  // namespace

int main()
{
    static_assert(std::is_same_v<decltype(EkfImuInput::xacc_mps2), double>);
    static_assert(std::is_same_v<decltype(EkfImuInput::xgyro_rad_s), double>);
    static_assert(std::is_same_v<decltype(EkfHilGpsInput::lat_deg), double>);
    static_assert(std::is_same_v<decltype(EkfHilGpsInput::vn_mps), double>);
    static_assert(std::is_same_v<decltype(EkfRangeInput::time_usec), std::uint64_t>);
    static_assert(std::is_same_v<decltype(EkfRangeInput::distance_m), double>);
    static_assert(std::is_same_v<decltype(EkfRangeInput::quality_percent), int>);
    static_assert(std::is_same_v<decltype(EkfRangeInput::min_distance_m), double>);
    static_assert(std::is_same_v<decltype(EkfRangeInput::max_distance_m), double>);
    static_assert(EkfRangeInput{}.quality_percent == -1);
    static_assert(std::is_same_v<decltype(EkfAdapterConfig::Px4EkfParams::ekf2_min_rng),
                                 std::optional<double>>);
    static_assert(!EkfAdapterConfig{}.px4_params.ekf2_min_rng.has_value());
    if (!has_unsupported_range_defaults()) {
        std::cerr << "An EKF without range support must report it and reject range input\n";
        return EXIT_FAILURE;
    }
    static_assert(std::is_same_v<decltype(RateControlInput::rate), AngularRateState>);
#ifdef HAKO_ENABLE_GYRO_SAMPLE_INPUT
    static_assert(std::is_same_v<decltype(GyroSample::time_usec), std::uint64_t>);
    static_assert(std::is_same_v<decltype(RateControlInput::gyro_samples), const GyroSample*>);
#endif
    const bool names_are_stable =
        std::string(sensor_data_type::kExact) == "exact"
        && std::string(sensor_data_type::kImuFifoInt16) == "imu_fifo_int16"
        && std::string(sensor_data_type::kMavlinkHilGps) == "mavlink_hil_gps";
    if (!names_are_stable) {
        std::cerr << "sensor data type name contract changed\n";
        return EXIT_FAILURE;
    }
#if defined(HAKO_ENABLE_GOTO_SPEED_LIMIT) && defined(HAKO_ENABLE_SENSOR_MODEL_V2) && defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min-goto-speed-baro-pressure-gyro-samples";
#elif defined(HAKO_ENABLE_GOTO_SPEED_LIMIT) && defined(HAKO_ENABLE_SENSOR_MODEL_V2)
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min-goto-speed-baro-pressure";
#elif defined(HAKO_ENABLE_GOTO_SPEED_LIMIT) && defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min-goto-speed-gyro-samples";
#elif defined(HAKO_ENABLE_GOTO_SPEED_LIMIT)
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min-goto-speed";
#elif defined(HAKO_ENABLE_SENSOR_MODEL_V2) && defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min-baro-pressure-gyro-samples";
#elif defined(HAKO_ENABLE_SENSOR_MODEL_V2)
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min-baro-pressure";
#elif defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min-gyro-samples";
#else
    constexpr const char* expected_revision = "2026-12-17.1-flight-phase-supervisor-motor-state-range-min";
#endif
    if (std::string(plugin::kInterfaceRevision) != expected_revision) {
        std::cerr << "sensor data type names must not change the interface revision\n";
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
