#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "hakoniwa/drone/control_adapter/control_allocation_backend.hpp"
#include "hakoniwa/drone/control_adapter/ekf_adapter.hpp"

namespace hakoniwa::drone::control_adapter {

// How the caller wants the vehicle to fly.
enum class RequestedFlightMode : std::uint8_t {
    Automatic = 0,       // fly to the caller's targets
    ManualPosition = 1,  // a pilot flies in a manual mode that holds the position
};

// How the vehicle flies now, as the supervisor decided. The caller makes the target of each mode.
enum class ActiveFlightMode : std::uint8_t {
    Normal = 0,          // as requested
    ManualFallback = 1,  // a manual mode that does not need the position
    Hold = 2,            // stop and hold the position
    Land = 3,            // land, holding the horizontal position
    Descend = 4,         // descend without using the horizontal position
    ReturnHome = 5,      // fly back to the takeoff point
    Terminate = 6,       // end the flight
};

// Why the active mode differs from the request, or why the supervisor warns.
enum class FlightModeReason : std::uint8_t {
    None = 0,
    PositionInvalid = 1,       // the position estimate cannot be used
    EstimateInconsistent = 2,  // the estimate and the sensors disagree
    ManualControlLost = 3,     // the pilot's control signal is lost
    ExcessiveTilt = 4,
    MotorFailure = 5,
    ImbalancedPropeller = 6,    // detected from accelerometer vibration
    Other = 255,
};

struct FlightSupervisorMotorState {
    double current_a{0.0};
    bool current_valid{false};
    double speed_rad_s{0.0};
    double voltage_v{0.0};
    bool voltage_valid{false};

    // The previous control step's normalized thrust command [0, 1], before
    // conversion to the plant input or any simulated motor fault. Initially zero.
    double command{0.0};
};

// One unaveraged accelerometer sample in body FRD, in m/s^2 including gravity.
struct FlightSupervisorAccelSample {
    std::uint64_t time_usec{0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    std::array<bool, 3> clipped{};  // same axes as EkfImuInput::accel_clipping
};

struct FlightSupervisorInput {
    // Simulation time. It never goes back between two resets.
    std::uint64_t time_usec{0};

    bool armed{false};
    bool in_air{false};

    RequestedFlightMode requested_mode{RequestedFlightMode::Automatic};
    bool manual_control_available{true};

    // The estimate after the EKF update of this step, also when its position is not valid.
    EkfEstimatedState estimate{};

    // Raw motor telemetry in control allocation order. Zero count when there
    // are no allocated motors. The supervisor owns all thresholds and timing.
    std::size_t motor_count{0};
    std::array<FlightSupervisorMotorState, kMaxActuatorCount> motors{};

    // New samples since the previous call, oldest first; valid only during update().
    const FlightSupervisorAccelSample* accel_samples{nullptr};
    std::size_t accel_sample_count{0};
};

struct FlightSupervisorOutput {
    ActiveFlightMode active_mode{ActiveFlightMode::Normal};
    FlightModeReason reason{FlightModeReason::None};

    // The supervisor found a problem but left the mode as it was.
    bool warning{false};

    // The autopilot's own name of the mode, for logs only: the caller decides nothing from it.
    // Never nullptr; valid while the supervisor lives.
    const char* native_mode{""};
};

/**
 * Watches the flight and decides the flight mode, the autopilot's way.
 *
 * - update() is called once per control step, after the EKF update and before the controllers.
 *   The implementation thins the calls to the autopilot's own rate with time_usec.
 * - Thresholds, waiting times and counters belong to the implementation.
 * - It decides the mode only. The caller makes the targets and detects the touchdown.
 * - Values of the EKF that EkfEstimatedState does not carry stay inside the adapter: the
 *   implementation takes them from its own EKF.
 */
class IFlightSupervisor {
public:
    virtual ~IFlightSupervisor() = default;

    virtual void reset() = 0;

    virtual FlightSupervisorOutput update(const FlightSupervisorInput& input) = 0;
};

}  // namespace hakoniwa::drone::control_adapter
