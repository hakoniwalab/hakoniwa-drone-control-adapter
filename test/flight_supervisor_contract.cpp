#include "hakoniwa/drone/control_adapter/flight_supervisor.hpp"
#include "hakoniwa/drone/control_adapter/adapter_plugin.hpp"
#include "hakoniwa/drone/control_adapter/position_control_3d_backend.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <string_view>

using namespace hakoniwa::drone::control_adapter;

namespace {

// The numbers are written to logs and cross the plugin boundary: they must not change.
static_assert(static_cast<int>(FlightPhase::Normal) == 0);
static_assert(static_cast<int>(FlightPhase::Takeoff) == 1);
static_assert(static_cast<int>(FlightPhase::Landing) == 2);
static_assert(static_cast<int>(FlightPhase::Descend) == 3);
static_assert(static_cast<int>(RequestedFlightMode::Automatic) == 0);
static_assert(static_cast<int>(RequestedFlightMode::ManualPosition) == 1);
static_assert(static_cast<int>(ActiveFlightMode::Normal) == 0);
static_assert(static_cast<int>(ActiveFlightMode::ManualFallback) == 1);
static_assert(static_cast<int>(ActiveFlightMode::Hold) == 2);
static_assert(static_cast<int>(ActiveFlightMode::Land) == 3);
static_assert(static_cast<int>(ActiveFlightMode::Descend) == 4);
static_assert(static_cast<int>(ActiveFlightMode::ReturnHome) == 5);
static_assert(static_cast<int>(ActiveFlightMode::Terminate) == 6);
static_assert(static_cast<int>(FlightModeReason::None) == 0);
static_assert(static_cast<int>(FlightModeReason::PositionInvalid) == 1);
static_assert(static_cast<int>(FlightModeReason::EstimateInconsistent) == 2);
static_assert(static_cast<int>(FlightModeReason::ManualControlLost) == 3);
static_assert(static_cast<int>(FlightModeReason::ExcessiveTilt) == 4);
static_assert(static_cast<int>(FlightModeReason::MotorFailure) == 5);
static_assert(static_cast<int>(FlightModeReason::Other) == 255);
static_assert(static_cast<int>(plugin::BackendKind::FlightSupervisor) == 9);

// An example: descend when the position has been invalid for one second in the air.
class ExampleSupervisor final : public IFlightSupervisor {
public:
    void reset() override { invalid_since_usec_ = 0; invalid_ = false; }

    FlightSupervisorOutput update(const FlightSupervisorInput& input) override
    {
        if (!input.in_air || input.estimate.local_position_valid) {
            reset();
            return {};
        }
        if (!invalid_) {
            invalid_ = true;
            invalid_since_usec_ = input.time_usec;
        }
        if (input.time_usec - invalid_since_usec_ < 1000000U) {
            return {ActiveFlightMode::Normal, FlightModeReason::PositionInvalid, true, "EXAMPLE_NORMAL"};
        }
        return {ActiveFlightMode::Descend, FlightModeReason::PositionInvalid, false, "EXAMPLE_DESCEND"};
    }

private:
    std::uint64_t invalid_since_usec_{0};
    bool invalid_{false};
};

int failures = 0;

void expect(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << message << "\n";
        ++failures;
    }
}

}  // namespace

int main()
{
    const FlightSupervisorOutput output{};
    expect(output.active_mode == ActiveFlightMode::Normal, "active_mode must default to Normal");
    expect(output.reason == FlightModeReason::None, "reason must default to None");
    expect(!output.warning, "warning must default to false");
    expect(output.native_mode != nullptr && std::string_view{output.native_mode}.empty(),
           "native_mode must default to an empty name");

    const FlightSupervisorInput defaults{};
    expect(defaults.requested_mode == RequestedFlightMode::Automatic, "requested_mode must default to Automatic");
    expect(defaults.manual_control_available, "manual control must default to available");
    expect(!defaults.armed && !defaults.in_air, "the vehicle must default to disarmed on the ground");
    expect(defaults.motor_count == 0 && defaults.motors.size() == kMaxActuatorCount,
           "motor telemetry must default to an empty set with actuator capacity");
    for (const auto& motor : defaults.motors) {
        expect(!motor.current_valid && !motor.voltage_valid && motor.command == 0.0,
               "a default motor must start with no telemetry and zero command");
    }

    std::unique_ptr<IFlightSupervisor> supervisor = std::make_unique<ExampleSupervisor>();
    FlightSupervisorInput input{};
    input.armed = true;
    input.in_air = true;
    input.time_usec = 1000000;
    input.estimate.local_position_valid = true;
    expect(supervisor->update(input).active_mode == ActiveFlightMode::Normal, "a valid position keeps Normal");

    input.estimate.local_position_valid = false;
    const auto waiting = supervisor->update(input);
    expect(waiting.active_mode == ActiveFlightMode::Normal && waiting.warning, "the wait must warn in Normal");

    input.time_usec += 1000000;
    const auto descend = supervisor->update(input);
    expect(descend.active_mode == ActiveFlightMode::Descend
               && descend.reason == FlightModeReason::PositionInvalid
               && std::string_view{descend.native_mode} == "EXAMPLE_DESCEND",
           "the mode, its reason and its native name must reach the caller");

    supervisor->reset();
    expect(supervisor->update(input).active_mode == ActiveFlightMode::Normal, "reset must clear the waiting time");

    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
