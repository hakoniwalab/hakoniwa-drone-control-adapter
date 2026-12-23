#pragma once

#include <cstddef>
#include <cstdint>

#include "hakoniwa/drone/control_adapter/allocation_feedback_policy.hpp"
#include "hakoniwa/drone/control_adapter/altitude_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/attitude_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/control_allocation_backend.hpp"
#include "hakoniwa/drone/control_adapter/ekf_adapter.hpp"
#include "hakoniwa/drone/control_adapter/flight_supervisor.hpp"
#include "hakoniwa/drone/control_adapter/horizontal_position_control_backend.hpp"
#include "hakoniwa/drone/control_adapter/position_control_3d_backend.hpp"
#include "hakoniwa/drone/control_adapter/rate_control_backend.hpp"

/**
 * Control adapter plugin: an adapter built as a shared library (.so/.dylib/.dll)
 * that a host loads at run time instead of linking it.
 *
 * The library exports one C function, HAKO_CONTROL_ADAPTER_PLUGIN_ENTRY_V1, that
 * returns the plugin table below. Backends cross the boundary only as the
 * interfaces of this repository; the host and the plugin must be built with the
 * same compiler, C++ standard library and interface revision (the host checks
 * abi_version and interface_revision when it loads the table).
 *
 * Rules for every table function:
 * - no exception crosses the boundary: a failure returns false / nullptr and
 *   writes a message into error (error_size bytes, always NUL-terminated);
 * - an object the plugin creates is destroyed by the plugin (destroy_backend,
 *   destroy_context), never with the host's delete.
 */
namespace hakoniwa::drone::control_adapter::plugin {

/// Version of ControlAdapterPluginV1. A host rejects a table of another version.
inline constexpr std::uint32_t kPluginAbiVersion = 2;

/// Layout revision of the interface headers within the plugin ABI version.
/// A host and a plugin must agree on both the ABI version and interface revision.
/// ABI version 2 adds accelerometer clipping marks to EkfImuInput and
/// the optional accelerometer fault flags to EkfEstimatedState.
/// The flight-phase field and the flight supervisor are part of this revision's standard interface.
/// The sensor model v2 switch adds the barometer pressure and temperature to EkfBaroInput.
/// The gyro sample input switch adds the gyro samples and rotor speeds to RateControlInput.
#if defined(HAKO_ENABLE_GOTO_SPEED_LIMIT) && defined(HAKO_ENABLE_SENSOR_MODEL_V2) && defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance-goto-speed-baro-pressure-gyro-samples";
#elif defined(HAKO_ENABLE_GOTO_SPEED_LIMIT) && defined(HAKO_ENABLE_SENSOR_MODEL_V2)
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance-goto-speed-baro-pressure";
#elif defined(HAKO_ENABLE_GOTO_SPEED_LIMIT) && defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance-goto-speed-gyro-samples";
#elif defined(HAKO_ENABLE_GOTO_SPEED_LIMIT)
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance-goto-speed";
#elif defined(HAKO_ENABLE_SENSOR_MODEL_V2) && defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance-baro-pressure-gyro-samples";
#elif defined(HAKO_ENABLE_SENSOR_MODEL_V2)
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance-baro-pressure";
#elif defined(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance-gyro-samples";
#else
inline constexpr const char* kInterfaceRevision = "2026-12-22.1-flight-phase-supervisor-motor-state-range-min-imbalance";
#endif

enum class BackendKind : std::uint32_t {
    RateControl = 1,               // IRateControlBackend
    AttitudeControl = 2,           // IAttitudeControlBackend
    AltitudeControl = 3,           // IAltitudeControlBackend
    HorizontalPositionControl = 4, // IHorizontalPositionControlBackend
    PositionControl3D = 5,         // IPositionControl3DBackend
    ControlAllocation = 6,         // IControlAllocationBackend
    AllocationFeedbackPolicy = 7,  // IAllocationFeedbackPolicy
    Ekf = 8,                       // IEkfAdapter
    FlightSupervisor = 9,          // IFlightSupervisor (takes the EKF's own values through the context)
};

struct ControlAdapterPluginV1 {
    /// kPluginAbiVersion of the headers the plugin was built with.
    std::uint32_t abi_version;
    /// kInterfaceRevision of the headers the plugin was built with.
    const char* interface_revision;
    /// Short adapter name (logs and contract reports).
    const char* adapter_id;

    /// Reads the adapter's own configuration file and returns its state; every
    /// backend of one vehicle is created from the same context.
    void* (*create_context)(const char* config_path, char* error, std::size_t error_size);
    void (*destroy_context)(void* context);

    /// Applies the host's Hakoniwa controller parameters (the PID_* text, with
    /// tuning overrides) to the adapter's own parameters. Called before the
    /// backends are created.
    bool (*apply_hakoniwa_params)(
        void* context, const char* param_text, char* error, std::size_t error_size);

    /// Creates the backend of one kind, returned as a pointer to that kind's
    /// interface (static_cast to the interface, then to void*). For Ekf,
    /// argument points to the EkfAdapterConfig; otherwise it is nullptr.
    /// A kind the adapter does not provide returns nullptr with an empty error.
    void* (*create_backend)(
        void* context, BackendKind kind, const void* argument, char* error, std::size_t error_size);
    void (*destroy_backend)(BackendKind kind, void* backend);

    /// The adapter's capability declaration (JSON, the contract checker's
    /// capability format). Valid while the context lives.
    const char* (*capabilities_json)(void* context);
};

}  // namespace hakoniwa::drone::control_adapter::plugin

/// The symbol the host looks up; it returns the plugin table (static storage).
#define HAKO_CONTROL_ADAPTER_PLUGIN_ENTRY_V1 "hako_control_adapter_plugin_v1"

extern "C" {
using HakoControlAdapterPluginEntryV1 =
    const hakoniwa::drone::control_adapter::plugin::ControlAdapterPluginV1* (*)();
}
