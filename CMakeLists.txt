cmake_minimum_required(VERSION 3.16)

project(hakoniwa_drone_control_adapter LANGUAGES CXX)

add_library(hakoniwa_drone_control_adapter INTERFACE)

option(
    HAKO_ENABLE_GOTO_SPEED_LIMIT
    "Expose the per-command goto horizontal speed limit"
    OFF
)

if(HAKO_ENABLE_GOTO_SPEED_LIMIT)
    target_compile_definitions(hakoniwa_drone_control_adapter
        INTERFACE HAKO_ENABLE_GOTO_SPEED_LIMIT)
endif()

option(
    HAKO_ENABLE_SENSOR_MODEL_V2
    "Pass the barometer pressure and temperature to the EKF adapter (sensor model v2)"
    OFF
)

if(HAKO_ENABLE_SENSOR_MODEL_V2)
    target_compile_definitions(hakoniwa_drone_control_adapter
        INTERFACE HAKO_ENABLE_SENSOR_MODEL_V2)
endif()

option(
    HAKO_ENABLE_GYRO_SAMPLE_INPUT
    "Pass timestamped gyro samples and rotor speeds to rate control"
    OFF
)

if(HAKO_ENABLE_GYRO_SAMPLE_INPUT)
    target_compile_definitions(hakoniwa_drone_control_adapter
        INTERFACE HAKO_ENABLE_GYRO_SAMPLE_INPUT)
endif()

target_include_directories(hakoniwa_drone_control_adapter
    INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(hakoniwa_drone_control_adapter
    INTERFACE
        cxx_std_17
)

option(
    HAKONIWA_DRONE_CONTROL_ADAPTER_BUILD_TESTS
    "Build standalone control-adapter contract tests"
    OFF
)

if(HAKONIWA_DRONE_CONTROL_ADAPTER_BUILD_TESTS)
    enable_testing()

    add_executable(
        control_allocation_input_contract_test
        test/control_allocation_input_contract.cpp
    )
    target_link_libraries(
        control_allocation_input_contract_test
        PRIVATE
            hakoniwa_drone_control_adapter
    )

    add_test(
        NAME control_allocation_input_contract
        COMMAND control_allocation_input_contract_test
    )

    add_executable(sensor_data_type_contract_test test/sensor_data_type_contract.cpp)
    target_link_libraries(sensor_data_type_contract_test PRIVATE hakoniwa_drone_control_adapter)
    add_test(NAME sensor_data_type_contract COMMAND sensor_data_type_contract_test)

    add_executable(flight_phase_contract_test test/flight_phase_contract.cpp)
    target_link_libraries(flight_phase_contract_test PRIVATE hakoniwa_drone_control_adapter)
    add_test(NAME flight_phase_contract COMMAND flight_phase_contract_test)

    add_executable(flight_supervisor_contract_test test/flight_supervisor_contract.cpp)
    target_link_libraries(flight_supervisor_contract_test PRIVATE hakoniwa_drone_control_adapter)
    add_test(NAME flight_supervisor_contract COMMAND flight_supervisor_contract_test)
endif()
