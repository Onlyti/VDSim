add_executable(vdsim_integration_tests
    test_bicycle_steady_state.cpp
    test_aero_elements.cpp
    test_aero_ride_51.cpp
    test_step_steer_sweep.cpp
    test_accel_brake.cpp
    test_weight_transfer.cpp
    test_seven_dof.cpp
    test_fourteen_dof.cpp
    test_channel_modeling.cpp
    test_control_dispatch.cpp
    test_lugre_tire.cpp
    test_stunt.cpp
    test_l5_driving.cpp
    test_l5_strut_validation.cpp
    test_l5_dae_pitch.cpp
    test_l5_reaction.cpp
    test_l5_rack_travel.cpp
    test_l5_wheel_gyro.cpp
    test_l5_hardpoint_output.cpp
    test_toe_geometry_52b.cpp
    test_cg_height_ref.cpp
    test_terrain_l5.cpp
    test_belt_transient.cpp
    test_belt_validation.cpp
    test_iso_baseline.cpp
    test_effective_rolling_radius.cpp
    test_camber_migration.cpp
    test_tire_inversion.cpp
    test_tire_frame.cpp
    test_drivetrain_v2.cpp
    test_user_modules.cpp
    test_module_plugin.cpp
    test_multi_vehicle.cpp
    test_vla_plant.cpp
    test_per_axle_tire.cpp
    test_per_wheel_tire.cpp
    test_low_speed_t3.cpp
    test_d0_flat_contact_baseline.cpp
    test_contact_frame_dynamics.cpp
    test_d2_grade_bank.cpp
    test_module_fault.cpp
    test_reverse_slip.cpp
    test_module_reset_keep.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../cosim/scene_loader.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../cosim/world_scenario.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../parity/test_chrono_pac02_parity.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../parity/test_chrono_kc_parity.cpp
)

target_include_directories(vdsim_integration_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../cosim
    ${CMAKE_CURRENT_SOURCE_DIR}/../support
    ${CMAKE_SOURCE_DIR}/core/src)   # internal L5 hooks (work order 52)

target_compile_definitions(vdsim_integration_tests PRIVATE
    VDSIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    VDSIM_TEST_MODULES_DIR="${CMAKE_BINARY_DIR}/test_modules")

# The module-plugin test dlopens the sample plugin .so built by the examples CMake.
add_dependencies(vdsim_integration_tests custom_brake_module)

target_link_libraries(vdsim_integration_tests PRIVATE
    vdsim::core
    GTest::gtest
    GTest::gtest_main
)

gtest_discover_tests(vdsim_integration_tests)

# Label `slow_debug` for the pull-request Debug jobs (list: cmake/slow_debug_labels.cmake).
# Appended after gtest_discover_tests so it is included once the test names exist.
set_property(DIRECTORY APPEND PROPERTY TEST_INCLUDE_FILES
    ${CMAKE_SOURCE_DIR}/cmake/slow_debug_labels.cmake)

# Work order 44 E4: C++ reference trajectories of the L5 model built directly,
# compared bit for bit by tests/scripts/test_level_parse.py (ctest level_parse).
add_executable(vdsim_l5_ref_dump l5_ref_dump.cpp)
target_link_libraries(vdsim_l5_ref_dump PRIVATE vdsim::core)

# Label `known_failure` (stated gates the code does not meet in a release) is excluded
# by the validation preset and CI. L5Reaction.R2_* returned to the release verdict in
# 0.8.2 (work order 47). They stay runnable (`ctest -L known_failure`) and fail visibly;
# when the cause is fixed the test moves back into vdsim_integration_tests.
# L5HardpointKnownFailure.K4FiveLinkPrescribedSweep returned to the release verdict
# (L5HardpointOutput.K4LinkLengthsPrescribedSweep) with the exact five-link driven pose
# (work order 52b); the executable stays for future information items.
# L5WheelGyro.V3_SkidpadRollMomentStrut returned to the release verdict with the strut
# mount couple repair (work order 57 C).
add_executable(vdsim_known_failure_tests test_l5_hardpoint_output.cpp test_l5_wheel_gyro.cpp)
target_include_directories(vdsim_known_failure_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../support
    ${CMAKE_SOURCE_DIR}/core/src)   # internal L5 hooks (work order 52)
target_compile_definitions(vdsim_known_failure_tests PRIVATE
    VDSIM_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    VDSIM_KNOWN_FAILURE_TESTS)
target_link_libraries(vdsim_known_failure_tests PRIVATE
    vdsim::core
    GTest::gtest
    GTest::gtest_main
)
foreach(_kf IN ITEMS)
    add_test(NAME ${_kf} COMMAND vdsim_known_failure_tests --gtest_filter=${_kf})
    set_tests_properties(${_kf} PROPERTIES LABELS known_failure)
endforeach()
