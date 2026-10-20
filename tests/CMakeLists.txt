cmake_minimum_required(VERSION 3.16)
project(h743_host_tests C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
option(ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
enable_testing()
add_compile_options(-Wall -Wextra -Werror -Wpedantic -UNDEBUG)
if(ENABLE_SANITIZERS)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
set(APP ${CMAKE_CURRENT_SOURCE_DIR}/../App)
include_directories(stubs ../Core/Inc ${APP}/runtime ${APP}/protocol ${APP}/config ${APP}/fusion
                    ${APP}/drivers/zed_f9p ${APP}/drivers/yb_mra02 ${APP}/drivers/chassis_can
                    ${APP}/drivers/wheel_speed)
function(host_test name)
  add_executable(${name} ${ARGN})
  if(name MATCHES "^test_manual_heading")
    target_compile_definitions(${name} PRIVATE FUSION_MANUAL_HEADING_ENABLE=1)
  else()
    # General regressions exercise the uncalibrated generic installation;
    # dedicated targets below exercise the deployed temporary compensation.
    target_compile_definitions(${name} PRIVATE FUSION_MANUAL_HEADING_ENABLE=0)
  endif()
  target_link_libraries(${name} PRIVATE m)
  add_test(NAME ${name} COMMAND ${name})
endfunction()
host_test(test_runtime test_runtime.c ${APP}/runtime/runtime_budget.c)
host_test(test_telemetry test_telemetry.c ${APP}/runtime/runtime_budget.c ${APP}/runtime/navigation_text.c ${APP}/runtime/localization_text.c ${APP}/fusion/fusion_output.c)
host_test(test_gnss test_gnss.c ${APP}/drivers/zed_f9p/zed_f9p.c)
host_test(test_fusion test_fusion.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
host_test(test_static_stability test_static_stability.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
host_test(test_fusion_ccw test_fusion.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_fusion_ccw PRIVATE FUSION_IMU_YAW_TO_COMPASS_SIGN=-1 FUSION_GYRO_YAW_TO_COMPASS_SIGN=1)
host_test(test_sensors test_sensors.c ${APP}/drivers/yb_mra02/yb_mra02.c
  ${APP}/drivers/wheel_speed/wheel_speed_manager.c ${APP}/drivers/chassis_can/vehicle_can_state.c
  ${APP}/drivers/chassis_can/chassis_can.c)
host_test(test_physical_wheel test_physical_wheel.c ${APP}/drivers/wheel_speed/physical_wheel_speed.c)
target_compile_definitions(test_physical_wheel PRIVATE WHEEL_SPEED_HOST_TEST)
host_test(test_soft_uart test_soft_uart.c ../Core/Src/soft_uart_imu2.c)
target_include_directories(test_soft_uart BEFORE PRIVATE soft_uart_stubs)

host_test(test_debug test_debug.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_debug PRIVATE FUSION_FAULT_INJECTION_ENABLE=1)
host_test(test_fusion_debug test_fusion.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_fusion_debug PRIVATE FUSION_FAULT_INJECTION_ENABLE=1)

host_test(test_navigation_replay test_navigation_replay.c ${APP}/drivers/zed_f9p/zed_f9p.c
  ${APP}/drivers/yb_mra02/yb_mra02.c ${APP}/drivers/wheel_speed/wheel_speed_manager.c
  ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c
  ${APP}/runtime/localization_text.c ${APP}/runtime/fusion_debug.c)

host_test(test_adaptive_navigation test_adaptive_navigation.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)

host_test(test_adaptive_navigation_ccw test_adaptive_navigation.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_adaptive_navigation_ccw PRIVATE FUSION_IMU_YAW_TO_COMPASS_SIGN=-1 FUSION_GYRO_YAW_TO_COMPASS_SIGN=1)

host_test(test_manual_heading test_manual_heading.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
host_test(test_manual_heading_ccw test_manual_heading.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_manual_heading_ccw PRIVATE FUSION_IMU_YAW_TO_COMPASS_SIGN=-1 FUSION_GYRO_YAW_TO_COMPASS_SIGN=1)

# Optional sparse field-capture adapter, driven explicitly by the tool below.
add_executable(replay_heading_capture replay_heading_capture.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c
  ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_link_libraries(replay_heading_capture PRIVATE m)

host_test(test_wheel_distance test_wheel_distance.c ${APP}/drivers/wheel_speed/physical_wheel_speed.c
  ${APP}/drivers/wheel_speed/wheel_speed_manager.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_gyro_calibration.c
  ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c
  ${APP}/runtime/localization_text.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_wheel_distance PRIVATE WHEEL_SPEED_HOST_TEST)
add_test(NAME test_wheel_profile COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test_wheel_profile.py)

host_test(test_gyro_calibration test_gyro_calibration.c ${APP}/fusion/fusion_gyro_calibration.c)
