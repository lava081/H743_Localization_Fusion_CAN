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
include_directories(stubs ../Core/Inc ${APP}/runtime ${APP}/protocol ${APP}/protocol/nanopb ${APP}/config ${APP}/fusion
                    ${APP}/drivers/zed_f9p ${APP}/drivers/yb_mra02 ${CMAKE_CURRENT_SOURCE_DIR}/support/legacy_can
                    ${APP}/drivers/wheel_speed)
add_compile_definitions(PB_BUFFER_ONLY)
add_library(h743_google_protobuf STATIC ${APP}/protocol/wire_pb_codec.c ${APP}/protocol/h743.pb.c
  ${APP}/protocol/nanopb/pb_common.c ${APP}/protocol/nanopb/pb_encode.c ${APP}/protocol/nanopb/pb_decode.c)
function(host_test name)
  add_executable(${name} ${ARGN})
  if(name MATCHES "^test_manual_heading")
    target_compile_definitions(${name} PRIVATE FUSION_MANUAL_HEADING_ENABLE=1)
  else()
    # General regressions exercise the uncalibrated generic installation;
    # dedicated targets below exercise the deployed temporary compensation.
    target_compile_definitions(${name} PRIVATE FUSION_MANUAL_HEADING_ENABLE=0)
  endif()
  target_link_libraries(${name} PRIVATE m h743_google_protobuf)
  add_test(NAME ${name} COMMAND ${name})
endfunction()
host_test(test_runtime test_runtime.c ${APP}/runtime/runtime_budget.c)
host_test(test_gnss_b_uart_baud test_gnss_b_uart_baud.c ${APP}/runtime/gnss_b_uart_baud.c)
host_test(test_wire_v3 test_wire_v3.c ${APP}/protocol/wire_v3.c)
host_test(test_telemetry test_telemetry.c ${APP}/runtime/heading_text.c ${APP}/runtime/pps_time.c ${APP}/runtime/runtime_budget.c ${APP}/runtime/navigation_text.c ${APP}/runtime/localization_text.c ${APP}/fusion/fusion_output.c)
host_test(test_gnss test_gnss.c ${APP}/drivers/zed_f9p/zed_f9p.c)
host_test(test_fusion test_fusion.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
host_test(test_static_stability test_static_stability.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
host_test(test_fusion_ccw test_fusion.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_fusion_ccw PRIVATE FUSION_IMU_YAW_TO_COMPASS_SIGN=-1 FUSION_GYRO_YAW_TO_COMPASS_SIGN=1)
host_test(test_sensors test_sensors.c ${APP}/drivers/yb_mra02/yb_mra02.c
  ${APP}/drivers/wheel_speed/wheel_speed_manager.c ${CMAKE_CURRENT_SOURCE_DIR}/support/legacy_can/vehicle_can_state.c
  ${CMAKE_CURRENT_SOURCE_DIR}/support/legacy_can/chassis_can.c)
host_test(test_physical_wheel test_physical_wheel.c ${APP}/drivers/wheel_speed/physical_wheel_speed.c)
target_compile_definitions(test_physical_wheel PRIVATE WHEEL_SPEED_HOST_TEST)

host_test(test_debug test_debug.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_debug PRIVATE FUSION_FAULT_INJECTION_ENABLE=1)
host_test(test_fusion_debug test_fusion.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_fusion_debug PRIVATE FUSION_FAULT_INJECTION_ENABLE=1)

host_test(test_navigation_replay test_navigation_replay.c ${APP}/drivers/zed_f9p/zed_f9p.c
  ${APP}/drivers/yb_mra02/yb_mra02.c ${APP}/drivers/wheel_speed/wheel_speed_manager.c
  ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c
  ${APP}/runtime/localization_text.c ${APP}/runtime/fusion_debug.c)

host_test(test_adaptive_navigation test_adaptive_navigation.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)

host_test(test_adaptive_navigation_ccw test_adaptive_navigation.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_adaptive_navigation_ccw PRIVATE FUSION_IMU_YAW_TO_COMPASS_SIGN=-1 FUSION_GYRO_YAW_TO_COMPASS_SIGN=1)

host_test(test_manual_heading test_manual_heading.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
host_test(test_manual_heading_ccw test_manual_heading.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_manual_heading_ccw PRIVATE FUSION_IMU_YAW_TO_COMPASS_SIGN=-1 FUSION_GYRO_YAW_TO_COMPASS_SIGN=1)

# Optional sparse field-capture adapter, driven explicitly by the tool below.
add_executable(replay_heading_capture replay_heading_capture.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c
  ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
target_link_libraries(replay_heading_capture PRIVATE m)

host_test(test_wheel_distance test_wheel_distance.c ${APP}/drivers/wheel_speed/physical_wheel_speed.c
  ${APP}/drivers/wheel_speed/wheel_speed_manager.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c
  ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c
  ${APP}/runtime/localization_text.c ${APP}/runtime/fusion_debug.c)
target_compile_definitions(test_wheel_distance PRIVATE WHEEL_SPEED_HOST_TEST)
add_test(NAME test_wheel_profile COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test_wheel_profile.py)

host_test(test_gyro_calibration test_gyro_calibration.c ${APP}/fusion/fusion_gyro_calibration.c)

host_test(test_pps_time test_pps_time.c ${APP}/runtime/pps_time.c)

host_test(test_binary_telemetry test_binary_telemetry.c ${APP}/runtime/telemetry_v3.c ${APP}/runtime/wire_session.c ${APP}/protocol/wire_v3.c ${APP}/drivers/yb_mra02/yb_mra02.c)
host_test(test_mcu_time_ref test_mcu_time_ref.c ${APP}/runtime/mcu_time_ref.c ${APP}/protocol/wire_v3.c ${APP}/runtime/telemetry_v3.c)
host_test(test_fusion_timing test_fusion_timing.c ${APP}/fusion/fusion_timing.c)
host_test(test_gnss_time_decode test_gnss_time_decode.c ${APP}/runtime/telemetry_v3.c ${APP}/runtime/gnss_time_decode.c ${APP}/runtime/mcu_time_ref.c ${APP}/protocol/wire_v3.c ${APP}/drivers/zed_f9p/zed_f9p.c)
host_test(test_delayed_navigation test_delayed_navigation.c ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)
host_test(test_gnss_time_config test_gnss_time_config.c ${APP}/runtime/gnss_time_config.c)

host_test(test_time_queue test_time_queue.c ${APP}/runtime/runtime_budget.c ${APP}/runtime/mcu_time_ref.c ${APP}/runtime/wire_session.c ${APP}/protocol/wire_v3.c)

host_test(test_probe_v3 test_probe_v3.c ${APP}/runtime/wire_session.c ${APP}/protocol/wire_v3.c)

host_test(test_gnss_correction_relay test_gnss_correction_relay.c ${APP}/runtime/gnss_correction_relay.c ${APP}/runtime/gnss_readonly_audit.c ${APP}/runtime/gnss_time_config.c)

host_test(test_gnss_tx_guard test_gnss_tx_guard.c ${APP}/runtime/gnss_tx_guard.c ${APP}/runtime/gnss_correction_relay.c ${APP}/runtime/gnss_readonly_audit.c ${APP}/runtime/gnss_time_config.c)

host_test(test_host_relay_wire test_host_relay_wire.c ${APP}/runtime/gnss_relay_wire.c ${APP}/runtime/gnss_correction_relay.c ${APP}/runtime/gnss_readonly_audit.c ${APP}/runtime/wire_session.c ${APP}/runtime/runtime_budget.c ${APP}/protocol/wire_v3.c)

# Compile the actual startup RNG state machine; only its MMIO/tick port is mocked.
host_test(test_boot_nonce test_boot_nonce.c ../Core/Src/boot_nonce.c)
target_compile_definitions(test_boot_nonce PRIVATE BOOT_NONCE_HOST_TEST)
target_include_directories(test_boot_nonce BEFORE PRIVATE boot_nonce_stubs)

# Exercise repository HAL functions verbatim with a mocked DMA/MMIO boundary.
set(RX_GENERATED ${CMAKE_CURRENT_BINARY_DIR}/uart_rx_generated)
add_custom_command(OUTPUT ${RX_GENERATED}/production_uart_rx.inc ${RX_GENERATED}/production_rx_adapter.inc
  COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/extract_uart_rx_hal.py
    --uart ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    --main ${CMAKE_CURRENT_SOURCE_DIR}/../Core/Src/main.c --output ${RX_GENERATED}
  DEPENDS extract_uart_rx_hal.py ../Core/Src/main.c ../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c)
host_test(test_uart_rx_recovery test_uart_rx_recovery.c ${APP}/runtime/uart_rx_recovery.c ${APP}/runtime/gnss_b_uart_baud.c
  ${RX_GENERATED}/production_uart_rx.inc ${RX_GENERATED}/production_rx_adapter.inc)
target_include_directories(test_uart_rx_recovery PRIVATE uart_rx_stubs ${RX_GENERATED})
# HAL MMIO addresses are 32 bits on target; host DMA mock never dereferences them.
target_compile_options(test_uart_rx_recovery PRIVATE -Wno-pointer-to-int-cast)

host_test(test_gnss_epoch_confirmation test_gnss_epoch_confirmation.c
  ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c
  ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c
  ${APP}/runtime/fusion_debug.c)

host_test(test_tx_generation test_tx_generation.c ${APP}/runtime/runtime_budget.c
  ${APP}/runtime/runtime_tx_generation.c ${APP}/protocol/wire_v3.c)
host_test(test_tx_clock_order test_tx_clock_order.c ${APP}/runtime/runtime_budget.c
  ${APP}/runtime/runtime_tx_generation.c ${APP}/runtime/telemetry_v3.c ${APP}/runtime/wire_session.c ${APP}/protocol/wire_v3.c
  ${APP}/fusion/fusion_pipeline.c ${APP}/fusion/fusion_timing.c ${APP}/fusion/fusion_gyro_calibration.c
  ${APP}/fusion/fusion_aiding.c ${APP}/fusion/fusion_dr.c ${APP}/fusion/fusion_output.c ${APP}/runtime/fusion_debug.c)

host_test(test_gnss_readonly_audit test_gnss_readonly_audit.c ${APP}/runtime/gnss_readonly_audit.c)
host_test(test_tx_schedule test_tx_schedule.c ${APP}/runtime/runtime_budget.c
  ${APP}/runtime/runtime_tx_generation.c ${APP}/protocol/wire_v3.c)

set(DMA_RX_GENERATED ${CMAKE_CURRENT_BINARY_DIR}/dma_rx_generated)
add_custom_command(OUTPUT ${DMA_RX_GENERATED}/production_dma_rx_observation.inc
  COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/extract_dma_rx_observation.py
    ${CMAKE_CURRENT_SOURCE_DIR}/../Core/Src/main.c ${DMA_RX_GENERATED}/production_dma_rx_observation.inc
  DEPENDS extract_dma_rx_observation.py ../Core/Src/main.c)
host_test(test_dma_rx_boundary test_dma_rx_boundary.c ${APP}/runtime/runtime_budget.c
  ${DMA_RX_GENERATED}/production_dma_rx_observation.inc)
target_include_directories(test_dma_rx_boundary PRIVATE ${DMA_RX_GENERATED})

# Exercise actual host relay framing/admission with the deployed1KiB ring as
# well as the legacy256B geometry retained by the original regression target.
host_test(test_host_relay_wire_1k test_host_relay_wire.c ${APP}/runtime/gnss_relay_wire.c
  ${APP}/runtime/gnss_correction_relay.c ${APP}/runtime/gnss_readonly_audit.c ${APP}/runtime/wire_session.c
  ${APP}/runtime/runtime_budget.c ${APP}/protocol/wire_v3.c)
target_compile_definitions(test_host_relay_wire_1k PRIVATE HOST_RX_TEST_CAPACITY=RUNTIME_UART_RX_DMA_BYTES)

host_test(test_gnss_b_rover_init test_gnss_b_rover_init.c ${APP}/runtime/gnss_b_rover_init.c)

host_test(test_app_boot_enter test_app_boot_enter.c ${APP}/runtime/app_boot_enter.c ${APP}/protocol/wire_v3.c)

host_test(test_bootloader test_bootloader.c ../Bootloader/boot_core.c ../Bootloader/boot_protocol.c)

host_test(test_boot_maintenance_rx test_boot_maintenance_rx.c ${APP}/runtime/boot_maintenance_rx.c
  ${APP}/runtime/app_boot_enter.c ${APP}/protocol/wire_v3.c)

host_test(test_boot_cycle_clock test_boot_cycle_clock.c)
target_compile_definitions(test_boot_cycle_clock PRIVATE BOOT_CYCLE_CLOCK_HOST_TEST)

# Actual HAL DMA/UART missing-TC abort chain and fixed B NVIC adapter.
set(ABORT_GENERATED ${CMAKE_CURRENT_BINARY_DIR}/dma_abort_generated)
add_custom_command(OUTPUT ${ABORT_GENERATED}/production_dma_abort.inc ${ABORT_GENERATED}/production_uart_abort.inc ${ABORT_GENERATED}/production_b_abort_poll.inc
  COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/extract_uart_rx_hal.py
    --uart ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    --dma ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
    --main ${CMAKE_CURRENT_SOURCE_DIR}/../Core/Src/main.c --output ${ABORT_GENERATED}
  DEPENDS extract_uart_rx_hal.py ../Core/Src/main.c
    ../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    ../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c)
host_test(test_uart_dma_abort_poll test_uart_dma_abort_poll.c
  ${ABORT_GENERATED}/production_dma_abort.inc ${ABORT_GENERATED}/production_uart_abort.inc ${ABORT_GENERATED}/production_b_abort_poll.inc)
target_include_directories(test_uart_dma_abort_poll PRIVATE uart_rx_stubs ${ABORT_GENERATED})
target_compile_options(test_uart_dma_abort_poll PRIVATE -Wno-pointer-compare)

set(CLOCK_GENERATED ${CMAKE_CURRENT_BINARY_DIR}/uart_clock_generated)
add_custom_command(OUTPUT ${CLOCK_GENERATED}/production_uart_clock_macro.inc ${CLOCK_GENERATED}/production_b_uart_clock.inc
  COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/extract_uart_clock_hal.py
    --main ${CMAKE_CURRENT_SOURCE_DIR}/../Core/Src/main.c
    --uart ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    --uart-ex ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Inc/stm32h7xx_hal_uart_ex.h
    --rcc-ex ${CMAKE_CURRENT_SOURCE_DIR}/../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
    --output ${CLOCK_GENERATED}
  DEPENDS extract_uart_clock_hal.py ../Core/Src/main.c
    ../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    ../Drivers/STM32H7xx_HAL_Driver/Inc/stm32h7xx_hal_uart.h
    ../Drivers/STM32H7xx_HAL_Driver/Inc/stm32h7xx_hal_uart_ex.h
    ../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c)
host_test(test_gnss_b_uart_clock test_gnss_b_uart_clock.c
  ${CLOCK_GENERATED}/production_uart_clock_macro.inc ${CLOCK_GENERATED}/production_b_uart_clock.inc)
target_include_directories(test_gnss_b_uart_clock PRIVATE uart_rx_stubs ${CLOCK_GENERATED})

add_test(NAME test_collector_sources COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test_collector_sources.py)
