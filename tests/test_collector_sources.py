#!/usr/bin/env python3
"""Production collector source closure excludes inactive CAN hardware paths."""
from pathlib import Path
import re
import subprocess

root=Path(__file__).resolve().parents[1]
output=subprocess.run(['make','-rR','-pn','FIRMWARE=app-a','WHEEL_PROFILE=',
                       'BUILD=build/collector-source-contract'],cwd=root,
                      text=True,capture_output=True,check=True).stdout
line=next(x for x in output.splitlines() if x.startswith('SRC := '))
sources=set(line[len('SRC := '):].split())
assert sources
assert not (root/'App/drivers/chassis_can').exists()
assert not (root/'App/config/vehicle_can_config.h').exists()
for path in sources:
    assert '/chassis_can/' not in path and 'hal_fdcan' not in path,path
    assert path not in ('App/fusion/fusion_pipeline.c','App/simulation/simulation.c',
                        'App/diagnostics/fault_manager.c','App/drivers/wheel_speed/wheel_speed_manager.c'),path
for path in ('App/drivers/wheel_speed/physical_wheel_speed.c','App/drivers/yb_mra02/yb_mra02.c',
             'App/drivers/zed_f9p/zed_f9p.c','App/runtime/gnss_b_rover_init.c',
             'App/runtime/gnss_relay_wire.c','App/runtime/gnss_time_config.c',
             'App/runtime/app_boot_enter.c','Bootloader/boot_request.c',
             'Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc.c'):
    assert path in sources,path
# No active source can introduce CAN handles, initialization, MSP or IRQ code.
for path in sources:
    if path.startswith(('Core/','App/')):
        text=(root/path).read_text()
        assert not re.search(r'\b(?:FDCAN_HandleTypeDef|HAL_FDCAN_\w+|chassis_can_\w+|Vehicle_CAN_State_\w+)\b',text),path
conf=(root/'Core/Inc/stm32h7xx_hal_conf.h').read_text()
assert not re.search(r'^\s*#\s*define\s+HAL_FDCAN_MODULE_ENABLED\b',conf,re.M)
assert 'RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_FDCAN' not in (root/'Core/Src/main.c').read_text()
print(f'PASS production source closure: {len(sources)} inputs, ADC/raw IMU/GNSS/time/relay/boot preserved; no CAN driver/HAL/strong IRQ or legacy CAN consumer')
