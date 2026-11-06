FIRMWARE ?= app-a
PROJECT := H743_Localization_Fusion_CAN_Final
LINKER_SCRIPT := Linker/STM32H743IITX_FLASH.ld
IMAGE_SLOT := A
# BUILD is an output root, not a variant suffix. Put explicit configurations
# under it (for example BUILD=build/firmware or BUILD=build/validation).
# Host tests remain in $(BUILD)/host and $(BUILD)/host-sanitize. This keeps
# normal, sanitizer and firmware outputs out of parallel build-* directories.
BUILD ?= build
# Explicit build-time source; empty keeps the standalone/test geometry default.
WHEEL_PROFILE ?=
ifneq ($(strip $(WHEEL_PROFILE)),)
ifeq ($(FIRMWARE),app-a)
WHEEL_HEADER := $(BUILD)/generated/wheel_profile.h
WHEEL_DEFS := -include $(WHEEL_HEADER)
endif
endif
# Set TOOLBIN to a toolchain bin directory, or resolve ARM GCC through PATH.
TOOLBIN ?=
CROSS_COMPILE ?= arm-none-eabi-
TOOL_PREFIX := $(if $(TOOLBIN),$(TOOLBIN)/,)$(CROSS_COMPILE)
CC := $(TOOL_PREFIX)gcc
OBJCOPY := $(TOOL_PREFIX)objcopy
SIZE := $(TOOL_PREFIX)size
CPU := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
BUILD_ID ?= h743-collector-slots-v1-20261105
DEFS := -DSTM32H743xx -DUSE_HAL_DRIVER -DUSE_USB_FS -DPB_BUFFER_ONLY -DFUSION_BUILD_ID='"$(BUILD_ID)"' $(EXTRA_DEFS) $(WHEEL_DEFS)
INCS := -IBootloader -ICore/Inc -IApp/runtime -IApp/protocol -IApp/protocol/nanopb -IApp/config -IApp/drivers/yb_mra02 -IApp/drivers/rs485_auto -IApp/drivers/zed_f9p -IApp/drivers/wheel_speed -IApp/drivers/usb_cdc -IApp/fusion -IApp/simulation -IApp/diagnostics \
 -IDrivers/STM32H7xx_HAL_Driver/Inc -IDrivers/STM32H7xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32H7xx/Include -IDrivers/CMSIS/Include \
 -IMiddlewares/ST/STM32_USB_Device_Library/Core/Inc -IMiddlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
CFLAGS := $(CPU) $(DEFS) $(INCS) -std=gnu11 -O2 -g3 -ffunction-sections -fdata-sections -Wall -Wextra -Werror -Wno-unused-parameter -MMD -MP
LDFLAGS = $(CPU) -T$(LINKER_SCRIPT) --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(PROJECT).map -lm
CORE_SRC := Core/Src/boot_nonce.c Core/Src/pps_pa15.c Core/Src/main.c Core/Src/navigation_protocol.c Core/Src/stm32h7xx_hal_msp.c Core/Src/stm32h7xx_it.c Core/Src/system_stm32h7xx.c Core/Src/syscalls.c Core/Src/usbd_conf.c Core/Src/usbd_desc.c Core/Src/usbd_cdc_interface.c
APP_SRC := $(wildcard App/runtime/*.c App/protocol/*.c App/protocol/nanopb/*.c App/drivers/*/*.c App/fusion/*.c App/localization/*.c App/simulation/*.c App/diagnostics/*.c)
# Historical CAN wheel/fusion consumers remain available to offline CMake tests.
# They are not production collector inputs and must not configure PB8/PB9/FDCAN.
APP_SRC := $(filter-out App/drivers/wheel_speed/wheel_speed_manager.c App/fusion/fusion_pipeline.c App/simulation/simulation.c App/diagnostics/fault_manager.c,$(APP_SRC))
HAL_SRC := Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_iwdg.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usb.c
USB_SRC := Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
SRC := $(CORE_SRC) $(APP_SRC) $(HAL_SRC) $(USB_SRC) Bootloader/boot_request.c
ifeq ($(FIRMWARE),bootloader)
PROJECT := H743_Bootloader
LINKER_SCRIPT := Linker/STM32H743IITX_BOOT.ld
IMAGE_SLOT :=
SRC := Bootloader/boot_main.c Bootloader/boot_core.c Bootloader/boot_protocol.c Bootloader/boot_request.c Core/Src/system_stm32h7xx.c Core/Src/boot_nonce.c
else ifeq ($(FIRMWARE),app-b)
PROJECT := H743_APP_B
LINKER_SCRIPT := Linker/STM32H743IITX_APP_B.ld
IMAGE_SLOT := B
APP_B_SRC ?= AppB/main.c
SRC := $(APP_B_SRC) Core/Src/system_stm32h7xx.c Core/Src/boot_nonce.c Bootloader/boot_request.c App/runtime/app_boot_enter.c App/protocol/wire_v3.c App/protocol/wire_pb_codec.c App/protocol/h743.pb.c App/protocol/nanopb/pb_common.c App/protocol/nanopb/pb_encode.c App/protocol/nanopb/pb_decode.c
else ifneq ($(FIRMWARE),app-a)
$(error FIRMWARE must be app-a, app-b or bootloader)
endif
OBJ := $(addprefix $(BUILD)/,$(SRC:.c=.o)) $(BUILD)/Startup/startup_stm32h743xx.o
all: $(BUILD)/$(PROJECT).elf $(BUILD)/$(PROJECT).hex $(BUILD)/$(PROJECT).bin
ifneq ($(IMAGE_SLOT),)
all: $(BUILD)/$(PROJECT).image.json
$(BUILD)/$(PROJECT).image.json: $(BUILD)/$(PROJECT).bin tools/h743/h743_boot_cli.py
	python3 tools/h743/h743_boot_cli.py package --slot $(IMAGE_SLOT) --image "$<" --output "$@"
endif
.PHONY: bootloader app-a app-b factory
bootloader app-a app-b:
	$(MAKE) FIRMWARE=$@ BUILD=$(BUILD)/$@ all
factory: bootloader app-a
	python3 tools/h743/build_factory_image.py --boot "$(BUILD)/bootloader/H743_Bootloader.bin" --app-a "$(BUILD)/app-a/H743_Localization_Fusion_CAN_Final.bin" --output "$(BUILD)/factory.bin"
$(BUILD)/$(PROJECT).elf: $(OBJ) $(LINKER_SCRIPT)
	$(CC) $(OBJ) $(LDFLAGS) -o $@
	$(SIZE) $@
$(BUILD)/$(PROJECT).hex: $(BUILD)/$(PROJECT).elf
	$(OBJCOPY) -O ihex $< $@
$(BUILD)/$(PROJECT).bin: $(BUILD)/$(PROJECT).elf Makefile
	$(OBJCOPY) -O binary --gap-fill 0xff $< $@
$(BUILD)/%.o: %.c
	@mkdir -p "$(dir $@)"
	$(CC) $(CFLAGS) -c $< -o $@
$(BUILD)/Startup/startup_stm32h743xx.o: Startup/startup_stm32h743xx.s
	@mkdir -p "$(dir $@)"
	$(CC) $(CPU) -x assembler-with-cpp -c $< -o $@
clean:
	$(RM) -r "$(BUILD)"
-include $(OBJ:.o=.d)

.PHONY: all clean test test-sanitize
test:
	cmake -S tests -B "$(BUILD)/host" -DCMAKE_BUILD_TYPE=Debug
	cmake --build "$(BUILD)/host" -j2
	ctest --test-dir "$(BUILD)/host" --output-on-failure
test-sanitize:
	cmake -S tests -B "$(BUILD)/host-sanitize" -DCMAKE_BUILD_TYPE=Debug -DENABLE_SANITIZERS=ON
	cmake --build "$(BUILD)/host-sanitize" -j2
	ctest --test-dir "$(BUILD)/host-sanitize" --output-on-failure

.PHONY: FORCE
FORCE:
$(BUILD)/.build-id: FORCE
	@mkdir -p "$(BUILD)"
	@printf '%s\n' '$(BUILD_ID)' > "$@.tmp"
	@if ! cmp -s "$@.tmp" "$@"; then mv "$@.tmp" "$@"; else rm "$@.tmp"; fi
$(BUILD)/Core/Src/main.o: $(BUILD)/.build-id

ifneq ($(strip $(WHEEL_PROFILE)),)
ifeq ($(FIRMWARE),app-a)
$(WHEEL_HEADER): FORCE tools/generate_wheel_config.py
	python3 tools/generate_wheel_config.py --profile "$(WHEEL_PROFILE)" --output "$@" > /dev/null
$(OBJ): $(WHEEL_HEADER)
endif
endif
