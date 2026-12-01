MSPM0_SDK_INSTALL_DIR ?= C:/Users/lenovo/ti/mspm0_sdk_sparse
TICLANG_ARMCOMPILER ?= D:/CCS/ccs/tools/compiler/ti-cgt-armllvm_5.1.1.LTS
SYSCONFIG_TOOL ?= D:/CCS/ccs/utils/sysconfig_1.29.1/sysconfig_cli.bat
SYSCONFIG_DEVICE ?= MSPM0G3507
SYSCONFIG_PACKAGE ?= LQFP-64(PM)

CC      = "$(TICLANG_ARMCOMPILER)/bin/tiarmclang"
LNK     = "$(TICLANG_ARMCOMPILER)/bin/tiarmclang"
OBJCOPY = "$(TICLANG_ARMCOMPILER)/bin/tiarmobjcopy"

NAME = mspm0g3507_chassis
BUILD = build

SOURCES = \
    src/main.c \
    src/board.c \
    src/motor.c \
    src/line_sensor.c \
    src/imu.c \
    src/link.c \
    src/oled.c \
    src/track.c \
    generated/ti_msp_dl_config.c \
    ticlang/startup_mspm0g350x_ticlang.c

OBJECTS = $(addprefix $(BUILD)/,$(SOURCES:.c=.obj))
SYSCFG_STAMP = $(BUILD)/.syscfg.stamp

CFLAGS = \
    -Iinclude \
    -Igenerated \
    -D__MSPM0G3507__ \
    -O2 \
    -gdwarf-3 \
    -I"$(MSPM0_SDK_INSTALL_DIR)/source/third_party/CMSIS/Core/Include" \
    -I"$(MSPM0_SDK_INSTALL_DIR)/source" \
    -mcpu=cortex-m0plus \
    -march=thumbv6m \
    -mfloat-abi=soft \
    -mthumb \
    -Wall

LFLAGS = \
    "-l$(MSPM0_SDK_INSTALL_DIR)/source/ti/driverlib/lib/ticlang/m0p/mspm0g1x0x_g3x0x/driverlib.a" \
    -L"$(MSPM0_SDK_INSTALL_DIR)/source" \
    ticlang/mspm0g3507.cmd \
    "-Wl,-m,$(BUILD)/$(NAME).map" \
    -Wl,--rom_model \
    -Wl,--warn_sections \
    "-L$(TICLANG_ARMCOMPILER)/lib" \
    -llibc.a

all: $(BUILD)/$(NAME).out $(BUILD)/$(NAME).hex $(BUILD)/$(NAME).bin

$(BUILD):
	@if not exist "$(subst /,\,$@)" mkdir "$(subst /,\,$@)"

$(BUILD)/src $(BUILD)/generated $(BUILD)/ticlang: | $(BUILD)
	@if not exist "$(subst /,\,$@)" mkdir "$(subst /,\,$@)"

$(SYSCFG_STAMP): board.syscfg | $(BUILD)
	@echo Generating board configuration
	@$(SYSCONFIG_TOOL) --compiler ticlang \
	    --product "$(MSPM0_SDK_INSTALL_DIR)/.metadata/product.json" \
	    --device "$(SYSCONFIG_DEVICE)" \
	    --package "$(SYSCONFIG_PACKAGE)" \
	    --output generated board.syscfg
	@cmd /c "type nul > $(subst /,\,$@)"

$(BUILD)/src/%.obj: src/%.c $(SYSCFG_STAMP) | $(BUILD)/src
	@echo Building $<
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/generated/ti_msp_dl_config.obj: generated/ti_msp_dl_config.c $(SYSCFG_STAMP) | $(BUILD)/generated
	@echo Building $<
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/ticlang/%.obj: ticlang/%.c | $(BUILD)/ticlang
	@echo Building $<
	@$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/$(NAME).out: $(OBJECTS)
	@echo Linking $@
	@$(LNK) -Wl,-u,_c_int00 $(OBJECTS) $(LFLAGS) -o $@
	@echo Built $@

$(BUILD)/$(NAME).hex: $(BUILD)/$(NAME).out
	@$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(NAME).bin: $(BUILD)/$(NAME).out
	@$(OBJCOPY) -O binary $< $@

clean:
	@if exist "$(subst /,\,$(BUILD))" rmdir /s /q "$(subst /,\,$(BUILD))"

.PHONY: all clean
