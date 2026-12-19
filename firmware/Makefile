# Command-line build for ShieldTuner (same sources and flags as the STM32CubeIDE project).
#   make            -> build/shieldtuner.elf, .hex and .bin
#   make clean

TARGET  := shieldtuner
BUILD   := build
PREFIX  ?= arm-none-eabi-
CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

MCU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard

DEFS := -DUSE_HAL_DRIVER -DSTM32L452xx

INCS := -ICore/Inc \
        -IDrivers/STM32L4xx_HAL_Driver/Inc \
        -IDrivers/STM32L4xx_HAL_Driver/Inc/Legacy \
        -IDrivers/CMSIS/Device/ST/STM32L4xx/Include \
        -IDrivers/CMSIS/Include \
        -IDrivers/CMSIS/DSP/Include

C_SRCS   := $(wildcard Core/Src/*.c) $(wildcard Drivers/STM32L4xx_HAL_Driver/Src/*.c)
ASM_SRCS := Core/Startup/startup_stm32l452retx.s

CFLAGS  := $(MCU) $(DEFS) $(INCS) -std=gnu11 -Os -g3 -Wall \
           -ffunction-sections -fdata-sections -fstack-usage -MMD -MP
ASFLAGS := $(MCU) -x assembler-with-cpp -g3
LDFLAGS := $(MCU) -TSTM32L452RETX_FLASH.ld --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -Wl,--print-memory-usage \
           -LDrivers/CMSIS/DSP/Lib/GCC
LIBS    := -larm_cortexM4lf_math -lc -lm

OBJS := $(addprefix $(BUILD)/,$(C_SRCS:.c=.o) $(ASM_SRCS:.s=.o))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) $(LIBS) -o $@
	$(SIZE) $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)

.PHONY: all clean
