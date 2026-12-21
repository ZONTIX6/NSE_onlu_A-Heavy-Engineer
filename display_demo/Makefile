# Invoke from repository root: make -f display_demo/Makefile
BUILD := build/display_demo
TARGET := $(BUILD)/st7796s_demo
CROSS := $(if $(GCC_PATH),$(GCC_PATH)/)arm-none-eabi-
CC := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
SIZE := $(CROSS)size

HAL := Drivers/STM32F4xx_HAL_Driver
ARCH := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
FLAGS := -DSTM32F427xx -DUSE_HAL_DRIVER -ICore/Inc -I$(HAL)/Inc \
         -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include
CFLAGS := $(ARCH) -std=c99 -Os -g -Wall -Wextra -ffunction-sections -fdata-sections
HAL_MODULES := hal hal_cortex hal_gpio hal_rcc hal_spi
C_SOURCES := display_demo/main.c display_demo/st7796s.c Core/Src/system_stm32f4xx.c \
             $(addprefix $(HAL)/Src/stm32f4xx_,$(addsuffix .c,$(HAL_MODULES)))
OBJECTS := $(addprefix $(BUILD)/,$(notdir $(C_SOURCES:.c=.o))) $(BUILD)/startup_stm32f427xx.o
LINKER := STM32F427IIHx_FLASH.ld
vpath %.c $(sort $(dir $(C_SOURCES)))

.PHONY: all
all: $(TARGET).hex

$(BUILD):
ifeq ($(OS),Windows_NT)
	@if not exist "$(subst /,\,$@)" mkdir "$(subst /,\,$@)"
else
	@mkdir -p "$@"
endif

$(BUILD)/main.o: display_demo/main.c display_demo/Makefile | $(BUILD)
	"$(CC)" $(CFLAGS) $(FLAGS) -MMD -MP -c "$<" -o "$@"

$(BUILD)/%.o: %.c display_demo/Makefile | $(BUILD)
	"$(CC)" $(CFLAGS) $(FLAGS) -MMD -MP -c "$<" -o "$@"

$(BUILD)/%.o: %.s display_demo/Makefile | $(BUILD)
	"$(CC)" $(ARCH) -c "$<" -o "$@"

$(TARGET).elf: $(OBJECTS) $(LINKER)
	"$(CC)" $(ARCH) -nostartfiles --specs=nano.specs --specs=nosys.specs \
	    -T"$(LINKER)" -Wl,--gc-sections,-Map=$(TARGET).map $(OBJECTS) -o "$@"
	"$(SIZE)" "$@"

$(TARGET).hex: $(TARGET).elf
	"$(OBJCOPY)" -O ihex "$<" "$@"

-include $(OBJECTS:.o=.d)
