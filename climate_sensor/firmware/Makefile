# Command-line build of the firmware for the NUCLEO-F767ZI.
#
#   make            build the firmware
#   make flash      write it to the board with STM32CubeProgrammer

PREFIX  ?= arm-none-eabi-
CC      := $(PREFIX)gcc
PROGRAMMER ?= STM32_Programmer_CLI

BUILD := build
ELF   := $(BUILD)/sensor_node.elf
T     := third_party

OUR_SOURCES := $(wildcard core/*.c app/*.c)
SOURCES := $(OUR_SOURCES) $(wildcard startup/*.c) \
           $(wildcard $(T)/lwip/src/core/*.c $(T)/lwip/src/core/ipv4/*.c) \
           $(T)/lwip/src/api/tcpip.c $(T)/lwip/src/netif/ethernet.c $(T)/lwip/port/sys_arch.c \
           $(wildcard $(T)/freertos/*.c) $(T)/freertos/portable/GCC/ARM_CM7/r0p1/port.c \
           $(T)/freertos/portable/MemMang/heap_4.c \
           $(wildcard $(T)/hal/Src/*.c) $(T)/lan8742/lan8742.c $(T)/sht3x/sht3x.c
OBJECTS := $(SOURCES:%.c=$(BUILD)/%.o) $(BUILD)/startup/startup_stm32f767zitx.o

CPU    := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard
CFLAGS := $(CPU) -std=gnu11 -O2 -g3 -Wall -ffunction-sections -fdata-sections --specs=nano.specs \
          -MMD -MP -DUSE_HAL_DRIVER -DSTM32F767xx \
          -Iconfig -Icore -Iapp -I$(T)/lwip/src/include -I$(T)/lwip/port \
          -I$(T)/freertos/include -I$(T)/freertos/portable/GCC/ARM_CM7/r0p1 \
          -I$(T)/hal/Inc -I$(T)/hal/Inc/Legacy -I$(T)/cmsis/Device/ST/STM32F7xx/Include \
          -I$(T)/cmsis/Include -I$(T)/lan8742 -I$(T)/sht3x
LDFLAGS := $(CPU) -Tstartup/STM32F767ZITX_FLASH.ld --specs=nosys.specs --specs=nano.specs \
           -Wl,--gc-sections -static

.PHONY: all flash clean

all: $(ELF)

$(ELF): $(OBJECTS)
	$(CC) $(LDFLAGS) $^ -o $@
	$(PREFIX)size $@

$(OUR_SOURCES:%.c=$(BUILD)/%.o): CFLAGS += -Wextra

$(BUILD)/%.o: %.c
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(@D)
	$(CC) $(CPU) -x assembler-with-cpp -c $< -o $@

flash: $(ELF)
	$(PROGRAMMER) -c port=SWD -w $(ELF) -v -rst

clean:
	rm -rf $(BUILD)

-include $(OBJECTS:.o=.d)
