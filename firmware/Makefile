# DangyDrv firmware - AT32F423CBT7
# make BSP=/path/to/AT32F423_Firmware_Library  [CROSS=arm-none-eabi-]
#   make            -> build/dangydrv.elf/.hex/.bin
#   make flash      -> build + flash with OpenOCD (openocd.cfg: ST-Link, target artery)
#   make erase      -> erase the whole flash (including saved parameters)
#   make reset      -> reset MCU
#   make gdbserver  -> run OpenOCD as a GDB server (port 3333)
#   make compdb     -> generate compile_commands.json for clangd (Code-OSS)
#   make rtt        -> reset MCU + open the RTT channel over ST-Link at TCP localhost:9090
#                      (replaces USB-UART: nc localhost 9090, or select "localhost:9090" in the GUI)

BSP    ?= ../../AT32F423_Firmware_Library
CROSS  ?= arm-none-eabi-
CC      = $(CROSS)gcc
OBJCOPY = $(CROSS)objcopy
SIZE    = $(CROSS)size
BUILD   = build
TARGET  = dangydrv

DRV = $(BSP)/libraries/drivers
DEV = $(BSP)/libraries/cmsis/cm4/device_support
CORE= $(BSP)/libraries/cmsis/cm4/core_support

SRC = src/main.c \
      $(wildcard src/core/*.c) \
      $(wildcard src/comm/*.c) \
      src/board/hal_at32.c \
      bsp_cfg/at32f423_clock.c \
      $(DEV)/system_at32f423.c \
      $(DRV)/src/at32f423_adc.c  $(DRV)/src/at32f423_can.c   $(DRV)/src/at32f423_crm.c \
      $(DRV)/src/at32f423_dma.c  $(DRV)/src/at32f423_exint.c $(DRV)/src/at32f423_flash.c \
      $(DRV)/src/at32f423_gpio.c $(DRV)/src/at32f423_misc.c  $(DRV)/src/at32f423_scfg.c \
      $(DRV)/src/at32f423_tmr.c  $(DRV)/src/at32f423_usart.c $(DRV)/src/at32f423_wdt.c \
      $(DRV)/src/at32f423_pwc.c

ASM = $(DEV)/startup/gcc/startup_at32f423.s
LD  = ld/DangyDrv_AT32F423xB.ld

INC = -Iinc -Ibsp_cfg -I$(DRV)/inc -I$(DEV) -I$(CORE)
DEF = -DAT32F423CBT7 -DUSE_STDPERIPH_DRIVER

MCU    = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS = $(MCU) $(DEF) $(INC) -O2 -g3 -std=gnu11 -Wall -Wextra -Wno-unused-parameter \
         -ffunction-sections -fdata-sections -fsingle-precision-constant -MMD -MP
LDFLAGS= $(MCU) -T$(LD) -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map \
         --specs=nano.specs --specs=nosys.specs -u _printf_float -lm

OBJ = $(addprefix $(BUILD)/,$(notdir $(SRC:.c=.o))) $(BUILD)/startup_at32f423.o
VPATH = $(sort $(dir $(SRC) $(ASM)))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin
	$(SIZE) $(BUILD)/$(TARGET).elf

$(BUILD):
	mkdir -p $@

$(BUILD)/%.o: %.c | $(BUILD)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/startup_at32f423.o: $(ASM) | $(BUILD)
	$(CC) $(MCU) -x assembler-with-cpp -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJ) $(LD)
	$(CC) $(OBJ) $(LDFLAGS) -o $@

$(BUILD)/$(TARGET).hex: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

OPENOCD ?= openocd
OOCD_CFG ?= openocd.cfg

flash: $(BUILD)/$(TARGET).elf
	$(OPENOCD) -f $(OOCD_CFG) -c "program $< verify reset exit"

erase:
	$(OPENOCD) -f $(OOCD_CFG) -c "init; reset halt; artery mass_erase 0; exit"

reset:
	$(OPENOCD) -f $(OOCD_CFG) -c "init; reset run; exit"

gdbserver:
	$(OPENOCD) -f $(OOCD_CFG)

RTT_PORT ?= 9090
rtt:
	$(OPENOCD) -f $(OOCD_CFG) -c "init" -c "reset run" -c "sleep 500" \
	  -c 'rtt setup 0x20000000 0xC000 "SEGGER RTT"' -c "rtt start" \
	  -c "rtt polling_interval 5" -c "rtt server start $(RTT_PORT) 0"

compdb:
	@echo "[" > compile_commands.json
	@$(foreach f,$(filter %.c,$(SRC)),echo '{"directory":"$(CURDIR)","file":"$(abspath $(f))","command":"$(CC) $(CFLAGS) -c $(abspath $(f))"},' >> compile_commands.json;)
	@sed -i '$$ s/,$$//' compile_commands.json
	@echo "]" >> compile_commands.json
	@echo "compile_commands.json: $(words $(filter %.c,$(SRC))) files"

-include $(OBJ:.o=.d)

clean:
	rm -rf $(BUILD)

.PHONY: all clean flash erase reset gdbserver compdb rtt
