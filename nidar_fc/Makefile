# ============================================================================
# Makefile - Builds and flashes the NIDAR Quad-X Flight Controller firmware.
# Uses the native macOS ARM64 RISC-V GCC toolchain to produce two binaries:
#   - build/nidar_fc_flash.bin  (linked at 0x202000 for Flash bootloader mode)
#   - build/nidar_fc_ram.bin    (linked at 0x200000 for direct RAM XMODEM mode)
# Usage: `make` to compile, `make upload` to flash, `make clean` to delete build/.
# ============================================================================

TOOLCHAIN := ../.tools/xpack-riscv-none-elf-gcc-15.2.0-1/bin/riscv-none-elf
CC        := $(TOOLCHAIN)-gcc
OBJCOPY   := $(TOOLCHAIN)-objcopy
SIZE      := $(TOOLCHAIN)-size

PORT      ?= /dev/cu.usbserial-10
UPLOADER  := ../aries_upload.py

# Target VEGA ET1031 ISA: 32-bit integer + multiply/divide (M) + CSR instructions
ARCH_FLAGS := -march=rv32im_zicsr -mabi=ilp32
# -ffunction-sections/-fdata-sections allow the linker to strip unused code
CFLAGS     := $(ARCH_FLAGS) -O2 -Wall -Wextra -ffunction-sections -fdata-sections -Isrc
# Bare-metal link (no OS/libc startup); -Wl,--gc-sections removes dead code
LDFLAGS    := $(ARCH_FLAGS) -nostdlib -nostartfiles -Wl,--gc-sections -Wl,-N
LIBS       := -lgcc  # Software floating-point helpers (ET1031 has no hardware FPU)

SRCS := \
	src/main.c \
	src/drivers/time.c \
	src/drivers/gpio.c \
	src/drivers/uart.c \
	src/drivers/i2c.c \
	src/drivers/pwm.c \
	src/sensors/mpu6050.c \
	src/sensors/bmp280.c \
	src/sensors/gps.c \
	src/sensors/ibus.c \
	src/sensors/sbus.c \
	src/fc/attitude.c \
	src/fc/pid.c \
	src/fc/althold.c \
	src/fc/nav.c \
	src/fc/mixer.c \
	src/mavlink/mavlink.c

ASM := linker/crt0.S

BUILD := build

.PHONY: all clean upload

all: $(BUILD)/nidar_fc_flash.bin $(BUILD)/nidar_fc_ram.bin

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/nidar_fc_flash.elf: $(ASM) $(SRCS) linker/link1.lds | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) -T linker/link1.lds $(ASM) $(SRCS) $(LIBS) -o $@
	$(SIZE) $@

$(BUILD)/nidar_fc_flash.bin: $(BUILD)/nidar_fc_flash.elf
	$(OBJCOPY) -R .rel.dyn -O binary $< $@

$(BUILD)/nidar_fc_ram.elf: $(ASM) $(SRCS) linker/link.lds | $(BUILD)
	$(CC) $(CFLAGS) $(LDFLAGS) -T linker/link.lds $(ASM) $(SRCS) $(LIBS) -o $@
	$(SIZE) $@

$(BUILD)/nidar_fc_ram.bin: $(BUILD)/nidar_fc_ram.elf
	$(OBJCOPY) -R .rel.dyn -O binary $< $@

upload: all
	python3 $(UPLOADER) $(PORT) $(BUILD)/nidar_fc_flash.bin $(BUILD)/nidar_fc_ram.bin 120

clean:
	rm -rf $(BUILD)
