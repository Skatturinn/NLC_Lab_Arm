# ============================================================================
# NLC Lab Arm - ESP32 IMU firmware
#
#   make compile       build src/imu_firmware.cpp (native ESP-IDF, no Arduino) -> build/native/*.bin
#   make flash         compile + flash the native firmware
#   make compile-ino   build src/ESP32_3IMU.ino (Arduino)                      -> build/ino/*.bin
#   make flash-ino     compile + flash the Arduino sketch
#   make imu_monitor   compile + run the live arm/wrist/base IMU view on the Jetson (Ctrl+C to quit)
#   make imu_diag      test ONE BNO055 wired to GPIO25(SDA)/GPIO26(SCL); `make flash` to go back
#   make port          show which serial port is the ESP32 (read-only, opens nothing)
#   make clear-faults  forget saved bad IMU channels (also: make remove-faults); reboots the ESP32
#   make clean         delete build/
#
# Override:  make flash PORT=/dev/ttyUSB1   or   make flash ESP32_USB_ID=1a86:55d4
# Only flash, flash-ino and clear-faults touch hardware, and never the arm's port.
# ============================================================================

# ---- Toolchain: everything comes from the arduino-cli esp32 core already installed
ESP_PKG     ?= $(HOME)/.arduino15/packages/esp32
CORE_DIR    := $(lastword $(sort $(wildcard $(ESP_PKG)/hardware/esp32/*)))
SDK         := $(lastword $(sort $(wildcard $(ESP_PKG)/tools/esp32-libs/*)))
XTENSA_BIN  := $(lastword $(sort $(wildcard $(ESP_PKG)/tools/esp-x32/*)))/bin
ESPTOOL     := $(lastword $(sort $(wildcard $(ESP_PKG)/tools/esptool_py/*)))/esptool
GEN_PART    := python3 $(CORE_DIR)/tools/gen_esp32part.py
ARDUINO_CLI ?= $(shell command -v arduino-cli 2>/dev/null || echo $(HOME)/bin/arduino-cli)

# ---- Board: "ESP32 Dev Module" settings (same as the Arduino build)
FQBN        ?= esp32:esp32:esp32
CHIP        := esp32
FLASH_MODE  := dio
FLASH_FREQ  := 40m
FLASH_SIZE  := 4MB
MEM_TYPE    := dio_qspi
PARTITIONS  := $(CORE_DIR)/tools/partitions/default.csv
BOOT_APP0   := $(CORE_DIR)/tools/partitions/boot_app0.bin
UPLOAD_BAUD ?= 921600

# ---- Port safety: USB vendor:product IDs (see `make port`).
# The ESP32 board has a CP2102 bridge; the myCobot arm has a CH340.
# Flashing refuses anything matching ARM_USB_ID, even with PORT= given by hand.
ESP32_USB_ID ?= 10c4:ea60
ARM_USB_ID   ?= 1a86:7523

SRC_DIR   := src
BUILD_DIR := build

# ---- Native build (src/imu_firmware.cpp)
NATIVE_SRC  := $(SRC_DIR)/imu_firmware.cpp
NATIVE_DIR  := $(BUILD_DIR)/native
NATIVE_NAME := imu_firmware
NATIVE_OBJ  := $(NATIVE_DIR)/$(NATIVE_NAME).o
NATIVE_ELF  := $(NATIVE_DIR)/$(NATIVE_NAME).elf
NATIVE_BIN  := $(NATIVE_DIR)/$(NATIVE_NAME).bin
NATIVE_BOOT := $(NATIVE_DIR)/bootloader.bin
NATIVE_PART := $(NATIVE_DIR)/partitions.bin

XCXX := $(XTENSA_BIN)/xtensa-esp32-elf-g++
NATIVE_CPPFLAGS := @$(SDK)/flags/defines -iprefix $(SDK)/include/ @$(SDK)/flags/includes \
                   -I$(SDK)/$(MEM_TYPE)/include
NATIVE_CXXFLAGS := @$(SDK)/flags/cpp_flags -Os -Wall -Wextra -MMD -MP
NATIVE_LDFLAGS  := -Wl,--Map=$(NATIVE_DIR)/$(NATIVE_NAME).map -L$(SDK)/lib -L$(SDK)/ld \
                   -L$(SDK)/$(MEM_TYPE) @$(SDK)/flags/ld_flags @$(SDK)/flags/ld_scripts

# ---- Arduino build (src/*.ino, compiled from a copy so src/ stays untouched)
INO_SRC    := $(firstword $(wildcard $(SRC_DIR)/*.ino))
INO_NAME   := $(basename $(notdir $(INO_SRC)))
INO_SKETCH := $(BUILD_DIR)/ino/sketch/$(INO_NAME)
INO_DIR    := $(BUILD_DIR)/ino/bin
INO_BIN    := $(INO_DIR)/$(INO_NAME).ino.bin

# Prints "<vid>:<pid> /dev/ttyXXX" for every USB serial port, from sysfs only.
define LIST_USB_TTYS
for t in /sys/class/tty/ttyUSB* /sys/class/tty/ttyACM*; do \
  [ -e "$$t/device" ] || continue; \
  d=$$(readlink -f "$$t/device"); \
  while [ "$$d" != "/" ] && [ ! -f "$$d/idVendor" ]; do d=$$(dirname "$$d"); done; \
  [ -f "$$d/idVendor" ] && echo "$$(cat $$d/idVendor):$$(cat $$d/idProduct) /dev/$$(basename $$t)"; \
done
endef

# Sets $$port to the ESP32's port, or exits. Used by both flash targets.
define SELECT_PORT
if [ -n "$(PORT)" ]; then port="$(PORT)"; \
else \
  matches=$$($(LIST_USB_TTYS) | awk '$$1=="$(ESP32_USB_ID)"{print $$2}'); \
  n=$$(echo "$$matches" | grep -c . || true); \
  if [ "$$n" -eq 0 ]; then \
    echo "Error: the ESP32 isn't connected (no USB device $(ESP32_USB_ID)). Plug its USB in and try again."; \
    exit 1; fi; \
  if [ "$$n" -gt 1 ]; then \
    echo "Error: found $$n devices with USB ID $(ESP32_USB_ID). Run 'make port', then pass PORT=/dev/ttyUSBx."; \
    exit 1; fi; \
  port=$$matches; \
fi; \
id=$$($(LIST_USB_TTYS) | awk -v p="$$(readlink -f $$port)" '$$2==p{print $$1}'); \
if [ "$$id" = "$(ARM_USB_ID)" ]; then \
  echo "Refusing: $$port is the arm ($(ARM_USB_ID)), not the ESP32."; exit 1; fi; \
if fuser -s "$$port" 2>/dev/null; then \
  echo "Refusing: $$port is in use (a robot program running?). Stop it first."; exit 1; fi
endef

.PHONY: help compile flash compile-ino flash-ino port clean clear-faults remove-faults imu_monitor monitor imu_diag compile-diag

help:
	@sed -n '2,15p' Makefile | sed 's/^# \{0,1\}//'

# ============================ native (.cpp) ==================================
compile: $(NATIVE_BIN) $(NATIVE_BOOT) $(NATIVE_PART)
	@ls -l $(NATIVE_DIR)/*.bin | awk '{print "  " $$5 " bytes  " $$9}'

$(NATIVE_OBJ): $(NATIVE_SRC) Makefile | $(NATIVE_DIR)
	$(XCXX) $(NATIVE_CPPFLAGS) $(NATIVE_CXXFLAGS) -c $< -o $@

$(NATIVE_ELF): $(NATIVE_OBJ)
	$(XCXX) $(NATIVE_LDFLAGS) -Wl,--start-group $^ @$(SDK)/flags/ld_libs -Wl,--end-group -Wl,-EL -o $@

$(NATIVE_BIN): $(NATIVE_ELF)
	$(ESPTOOL) --chip $(CHIP) elf2image --flash-mode $(FLASH_MODE) --flash-freq $(FLASH_FREQ) \
		--flash-size $(FLASH_SIZE) --elf-sha256-offset 0xb0 -o $@ $<

$(NATIVE_BOOT): | $(NATIVE_DIR)
	$(ESPTOOL) --chip $(CHIP) elf2image --flash-mode $(FLASH_MODE) --flash-freq $(FLASH_FREQ) \
		--flash-size $(FLASH_SIZE) -o $@ $(SDK)/bin/bootloader_$(FLASH_MODE)_$(FLASH_FREQ).elf

$(NATIVE_PART): $(PARTITIONS) | $(NATIVE_DIR)
	$(GEN_PART) -q $< $@

$(NATIVE_DIR):
	@mkdir -p $@

flash: compile
	@set -e; $(SELECT_PORT); \
	echo "Flashing $(NATIVE_NAME) (native) to $$port (USB $$id)..."; \
	$(ESPTOOL) --chip $(CHIP) --port "$$port" --baud $(UPLOAD_BAUD) \
		--before default-reset --after hard-reset write-flash -z \
		--flash-mode keep --flash-freq keep --flash-size keep \
		0x1000 $(NATIVE_BOOT) 0x8000 $(NATIVE_PART) 0xe000 $(BOOT_APP0) 0x10000 $(NATIVE_BIN)

# ============================ BNO055 diagnostic =============================
# src/imu_diag.cpp: tests one BNO055 wired straight to GPIO 25 (SDA) / 26 (SCL),
# prints a text report at 115200 baud. Replaces the IMU firmware until `make flash`.
DIAG_SRC  := $(SRC_DIR)/imu_diag.cpp
DIAG_DIR  := $(BUILD_DIR)/diag
DIAG_OBJ  := $(DIAG_DIR)/imu_diag.o
DIAG_ELF  := $(DIAG_DIR)/imu_diag.elf
DIAG_BIN  := $(DIAG_DIR)/imu_diag.bin
DIAG_SECONDS ?= 40

compile-diag: $(DIAG_BIN) $(NATIVE_BOOT) $(NATIVE_PART)
	@ls -l $(DIAG_BIN) | awk '{print "  " $$5 " bytes  " $$9}'

$(DIAG_OBJ): $(DIAG_SRC) Makefile
	@mkdir -p $(DIAG_DIR)
	$(XCXX) $(NATIVE_CPPFLAGS) $(NATIVE_CXXFLAGS) -c $< -o $@

$(DIAG_ELF): $(DIAG_OBJ)
	$(XCXX) $(subst $(NATIVE_NAME).map,imu_diag.map,$(subst $(NATIVE_DIR),$(DIAG_DIR),$(NATIVE_LDFLAGS))) \
		-Wl,--start-group $^ @$(SDK)/flags/ld_libs -Wl,--end-group -Wl,-EL -o $@

$(DIAG_BIN): $(DIAG_ELF)
	$(ESPTOOL) --chip $(CHIP) elf2image --flash-mode $(FLASH_MODE) --flash-freq $(FLASH_FREQ) \
		--flash-size $(FLASH_SIZE) --elf-sha256-offset 0xb0 -o $@ $<

imu_diag: compile-diag
	@set -e; $(SELECT_PORT); \
	echo "Flashing the BNO055 diagnostic to $$port (USB $$id)..."; \
	$(ESPTOOL) --chip $(CHIP) --port "$$port" --baud $(UPLOAD_BAUD) \
		--before default-reset --after hard-reset write-flash -z \
		--flash-mode keep --flash-freq keep --flash-size keep \
		0x1000 $(NATIVE_BOOT) 0x8000 $(NATIVE_PART) 0xe000 $(BOOT_APP0) 0x10000 $(DIAG_BIN) >/dev/null; \
	echo "Reading the report for $(DIAG_SECONDS) s (it repeats every 15 s)..."; \
	stty -F "$$port" 9600; stty -F "$$port" 115200 raw -echo -hupcl; \
	timeout $(DIAG_SECONDS) cat "$$port" | tr -d '\000' || true; \
	echo; echo "Done. Run 'make flash' to put the normal IMU firmware back."

# ============================ Arduino (.ino) =================================
compile-ino: $(INO_BIN)
	@ls -l $(INO_DIR)/*.bin | awk '{print "  " $$5 " bytes  " $$9}'

$(INO_BIN): $(INO_SRC) Makefile
	@if [ -z "$(INO_SRC)" ]; then echo "No .ino found in $(SRC_DIR)/"; exit 1; fi
	@mkdir -p $(INO_SKETCH) $(INO_DIR)
	@cp $(INO_SRC) $(INO_SKETCH)/
	$(ARDUINO_CLI) compile --fqbn $(FQBN) --build-path $(BUILD_DIR)/ino/cache \
		--output-dir $(INO_DIR) $(INO_SKETCH)

flash-ino: compile-ino
	@set -e; $(SELECT_PORT); \
	echo "Flashing $(INO_NAME) (Arduino) to $$port (USB $$id)..."; \
	$(ARDUINO_CLI) upload --fqbn $(FQBN) -p "$$port" --input-dir $(INO_DIR) \
		--board-options UploadSpeed=$(UPLOAD_BAUD)

# ============================ Jetson-side IMU monitor ========================
# Reads the stream through shared/arm/ImuSensor.hpp (what RobotInterface uses).
# Only opens the ESP32's port. ARGS=<seconds> prints plain lines for that long.
MONITOR_SRC := tools/imu_monitor.cpp
MONITOR_BIN := $(BUILD_DIR)/host/imu_monitor
SHARED_ARM  := ../shared/arm

$(MONITOR_BIN): $(MONITOR_SRC) $(SHARED_ARM)/ImuSensor.hpp
	@mkdir -p $(dir $@)
	g++ -std=c++17 -O2 -Wall -Wextra -isystem $(SHARED_ARM) $< -o $@ -pthread

imu_monitor: $(MONITOR_BIN)
	@set -e; $(SELECT_PORT); exec ./$(MONITOR_BIN) "$$port" $(ARGS)

monitor: imu_monitor  # old name

# ============================ utilities ======================================
# The native firmware remembers (in NVS, 0x9000-0xDFFF in default.csv) an IMU
# channel that dragged the bus low, and skips it. This forgets it.
clear-faults:
	@set -e; $(SELECT_PORT); \
	echo "Clearing saved IMU faults on $$port (USB $$id)..."; \
	$(ESPTOOL) --chip $(CHIP) --port "$$port" --baud $(UPLOAD_BAUD) \
		--before default-reset --after hard-reset erase-region 0x9000 0x5000
	@echo "Faults cleared. The ESP32 rebooted and will try every IMU channel again."

remove-faults: clear-faults

port:
	@echo "USB serial devices (vid:pid  port):"
	@$(LIST_USB_TTYS) | while read id p; do \
		tag=""; [ "$$id" = "$(ESP32_USB_ID)" ] && tag="  <- ESP32"; \
		[ "$$id" = "$(ARM_USB_ID)" ] && tag="  <- arm (never flashed)"; \
		echo "  $$id  $$p$$tag"; done

clean:
	rm -rf $(BUILD_DIR)

-include $(NATIVE_OBJ:.o=.d)
