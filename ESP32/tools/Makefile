# Run from tools/:  make imu_monitor   (or just: make)
#                   make clear-faults  (or: make remove-faults)
# Everything is done by ../Makefile, which picks the ESP32 port safely.
MAKEFLAGS += --no-builtin-rules
.PHONY: all imu_monitor clear-faults remove-faults clean

all imu_monitor:
	@$(MAKE) --no-print-directory -C .. imu_monitor

clear-faults remove-faults clean:
	@$(MAKE) --no-print-directory -C .. $@
