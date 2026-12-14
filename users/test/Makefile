include ../common.mk

# ---- mobile base (Raspberry Pi on the Jetson's USB-C port) ----
# make pi        : checks the USB link, rebuilds the Pi code (~/MotorTest/fall_2026) and starts the base server
#                  (asks for the Pi's password for sudo). Ctrl-C stops it (the motors stop with it).
# make pi-check  : only checks that the Pi answers and whether the server is running
PI ?= nlc@192.168.55.100
pi-check:
	@ping -c 1 -W 2 192.168.55.100 >/dev/null && echo "Pi reachable over USB-C (192.168.55.100)" || { echo "Pi NOT reachable: USB-C cable / Pi power?"; exit 1; }
	@ls -l /dev/ttyGS0
	@ssh -o BatchMode=yes -o ConnectTimeout=5 $(PI) 'pidof 261214_serial_teleop >/dev/null && echo "base server running" || echo "base server NOT running (make pi)"'
pi: pi-check
	ssh -t $(PI) "cd ~/MotorTest/fall_2026 && make && sudo ./build/261214_serial_teleop /dev/ttyACM0 115200"
.PHONY: pi pi-check
