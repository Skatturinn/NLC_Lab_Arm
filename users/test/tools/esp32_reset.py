# Reboots the IMU ESP32 (RTS pulse, which also resets every BNO055 and its calibration) and prints its boot messages.
# Touches only the ESP32 (CP2102) port, never the arm.
import serial, time
p = serial.Serial("/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0", 500000, timeout=0.1)
p.dtr = False; p.rts = True; time.sleep(0.1); p.rts = False
end = time.time() + 8; buf = b""
while time.time() < end:
    buf += p.read(4096)
for line in buf.split(b"\n"):
    if line.startswith(b"MSG,"): print(line.decode(errors="replace").strip())
p.close()
