# Reads the ESP32 IMU stream for a few seconds WITHOUT resetting it. Prints MSG lines and, per slot,
# packet count, zero-quaternion count, last quaternion norm and last calibration (sys/gyro/accel/mag).
import serial, struct, time, sys
NAMES = ["ARM", "WRIST", "BASE", "FOREARM"]; N = 4; SZ = 2 + 4 + 57 * N + 1
p = serial.Serial("/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0", 500000, timeout=0.1)
end = time.time() + float(sys.argv[1] if len(sys.argv) > 1 else 3); buf = b""
while time.time() < end: buf += p.read(8192)
p.close()
for line in buf.split(b"\n"):
    if line.startswith(b"MSG,"): print(line.decode(errors="replace").strip()[:200])
pk = 0; zero = [0] * N; last = [None] * N; i = 0; bad = 0
while i + SZ <= len(buf):
    if buf[i] == 0xAA and buf[i + 1] == 0xBB:
        f = buf[i:i + SZ]; c = 0
        for b in f[2:SZ - 1]: c ^= b
        if c != f[-1]: bad += 1; i += 1; continue
        pk += 1
        for s in range(N):
            o = 6 + 57 * s; q = struct.unpack_from("<4d", f, o); cal = f[o + 56]
            n = sum(x * x for x in q) ** 0.5
            if n < 0.5: zero[s] += 1
            last[s] = (n, cal)
        i += SZ
    else: i += 1
print(f"{pk} good packets, {bad} bad checksums")
for s in range(N):
    if last[s]: n, c = last[s]; print(f"{NAMES[s]:8s} zero packets {zero[s]:4d}  last |q| {n:.3f}  calib {c>>6}/{(c>>4)&3}/{(c>>2)&3}/{c&3}")
