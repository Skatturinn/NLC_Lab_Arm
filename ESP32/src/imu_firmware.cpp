// imu_firmware.cpp - native ESP-IDF IMU firmware (no Arduino, no Adafruit)
//
// Same job as ESP32_3IMU.ino, plus a 4th IMU. Wire format matches shared/arm/ImuSensor.hpp
// (port_discovery.hpp only looks for the 0xAA 0xBB header):
//   * 4 x BNO055 (I2C 0x28) behind a TCA9548A multiplexer (0x70)
//       ARM = mux ch 6, WRIST = mux ch 5, BASE = mux ch 0, FOREARM = mux ch 2
//       (wrist moved to ch5 on 2026-12-01; forearm IMU, after J3, added 2026-12-09)
//   * packet order ARM, WRIST, BASE, FOREARM (what RobotInterface expects)
//   * one 235-byte binary packet every 20 ms on UART0 (USB) at 500000 baud
//   * NOTE: the .ino still sends the old 3-IMU, 178-byte packet; it no longer matches ImuSensor.hpp
//
// Differences from the .ino:
//   * one 34-byte burst read per IMU (gyro + euler + quat + lin. accel + gravity + calib, 0x14..0x35)
//   * 2026-12-13: the packet's "gravity" slot now carries the GYRO rate [deg/s, sensor frame] instead of the
//     gravity vector (nothing read gravity; same 235-byte layout, so shared/ and other code keep working)
//     instead of 4 separate reads
//   * fixed 20 ms period with vTaskDelayUntil (no drift)
//   * a missing IMU is tried 3 times, then skipped (the .ino hangs forever)
//   * a missing IMU (not found at boot, or 5 failed reads in a row) sends ALL ZEROS in its slot;
//     the working IMUs keep streaming
//
//   * calibration save/restore (fixed 2026-12-13): the line "CALSAVE\n" from the Jetson saves each IMU's
//     calibration offsets (only the parts at level 3) in NVS; every BNO055 setup writes the saved parts back,
//     so the IMUs don't start uncalibrated. If the fusion doesn't start after a restore, the chip is set up again
//     without it. `make clear-faults` erases NVS, which also forgets the saved calibration.
//
// Build / flash:  cd ESP32 && make compile && make flash

#include <cstdint>
#include <cstring>
#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "nvs.h"

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------
constexpr gpio_num_t PIN_SDA   = GPIO_NUM_21;
constexpr gpio_num_t PIN_SCL   = GPIO_NUM_22;
constexpr uint32_t   I2C_HZ    = 100000;   // same as the .ino; BNO055 supports up to 400 kHz
constexpr int        I2C_TIMEOUT_MS = 50;      // per transfer
constexpr int        HOTPLUG_PROBE_TIMEOUT_MS = 3;
constexpr uint32_t   I2C_SCL_WAIT_US = 13000;  // max clock stretch to allow (BNO055 stretches; ~13 ms is the ESP32 limit)

constexpr uint8_t MUX_ADDR = 0x70;         // TCA9548A
constexpr uint8_t BNO_ADDR = 0x28;         // BNO055 (all three, one per mux channel)

constexpr uart_port_t UART_PORT = UART_NUM_0;  // USB-serial bridge
constexpr int         UART_BAUD = 500000;
constexpr uint32_t    PERIOD_MS = 20;          // 50 Hz packets

struct ImuChannel { const char* name; uint8_t mux_channel; };
// Packet slot order = what shared/arm/RobotInterface.hpp expects:
//   sensors[0] = ARM (link 2: J1,J2), sensors[1] = WRIST (link 5: J1..J5),
//   sensors[2] = BASE (mobile base), sensors[3] = FOREARM (link 3: J1..J3).
// New IMUs are appended so the existing slot numbers never change.
constexpr int        NUM_IMUS = 4;
constexpr ImuChannel IMUS[NUM_IMUS] = { {"ARM", 6}, {"WRIST", 5}, {"BASE", 0}, {"FOREARM", 2} };

// ---------------------------------------------------------------------------
// Wire format - must match shared/arm/ImuSensor.hpp byte for byte
// ---------------------------------------------------------------------------
struct __attribute__((packed)) SensorData {
    double  quat[4];      // w, x, y, z
    float   linAcc[3];    // m/s^2
    float   gyro[3];      // deg/s, sensor frame (was the gravity vector until 2026-12-13; same bytes)
    uint8_t calibration;  // [sys:2][gyro:2][accel:2][mag:2]
};

struct __attribute__((packed)) ImuDataPacket {
    uint8_t    header[2];   // 0xAA 0xBB
    uint32_t   timestamp;   // ms since boot
    SensorData sensors[NUM_IMUS];  // 0 = arm, 1 = wrist, 2 = base, 3 = forearm (see IMUS)
    uint8_t    checksum;    // XOR of every byte between header and checksum
};
static_assert(sizeof(SensorData) == 57, "SensorData layout changed");
static_assert(sizeof(ImuDataPacket) == 235, "ImuDataPacket layout changed");

// ---------------------------------------------------------------------------
// BNO055 registers (page 0)
// ---------------------------------------------------------------------------
namespace bno {
constexpr uint8_t CHIP_ID     = 0x00;  // reads 0xA0
constexpr uint8_t PAGE_ID     = 0x07;
constexpr uint8_t DATA_START  = 0x14;  // GYR_DATA_X_LSB .. CALIB_STAT (0x35) = 34 bytes
constexpr uint8_t DATA_LEN    = 34;
constexpr uint8_t OPR_MODE    = 0x3D;
constexpr uint8_t PWR_MODE    = 0x3E;
constexpr uint8_t SYS_TRIGGER = 0x3F;
constexpr uint8_t QUA_DATA    = 0x20;
constexpr uint8_t OFFSET_START = 0x55;  // ACC_OFFSET_X_LSB .. MAG_RADIUS_MSB (0x6A) = 22 bytes, CONFIG mode only
constexpr uint8_t OFFSET_LEN   = 22;    // [0..5] accel  [6..11] mag  [12..17] gyro  [18..19] acc radius  [20..21] mag radius

constexpr uint8_t CHIP_ID_VALUE = 0xA0;
constexpr uint8_t MODE_CONFIG   = 0x00;
constexpr uint8_t MODE_NDOF     = 0x0C;   // accel + gyro + magnetometer (absolute heading)
constexpr uint8_t MODE_IMUPLUS  = 0x08;   // accel + gyro only (relative heading, no magnetometer)
// 2026-12-13: IMUPLUS. In NDOF the uncalibrated magnetometers (servo motors nearby) made headings snap by
// 30-170 deg after boot and by -42 deg mid-run; the encoders on the Jetson hold heading instead.
constexpr uint8_t MODE_ACCGYRO  = 0x05;   // raw accelerometer + gyro, no onboard fusion
// RAW_MODE (test 2026-12-13): chips in ACCGYRO with wider filters; the packet carries raw data instead of the
// fused quaternion: quat = (1,0,0,0) (constant, so the Jetson does not see the IMU as missing),
// linAcc slot = raw accelerometer [m/s^2, incl. gravity], gyro slot = raw gyro [deg/s, no bias removal].
// Set false for the normal IMUPLUS firmware.
constexpr bool    RAW_MODE      = false;
constexpr uint8_t MODE_FUSION   = RAW_MODE ? MODE_ACCGYRO : MODE_IMUPLUS;
constexpr uint8_t ACC_CONFIG    = 0x08;   // page 1: [4:2] bandwidth, [1:0] range
constexpr uint8_t GYR_CONFIG_0  = 0x0A;   // page 1: [5:3] bandwidth, [2:0] range
constexpr uint8_t ACC_CFG_RAW   = (4 << 2) | 1;   // 125 Hz bandwidth, +-4 g   (reset: 62.5 Hz)
constexpr uint8_t GYR_CFG_RAW   = (2 << 3) | 0;   // 116 Hz bandwidth, 2000 dps (reset: 32 Hz)
constexpr uint8_t RAW_START     = 0x08;   // ACC_DATA_X_LSB .. GYR_DATA_Z_MSB (0x19) = 18 bytes (mag unused)
constexpr uint8_t RAW_LEN       = 18;
constexpr uint8_t CALIB_STAT    = 0x35;
constexpr uint8_t TRIG_RESET    = 0x20;
constexpr uint8_t TRIG_EXT_XTAL = 0x80;

constexpr double QUAT_SCALE = 1.0 / 16384.0;  // 1 quaternion unit = 2^14 LSB
constexpr float  ACC_SCALE  = 1.0f / 100.0f;  // 1 m/s^2 = 100 LSB
constexpr float  GYR_SCALE  = 1.0f / 16.0f;   // 1 deg/s = 16 LSB (UNIT_SEL default: dps)
}

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_mux;
static i2c_master_dev_handle_t s_bno;

static esp_err_t s_last_err = ESP_OK;  // last I2C error, for the boot messages

static void delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

static void uart_print(const char* msg) { uart_write_bytes(UART_PORT, msg, strlen(msg)); }

// A NACK or timeout can leave the ESP-IDF I2C driver refusing every later
// transfer (ESP_ERR_INVALID_STATE). Reset the bus after any failure.
static void recover_if_failed() {
    if (s_last_err != ESP_OK) i2c_master_bus_reset(s_bus);
}

static bool select_channel(uint8_t ch) {
    uint8_t mask = 1u << ch;
    s_last_err = i2c_master_transmit(s_mux, &mask, 1, I2C_TIMEOUT_MS);
    recover_if_failed();
    esp_rom_delay_us(500);  // same settle time as the .ino
    return s_last_err == ESP_OK;
}

// Disconnect every mux channel, so only the IMU being talked to is on the bus.
static void deselect_all() {
    uint8_t none = 0x00;
    s_last_err = i2c_master_transmit(s_mux, &none, 1, I2C_TIMEOUT_MS);
    recover_if_failed();
}

static bool bno_write(uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {reg, value};
    s_last_err = i2c_master_transmit(s_bno, buf, 2, I2C_TIMEOUT_MS);
    recover_if_failed();
    return s_last_err == ESP_OK;
}

static bool bno_read(uint8_t reg, uint8_t* out, size_t len) {
    s_last_err = i2c_master_transmit_receive(s_bno, &reg, 1, out, len, I2C_TIMEOUT_MS);
    recover_if_failed();
    return s_last_err == ESP_OK;
}

static int16_t le16(const uint8_t* p) { return static_cast<int16_t>(p[0] | (p[1] << 8)); }

static bool restore_calibration(uint8_t ch);  // below (needs the NVS helpers)

// Same sequence as Adafruit_BNO055::begin() + setExtCrystalUse(true), plus the saved calibration
// offsets written back in CONFIG mode. If the chip will not start its fusion after a restore, it is reset
// and started again without the restore (it then calibrates itself, as before).
// Returns nullptr on success, otherwise the name of the step that failed.
static const char* bno_init(uint8_t ch, bool restore = !bno::RAW_MODE) {
    if (!select_channel(ch)) return "select mux channel";

    uint8_t id = 0;
    // app_main already waited 700 ms for BNO055 power-up (650 ms), and an ESP32
    // reset doesn't reset the IMUs, so a short wait is enough here.
    for (int i = 0; i < 4 && !(bno_read(bno::CHIP_ID, &id, 1) && id == bno::CHIP_ID_VALUE); ++i)
        delay_ms(50);
    if (id != bno::CHIP_ID_VALUE) return "read chip id";

    if (!bno_write(bno::OPR_MODE, bno::MODE_CONFIG))  return "set CONFIG mode";
    delay_ms(30);
    if (!bno_write(bno::SYS_TRIGGER, bno::TRIG_RESET)) return "reset";
    delay_ms(650);  // datasheet: 650 ms from reset to normal mode
    bool back = false;
    for (int i = 0; i < 100 && !back; ++i) {  // wait up to 1 s more
        select_channel(ch);
        back = bno_read(bno::CHIP_ID, &id, 1) && id == bno::CHIP_ID_VALUE;
        if (!back) delay_ms(10);
    }
    if (!back) return "come back after reset";
    delay_ms(50);

    if (!bno_write(bno::PWR_MODE, 0x00))                 return "set normal power";
    delay_ms(10);
    if (!bno_write(bno::PAGE_ID, 0x00))                  return "set page 0";
    if (!bno_write(bno::SYS_TRIGGER, bno::TRIG_EXT_XTAL)) return "enable external crystal";
    delay_ms(10);
    // Wider sensor filters for RAW_MODE: the page-1 writes are refused (SYS_ERR 6 "register map write error",
    // settings read back at the reset values 0x0D / 0x38 = accel 62.5 Hz, gyro 32 Hz), so this is off for now.
    constexpr bool kSetRawFilters = false;
    if (bno::RAW_MODE && kSetRawFilters) {   // sensor filters (page 1, CONFIG mode only).
        // Like the calibration restore: the chip has to run a mode once after its reset, or it won't leave CONFIG.
        if (!bno_write(bno::OPR_MODE, bno::MODE_FUSION))          return "first mode start";
        delay_ms(50);
        if (!bno_write(bno::OPR_MODE, bno::MODE_CONFIG))          return "back to CONFIG";
        delay_ms(25);
        if (!bno_write(bno::PAGE_ID, 0x01))                       return "set page 1";
        delay_ms(20);
        if (!bno_write(bno::ACC_CONFIG, bno::ACC_CFG_RAW))        return "accel config";
        delay_ms(20);
        if (!bno_write(bno::GYR_CONFIG_0, bno::GYR_CFG_RAW))      return "gyro config";
        delay_ms(20);
        if (!bno_write(bno::PAGE_ID, 0x00))                       return "set page 0 again";
        delay_ms(20);
    }
    if (!bno_write(bno::OPR_MODE, bno::MODE_FUSION))      return "set operating mode";
    delay_ms(30);
    if (bno::RAW_MODE) {   // DIAG (raw test): did the mode and the filter settings take?
        uint8_t m = 0xFF, st[2] = {0xFF, 0xFF}, cfg[3] = {};
        bno_read(bno::OPR_MODE, &m, 1); bno_read(0x39, st, 2);
        bno_write(bno::PAGE_ID, 0x01); delay_ms(20); bno_read(bno::ACC_CONFIG, cfg, 3); bno_write(bno::PAGE_ID, 0x00); delay_ms(20);
        char msg[140];
        snprintf(msg, sizeof(msg), "MSG,DIAG: ch%u OPR_MODE 0x%02X SYS_STATUS %u SYS_ERR %u ACC_CFG 0x%02X GYR_CFG0 0x%02X\r\n",
                 ch, m, st[0], st[1], cfg[0], cfg[2]);
        uart_print(msg);
    }
    // Offsets are written like Adafruit setSensorOffsets(): after the fusion has run once, back in CONFIG.
    // (Written straight after the reset, before any fusion start, the chip then stayed in CONFIG: 2026-12-13.)
    bool restored = false;
    if (restore) {
        delay_ms(50);
        if (!bno_write(bno::OPR_MODE, bno::MODE_CONFIG)) return "set CONFIG mode for restore";
        delay_ms(25);
        restored = restore_calibration(ch);
        if (!bno_write(bno::OPR_MODE, bno::MODE_FUSION))  return "set fusion mode after restore";
        delay_ms(30);
    }
    if (restored) {
        // Check the fusion really started: mode reads back and a quaternion appears (2026-12-11 a bad restore
        // left the chip in CONFIG with all-zero quaternions).
        uint8_t m = 0xFF, q[8] = {};
        bool ok = false;
        for (int i = 0; i < 30 && !ok; ++i) {   // up to 600 ms
            delay_ms(20);
            ok = bno_read(bno::OPR_MODE, &m, 1) && (m & 0x0F) == bno::MODE_FUSION &&
                 bno_read(bno::QUA_DATA, q, sizeof(q)) && (q[0] | q[1] | q[2] | q[3] | q[4] | q[5] | q[6] | q[7]) != 0;
        }
        if (!ok) {
            char msg[120];
            snprintf(msg, sizeof(msg), "MSG,CAL: ch%u fusion did not start after restore (mode 0x%02X) - restarting without it\r\n", ch, m);
            uart_print(msg);
            return bno_init(ch, false);
        }
    }
    return nullptr;
}

// One burst read of 0x14..0x35 (gyro, euler, quaternion, linear accel, gravity, temp, calib), decoded into
// the packet layout. Offsets below are from 0x14. In the fusion modes the gyro registers are offset-compensated.
static bool bno_sample(uint8_t ch, SensorData& d) {
    if (bno::RAW_MODE) {
        uint8_t r[bno::RAW_LEN];
        if (!select_channel(ch) || !bno_read(bno::RAW_START, r, sizeof(r))) return false;
        static uint8_t calib[8]; static int n = 0;            // calibration status: one IMU every 20th packet
        if ((n++ % 20) == 0) bno_read(bno::CALIB_STAT, &calib[ch & 7], 1);
        d.quat[0] = 1.0; d.quat[1] = d.quat[2] = d.quat[3] = 0.0;
        for (int i = 0; i < 3; ++i) d.linAcc[i] = le16(r + 0x00 + 2 * i) * bno::ACC_SCALE;   // 0x08 ACC_DATA
        for (int i = 0; i < 3; ++i) d.gyro[i]   = le16(r + 0x0C + 2 * i) * bno::GYR_SCALE;   // 0x14 GYR_DATA
        d.calibration = calib[ch & 7];
        return true;
    }
    uint8_t raw[bno::DATA_LEN];
    if (!select_channel(ch) || !bno_read(bno::DATA_START, raw, sizeof(raw))) return false;

    for (int i = 0; i < 3; ++i) d.gyro[i]    = le16(raw + 0x00 + 2 * i) * bno::GYR_SCALE;    // 0x14 GYR_DATA
    for (int i = 0; i < 4; ++i) d.quat[i]    = le16(raw + 0x0C + 2 * i) * bno::QUAT_SCALE;   // 0x20 QUA_DATA
    for (int i = 0; i < 3; ++i) d.linAcc[i]  = le16(raw + 0x14 + 2 * i) * bno::ACC_SCALE;    // 0x28 LIA_DATA
    d.calibration = raw[0x21];  // 0x35 CALIB_STAT is already [sys][gyro][accel][mag]
    return true;
}

static uint8_t checksum(const uint8_t* data, size_t len) {
    uint8_t c = 0;
    for (size_t i = 0; i < len; ++i) c ^= data[i];
    return c;
}

static void setup_uart() {
    uart_config_t cfg = {};
    cfg.baud_rate  = UART_BAUD;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    uart_driver_install(UART_PORT, 256, 1024, 0, nullptr, 0);
    uart_param_config(UART_PORT, &cfg);
}

static void setup_i2c() {
    i2c_master_bus_config_t bus = {};
    bus.i2c_port = I2C_NUM_0;
    bus.sda_io_num = PIN_SDA;
    bus.scl_io_num = PIN_SCL;
    bus.clk_source = I2C_CLK_SRC_DEFAULT;
    bus.glitch_ignore_cnt = 7;
    bus.flags.enable_internal_pullup = true;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus, &s_bus));

    i2c_device_config_t dev = {};
    dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev.scl_speed_hz = I2C_HZ;
    dev.scl_wait_us = I2C_SCL_WAIT_US;
    dev.device_address = MUX_ADDR;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev, &s_mux));
    dev.device_address = BNO_ADDR;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev, &s_bno));
}

// ===========================================================================
// Pin-level checks and bus recovery (I2C driver must NOT own the pins)
// ===========================================================================

// Read SDA/SCL with the internal pull-up, then pull-down. "1/1" = healthy
// (external pull-ups), "1/0" = wire floating, "0/0" = something holds it low
// (unpowered/faulty board or short to GND).
static bool line_check(bool print = true) {
    int up[2], down[2];
    const gpio_num_t pins[2] = {PIN_SDA, PIN_SCL};
    for (int i = 0; i < 2; ++i) {
        gpio_reset_pin(pins[i]);
        gpio_set_direction(pins[i], GPIO_MODE_INPUT);
        gpio_set_pull_mode(pins[i], GPIO_PULLUP_ONLY);   delay_ms(5); up[i] = gpio_get_level(pins[i]);
        gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY); delay_ms(5); down[i] = gpio_get_level(pins[i]);
        gpio_set_pull_mode(pins[i], GPIO_PULLUP_ONLY);
    }
    if (print) {
        char msg[96];
        snprintf(msg, sizeof(msg), "MSG,LINES: SDA pullup/pulldown=%d/%d  SCL pullup/pulldown=%d/%d\r\n",
                 up[0], down[0], up[1], down[1]);
        uart_print(msg);
    }
    return up[0] == 1 && up[1] == 1;
}

// Standard I2C bus recovery: 9 clocks on SCL (frees a device stuck holding SDA
// mid-byte), then a STOP. Can't help if a device holds SCL itself low.
static void bus_recover() {
    gpio_set_direction(PIN_SCL, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction(PIN_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_level(PIN_SDA, 1);
    for (int i = 0; i < 9; ++i) {
        gpio_set_level(PIN_SCL, 0); esp_rom_delay_us(10);
        gpio_set_level(PIN_SCL, 1); esp_rom_delay_us(10);
    }
    gpio_set_level(PIN_SDA, 0); esp_rom_delay_us(10);  // STOP: SDA low -> high while SCL high
    gpio_set_level(PIN_SCL, 1); esp_rom_delay_us(10);
    gpio_set_level(PIN_SDA, 1); esp_rom_delay_us(10);
    gpio_set_direction(PIN_SCL, GPIO_MODE_INPUT);
    gpio_set_direction(PIN_SDA, GPIO_MODE_INPUT);
}

static void stop_i2c() {
    i2c_master_bus_rm_device(s_bno);
    i2c_master_bus_rm_device(s_mux);
    i2c_del_master_bus(s_bus);
}

// After a failed transfer: release the pins and test them properly.
// Returns true if the bus is really held low (a device is shorting it);
// otherwise recovers, restarts the driver and returns false.
// (A single gpio read during/after a failed transfer is NOT reliable: an
// interrupted transfer can leave a line low for a moment.)
static bool bus_is_dead() {
    stop_i2c();
    bus_recover();
    delay_ms(20);
    bool free_now = line_check(false);
    if (!free_now) { bus_recover(); delay_ms(50); free_now = line_check(false); }
    setup_i2c();
    return !free_now;
}

// ===========================================================================
// Saved state in NVS (survives resets; erased by `make clear-faults`)
//   bad_mask  : bitmask of mux channels whose IMU shorted the bus (skipped)
//   stage(_old): how far the last two boots got, for diagnosis
// Opening the serial port resets the ESP32 but not the mux or IMUs, so the
// boot that found a problem is usually not the one being watched.
// ===========================================================================
static uint8_t fault_mask_load() {
    nvs_handle_t h;
    uint8_t m = 0;
    if (nvs_open("imu", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "bad_mask", &m); nvs_close(h); }
    return m;
}

static void fault_mask_add(uint8_t ch) {
    nvs_handle_t h;
    if (nvs_open("imu", NVS_READWRITE, &h) != ESP_OK) return;
    uint8_t m = 0;
    nvs_get_u8(h, "bad_mask", &m);
    nvs_set_u8(h, "bad_mask", m | (1u << ch));
    nvs_erase_key(h, "bad_ch");  // key used by older firmware
    nvs_commit(h);
    nvs_close(h);
}

static void stage(const char* what) {
    nvs_handle_t h;
    if (nvs_open("imu", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, "stage", what);
    nvs_commit(h);
    nvs_close(h);
}

static void report_and_shift_history() {
    nvs_handle_t h;
    if (nvs_open("imu", NVS_READWRITE, &h) != ESP_OK) return;
    char last[96] = "none", older[96] = "none";
    size_t len = sizeof(last);
    nvs_get_str(h, "stage", last, &len);
    len = sizeof(older);
    nvs_get_str(h, "stage_old", older, &len);
    nvs_set_str(h, "stage_old", last);
    nvs_set_str(h, "stage", "booting");
    nvs_erase_key(h, "bad_ch");  // key used by older firmware
    nvs_commit(h);
    nvs_close(h);
    char msg[240];
    snprintf(msg, sizeof(msg), "MSG,PREV_BOOT: last boot got to '%s'; the boot before: '%s'\r\n", last, older);
    uart_print(msg);
}

static void report_skipped(uint8_t mask) {
    for (const ImuChannel& imu : IMUS) {
        if (!(mask & (1u << imu.mux_channel))) continue;
        char msg[200];
        snprintf(msg, sizeof(msg), "MSG,SKIP: %s IMU (mux ch %u) is disabled - it pulled SDA/SCL to ground on "
                 "an earlier boot. Fix it, then run 'make clear-faults'\r\n", imu.name, imu.mux_channel);
        uart_print(msg);
    }
}

// The bus is dead until power is removed. Remember the culprit and keep saying why.
[[noreturn]] static void halt_bus_dead(const ImuChannel& imu, const char* when) {
    fault_mask_add(imu.mux_channel);
    char st[96];
    snprintf(st, sizeof(st), "%s (ch%u) pulled the bus low during %s", imu.name, imu.mux_channel, when);
    stage(st);
    while (true) {
        char msg[200];
        snprintf(msg, sizeof(msg), "MSG,FAULT: %s IMU (mux ch %u) pulls SDA/SCL to ground. Power-cycle "
                 "(unplug ESP32 USB 5 s): the next boot skips it and streams the others\r\n",
                 imu.name, imu.mux_channel);
        uart_print(msg);
        delay_ms(1000);
    }
}

// Never start the I2C driver on a stuck bus (it blocks). Wait for it to be free.
static void wait_for_free_bus(uint8_t skip_mask) {
    if (line_check()) { stage("bus free at boot"); return; }
    stage("bus HELD LOW at boot (before any I2C)");
    while (true) {
        bus_recover();
        if (line_check()) return;
        report_skipped(skip_mask);
        uart_print("MSG,ERROR: I2C bus held low - power-cycle the IMU board "
                   "(unplug the ESP32 USB for 5 s), retrying\r\n");
        delay_ms(1000);
    }
}

// The bus went dead while streaming. That happens when cables are unplugged or
// plugged in while running, so it is NOT saved as a fault (only the boot-time
// check, which switches in one channel at a time, can blame a specific IMU).
// Wait for the bus to come back, then restart cleanly.
[[noreturn]] static void bus_lost_while_streaming() {
    stage("bus lost while streaming (cable handled while running?)");
    stop_i2c();
    while (true) {
        bus_recover();
        if (line_check(false)) {
            uart_print("MSG,OK: bus free again, restarting\r\n");
            delay_ms(20);
            esp_restart();
        }
        uart_print("MSG,ERROR: I2C bus held low while streaming - waiting for it to free up "
                   "(power-cycle the ESP32 USB if it stays like this)\r\n");
        delay_ms(1000);
    }
}

// ===========================================================================
// Saved calibration offsets (NVS namespace "imucal", one blob per mux channel)
//   blob = 22 offset bytes + 1 byte saying which parts are valid (bit0 accel, bit1 mag, bit2 gyro)
// The host line "CALSAVE\n" saves the parts at level 3 now (merged with what was saved before); every
// BNO055 setup writes the saved parts back. `make clear-faults` erases NVS, and with it the calibration.
// ===========================================================================
constexpr int CAL_BLOB = bno::OFFSET_LEN + 1;
constexpr uint8_t CAL_ACC = 1, CAL_MAG = 2, CAL_GYR = 4;

static bool cal_load(uint8_t ch, uint8_t* blob) {
    nvs_handle_t h;
    if (nvs_open("imucal", NVS_READONLY, &h) != ESP_OK) return false;
    char key[8]; snprintf(key, sizeof(key), "ch%u", ch);
    size_t len = CAL_BLOB;
    bool ok = nvs_get_blob(h, key, blob, &len) == ESP_OK && len == CAL_BLOB && blob[bno::OFFSET_LEN] != 0;
    nvs_close(h);
    return ok;
}

static bool cal_store(uint8_t ch, const uint8_t* blob) {
    nvs_handle_t h;
    if (nvs_open("imucal", NVS_READWRITE, &h) != ESP_OK) return false;
    char key[8]; snprintf(key, sizeof(key), "ch%u", ch);
    bool ok = nvs_set_blob(h, key, blob, CAL_BLOB) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

static const char* cal_parts(uint8_t mask, char* out, size_t n) {
    snprintf(out, n, "%s%s%s", (mask & CAL_ACC) ? " accel" : "", (mask & CAL_MAG) ? " mag" : "", (mask & CAL_GYR) ? " gyro" : "");
    if (!mask) snprintf(out, n, " nothing");
    return out;
}

static int radius(const uint8_t* p) { return p[0] | (p[1] << 8); }

// Save IMU i's offsets. Needs CONFIG mode, so its fusion restarts (heading starts again from where the chip
// points): only do it with the arm still and BEFORE a tare. Only parts at level 3 are taken.
static void cal_save_one(int i, uint8_t calib_stat) {
    const ImuChannel& imu = IMUS[i];
    uint8_t now_ok = (((calib_stat >> 2) & 3) == 3 ? CAL_ACC : 0) | (((calib_stat >> 4) & 3) == 3 ? CAL_GYR : 0);
    if (bno::MODE_FUSION == bno::MODE_NDOF && (calib_stat & 3) == 3) now_ok |= CAL_MAG;  // mag unused in IMUPLUS
    char msg[160], parts[24], kept[24];
    if (!now_ok) {
        snprintf(msg, sizeof(msg), "MSG,CAL: %s nothing at level 3 (calib 0x%02X), saved offsets unchanged\r\n", imu.name, calib_stat);
        uart_print(msg);
        return;
    }
    uint8_t cur[bno::OFFSET_LEN];
    bool ok = select_channel(imu.mux_channel) && bno_write(bno::OPR_MODE, bno::MODE_CONFIG);
    delay_ms(25);
    ok = ok && bno_read(bno::OFFSET_START, cur, sizeof(cur));
    bool back = bno_write(bno::OPR_MODE, bno::MODE_FUSION);
    delay_ms(20);
    deselect_all();
    if (!ok || !back) {
        snprintf(msg, sizeof(msg), "MSG,CAL: %s save FAILED (I2C %s)\r\n", imu.name, esp_err_to_name(s_last_err));
        uart_print(msg);
        return;
    }
    if ((now_ok & CAL_ACC) && (radius(cur + 18) < 500 || radius(cur + 18) > 2000)) now_ok &= ~CAL_ACC;  // implausible
    uint8_t blob[CAL_BLOB] = {};
    if (!cal_load(imu.mux_channel, blob)) memset(blob, 0, sizeof(blob));
    if (now_ok & CAL_ACC) { memcpy(blob + 0, cur + 0, 6);   memcpy(blob + 18, cur + 18, 2); }
    if (now_ok & CAL_MAG) { memcpy(blob + 6, cur + 6, 6);   memcpy(blob + 20, cur + 20, 2); }
    if (now_ok & CAL_GYR) { memcpy(blob + 12, cur + 12, 6); }
    blob[bno::OFFSET_LEN] |= now_ok;
    const bool stored = now_ok && cal_store(imu.mux_channel, blob);
    snprintf(msg, sizeof(msg), "MSG,CAL: %s %s, saved:%s (new now:%s)\r\n", imu.name, stored ? "saved" : "NOT saved",
             cal_parts(blob[bno::OFFSET_LEN], kept, sizeof(kept)), cal_parts(now_ok, parts, sizeof(parts)));
    uart_print(msg);
}

// Called from bno_init (CONFIG mode, channel selected). Writes ONLY the registers of the saved parts.
// (2026-12-11 bug: all 22 bytes were written back, so a part that was never saved wrote its reset value -
// an accelerometer radius of 0 - and the BNO055 then refused to leave CONFIG mode.)
static bool restore_calibration(uint8_t ch) {
    uint8_t blob[CAL_BLOB];
    if (!cal_load(ch, blob)) return false;
    uint8_t valid = blob[bno::OFFSET_LEN] & (CAL_ACC | CAL_GYR | (bno::MODE_FUSION == bno::MODE_NDOF ? CAL_MAG : 0));
    if ((valid & CAL_ACC) && (radius(blob + 18) < 500 || radius(blob + 18) > 2000)) valid &= ~CAL_ACC;
    if ((valid & CAL_MAG) && (radius(blob + 20) < 100 || radius(blob + 20) > 2000)) valid &= ~CAL_MAG;
    if (!valid) return false;
    const char* name = "?";
    for (const ImuChannel& imu : IMUS) if (imu.mux_channel == ch) name = imu.name;
    auto put = [&](int off, int n) { bool ok = true; for (int k = off; k < off + n && ok; ++k) ok = bno_write(bno::OFFSET_START + k, blob[k]); return ok; };
    bool ok = true;
    if (valid & CAL_ACC) ok = ok && put(0, 6) && put(18, 2);
    if (valid & CAL_MAG) ok = ok && put(6, 6) && put(20, 2);
    if (valid & CAL_GYR) ok = ok && put(12, 6);
    delay_ms(10);
    char msg[120], parts[24];
    snprintf(msg, sizeof(msg), "MSG,CAL: %s restored saved offsets:%s%s\r\n", name,
             cal_parts(valid, parts, sizeof(parts)), ok ? "" : " (I2C FAILED)");
    uart_print(msg);
    return true;
}

// Lines from the Jetson. Only "CALSAVE" is understood.
static bool host_asked_calsave() {
    static char line[16];
    static int n = 0;
    uint8_t b[32];
    int got = uart_read_bytes(UART_PORT, b, sizeof(b), 0);
    bool ask = false;
    for (int k = 0; k < got; ++k) {
        if (b[k] == '\n' || b[k] == '\r') {
            line[n] = 0;
            if (n && strcmp(line, "CALSAVE") == 0) ask = true;
            n = 0;
        } else if (n < (int)sizeof(line) - 1) {
            line[n++] = static_cast<char>(b[k]);
        }
    }
    return ask;
}

// ===========================================================================
// Boot
// ===========================================================================
constexpr int INIT_ATTEMPTS = 3;

extern "C" void app_main() {
    esp_log_level_set("*", ESP_LOG_NONE);  // keep the binary stream clean
    setup_uart();
    if (nvs_flash_init() != ESP_OK) { nvs_flash_erase(); nvs_flash_init(); }
    delay_ms(700);  // BNO055 power-up time
    report_and_shift_history();

    const uint8_t skip_mask = fault_mask_load();
    wait_for_free_bus(skip_mask);
    setup_i2c();
    delay_ms(50);
    report_skipped(skip_mask);

    bool mux_ok = i2c_master_probe(s_bus, MUX_ADDR, I2C_TIMEOUT_MS) == ESP_OK;
    if (!mux_ok) {
        // Mux missing: list every address that answers, to spot wiring/address problems.
        char msg[200];
        int n = snprintf(msg, sizeof(msg), "MSG,BUS: mux 0x70 not answering; found:");
        int count = 0;
        for (uint8_t a = 0x08; a < 0x78; ++a)
            if (i2c_master_probe(s_bus, a, I2C_TIMEOUT_MS) == ESP_OK) {
                n += snprintf(msg + n, sizeof(msg) - n, " 0x%02X", a);
                ++count;
            }
        snprintf(msg + n, sizeof(msg) - n, "%s\r\n", count ? "" : " none");
        while (true) { uart_print(msg); stage("mux missing"); delay_ms(1000); }
    }
    deselect_all();

    // Set up each IMU on its own. A missing IMU doesn't stop the others;
    // one that shorts the bus is remembered and skipped from then on.
    bool enabled[NUM_IMUS] = {};
    char scan[200];
    int sn = snprintf(scan, sizeof(scan), "MSG,SCAN: mux=ok");
    for (int i = 0; i < NUM_IMUS; ++i) {
        const ImuChannel& imu = IMUS[i];
        const char* result;
        if (skip_mask & (1u << imu.mux_channel)) {
            result = "SKIPPED";
        } else {
            const char* failed = nullptr;
            for (int attempt = 1; attempt <= INIT_ATTEMPTS; ++attempt) {
                failed = bno_init(imu.mux_channel);
                if (!failed) break;
                if (bus_is_dead()) halt_bus_dead(imu, failed);
                char msg[160];
                snprintf(msg, sizeof(msg), "MSG,ERROR: %s (mux ch %u) attempt %d/%d failed at '%s': %s\r\n",
                         imu.name, imu.mux_channel, attempt, INIT_ATTEMPTS, failed, esp_err_to_name(s_last_err));
                uart_print(msg);
            }
            enabled[i] = (failed == nullptr);
            result = enabled[i] ? "ready" : "MISSING";
            deselect_all();
        }
        sn += snprintf(scan + sn, sizeof(scan) - sn, " %s(ch%u)=%s", imu.name, imu.mux_channel, result);
    }
    snprintf(scan + sn, sizeof(scan) - sn, "\r\n");
    uart_print(scan);

    int n_enabled = 0;
    {
        char msg[160], st[96];
        int mn = snprintf(msg, sizeof(msg), "MSG,OK: streaming ");
        char names[80] = "";
        int nn = 0;
        for (int i = 0; i < NUM_IMUS; ++i)
            if (enabled[i]) { ++n_enabled; nn += snprintf(names + nn, sizeof(names) - nn, "%s%s", nn ? " " : "", IMUS[i].name); }
        snprintf(msg + mn, sizeof(msg) - mn, "%d/%d IMUs (%s)\r\n", n_enabled, NUM_IMUS, names);
        uart_print(msg);
        snprintf(st, sizeof(st), "streaming %d/%d IMUs", n_enabled, NUM_IMUS);
        stage(st);
    }

    static ImuDataPacket packet = {};
    packet.header[0] = 0xAA;
    packet.header[1] = 0xBB;
    // A missing IMU's slot is ALL ZEROS (quat 0,0,0,0 is not a valid rotation, so it can't be
    // mistaken for data). `packet = {}` already zeroed everything.

    TickType_t last_wake = xTaskGetTickCount();
    int fail_streak[NUM_IMUS] = {};
    int64_t next_hotplug_us = esp_timer_get_time() + 2000000;
    int hotplug_next = 0;
    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
        packet.timestamp = static_cast<uint32_t>(esp_timer_get_time() / 1000);

        for (int i = 0; i < NUM_IMUS; ++i) {
            if (!enabled[i]) continue;
            if (bno_sample(IMUS[i].mux_channel, packet.sensors[i])) { fail_streak[i] = 0; continue; }
            // Failed read: keep the last good sample for a moment. After 5 in a row (100 ms)
            // the IMU counts as missing (unplugged?): zero its slot and check the bus.
            if (++fail_streak[i] >= 5) {
                fail_streak[i] = 0;
                enabled[i] = false;
                packet.sensors[i] = {};
                char msg[96];
                snprintf(msg, sizeof(msg), "MSG,ERROR: %s (mux ch %u) stopped answering - now MISSING\r\n",
                         IMUS[i].name, IMUS[i].mux_channel);
                uart_print(msg);
                if (bus_is_dead()) bus_lost_while_streaming();
            }
        }

        // Hot-plug: every 2 s, look for one missing (not skipped) IMU. The probe is a
        // ~1 ms address check; a full setup (~1.3 s pause) only happens if it answers.
        if (esp_timer_get_time() >= next_hotplug_us) {
            next_hotplug_us = esp_timer_get_time() + 2000000;
            for (int k = 0; k < NUM_IMUS; ++k) {
                int i = (hotplug_next + k) % NUM_IMUS;
                if (enabled[i] || (skip_mask & (1u << IMUS[i].mux_channel))) continue;
                hotplug_next = (i + 1) % NUM_IMUS;
                // Address-only probe: no clock stretching, so a short timeout is safe and
                // keeps the check under one 20 ms packet period (50 ms cost a packet).
                bool answers = select_channel(IMUS[i].mux_channel) &&
                               i2c_master_probe(s_bus, BNO_ADDR, HOTPLUG_PROBE_TIMEOUT_MS) == ESP_OK;
                // No answer is normal (nothing plugged in). Only run the slow (~50 ms) full
                // bus check if a line actually reads low right now.
                bool line_low = gpio_get_level(PIN_SDA) == 0 || gpio_get_level(PIN_SCL) == 0;
                if (!answers && line_low && bus_is_dead()) bus_lost_while_streaming();
                if (answers && bno_init(IMUS[i].mux_channel) == nullptr) {
                    enabled[i] = true;
                    char msg[96];
                    snprintf(msg, sizeof(msg), "MSG,OK: %s (mux ch %u) found - now streaming\r\n",
                             IMUS[i].name, IMUS[i].mux_channel);
                    uart_print(msg);
                    last_wake = xTaskGetTickCount();  // setup took ~1.3 s; don't burst-catch-up
                }
                deselect_all();
                break;  // at most one IMU per check
            }
        }

        if (host_asked_calsave()) {
            for (int i = 0; i < NUM_IMUS; ++i)
                if (enabled[i]) cal_save_one(i, packet.sensors[i].calibration);
            last_wake = xTaskGetTickCount();  // the saves took ~50 ms per IMU; don't burst-catch-up
        }

        auto* bytes = reinterpret_cast<uint8_t*>(&packet);
        packet.checksum = checksum(bytes + 2, sizeof(packet) - 3);
        uart_write_bytes(UART_PORT, bytes, sizeof(packet));
    }
}
