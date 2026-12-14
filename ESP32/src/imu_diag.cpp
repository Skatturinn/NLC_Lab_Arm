// imu_diag.cpp - diagnostic firmware for ONE BNO055 wired straight to the ESP32
// (no multiplexer), so a faulty IMU can't take down the main IMU bus.
//
//   Wiring:  IMU SDA -> GPIO 25,  IMU SCL -> GPIO 26,  VIN -> 3V3,  GND -> GND
//            (if SDA/SCL are swapped the test notices and tries the other way)
//   Run:     cd ESP32 && make imu_diag     (flashes this, prints the report)
//   Restore: make flash                     (back to the normal IMU firmware)
//
// Prints a plain-text report on USB serial at 115200 baud, then repeats it
// every 15 s. Every step says whether the IMU answered and whether SDA/SCL
// were left held low afterwards, so you can see exactly where it breaks.

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

constexpr gpio_num_t PIN_A = GPIO_NUM_25;   // SDA as wired
constexpr gpio_num_t PIN_B = GPIO_NUM_26;   // SCL as wired
static uint32_t      s_hz = 50000;      // start gentle; the arm/base firmware uses 100 kHz
static bool          s_split = true;    // write, STOP, then read (no repeated start)
constexpr int        TIMEOUT_MS = 50;
constexpr uart_port_t UART_PORT = UART_NUM_0;

static gpio_num_t s_sda = PIN_A, s_scl = PIN_B;
static i2c_master_bus_handle_t s_bus = nullptr;
static i2c_master_dev_handle_t s_dev = nullptr;
static uint8_t s_addr = 0x28;

static void delay_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

static void out(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void out(const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) uart_write_bytes(UART_PORT, buf, n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1);
}

// ---- pin-level checks (driver must not own the pins) -----------------------
static void read_pin(gpio_num_t p, int& up, int& down) {
    gpio_reset_pin(p);
    gpio_set_direction(p, GPIO_MODE_INPUT);
    gpio_set_pull_mode(p, GPIO_PULLUP_ONLY);   delay_ms(5); up = gpio_get_level(p);
    gpio_set_pull_mode(p, GPIO_PULLDOWN_ONLY); delay_ms(5); down = gpio_get_level(p);
    gpio_set_pull_mode(p, GPIO_PULLUP_ONLY);
}

static const char* verdict(int up, int down) {
    if (up && down)   return "pulled up by the IMU board (good)";
    if (up && !down)  return "FLOATING - wire not connected?";
    if (!up && !down) return "HELD LOW - something drives it to ground";
    return "odd (reads 0 with pull-up, 1 with pull-down)";
}

static bool line_report(const char* when) {
    int su, sd, cu, cd;
    read_pin(s_sda, su, sd);
    read_pin(s_scl, cu, cd);
    out("  lines %s: SDA(GPIO%d) %d/%d %s | SCL(GPIO%d) %d/%d %s\r\n", when, s_sda, su, sd, verdict(su, sd),
        s_scl, cu, cd, verdict(cu, cd));
    return su && cu;
}

static bool line_report_quiet() {
    gpio_set_direction(s_sda, GPIO_MODE_INPUT); gpio_set_pull_mode(s_sda, GPIO_PULLUP_ONLY);
    gpio_set_direction(s_scl, GPIO_MODE_INPUT); gpio_set_pull_mode(s_scl, GPIO_PULLUP_ONLY);
    return gpio_get_level(s_sda) && gpio_get_level(s_scl);
}

static void bus_recover() {  // 9 clocks + STOP
    gpio_set_direction(s_scl, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction(s_sda, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_level(s_sda, 1);
    for (int i = 0; i < 9; ++i) {
        gpio_set_level(s_scl, 0); esp_rom_delay_us(10);
        gpio_set_level(s_scl, 1); esp_rom_delay_us(10);
    }
    gpio_set_level(s_sda, 0); esp_rom_delay_us(10);
    gpio_set_level(s_scl, 1); esp_rom_delay_us(10);
    gpio_set_level(s_sda, 1); esp_rom_delay_us(10);
    gpio_set_direction(s_scl, GPIO_MODE_INPUT);
    gpio_set_direction(s_sda, GPIO_MODE_INPUT);
}

// Watch both lines for `ms` milliseconds WITHOUT sending anything (pins are plain
// inputs with pull-ups). Reports the first moment either line goes low, so we can
// tell an IMU that hangs by itself from one that hangs when it is talked to.
static bool passive_watch(uint32_t ms) {
    gpio_reset_pin(s_sda); gpio_set_direction(s_sda, GPIO_MODE_INPUT); gpio_set_pull_mode(s_sda, GPIO_PULLUP_ONLY);
    gpio_reset_pin(s_scl); gpio_set_direction(s_scl, GPIO_MODE_INPUT); gpio_set_pull_mode(s_scl, GPIO_PULLUP_ONLY);
    delay_ms(2);
    for (uint32_t t = 0; t < ms; ++t) {
        int sda = gpio_get_level(s_sda), scl = gpio_get_level(s_scl);
        if (!sda || !scl) {
            out("  !! %s went LOW by itself after %lu ms of watching - NO I2C traffic was sent\r\n",
                !scl ? (!sda ? "SDA and SCL" : "SCL") : "SDA", (unsigned long)t);
            return false;
        }
        if (t % 5000 == 0 && t) out("  ... %lu s, both lines still high\r\n", (unsigned long)(t / 1000));
        vTaskDelay(1);  // 1 ms tick: yields to the system (a busy-wait tripped the watchdog)
    }
    out("  both lines stayed high for %lu s with no traffic\r\n", (unsigned long)(ms / 1000));
    return true;
}

// ---- I2C driver on the test pins ---------------------------------------------
static void bus_stop() {
    if (s_dev) { i2c_master_bus_rm_device(s_dev); s_dev = nullptr; }
    if (s_bus) { i2c_del_master_bus(s_bus); s_bus = nullptr; }
}

static bool bus_start() {
    i2c_master_bus_config_t bc = {};
    bc.i2c_port = I2C_NUM_1;  // separate from the main firmware's I2C_NUM_0 bus
    bc.sda_io_num = s_sda;
    bc.scl_io_num = s_scl;
    bc.clk_source = I2C_CLK_SRC_DEFAULT;
    bc.glitch_ignore_cnt = 7;
    bc.flags.enable_internal_pullup = true;
    if (i2c_new_master_bus(&bc, &s_bus) != ESP_OK) { s_bus = nullptr; return false; }
    i2c_device_config_t dc = {};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = s_addr;
    dc.scl_speed_hz = s_hz;
    dc.scl_wait_us = 13000;  // allow BNO055 clock stretching
    return i2c_master_bus_add_device(s_bus, &dc, &s_dev) == ESP_OK;
}

// Live line levels while the driver owns the pins (input stays enabled).
static void stuck_check(const char* step) {
    int sda = gpio_get_level(s_sda), scl = gpio_get_level(s_scl);
    if (sda && scl) return;
    out("  !! after '%s': %s%s held LOW\r\n", step, sda ? "" : "SDA ", scl ? "" : "SCL ");
}

static esp_err_t raw_read(uint8_t reg, uint8_t* v, size_t n) {
    if (!s_split) return i2c_master_transmit_receive(s_dev, &reg, 1, v, n, TIMEOUT_MS);  // repeated start
    esp_err_t e = i2c_master_transmit(s_dev, &reg, 1, TIMEOUT_MS);                       // ... STOP
    if (e != ESP_OK) return e;
    esp_rom_delay_us(200);
    return i2c_master_receive(s_dev, v, n, TIMEOUT_MS);                                  // separate read
}

static bool rd(uint8_t reg, uint8_t* v, size_t n, const char* name) {
    esp_err_t e = raw_read(reg, v, n);
    if (e != ESP_OK) {
        out("  read  %-14s (0x%02X): FAILED %s\r\n", name, reg, esp_err_to_name(e));
        stuck_check(name);
        i2c_master_bus_reset(s_bus);
        return false;
    }
    return true;
}

static bool wr(uint8_t reg, uint8_t v, const char* name) {
    uint8_t b[2] = {reg, v};
    esp_err_t e = i2c_master_transmit(s_dev, b, 2, TIMEOUT_MS);
    out("  write %-14s (0x%02X)=0x%02X: %s\r\n", name, reg, v, e == ESP_OK ? "ok" : esp_err_to_name(e));
    if (e != ESP_OK) { stuck_check(name); i2c_master_bus_reset(s_bus); return false; }
    stuck_check(name);
    return true;
}

static void reg_line(uint8_t reg, const char* name, int expect) {
    uint8_t v = 0;
    if (!rd(reg, &v, 1, name)) return;
    if (expect >= 0)
        out("  read  %-14s (0x%02X) = 0x%02X  %s\r\n", name, reg, v, v == expect ? "OK" : "UNEXPECTED");
    else
        out("  read  %-14s (0x%02X) = 0x%02X\r\n", name, reg, v);
}

static void decode_status() {
    static const char* sys_status[] = {"idle", "system error", "initialising peripherals", "system initialisation",
                                       "running self-test", "running fusion", "running without fusion"};
    static const char* sys_err[] = {"no error", "peripheral init error", "system init error", "self-test failed",
                                    "register value out of range", "register address out of range",
                                    "register write error", "low-power mode not available",
                                    "accelerometer power mode not available", "fusion config error",
                                    "sensor config error"};
    uint8_t st = 0, er = 0, test = 0, cal = 0, mode = 0;
    if (rd(0x39, &st, 1, "SYS_STATUS"))
        out("  SYS_STATUS = %u (%s)\r\n", st, st < 7 ? sys_status[st] : "?");
    if (rd(0x3A, &er, 1, "SYS_ERR"))
        out("  SYS_ERR    = %u (%s)\r\n", er, er < 11 ? sys_err[er] : "?");
    if (rd(0x36, &test, 1, "ST_RESULT"))
        out("  SELF-TEST  : accel %s, mag %s, gyro %s, processor %s  (raw 0x%02X)\r\n",
            test & 1 ? "PASS" : "FAIL", test & 2 ? "PASS" : "FAIL", test & 4 ? "PASS" : "FAIL",
            test & 8 ? "PASS" : "FAIL", test);
    if (rd(0x35, &cal, 1, "CALIB_STAT"))
        out("  CALIB      : sys %u gyro %u accel %u mag %u (0-3)\r\n", cal >> 6 & 3, cal >> 4 & 3, cal >> 2 & 3, cal & 3);
    if (rd(0x3D, &mode, 1, "OPR_MODE"))
        out("  OPR_MODE   = 0x%02X\r\n", mode);
}

// ---- the test ---------------------------------------------------------------
static bool find_device() {
    for (int swap = 0; swap < 2; ++swap) {
        s_sda = swap ? PIN_B : PIN_A;
        s_scl = swap ? PIN_A : PIN_B;
        static const uint8_t kAddrs[2] = {0x28, 0x29};
        for (uint8_t a : kAddrs) {
            bus_stop();
            s_addr = a;
            if (!bus_start()) { out("  could not start I2C driver\r\n"); continue; }
            esp_err_t e = i2c_master_probe(s_bus, a, TIMEOUT_MS);
            out("  probe 0x%02X with SDA=GPIO%d SCL=GPIO%d: %s\r\n", a, s_sda, s_scl,
                e == ESP_OK ? "ANSWERED" : esp_err_to_name(e));
            if (e == ESP_OK) return true;
            stuck_check("probe");
        }
    }
    s_sda = PIN_A; s_scl = PIN_B;
    return false;
}

static void run_test(int round) {
    out("\r\n=============== BNO055 DIAGNOSTIC (round %d) ===============\r\n", round);
    out("[1] Lines before any I2C (IMU powered, nothing sent yet)\r\n");
    bus_stop();
    s_sda = PIN_A; s_scl = PIN_B;
    if (!line_report("at rest")) {
        out("  -> a line is low before anything was sent; trying bus recovery...\r\n");
        bus_recover();
        if (!line_report("after recovery")) {
            out("  -> still low. Waiting for it to free up: unplug the IMU's VIN for 5 s and plug it back in.\r\n");
            int waited = 0;
            while (!line_report_quiet()) { delay_ms(10); waited += 10; if (waited % 10000 == 0) out("  ... still low after %d s\r\n", waited / 1000); }
            out("  lines went HIGH after %d ms of waiting (IMU power-cycled?) - starting the watch now\r\n", waited);
        }
    }
    out("[1b] Watching SDA/SCL for 15 s with NO I2C traffic\r\n");
    if (!passive_watch(15000)) {
        out("RESULT: the IMU pulls the bus low ON ITS OWN, without being talked to -> faulty BNO055.\r\n");
        return;
    }

    out("[2] Is anything answering? (address 0x28 / 0x29, both pin orders)\r\n");
    if (!find_device()) {
        bus_stop();
        line_report("after probing");
        out("RESULT: no BNO055 answers. Check SDA->GPIO25, SCL->GPIO26, VIN, GND.\r\n");
        return;
    }

    out("[2b] Read method test on CHIP_ID (0x00), gentlest first\r\n");
    struct Method { uint32_t hz; bool split; const char* name; };
    static const Method methods[] = {
        {50000, true, "50 kHz, write + STOP + separate read"},
        {100000, true, "100 kHz, write + STOP + separate read"},
        {100000, false, "100 kHz, repeated start (what the IMU firmware uses)"},
    };
    bool any_ok = false;
    Method best = methods[0];
    for (const Method& m : methods) {
        bus_stop(); s_hz = m.hz; s_split = m.split; bus_start();
        uint8_t id = 0;
        esp_err_t e = raw_read(0x00, &id, 1);
        int sda = gpio_get_level(s_sda), scl = gpio_get_level(s_scl);
        out("  %-55s -> %s, CHIP_ID=0x%02X, lines after: SDA=%d SCL=%d\r\n", m.name,
            e == ESP_OK ? "ok" : esp_err_to_name(e), id, sda, scl);
        if (e == ESP_OK && id == 0xA0 && !any_ok) { any_ok = true; best = m; }
        if (!sda || !scl) { out("  !! that method left the bus held low - stopping the method test here\r\n"); break; }
    }
    if (!any_ok) { out("RESULT: no read method works - the IMU locks up on its first register read.\r\n"); return; }
    out("  -> using: %s\r\n", best.name);
    bus_stop(); s_hz = best.hz; s_split = best.split; bus_start();

    out("[3] Identity registers\r\n");
    wr(0x07, 0x00, "PAGE_ID");
    reg_line(0x00, "CHIP_ID", 0xA0);
    reg_line(0x01, "ACC_ID", 0xFB);
    reg_line(0x02, "MAG_ID", 0x32);
    reg_line(0x03, "GYR_ID", 0x0F);
    uint8_t sw[2] = {0, 0}, bl = 0;
    if (rd(0x04, sw, 2, "SW_REV")) out("  firmware version %u.%02u\r\n", sw[1], sw[0]);
    if (rd(0x06, &bl, 1, "BL_REV")) out("  bootloader version %u\r\n", bl);

    out("[4] Status as found (power-on self-test result)\r\n");
    decode_status();

    out("[5] Setup, one step at a time (same as the IMU firmware)\r\n");
    wr(0x3D, 0x00, "OPR_MODE=CONFIG"); delay_ms(30);
    wr(0x3F, 0x20, "SYS_TRIGGER=RST");
    out("  waiting 650 ms for it to restart...\r\n");
    delay_ms(650);
    bool back = false;
    for (int i = 0; i < 20 && !back; ++i) {
        uint8_t id = 0;
        const uint8_t reg_chip_id = 0x00;
        back = raw_read(reg_chip_id, &id, 1) == ESP_OK && id == 0xA0;
        if (!back) { i2c_master_bus_reset(s_bus); delay_ms(50); }
    }
    out("  came back after reset: %s\r\n", back ? "yes" : "NO (did not answer for 1 s)");
    stuck_check("reset");
    if (!back) { out("RESULT: IMU does not come back after a software reset.\r\n"); return; }
    wr(0x3E, 0x00, "PWR_MODE=NORMAL"); delay_ms(10);
    wr(0x07, 0x00, "PAGE_ID=0");
    wr(0x3F, 0x80, "SYS_TRIGGER=XTAL"); delay_ms(10);

    out("[6] Built-in self-test (triggered now)\r\n");
    wr(0x3F, 0x81, "SYS_TRIGGER=SELFTEST"); delay_ms(500);
    decode_status();

    out("[7] Fusion mode + live data\r\n");
    wr(0x3D, 0x0C, "OPR_MODE=NDOF"); delay_ms(100);
    int good = 0;
    for (int i = 0; i < 10; ++i) {
        uint8_t raw[22];
        if (rd(0x20, raw, sizeof(raw), "DATA")) {
            auto s16 = [&](int k) { return (int16_t)(raw[k] | raw[k + 1] << 8); };
            if (i % 3 == 0)
                out("  quat w=%+.3f x=%+.3f y=%+.3f z=%+.3f  gravity z=%+.2f m/s^2\r\n", s16(0) / 16384.0,
                    s16(2) / 16384.0, s16(4) / 16384.0, s16(6) / 16384.0, s16(18) / 100.0);
            ++good;
        }
        delay_ms(50);
    }
    out("  %d/10 data reads OK\r\n", good);
    decode_status();
    bus_stop();
    bool free_after = line_report("after the whole test");
    out("RESULT: %s\r\n", good == 10 && free_after ? "this IMU WORKS on its own bus"
                                                   : "problem found - see the !! / FAILED lines above");
}

extern "C" void app_main() {
    esp_log_level_set("*", ESP_LOG_NONE);
    uart_config_t cfg = {};
    cfg.baud_rate = 115200;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    uart_driver_install(UART_PORT, 256, 2048, 0, nullptr, 0);
    uart_param_config(UART_PORT, &cfg);
    delay_ms(800);  // BNO055 power-up
    for (int round = 1;; ++round) {
        run_test(round);
        out("(repeats in 5 s; run 'make flash' to go back to the normal IMU firmware)\r\n");
        delay_ms(5000);
    }
}
