// Living Map - Writer base controller, ENSIT 4-wheel robot (version 2)
// ====================================================================
// Board  : ESP32-WROOM-32 devkit (30 or 38 pins) on a screw-terminal adapter.
//          Powered ONLY by the USB cable from the Raspberry Pi 4 (or the laptop for tests).
// Drives : 2 x L298N, one per side (left board = both left TT motors, right board = both right).
// Senses : HC-SR04 ultrasonic (front), MPU-6050 IMU, temperature/humidity (AHT10/AHT20,
//          BME280/BMP280, or DHT11/DHT22), battery voltage, optional wheel sensors
//          (LM393 slot sensors or quadrature encoders), optional MQ gas sensors.
// Shows  : the robot status on the I2C character LCD (the Pi sends the text).
// Extras : buzzer, headlight, servo (beacon dropper, later).
// Safety : motors stop if the Pi is silent for 0.5 s (watchdog), if the robot tilts
//          more than tilt_stop_deg (stuck on an obstacle / tipping), and forward motion
//          stops when the ultrasonic sees something closer than stop_mm.
//
// Nothing here can hurt the Raspberry Pi: the Pi only sees a USB serial port.
//
// ---------------------------------------------------------------- protocol (115200 baud)
// Pi -> ESP32 (one command per line)
//   V <l> <r>        side speeds, ticks/s (open loop: virtual ticks)   M <l> <r>  raw power -100..100 %
//   S <deg>          servo 0..180 (GPIO 5)                             H <pct>    headlight 0..100 %
//   BZ <ms>          beep                                              R 0|1|2    stream off/on/on+debug
//   L0..L3 <text>    LCD line (text may contain spaces)                LC         clear the LCD
//   C  counters      Z  zero counters      IMUCAL  re-measure gyro bias (robot STILL)
//   SCAN  I2C scan   STATUS  what is detected     PING     G <kp> <ki>     U <mm>
//   SET <name> <v>   GET   SAVE   DEFAULTS
// ESP32 -> Pi
//   E <l> <r> <mq7> <mq4> <ms> <us_mm> <flags>                     50 Hz
//   I <yaw_mrad> <yawrate_mrad_s> <tilt_0.1deg> <ax_mg> <ay_mg> <az_mg> <gx> <gy> <gz>   50 Hz (gx..gz mrad/s)
//   T <temp_0.1C> <hum_0.1%|-1> <press_0.1hPa|-1> <source>       every 2 s
//   B <battery_mV>                                                 every 1 s
//   Q <c0> <c1>  (R 2 only)       OK ... / ERR ... / CFG ...
// flags: 1 ultrasonic stop, 2 watchdog stop, 4 left open loop, 8 right open loop,
//        16 tilt stop, 32 no IMU
// temperature source: 0 none, 1 AHT10/20, 2 BME280, 3 BMP280, 4 DHT, 5 MPU-6050 chip (board temp)

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <ESP32Encoder.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

static const char *FW_VERSION = "living-map-esp32-base 2.0";

// ------------------------------------------------------------------ pins
static const int PIN_L_EN = 25, PIN_L_IN1 = 26, PIN_L_IN2 = 27;   // LEFT  L298N: ENA+ENB, IN1+IN3, IN2+IN4
static const int PIN_R_EN = 13, PIN_R_IN1 = 18, PIN_R_IN2 = 19;   // RIGHT L298N: ENA+ENB, IN1+IN3, IN2+IN4 (18/19: boards without GPIO 16/17)
static const int PIN_SDA = 21, PIN_SCL = 22;                       // I2C: IMU, temperature, LCD (level shifter)
static const int PIN_US_TRIG = 23, PIN_US_ECHO = 4;                // ECHO through the 1k/2k divider!
static const int ENC_A[2] = {34, 39}, ENC_B[2] = {35, 39};         // slot sensors only (enc_mode 1): left 34, right 39
static const int PIN_DHT = 32;                                     // only if dht_type != 0 (then no MQ-7 on 32)
static const int PIN_VBAT = 36;                                    // VP: battery through 47k / 10k
static const int PIN_MQ7 = 32, PIN_MQ4 = 33;                       // later, through 10k/20k dividers
static const int PIN_BUZZ = 14, PIN_HEAD = 15, PIN_SERVO = 5, PIN_LED = 2;

static const int CH_L = 0, CH_R = 1, CH_SERVO = 2, CH_HEAD = 4;    // LEDC channels (core 2.x)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define PWM_ATTACH(pin, ch, freq, bits) ledcAttach((pin), (freq), (bits))
#define PWM_WRITE(pin, ch, duty) ledcWrite((pin), (duty))
#else
#define PWM_ATTACH(pin, ch, freq, bits) do { ledcSetup((ch), (freq), (bits)); ledcAttachPin((pin), (ch)); } while (0)
#define PWM_WRITE(pin, ch, duty) ledcWrite((ch), (duty))
#endif
static const int PWM_BITS = 10, PWM_MAX = (1 << PWM_BITS) - 1;
static const int LOOP_MS = 20;

// ------------------------------------------------------------------ settings (kept in flash)
struct Config {
  uint32_t magic;
  float max_tps, min_pwm, max_pwm, kp, ki, stop_mm, vbat_k, tilt_stop_deg, cell_low_v;
  int enc_mode;          // 0 none (TT motors as delivered), 1 LM393 slot sensor, 2 quadrature encoder
  int enc_mask;          // 1 left, 2 right, 3 both
  int inv_enc, inv_ml, inv_mr, pwm_hz, wd_ms, cells, buzzer, dht_type;
  int lcd_addr, lcd_cols, lcd_rows, servo_min_us, servo_max_us;
};
static const uint32_t CFG_MAGIC = 0x4C4D3032;  // "LM02"
static Config cfg;

static void cfg_defaults() {
  cfg.magic = CFG_MAGIC;
  cfg.max_tps = 1000; cfg.min_pwm = 40; cfg.max_pwm = 100; cfg.kp = 0.0006f; cfg.ki = 0.004f;
  cfg.stop_mm = 120; cfg.vbat_k = 5.7f; cfg.tilt_stop_deg = 35; cfg.cell_low_v = 3.45f;
  cfg.enc_mode = 0; cfg.enc_mask = 3; cfg.inv_enc = 0; cfg.inv_ml = 0; cfg.inv_mr = 0;
  cfg.pwm_hz = 1000; cfg.wd_ms = 500; cfg.cells = 2; cfg.buzzer = 1; cfg.dht_type = 0;
  cfg.lcd_addr = 0; cfg.lcd_cols = 16; cfg.lcd_rows = 2; cfg.servo_min_us = 500; cfg.servo_max_us = 2400;
}
Preferences prefs;
static void cfg_load() {
  cfg_defaults();
  prefs.begin("lmbase2", true);
  Config c;
  if (prefs.getBytesLength("cfg") == sizeof(Config) && prefs.getBytes("cfg", &c, sizeof(Config)) == sizeof(Config)
      && c.magic == CFG_MAGIC) cfg = c;
  prefs.end();
}
static void cfg_save() { prefs.begin("lmbase2", false); prefs.putBytes("cfg", &cfg, sizeof(Config)); prefs.end(); }
static void cfg_print() {
  Serial.printf("CFG max_tps=%.0f min_pwm=%.0f max_pwm=%.0f kp=%.6f ki=%.6f stop_mm=%.0f vbat_k=%.3f "
                "tilt_stop_deg=%.0f cell_low_v=%.2f enc_mode=%d enc_mask=%d inv_enc=%d inv_ml=%d inv_mr=%d "
                "pwm_hz=%d wd_ms=%d cells=%d buzzer=%d dht_type=%d lcd_addr=%d lcd_cols=%d lcd_rows=%d "
                "servo_min_us=%d servo_max_us=%d\n",
                cfg.max_tps, cfg.min_pwm, cfg.max_pwm, cfg.kp, cfg.ki, cfg.stop_mm, cfg.vbat_k, cfg.tilt_stop_deg,
                cfg.cell_low_v, cfg.enc_mode, cfg.enc_mask, cfg.inv_enc, cfg.inv_ml, cfg.inv_mr, cfg.pwm_hz,
                cfg.wd_ms, cfg.cells, cfg.buzzer, cfg.dht_type, cfg.lcd_addr, cfg.lcd_cols, cfg.lcd_rows,
                cfg.servo_min_us, cfg.servo_max_us);
}
static bool cfg_set(const char *n, float v) {
  if (!strcmp(n, "max_tps")) cfg.max_tps = v > 1 ? v : 1;
  else if (!strcmp(n, "min_pwm")) cfg.min_pwm = constrain(v, 0.0f, 90.0f);
  else if (!strcmp(n, "max_pwm")) cfg.max_pwm = constrain(v, 10.0f, 100.0f);
  else if (!strcmp(n, "kp")) cfg.kp = v;
  else if (!strcmp(n, "ki")) cfg.ki = v;
  else if (!strcmp(n, "stop_mm")) cfg.stop_mm = v < 0 ? 0 : v;
  else if (!strcmp(n, "vbat_k")) cfg.vbat_k = v;
  else if (!strcmp(n, "tilt_stop_deg")) cfg.tilt_stop_deg = constrain(v, 0.0f, 90.0f);
  else if (!strcmp(n, "cell_low_v")) cfg.cell_low_v = v;
  else if (!strcmp(n, "enc_mode")) cfg.enc_mode = constrain((int)v, 0, 1);   // 2 (quadrature) needs pins this board lacks
  else if (!strcmp(n, "enc_mask")) cfg.enc_mask = ((int)v) & 3;
  else if (!strcmp(n, "inv_enc")) cfg.inv_enc = ((int)v) & 3;
  else if (!strcmp(n, "inv_ml")) cfg.inv_ml = v != 0;
  else if (!strcmp(n, "inv_mr")) cfg.inv_mr = v != 0;
  else if (!strcmp(n, "pwm_hz")) cfg.pwm_hz = constrain((int)v, 100, 20000);
  else if (!strcmp(n, "wd_ms")) cfg.wd_ms = constrain((int)v, 100, 5000);
  else if (!strcmp(n, "cells")) cfg.cells = constrain((int)v, 0, 6);
  else if (!strcmp(n, "buzzer")) cfg.buzzer = constrain((int)v, 0, 2);
  else if (!strcmp(n, "dht_type")) cfg.dht_type = ((int)v == 11 || (int)v == 22) ? (int)v : 0;
  else if (!strcmp(n, "lcd_addr")) cfg.lcd_addr = (int)v;
  else if (!strcmp(n, "lcd_cols")) cfg.lcd_cols = ((int)v == 20) ? 20 : 16;
  else if (!strcmp(n, "lcd_rows")) cfg.lcd_rows = ((int)v == 4) ? 4 : 2;
  else if (!strcmp(n, "servo_min_us")) cfg.servo_min_us = (int)v;
  else if (!strcmp(n, "servo_max_us")) cfg.servo_max_us = (int)v;
  else return false;
  return true;
}
static bool needs_reboot(const char *n) {
  return !strcmp(n, "enc_mode") || !strcmp(n, "enc_mask") || !strcmp(n, "dht_type") || !strcmp(n, "lcd_addr") ||
         !strcmp(n, "lcd_cols") || !strcmp(n, "lcd_rows");
}

// ------------------------------------------------------------------ I2C helpers
static bool i2c_ping(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }
static bool i2c_write(uint8_t a, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0;
}
static bool i2c_read(uint8_t a, uint8_t reg, uint8_t *buf, int n) {
  Wire.beginTransmission(a); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)a, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// ------------------------------------------------------------------ buzzer
static uint32_t buzz_until = 0;
static void buzz_set(bool on) {
  if (cfg.buzzer == 0) return;
  digitalWrite(PIN_BUZZ, (cfg.buzzer == 1) == on ? HIGH : LOW);
}
static void beep(uint32_t ms) { if (cfg.buzzer) { buzz_set(true); buzz_until = millis() + ms; } }
static void buzz_service(uint32_t now) { if (buzz_until && (int32_t)(now - buzz_until) >= 0) { buzz_set(false); buzz_until = 0; } }

// ------------------------------------------------------------------ LCD (HD44780 + PCF8574, written a few characters per loop)
static uint8_t lcd_a = 0;
static char lcd_want[4][21], lcd_shown[4][21];
static bool lcd_from_pi = false;
static const uint8_t LCD_RS = 0x01, LCD_EN = 0x04, LCD_BL = 0x08;
static const uint8_t LCD_ROW[4] = {0x00, 0x40, 0x14, 0x54};
static int lcd_cur_r = -1, lcd_cur_c = -1;

static void lcd_nibble(uint8_t bits) {
  Wire.beginTransmission(lcd_a);
  Wire.write(bits | LCD_BL); Wire.write(bits | LCD_BL | LCD_EN); Wire.write(bits | LCD_BL);
  Wire.endTransmission();
}
static void lcd_send(uint8_t v, uint8_t mode) { lcd_nibble(mode | (v & 0xF0)); lcd_nibble(mode | ((v << 4) & 0xF0)); }
static void lcd_text(int row, const char *t) {
  if (row < 0 || row >= cfg.lcd_rows) return;
  int i = 0;
  for (; i < cfg.lcd_cols && t[i]; i++) lcd_want[row][i] = (t[i] >= 32 && t[i] < 127) ? t[i] : '?';
  for (; i < cfg.lcd_cols; i++) lcd_want[row][i] = ' ';
  lcd_want[row][cfg.lcd_cols] = 0;
}
static void lcd_begin() {
  lcd_a = 0;
  if (cfg.lcd_addr > 0) { if (i2c_ping(cfg.lcd_addr)) lcd_a = cfg.lcd_addr; }
  else if (i2c_ping(0x27)) lcd_a = 0x27;
  else if (i2c_ping(0x3F)) lcd_a = 0x3F;
  if (!lcd_a) return;
  delay(50);
  for (int i = 0; i < 3; i++) { lcd_nibble(0x30); delay(5); }
  lcd_nibble(0x20); delay(1);
  lcd_send(0x28, 0); lcd_send(0x0C, 0); lcd_send(0x06, 0); lcd_send(0x01, 0); delay(3);
  for (int r = 0; r < 4; r++) { memset(lcd_shown[r], ' ', 20); lcd_shown[r][20] = 0; lcd_text(r, ""); }
  lcd_cur_r = -1;
}
static void lcd_service() {                     // at most 8 characters per call (~7 ms)
  if (!lcd_a) return;
  int budget = 8;
  for (int r = 0; r < cfg.lcd_rows && budget > 0; r++)
    for (int c = 0; c < cfg.lcd_cols && budget > 0; c++)
      if (lcd_want[r][c] != lcd_shown[r][c]) {
        if (lcd_cur_r != r || lcd_cur_c != c) lcd_send(0x80 | (LCD_ROW[r] + c), 0);
        lcd_send(lcd_want[r][c], LCD_RS);
        lcd_shown[r][c] = lcd_want[r][c];
        lcd_cur_r = r; lcd_cur_c = c + 1;
        budget--;
      }
}

// ------------------------------------------------------------------ IMU (MPU-6050 / 6500 / 9250)
static uint8_t imu_a = 0;
static const char *imu_name = "none";
static float gbias[3] = {0, 0, 0}, up[3] = {0, 0, 1}, acc_f[3] = {0, 0, 1};
static float ax_g, ay_g, az_g, gx_r, gy_r, gz_r, yaw_rate = 0, tilt_deg = 0, imu_temp = NAN;
static double yaw = 0;
static bool imu_ok = false;

static bool imu_raw(float *a, float *g, float *t) {
  uint8_t b[14];
  if (!i2c_read(imu_a, 0x3B, b, 14)) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  for (int i = 0; i < 3; i++) { a[i] = v[i] / 8192.0f; g[i] = v[4 + i] / 65.5f * DEG_TO_RAD; }   // +-4 g, +-500 dps
  *t = v[3] / 340.0f + 36.53f;
  return true;
}
static void imu_calibrate() {                   // robot must stand still: ~1.5 s
  if (!imu_a) return;
  float sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0}, a[3], g[3], t;
  int n = 0;
  for (int k = 0; k < 150; k++) {
    if (imu_raw(a, g, &t)) { for (int i = 0; i < 3; i++) { sa[i] += a[i]; sg[i] += g[i]; } n++; }
    delay(10);
  }
  if (n < 50) { imu_ok = false; return; }
  float norm = sqrtf(sa[0] * sa[0] + sa[1] * sa[1] + sa[2] * sa[2]);
  if (norm < 1e-3f) { imu_ok = false; return; }
  for (int i = 0; i < 3; i++) { gbias[i] = sg[i] / n; up[i] = sa[i] / norm; acc_f[i] = up[i]; }
  imu_ok = true;
}
static void imu_begin() {
  imu_a = 0;
  for (uint8_t a : {0x68, 0x69}) {
    uint8_t who = 0;
    if (i2c_read(a, 0x75, &who, 1) && who != 0x00 && who != 0xFF) {   // any MPU-6xxx, clones included
      imu_a = a;
      imu_name = who == 0x68 ? "mpu6050" : (who == 0x70 ? "mpu6500" : (who == 0x71 || who == 0x73 ? "mpu9250" : "mpu6xxx"));
      break;
    }
  }
  if (!imu_a) return;
  i2c_write(imu_a, 0x6B, 0x01);                 // wake up, clock from the X gyro
  delay(50);
  i2c_write(imu_a, 0x1A, 0x03);                 // low-pass filter ~44 Hz
  i2c_write(imu_a, 0x1B, 0x08);                 // gyro +-500 deg/s
  i2c_write(imu_a, 0x1C, 0x08);                 // accel +-4 g
  delay(100);
  imu_calibrate();
}
static uint32_t still_since = 0;
static void imu_update(float dt, bool motors_off) {
  if (!imu_a) return;
  float a[3], g[3], t;
  if (!imu_raw(a, g, &t)) { imu_ok = false; return; }
  imu_ok = true;
  imu_temp = t;
  ax_g = a[0]; ay_g = a[1]; az_g = a[2];
  // gyro bias follows slow drift while the robot stands still with motors off
  float gm = fabsf(g[0] - gbias[0]) + fabsf(g[1] - gbias[1]) + fabsf(g[2] - gbias[2]);
  if (motors_off && gm < 0.05f) {
    if (!still_since) still_since = millis();
    if (millis() - still_since > 2000) for (int i = 0; i < 3; i++) gbias[i] += 0.01f * (g[i] - gbias[i]);
  } else {
    still_since = 0;
  }
  gx_r = g[0] - gbias[0]; gy_r = g[1] - gbias[1]; gz_r = g[2] - gbias[2];
  // yaw rate = rotation about the "up" direction measured at power-on: works whatever way the board is mounted
  yaw_rate = gx_r * up[0] + gy_r * up[1] + gz_r * up[2];
  if (fabsf(yaw_rate) < 0.004f && motors_off) yaw_rate = 0;   // dead band while parked
  yaw += yaw_rate * dt;
  for (int i = 0; i < 3; i++) acc_f[i] += 0.1f * (a[i] - acc_f[i]);
  float n = sqrtf(acc_f[0] * acc_f[0] + acc_f[1] * acc_f[1] + acc_f[2] * acc_f[2]);
  if (n > 0.3f) {
    float c = (acc_f[0] * up[0] + acc_f[1] * up[1] + acc_f[2] * up[2]) / n;
    tilt_deg = acosf(constrain(c, -1.0f, 1.0f)) * RAD_TO_DEG;
  }
}

// ------------------------------------------------------------------ temperature / humidity
static int temp_src = 0;                       // see header
static uint8_t th_a = 0;
static float t_c = NAN, h_pct = NAN, p_hpa = NAN;
static struct { uint16_t T1; int16_t T2, T3; uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
                uint8_t H1, H3; int16_t H2, H4, H5; int8_t H6; } bme;

static bool bme_begin(uint8_t a) {
  uint8_t id = 0, c[26], h[7];
  if (!i2c_read(a, 0xD0, &id, 1) || (id != 0x60 && id != 0x58)) return false;
  if (!i2c_read(a, 0x88, c, 26)) return false;
  bme.T1 = c[0] | c[1] << 8; bme.T2 = c[2] | c[3] << 8; bme.T3 = c[4] | c[5] << 8;
  bme.P1 = c[6] | c[7] << 8; bme.P2 = c[8] | c[9] << 8; bme.P3 = c[10] | c[11] << 8;
  bme.P4 = c[12] | c[13] << 8; bme.P5 = c[14] | c[15] << 8; bme.P6 = c[16] | c[17] << 8;
  bme.P7 = c[18] | c[19] << 8; bme.P8 = c[20] | c[21] << 8; bme.P9 = c[22] | c[23] << 8;
  bme.H1 = c[25];
  if (id == 0x60) {
    if (!i2c_read(a, 0xE1, h, 7)) return false;
    bme.H2 = h[0] | h[1] << 8; bme.H3 = h[2];
    bme.H4 = (int16_t)((int8_t)h[3] * 16 | (h[4] & 0x0F));
    bme.H5 = (int16_t)((int8_t)h[5] * 16 | (h[4] >> 4));
    bme.H6 = (int8_t)h[6];
    i2c_write(a, 0xF2, 0x01);                   // humidity x1
  }
  i2c_write(a, 0xF5, 0xA0);                     // standby 1 s
  i2c_write(a, 0xF4, 0x27);                     // temp x1, pressure x1, normal mode
  th_a = a;
  temp_src = id == 0x60 ? 2 : 3;
  return true;
}
static void bme_read() {
  uint8_t d[8];
  if (!i2c_read(th_a, 0xF7, d, temp_src == 2 ? 8 : 6)) { t_c = NAN; return; }
  int32_t adc_P = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4);
  int32_t adc_T = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4);
  double v1 = (adc_T / 16384.0 - bme.T1 / 1024.0) * bme.T2;
  double v2 = (adc_T / 131072.0 - bme.T1 / 8192.0) * (adc_T / 131072.0 - bme.T1 / 8192.0) * bme.T3;
  double t_fine = v1 + v2;
  t_c = t_fine / 5120.0;
  v1 = t_fine / 2.0 - 64000.0;
  v2 = v1 * v1 * bme.P6 / 32768.0;
  v2 = v2 + v1 * bme.P5 * 2.0;
  v2 = v2 / 4.0 + bme.P4 * 65536.0;
  v1 = (bme.P3 * v1 * v1 / 524288.0 + bme.P2 * v1) / 524288.0;
  v1 = (1.0 + v1 / 32768.0) * bme.P1;
  if (v1 != 0) {
    double p = 1048576.0 - adc_P;
    p = (p - v2 / 4096.0) * 6250.0 / v1;
    double w1 = bme.P9 * p * p / 2147483648.0, w2 = p * bme.P8 / 32768.0;
    p_hpa = (p + (w1 + w2 + bme.P7) / 16.0) / 100.0;
  }
  if (temp_src == 2) {
    int32_t adc_H = (d[6] << 8) | d[7];
    double x = t_fine - 76800.0;
    x = (adc_H - (bme.H4 * 64.0 + bme.H5 / 16384.0 * x)) *
        (bme.H2 / 65536.0 * (1.0 + bme.H6 / 67108864.0 * x * (1.0 + bme.H3 / 67108864.0 * x)));
    x = x * (1.0 - bme.H1 * x / 524288.0);
    h_pct = constrain(x, 0.0, 100.0);
  }
}
static bool aht_begin() {
  if (!i2c_ping(0x38)) return false;
  uint8_t s = 0;
  Wire.requestFrom(0x38, 1);
  if (Wire.available()) s = Wire.read();
  if (!(s & 0x08)) {                            // not calibrated: init command (AHT20: 0xBE)
    Wire.beginTransmission(0x38); Wire.write(0xBE); Wire.write(0x08); Wire.write(0x00); Wire.endTransmission();
    delay(20);
    s = 0;
    Wire.requestFrom(0x38, 1);
    if (Wire.available()) s = Wire.read();
    if (!(s & 0x08)) {                          // an AHT10 wants 0xE1 instead
      Wire.beginTransmission(0x38); Wire.write(0xE1); Wire.write(0x08); Wire.write(0x00); Wire.endTransmission();
      delay(20);
    }
  }
  th_a = 0x38;
  temp_src = 1;
  return true;
}
static void aht_trigger() {
  Wire.beginTransmission(0x38); Wire.write(0xAC); Wire.write(0x33); Wire.write(0x00); Wire.endTransmission();
}
static void aht_read() {
  uint8_t b[6];
  if (Wire.requestFrom(0x38, 6) != 6) { t_c = NAN; return; }
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  if (b[0] & 0x80) return;                      // still busy: keep the last value
  uint32_t hr = ((uint32_t)b[1] << 12) | ((uint32_t)b[2] << 4) | (b[3] >> 4);
  uint32_t tr = ((uint32_t)(b[3] & 0x0F) << 16) | ((uint32_t)b[4] << 8) | b[5];
  h_pct = hr * 100.0f / 1048576.0f;
  t_c = tr * 200.0f / 1048576.0f - 50.0f;
}
static bool dht_read() {                        // DHT11 / DHT22 on GPIO 19, ~5 ms with interrupts off
  uint8_t d[5] = {0, 0, 0, 0, 0};
  pinMode(PIN_DHT, OUTPUT); digitalWrite(PIN_DHT, LOW);
  delay(cfg.dht_type == 11 ? 20 : 2);
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  portENTER_CRITICAL(&mux);
  digitalWrite(PIN_DHT, HIGH); delayMicroseconds(30);
  pinMode(PIN_DHT, INPUT_PULLUP);
  bool ok = true;
  auto wait = [&](int level, uint32_t us) -> uint32_t {
    uint32_t t0 = (uint32_t)micros();
    while (digitalRead(PIN_DHT) == level) if ((uint32_t)micros() - t0 > us) return 0xFFFFu;
    return (uint32_t)micros() - t0;
  };
  if (wait(HIGH, 100) == 0xFFFF || wait(LOW, 100) == 0xFFFF || wait(HIGH, 100) == 0xFFFF) ok = false;
  for (int i = 0; ok && i < 40; i++) {
    if (wait(LOW, 80) == 0xFFFF) { ok = false; break; }
    uint32_t hi = wait(HIGH, 100);
    if (hi == 0xFFFF) { ok = false; break; }
    d[i / 8] = (d[i / 8] << 1) | (hi > 45 ? 1 : 0);
  }
  portEXIT_CRITICAL(&mux);
  if (!ok || (uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return false;
  if (cfg.dht_type == 11) { h_pct = d[0]; t_c = d[2] + d[3] / 10.0f; }
  else {
    h_pct = ((d[0] << 8) | d[1]) / 10.0f;
    float t = (((d[2] & 0x7F) << 8) | d[3]) / 10.0f;
    t_c = (d[2] & 0x80) ? -t : t;
  }
  return true;
}
static void temp_begin() {
  temp_src = 0; th_a = 0;
  if (aht_begin()) return;
  if (bme_begin(0x76) || bme_begin(0x77)) return;
  if (cfg.dht_type && cfg.enc_mode != 2) { pinMode(PIN_DHT, INPUT_PULLUP); temp_src = 4; return; }
  if (imu_a) temp_src = 5;                       // last resort: the IMU's chip temperature
}
static uint32_t t_temp = 0;
static int temp_phase = 0;
static void temp_service(uint32_t now, bool stream) {
  if (temp_src == 1) {                          // AHT: trigger, read 100 ms later
    if (temp_phase == 0 && now - t_temp >= 1900) { aht_trigger(); temp_phase = 1; t_temp = now; }
    else if (temp_phase == 1 && now - t_temp >= 100) { aht_read(); temp_phase = 2; }
  } else if (now - t_temp >= 2000) {
    t_temp = now;
    if (temp_src == 2 || temp_src == 3) bme_read();
    else if (temp_src == 4) { if (!dht_read()) { /* keep last value */ } }
    else if (temp_src == 5) { t_c = imu_temp; h_pct = NAN; }
    temp_phase = 2;
  }
  if (temp_phase == 2) {
    temp_phase = 0;
    if (temp_src == 1) t_temp = now;
    if (stream && temp_src)
      Serial.printf("T %d %d %d %d\n", isnan(t_c) ? -9999 : (int)lroundf(t_c * 10),
                    isnan(h_pct) ? -1 : (int)lroundf(h_pct * 10), isnan(p_hpa) ? -1 : (int)lroundf(p_hpa * 10), temp_src);
  }
}

// ------------------------------------------------------------------ motors
struct Side { int en, in1, in2, ch; int *invert; float last_out; };
static Side side_l = {PIN_L_EN, PIN_L_IN1, PIN_L_IN2, CH_L, &cfg.inv_ml, 0};
static Side side_r = {PIN_R_EN, PIN_R_IN1, PIN_R_IN2, CH_R, &cfg.inv_mr, 0};

static void pwm_begin() {
  PWM_ATTACH(PIN_L_EN, CH_L, cfg.pwm_hz, PWM_BITS);
  PWM_ATTACH(PIN_R_EN, CH_R, cfg.pwm_hz, PWM_BITS);
  PWM_WRITE(PIN_L_EN, CH_L, 0);
  PWM_WRITE(PIN_R_EN, CH_R, 0);
}
static void side_raw(Side &s, float duty) {     // -1..1 to the L298N; 0 = coast
  s.last_out = duty;
  if (*s.invert) duty = -duty;
  float lim = cfg.max_pwm / 100.0f;
  duty = constrain(duty, -lim, lim);
  if (duty > 0) { digitalWrite(s.in1, HIGH); digitalWrite(s.in2, LOW); }
  else if (duty < 0) { digitalWrite(s.in1, LOW); digitalWrite(s.in2, HIGH); }
  else { digitalWrite(s.in1, LOW); digitalWrite(s.in2, LOW); }
  PWM_WRITE(s.en, s.ch, (int)(fabsf(duty) * PWM_MAX + 0.5f));
}
static void side_power(Side &s, float p) {      // -1..1 mapped between min_pwm and max_pwm
  p = constrain(p, -1.0f, 1.0f);
  if (fabsf(p) < 0.005f) { side_raw(s, 0); return; }
  float lo = cfg.min_pwm / 100.0f, hi = cfg.max_pwm / 100.0f;
  float d = lo + (hi - lo) * fabsf(p);
  side_raw(s, p > 0 ? d : -d);
}

// ------------------------------------------------------------------ wheel sensors
static ESP32Encoder qenc[2];
static volatile long slot_count[2] = {0, 0};
static volatile uint32_t slot_last_us[2] = {0, 0};
static volatile int slot_dir[2] = {1, 1};
static long cnt_zero[2] = {0, 0};
static double open_count[2] = {0, 0};
static void IRAM_ATTR slot_isr(int i) {
  uint32_t t = micros();
  if (t - slot_last_us[i] < 100) return;        // ignore chatter on the slot edge (max 10 kHz)
  slot_last_us[i] = t;
  slot_count[i] += slot_dir[i];
}
static void IRAM_ATTR slot_isr_l() { slot_isr(0); }
static void IRAM_ATTR slot_isr_r() { slot_isr(1); }
static bool side_has_enc(int s) { return cfg.enc_mode != 0 && (cfg.enc_mask >> s & 1); }
static long raw_count(int s) {
  if (cfg.enc_mode == 2) return (long)qenc[s].getCount();
  if (cfg.enc_mode == 1) return slot_count[s];
  return 0;
}
static long side_count(int s) {
  if (!side_has_enc(s)) return (long)lround(open_count[s]);
  long c = raw_count(s) - cnt_zero[s];
  return (cfg.inv_enc >> s & 1) ? -c : c;
}
static void counts_zero() {
  for (int s = 0; s < 2; s++) { cnt_zero[s] = raw_count(s); open_count[s] = 0; }
}
static void enc_begin() {
  if (cfg.enc_mode == 2) {
    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    for (int s = 0; s < 2; s++) if (cfg.enc_mask >> s & 1) {
      qenc[s].attachFullQuad(ENC_A[s], ENC_B[s]); qenc[s].setFilter(250); qenc[s].clearCount();
    }
  } else if (cfg.enc_mode == 1) {
    if (cfg.enc_mask & 1) { pinMode(ENC_A[0], INPUT_PULLUP); attachInterrupt(digitalPinToInterrupt(ENC_A[0]), slot_isr_l, CHANGE); }
    if (cfg.enc_mask & 2) { pinMode(ENC_A[1], INPUT); attachInterrupt(digitalPinToInterrupt(ENC_A[1]), slot_isr_r, CHANGE); }
  }
  counts_zero();
}

// ------------------------------------------------------------------ speed loop
struct Loop { float target = 0, speed = 0, integ = 0; long hist[10] = {0}; int hi = 0; };
static Loop loop_l, loop_r;
static void loop_reset(Loop &L, int s) { long c = side_count(s); for (long &h : L.hist) h = c; L.speed = 0; L.integ = 0; }
static void loop_update(Loop &L, Side &sd, int s, float dt) {
  bool closed = side_has_enc(s);
  if (closed) {
    int win = cfg.enc_mode == 1 ? 10 : 2;       // slot sensors give few counts: measure over 200 ms
    long c = side_count(s);
    long old = L.hist[(L.hi + 10 - win + 1) % 10];
    L.hi = (L.hi + 1) % 10;
    L.hist[L.hi] = c;
    float raw = (c - old) / (win * dt);
    L.speed = cfg.enc_mode == 1 ? raw : 0.6f * L.speed + 0.4f * raw;
  }
  if (L.target == 0) { L.integ = 0; side_power(sd, 0); return; }
  float out;
  if (closed) {
    float err = L.target - L.speed;
    out = L.target / cfg.max_tps + cfg.kp * err + cfg.ki * L.integ;
    if ((out > -1 && out < 1) || (out >= 1 && err < 0) || (out <= -1 && err > 0)) L.integ += err * dt;
  } else {
    out = L.target / cfg.max_tps;
    float real = constrain(L.target, -cfg.max_tps, cfg.max_tps);
    open_count[s] += real * dt;
    L.speed = real;
  }
  if (cfg.enc_mode == 1) slot_dir[s] = out >= 0 ? 1 : -1;   // slot sensors cannot see direction
  side_power(sd, out);
}

// ------------------------------------------------------------------ ultrasonic
static volatile uint32_t us_rise = 0, us_width = 0;
static volatile bool us_ready = false;
static void IRAM_ATTR us_isr() {
  uint32_t t = micros();
  if (digitalRead(PIN_US_ECHO)) us_rise = t; else { us_width = t - us_rise; us_ready = true; }
}
static int us_hist[3] = {9999, 9999, 9999}, us_mm = -1, us_misses = 0;
static uint32_t us_t_trig = 0;
static bool us_got = false;
static int median3(int a, int b, int c) { return max(min(a, b), min(max(a, b), c)); }
static void us_service(uint32_t now) {
  if (us_ready) {
    us_ready = false; us_misses = 0; us_got = true;
    int mm = (int)(us_width * 0.1715f);
    if (mm < 20 || mm > 4000) mm = 9999;
    us_hist[0] = us_hist[1]; us_hist[1] = us_hist[2]; us_hist[2] = mm;
    us_mm = median3(us_hist[0], us_hist[1], us_hist[2]);
  }
  if (now - us_t_trig >= 60) {
    if (us_t_trig != 0 && !us_got && ++us_misses > 5) us_mm = -1;
    us_got = false;
    us_t_trig = now;
    digitalWrite(PIN_US_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_US_TRIG, LOW);
  }
}

// ------------------------------------------------------------------ battery
static uint32_t bat_mv = 0;
static void bat_measure() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(PIN_VBAT);
  mv = (uint32_t)(mv / 8 * cfg.vbat_k);
  bat_mv = mv < 1500 ? 0 : mv;
}
static bool bat_low() { return cfg.cells > 0 && bat_mv > 0 && bat_mv < cfg.cells * cfg.cell_low_v * 1000; }

// ------------------------------------------------------------------ servo, headlight
static bool servo_on = false, head_on = false;
static void servo_deg(float deg) {
  if (!servo_on) { PWM_ATTACH(PIN_SERVO, CH_SERVO, 50, 16); servo_on = true; }
  deg = constrain(deg, 0.0f, 180.0f);
  float us = cfg.servo_min_us + (cfg.servo_max_us - cfg.servo_min_us) * deg / 180.0f;
  PWM_WRITE(PIN_SERVO, CH_SERVO, (int)(us / 20000.0f * 65535.0f));
}
static void headlight(float pct) {
  if (!head_on) { PWM_ATTACH(PIN_HEAD, CH_HEAD, 1000, 10); head_on = true; }
  PWM_WRITE(PIN_HEAD, CH_HEAD, (int)(constrain(pct, 0.0f, 100.0f) / 100.0f * PWM_MAX));
}

// ------------------------------------------------------------------ state, commands
enum Mode { STOP, SPEED, RAW };
static Mode mode = STOP;
static float raw_l = 0, raw_r = 0;
static int stream = 1;
static uint32_t last_cmd = 0;
static bool wd_tripped = false, us_block = false, tilt_block = false;

static void stop_all() {
  mode = STOP;
  loop_l.target = loop_r.target = 0;
  side_raw(side_l, 0); side_raw(side_r, 0);
}
static void i2c_scan() {
  Serial.print("OK SCAN");
  for (uint8_t a = 1; a < 127; a++) if (i2c_ping(a)) Serial.printf(" 0x%02X", a);
  Serial.println();
}
static void print_status() {
  static const char *tnames[] = {"none", "aht", "bme280", "bmp280", "dht", "mpu-chip"};
  char lcd_txt[8];
  if (lcd_a) snprintf(lcd_txt, sizeof lcd_txt, "0x%02X", lcd_a); else snprintf(lcd_txt, sizeof lcd_txt, "none");
  Serial.printf("OK STATUS imu=%s%s temp=%s lcd=%s enc_mode=%d battery_mV=%lu us_mm=%d tilt=%.1f\n",
                imu_name, imu_a && !imu_ok ? "(read error)" : "", tnames[temp_src],
                lcd_txt, cfg.enc_mode, (unsigned long)bat_mv, us_mm, tilt_deg);
}
static void handle(char *line) {
  while (*line == ' ') line++;
  if (!*line) return;
  // LCD lines carry free text: handle them before splitting into words
  if ((line[0] == 'L' || line[0] == 'l') && line[1] >= '0' && line[1] <= '3' && (line[2] == ' ' || line[2] == 0)) {
    lcd_text(line[1] - '0', line[2] ? line + 3 : "");
    lcd_from_pi = true;
    return;
  }
  char *argv[4] = {0};
  int argc = 0;
  for (char *tok = strtok(line, " \t"); tok && argc < 4; tok = strtok(NULL, " \t")) argv[argc++] = tok;
  for (char *p = argv[0]; *p; p++) *p = toupper(*p);
  const char *c = argv[0];
  if (!strcmp(c, "V") && argc >= 3) {
    loop_l.target = atof(argv[1]); loop_r.target = atof(argv[2]);
    if (mode != SPEED) { loop_reset(loop_l, 0); loop_reset(loop_r, 1); }
    mode = SPEED; last_cmd = millis(); wd_tripped = false;
  } else if (!strcmp(c, "M") && argc >= 3) {
    raw_l = constrain(atof(argv[1]), -100.0, 100.0) / 100.0f;
    raw_r = constrain(atof(argv[2]), -100.0, 100.0) / 100.0f;
    mode = RAW; last_cmd = millis(); wd_tripped = false;
    Serial.printf("OK M %.0f %.0f\n", raw_l * 100, raw_r * 100);
  } else if (!strcmp(c, "S") && argc >= 2) { servo_deg(atof(argv[1])); Serial.printf("OK S %s\n", argv[1]);
  } else if (!strcmp(c, "H") && argc >= 2) { headlight(atof(argv[1])); Serial.printf("OK H %s\n", argv[1]);
  } else if (!strcmp(c, "BZ") && argc >= 2) { beep(constrain(atoi(argv[1]), 1, 3000)); Serial.println("OK BZ");
  } else if (!strcmp(c, "LC")) { for (int r = 0; r < 4; r++) lcd_text(r, ""); lcd_from_pi = true; Serial.println("OK LC");
  } else if (!strcmp(c, "R") && argc >= 2) { stream = constrain(atoi(argv[1]), 0, 2); Serial.printf("OK R %d\n", stream);
  } else if (!strcmp(c, "C")) {
    Serial.printf("C %ld %ld %ld %ld\n", side_count(0), side_count(1), raw_count(0), raw_count(1));
  } else if (!strcmp(c, "Z")) { counts_zero(); loop_reset(loop_l, 0); loop_reset(loop_r, 1); yaw = 0; Serial.println("OK Z");
  } else if (!strcmp(c, "IMUCAL")) {
    stop_all(); imu_calibrate(); yaw = 0;
    Serial.printf("OK IMUCAL %s bias %.4f %.4f %.4f\n", imu_ok ? "done" : "FAILED", gbias[0], gbias[1], gbias[2]);
  } else if (!strcmp(c, "SCAN")) { i2c_scan();
  } else if (!strcmp(c, "STATUS")) { print_status();
  } else if (!strcmp(c, "G") && argc >= 3) { cfg.kp = atof(argv[1]); cfg.ki = atof(argv[2]); Serial.println("OK G");
  } else if (!strcmp(c, "U") && argc >= 2) { cfg_set("stop_mm", atof(argv[1])); Serial.printf("OK U %.0f\n", cfg.stop_mm);
  } else if (!strcmp(c, "SET") && argc >= 3) {
    for (char *p = argv[1]; *p; p++) *p = tolower(*p);
    if (cfg_set(argv[1], atof(argv[2]))) {
      if (!strcmp(argv[1], "pwm_hz")) { stop_all(); pwm_begin(); }
      Serial.printf("OK SET %s %s%s\n", argv[1], argv[2], needs_reboot(argv[1]) ? " (SAVE, then press EN to apply)" : "");
    } else Serial.printf("ERR unknown setting %s (GET lists them)\n", argv[1]);
  } else if (!strcmp(c, "GET")) { cfg_print();
  } else if (!strcmp(c, "SAVE")) { cfg_save(); Serial.println("OK SAVE");
  } else if (!strcmp(c, "DEFAULTS")) { stop_all(); cfg_defaults(); pwm_begin(); Serial.println("OK DEFAULTS (not saved: send SAVE)");
  } else if (!strcmp(c, "PING")) { Serial.printf("OK PONG %s\n", FW_VERSION);
  } else Serial.printf("ERR unknown or incomplete command %s\n", c);
}

// ------------------------------------------------------------------ local LCD screen (before the Pi talks)
static void lcd_local(uint32_t now) {
  if (lcd_from_pi || !lcd_a) return;
  char l1[24], l2[24];
  if (bat_mv) snprintf(l1, sizeof l1, "Living Map %4.1fV", bat_mv / 1000.0f); else snprintf(l1, sizeof l1, "Living Map");
  if ((now / 3000) % 2 == 0) {
    if (us_mm == -1) snprintf(l2, sizeof l2, "No Pi  US --");
    else if (us_mm == 9999) snprintf(l2, sizeof l2, "No Pi  US >4m");
    else snprintf(l2, sizeof l2, "No Pi  US %.2fm", us_mm / 1000.0f);
  } else {
    if (!isnan(t_c)) snprintf(l2, sizeof l2, "IMU %s T%.1fC", imu_ok ? "ok" : "--", t_c);
    else snprintf(l2, sizeof l2, "IMU %s T --", imu_ok ? "ok" : "--");
  }
  lcd_text(0, l1); lcd_text(1, l2);
  if (cfg.lcd_rows == 4) { lcd_text(2, "waiting for the Pi"); lcd_text(3, FW_VERSION + 11); }
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  int outs[] = {PIN_L_IN1, PIN_L_IN2, PIN_R_IN1, PIN_R_IN2, PIN_L_EN, PIN_R_EN, PIN_US_TRIG, PIN_LED, PIN_BUZZ};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);
  cfg_load();
  buzz_set(false);
  pwm_begin();
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(20);
  lcd_begin();
  lcd_text(0, "Living Map"); lcd_text(1, "starting: still!");
  for (int i = 0; i < 40; i++) { lcd_service(); delay(2); }
  imu_begin();                                  // ~1.7 s: the robot must not move
  temp_begin();
  enc_begin();
  pinMode(PIN_US_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), us_isr, CHANGE);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  bat_measure();
  beep(80);
  Serial.printf("OK boot %s\n", FW_VERSION);
  cfg_print();
  print_status();
}

static char buf[96];
static int blen = 0;
static uint32_t t_prev = 0, t_bat = 0, t_q = 0, t_lowbeep = 0, tilt_since = 0;
static bool us_was_block = false;

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') { if (blen) { buf[blen] = 0; handle(buf); } blen = 0; }
    else if (blen < (int)sizeof(buf) - 1) buf[blen++] = ch;
  }
  uint32_t now = millis();
  if (mode != STOP && now - last_cmd > (uint32_t)cfg.wd_ms) {
    stop_all(); wd_tripped = true;
    if (lcd_from_pi) lcd_text(cfg.lcd_rows - 1, "!PI LINK LOST");
  }
  us_service(now);
  buzz_service(now);

  if (now - t_prev >= (uint32_t)LOOP_MS) {
    float dt = (now - t_prev) / 1000.0f;
    if (dt > 0.1f) dt = 0.1f;
    t_prev = now;
    imu_update(dt, mode == STOP || (loop_l.target == 0 && loop_r.target == 0 && mode != RAW));
    // tilt: stuck on an obstacle or tipping over -> stop until level again
    if (imu_ok && cfg.tilt_stop_deg > 0) {
      if (tilt_deg > cfg.tilt_stop_deg) {
        if (!tilt_since) tilt_since = now;
        if (now - tilt_since > 300 && !tilt_block) { tilt_block = true; beep(600); }
      } else if (tilt_deg < cfg.tilt_stop_deg - 5) { tilt_since = 0; tilt_block = false; }
    }
    bool near = cfg.stop_mm > 0 && us_mm > 0 && us_mm < 9999 && us_mm < cfg.stop_mm;
    us_block = false;
    if (tilt_block) {
      side_raw(side_l, 0); side_raw(side_r, 0);
    } else if (mode == SPEED) {
      float tl = loop_l.target, tr = loop_r.target, fwd = (tl + tr) / 2;
      if (near && fwd > 0) { loop_l.target = tl - fwd; loop_r.target = tr - fwd; us_block = true; }
      loop_update(loop_l, side_l, 0, dt);
      loop_update(loop_r, side_r, 1, dt);
      loop_l.target = tl; loop_r.target = tr;
    } else if (mode == RAW) {
      float rl = raw_l, rr = raw_r, fwd = (rl + rr) / 2;
      if (near && fwd > 0) { rl -= fwd; rr -= fwd; us_block = true; }
      if (cfg.enc_mode == 1) { slot_dir[0] = rl >= 0 ? 1 : -1; slot_dir[1] = rr >= 0 ? 1 : -1; }
      side_raw(side_l, rl); side_raw(side_r, rr);
    }
    if (us_block && !us_was_block) beep(60);
    us_was_block = us_block;
    digitalWrite(PIN_LED, mode != STOP ? HIGH : ((now / 500) % 2));
    if (stream) {
      int flags = (us_block ? 1 : 0) | (wd_tripped ? 2 : 0) | (side_has_enc(0) ? 0 : 4) | (side_has_enc(1) ? 0 : 8) |
                  (tilt_block ? 16 : 0) | (imu_ok ? 0 : 32);
      Serial.printf("E %ld %ld %d %d %lu %d %d\n", side_count(0), side_count(1),
                    analogRead(PIN_MQ7) << 4, analogRead(PIN_MQ4) << 4, (unsigned long)now, us_mm, flags);
      if (imu_ok)
        Serial.printf("I %ld %ld %d %d %d %d %d %d %d\n", (long)lround(yaw * 1000), (long)lroundf(yaw_rate * 1000),
                      (int)lroundf(tilt_deg * 10), (int)lroundf(ax_g * 1000), (int)lroundf(ay_g * 1000),
                      (int)lroundf(az_g * 1000), (int)lroundf(gx_r * 1000), (int)lroundf(gy_r * 1000),
                      (int)lroundf(gz_r * 1000));
    }
    lcd_local(now);
    lcd_service();
  }
  temp_service(now, stream != 0);
  if (stream == 2 && now - t_q >= 100) { t_q = now; Serial.printf("Q %ld %ld\n", raw_count(0), raw_count(1)); }
  if (now - t_bat >= 1000) {
    t_bat = now;
    bat_measure();
    if (stream) Serial.printf("B %lu\n", (unsigned long)bat_mv);
    if (bat_low() && now - t_lowbeep > 15000) { t_lowbeep = now; beep(150); }
  }
}
