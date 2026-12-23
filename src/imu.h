// BMI270 through its FIFO: the sensor keeps every sample while the screen is being drawn.
// M5Unified resets the chip and loads its firmware; this only changes ranges, rate and FIFO.
#pragma once
#include <M5Unified.h>
#include "angle.h"

class Imu270 {
 public:
  static constexpr float RATE = 200.0f;
  bool begin() {
    if (rd(0x00) != 0x24) return false;
    wr(0x7C, 0x00);               // power save off
    wr(0x40, 0xA9); wr(0x41, 1);  // accel 200 Hz, normal filter, +-4 g
    wr(0x42, 0xE9); wr(0x43, 1);  // gyro 200 Hz, normal filter, +-1000 dps
    wr(0x48, 0x00);               // FIFO: no time frames, overwrite when full
    wr(0x49, 0xC0);               // FIFO: accel + gyro, no headers
    int zx = rd(0x3C) & 0x7F;     // Bosch's gyro cross-axis trim, 7-bit signed
    zx_ = (zx > 63 ? zx - 128 : zx) / 512.0f;
    delay(60);
    // Confirm which half of a frame is accel by comparing with the plain data registers.
    flush(); delay(12);
    int16_t f[6], r[3];
    if (!bytes(0x0C, r, 6) || length() < 12 || !bytes(0x26, f, 12)) return false;
    long g = 0, a = 0;
    for (int i = 0; i < 3; i++) { g += labs((long)f[i] - r[i]); a += labs((long)f[i + 3] - r[i]); }
    accelAt_ = a <= g ? 3 : 0;
    flush();
    t0_ = micros(); total_ = 0;
    return true;
  }
  // Calls fn(accel g, gyro rad/s, dt) for each waiting sample. Returns false if samples were lost.
  template <class F> bool read(F fn) {
    int len = length();
    if (len >= 2028) { flush(); t0_ = micros(); total_ = 0; return false; }
    int frames = len / 12;
    while (frames > 0) {
      int16_t b[16 * 6];
      int n = frames > 16 ? 16 : frames;
      if (!bytes(0x26, b, n * 12)) return false;
      for (int i = 0; i < n; i++) {
        const int16_t* a = b + i * 6 + accelAt_;
        const int16_t* g = b + i * 6 + (3 - accelAt_);
        if (g[0] == INT16_MIN && g[1] == INT16_MIN) continue;   // "no data" marker
        constexpr float A = 1.0f / 8192.0f, G = 1000.0f / 32768.0f / ka::DEG;
        fn(ka::V3{a[0] * A, a[1] * A, a[2] * A}, ka::V3{(g[0] - zx_ * g[2]) * G, g[1] * G, g[2] * G}, dt_);
      }
      total_ += n; frames -= n;
    }
    uint32_t el = micros() - t0_;
    if (el > 10000000u) {         // the sensor's clock is a little off: measure its real sample time
      float d = el * 1e-6f / total_;
      if (fabsf(d * RATE - 1) < 0.05f) dt_ = d;
      t0_ += el; total_ = 0;
    }
    return true;
  }
  float dt() const { return dt_; }

 private:
  static constexpr uint8_t ADDR = 0x68;
  static constexpr uint32_t HZ = 400000;
  uint8_t rd(uint8_t r) { return M5.In_I2C.readRegister8(ADDR, r, HZ); }
  void wr(uint8_t r, uint8_t v) { M5.In_I2C.writeRegister8(ADDR, r, v, HZ); delay(1); }
  bool bytes(uint8_t r, void* p, size_t n) { return M5.In_I2C.readRegister(ADDR, r, (uint8_t*)p, n, HZ); }
  void flush() { wr(0x7E, 0xB0); }
  int length() { uint8_t b[2] = {0, 0}; bytes(0x24, b, 2); return b[0] | (b[1] & 0x3F) << 8; }
  float zx_ = 0, dt_ = 1.0f / RATE;
  int accelAt_ = 3;
  uint32_t t0_ = 0, total_ = 0;
};
