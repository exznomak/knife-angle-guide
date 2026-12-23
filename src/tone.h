// A continuous tone whose pitch can change without clicks. Its own task fills the buffers, so they
// can be short: drawing the screen does not hold it up.
#pragma once
#include <M5Unified.h>

class Tone {
 public:
  void begin() {
    auto c = M5.Speaker.config();
    c.dma_buf_len = 128;          // the library default holds 93 ms of sound at 22050 Hz; this is 35 ms
    c.dma_buf_count = 6;
    M5.Speaker.config(c);
    M5.Speaker.begin();
    M5.Speaker.setVolume(110);
    xTaskCreatePinnedToCore([](void* t) { for (;;) { ((Tone*)t)->run(); vTaskDelay(pdMS_TO_TICKS(3)); } },
                            "tone", 4096, this, 2, nullptr, 0);
  }
  void set(float hz, bool on) { hz_ = hz; want_ = on ? 1.0f : 0.0f; }
  void beep(float hz, int ms) { M5.Speaker.tone(hz, ms, 1); }

 private:
  void run() {
    while ((want_ > 0 || amp_ > 0) && M5.Speaker.isPlaying(CH) < 2) {
      int16_t* b = buf_[next_];
      next_ = (next_ + 1) % 3;
      float hz = hz_, want = want_;
      for (int i = 0; i < N; i++) {
        amp_ += constrain(want - amp_, -0.004f, 0.004f);
        cur_ += (hz - cur_) * 0.01f;
        ph_ += cur_ / RATE;
        if (ph_ >= 1) ph_ -= 1;
        b[i] = (int16_t)(sinf(ph_ * 6.2831853f) * amp_ * 9000);
      }
      if (want == 0 && amp_ < 0.004f) amp_ = 0;
      M5.Speaker.playRaw(b, N, RATE, false, 1, CH, false);
    }
  }
  static constexpr int N = 128, RATE = 16000, CH = 0;   // three 8 ms buffers
  int16_t buf_[3][N];
  int next_ = 0;
  volatile float hz_ = 660, want_ = 0;                  // set by the main loop, read by the task
  float cur_ = 660, amp_ = 0, ph_ = 0;
};
