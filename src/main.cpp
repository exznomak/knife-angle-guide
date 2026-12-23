// Knife angle guide for the M5StickS3. Front button = A, side button = B.
#include <M5Unified.h>
#include <Preferences.h>
#include "angle.h"
#include "imu.h"
#include "tone.h"

using namespace ka;

enum Screen { MENU, ZERO_A, ZERO_B, LIVE, TARGET, LEVEL, TEST, CAL };
static const char* MENU_ITEMS[] = {"Sharpen", "Target angle", "Level the stone", "Accuracy test",
                                   "Calibrate", "Sound", "Flip screen"};
constexpr int MENU_N = 7;
constexpr uint32_t OFF_AFTER_MS = 10 * 60 * 1000;

static Imu270 imu;
static Tone tone_;
static Tracker tracker;
static Live live;
static Blade& blade = live.blade;
static AccelCal cal;
static Level level_;
static M5Canvas cv(&M5.Display);
static Preferences prefs;

static Screen screen = MENU;
static int menuAt = 0, target = 15, rotation_ = 1;
static bool sound = true, calibrated = false, imuOk = false, logging = false;
static bool started = false;
static uint32_t lastMove = 0, noteUntil = 0;
static String note;

static Capture cap;
static CalFlow calFlow;
static int levelStep = 0;
static V3 levelFirst;
static float levelTilt = 0;

static void say(const char* s, int ms = 1800) { note = s; noteUntil = millis() + ms; }

static void save() {
  prefs.putInt("target", target); prefs.putBool("sound", sound); prefs.putInt("rot", rotation_);
}

static void go(Screen s) {
  screen = s;
  cap.cancel();
  lastMove = millis();
  if (s == CAL) calFlow.reset();
  live.begin(0);
  if (s == LEVEL) levelStep = 0;
  if (s == ZERO_A) live.clear();
}

static void onSample(const V3& raw, const V3& gyro, float dt) {
  V3 a = cal.apply(raw);
  if (!started) { tracker.reset(a); tracker.settle(2.5f); started = true; }
  tracker.update(a, gyro, dt);
  cap.feed(raw, a, tracker.still(), dt);
  if (!tracker.still()) lastMove = millis();
  if (screen == LIVE) live.sample(tracker, gyro, dt, target);
}

static void saveCal() {
  if (prefs.putBytes("cal", &calFlow.fit, sizeof calFlow.fit) == sizeof calFlow.fit) {
    cal = calFlow.fit; calibrated = true; started = false;   // restart the tracker, corrected
    note = "Saved " + String(calFlow.worst, 1) + " mg max"; noteUntil = millis() + 3000;
    tone_.beep(1300, 200);
  } else say("Save failed");
  go(MENU);
}

static void buttons() {
  bool a = M5.BtnA.wasClicked(), b = M5.BtnB.wasClicked(), ha = M5.BtnA.wasHold(), hb = M5.BtnB.wasHold();
  if (a || b || ha || hb) lastMove = millis();
  if (ha && screen != MENU) { if (screen == TARGET) save(); go(MENU); return; }
  switch (screen) {
    case MENU:
      if (b) menuAt = (menuAt + 1) % MENU_N;
      if (a) switch (menuAt) {
        case 0: go(ZERO_A); if (!calibrated) say("Not calibrated yet"); break;
        case 1: go(TARGET); break;
        case 2: go(LEVEL); break;
        case 3: go(TEST); cap.start(); break;
        case 4: go(CAL); break;
        case 5: sound = !sound; save(); break;
        case 6: rotation_ = rotation_ == 1 ? 3 : 1; M5.Display.setRotation(rotation_); save(); break;
      }
      break;
    case ZERO_A: if (a) cap.start(); break;
    case ZERO_B:
      if (a) cap.start();
      if (hb) { say("One side only"); go(LIVE); }
      break;
    case LIVE:
      if (a) { sound = !sound; save(); }
      if (b) { target = nextTarget(target); save(); }
      if (hb) go(ZERO_A);
      break;
    case TARGET:
      if (a) target = min(40, target + 1);
      if (b) target = max(5, target - 1);
      break;
    case LEVEL: if (a) { if (levelStep == 2) levelStep = 0; cap.start(); } break;
    case TEST: if (a) cap.start(); break;
    case CAL:
      if (a) go(CAL);
      if (hb && calFlow.finished()) saveCal();   // the check failed, but the user wants it anyway
      break;
  }
}

static void captures() {
  if (screen == CAL && !calFlow.finished() && cap.idle() && tracker.still()) cap.start();
  if (!cap.take()) return;
  V3 up = cap.up();
  switch (screen) {
    case ZERO_A:
    case TEST:
      blade.zeroA(up); tone_.beep(880, 90);
      if (screen == ZERO_A) screen = ZERO_B;
      break;
    case ZERO_B:
      if (angleDeg(up, blade.faceUp[0]) < 90) { say("Turn the knife over"); tone_.beep(300, 200); break; }
      if (!blade.zeroB(up)) { say("Not flat. Try again"); tone_.beep(300, 200); break; }
      tone_.beep(1100, 120); live.begin(1); screen = LIVE;
      break;
    case LEVEL:
      tone_.beep(880, 90);
      if (levelStep == 0) { levelFirst = up; levelStep = 1; }
      else { levelTilt = level_.solve(levelFirst, up); levelStep = 2; }
      break;
    case CAL:
      switch (calFlow.add(cap.raw())) {
        case CalFlow::FACE: tone_.beep(880, 90); break;
        case CalFlow::FITTED: tone_.beep(1100, 200); break;
        case CalFlow::LEAN: tone_.beep(1000, 90); break;
        case CalFlow::PASS: saveCal(); break;
        case CalFlow::BAD_FIT: say("Failed. Start again"); tone_.beep(300, 300); break;
        case CalFlow::FAIL: tone_.beep(300, 300); break;
        case CalFlow::NONE: break;
      }
      break;
    default: break;
  }
}

static void text(int x, int y, const lgfx::IFont* f, uint32_t col, const String& s, int datum = top_left) {
  cv.setFont(f); cv.setTextColor(col); cv.setTextDatum((textdatum_t)datum); cv.drawString(s, x, y);
}

static void steps(const char* title, const char* l1, const char* l2, const char* l3 = "") {
  int w = cv.width();
  text(6, 5, &fonts::FreeSansBold9pt7b, TFT_ORANGE, title);
  text(6, 34, &fonts::Font2, TFT_WHITE, l1);
  text(6, 52, &fonts::Font2, TFT_WHITE, l2);
  text(6, 70, &fonts::Font2, TFT_WHITE, l3);
  if (cap.on()) text(w / 2, cv.height() - 14, &fonts::Font2, TFT_CYAN,
                   tracker.still() ? "Measuring..." : "Hold still...", middle_center);
}

static void drawLive() {
  int w = cv.width(), h = cv.height();
  float lift = blade.lift(tracker.up(), live.side), err = live.feedback.shown - target;
  uint32_t col = fabsf(err) <= GOOD ? TFT_GREEN : fabsf(err) <= NEAR ? TFT_YELLOW : TFT_RED;
  String who = blade.both ? (live.side ? "SIDE B" : "SIDE A") : "ONE SIDE";
  text(4, 3, &fonts::Font2, TFT_ORANGE, who);
  text(w - 4, 3, &fonts::Font2, TFT_WHITE, String(sound ? "" : "mute ") + "target " + target, top_right);
  if (lift < 4) {
    // Knife flat again: this should read close to 0. A larger number means the strap moved.
    text(w / 2, h / 2 - 12, &fonts::FreeSansBold18pt7b, TFT_CYAN, "flat " + String(lift, 2), middle_center);
    text(w / 2, h / 2 + 16, &fonts::Font2, TFT_WHITE, checkStrap(lift, tracker) ? "strap moved? hold B: zero" :
         tracker.stillSeconds() < STRAP_WAIT || tracker.settling() ? "hold still to check" : "zero is good", middle_center);
  } else {
    text(w / 2, h / 2 - 10, &fonts::Font7, tracker.settling() ? TFT_DARKGREY : col, String(live.feedback.shown, 1), middle_center);
    const char* hint = fabsf(err) <= GOOD ? "GOOD" : err > 0 ? "lower the spine" : "raise the spine";
    text(w / 2, h / 2 + 27, &fonts::Font2, col, tracker.settling() ? "settling" : hint, middle_center);
  }
  for (int s = 0; s < 2; s++) {
    if (s && !blade.both) break;
    String t = String(s ? "B " : "A ") + live.passes[s] + "x";
    if (live.stats[s].n > 5) t += " " + String((float)live.stats[s].mean, 1) + "~" + String(live.stats[s].sd(), 1);
    text(s ? w - 4 : 4, h - 18, &fonts::Font2, TFT_LIGHTGREY, t, s ? top_right : top_left);
  }
  if (blade.both && w > 200 && live.stats[0].n > 5 && live.stats[1].n > 5)
    text(w / 2, h - 30, &fonts::Font0, TFT_WHITE,
         "total edge " + String((float)(live.stats[0].mean + live.stats[1].mean), 1), middle_center);
}

static void draw() {
  int w = cv.width(), h = cv.height();
  cv.fillScreen(TFT_BLACK);
  V3 up = tracker.up();
  switch (screen) {
    case MENU:
      for (int i = 0; i < MENU_N; i++) {
        int y = 2 + i * 17;
        if (i == menuAt) cv.fillRoundRect(0, y - 1, w, 17, 3, 0x0339);
        String s = MENU_ITEMS[i];
        if (i == 1) s += ": " + String(target);
        if (i == 4 && !calibrated) s += "  (do first)";
        if (i == 5) s += sound ? ": on" : ": off";
        text(6, y, &fonts::Font2, TFT_WHITE, s);
      }
      text(w - 4, h - 14, &fonts::Font2, TFT_DARKGREY, String(M5.Power.getBatteryLevel()) + "%", top_right);
      break;
    case ZERO_A:
      steps("Zero side A", "Strap the stick to the handle.", "Lay the blade flat, still.", "Press A.");
      break;
    case ZERO_B:
      steps("Zero side B", "Turn the knife over.", "Lay it flat, still. Press A.", "Hold B: one side only");
      break;
    case LIVE: drawLive(); break;
    case TARGET:
      text(w / 2, h / 2 - 8, &fonts::Font7, TFT_GREEN, String(target), middle_center);
      text(w / 2, h - 28, &fonts::Font2, TFT_WHITE, "A +   B -", middle_center);
      text(w / 2, h - 11, &fonts::Font2, TFT_LIGHTGREY, "hold A: save", middle_center);
      break;
    case LEVEL:
      if (levelStep == 0) steps("Level 1 of 2", "Lay the stick on the stone,", "screen up. Press A.");
      else if (levelStep == 1) steps("Level 2 of 2", "Turn it half a turn, flat,", "same place. Press A.");
      else {
        float t = level_.tilt(up);
        steps("Stone tilt", ("Measured " + String(levelTilt, 2) + " deg").c_str(), "Shim until under 0.2", "");
        text(w / 2, 96, &fonts::FreeSansBold18pt7b, t < 0.2f ? TFT_GREEN : TFT_RED, String(t, 2), middle_center);
      }
      break;
    case TEST: {
      float a = angleDeg(up, blade.faceUp[0]);
      text(6, 5, &fonts::FreeSansBold9pt7b, TFT_ORANGE, "Accuracy test");
      if (cap.on()) text(w / 2, h / 2, &fonts::Font4, TFT_CYAN, "hold still", middle_center);
      else {
        text(w / 2, h / 2 - 6, &fonts::FreeSansBold24pt7b, tracker.still() ? TFT_GREEN : TFT_LIGHTGREY, String(a, 2), middle_center);
        text(w / 2, h - 34, &fonts::Font2, TFT_WHITE, "200 mm rises " + String(200 * sinf(a / DEG), 1) + " mm", middle_center);
      }
      text(w / 2, h - 12, &fonts::Font2, TFT_LIGHTGREY, "A: zero here", middle_center);
      break;
    }
    case CAL: {
      if (calFlow.finished()) {
        steps("Check failed", ("Error " + String(calFlow.worst, 1) + " mg, limit " + String(MAX_RESIDUAL_MG, 0)).c_str(),
              "Press A: calibrate again", "Hold B: use it anyway");
        break;
      }
      bool lean = calFlow.checking();
      uint8_t done = lean ? calFlow.covered : calFlow.have;
      uint8_t now = CalFlow::leanSides(up);
      int flat = sideUp(up);
      if (!lean) now = flat >= 0 ? 1 << flat : 0;
      text(6, 5, &fonts::FreeSansBold9pt7b, TFT_ORANGE, lean ? "Check calibration" : "Calibrate");
      text(6, 30, &fonts::Font2, TFT_WHITE, lean ? "Lean it at about 45 degrees." : "Rest it on all six sides.");
      text(6, 47, &fonts::Font2, TFT_WHITE, lean ? "Beep, then lean another way." : "Wait for a beep each time.");
      for (int i = 0; i < 6; i++) {
        int x = 10 + i * (w - 20) / 6;
        bool have = done >> i & 1;
        cv.fillRoundRect(x, 76, (w - 20) / 6 - 4, 20, 4, have ? TFT_DARKGREEN : TFT_DARKGREY);
        if (now >> i & 1) cv.drawRoundRect(x - 2, 74, (w - 20) / 6, 24, 5, TFT_CYAN);
      }
      text(w / 2, h - 14, &fonts::Font2, TFT_CYAN,
           now && !(now & ~done) ? (lean ? "Done. Lean another way" : "Done. Next side") : lean && !now ? "Lean it more" : tracker.still() ? "Measuring..." : "Hold still", middle_center);
      break;
    }
  }
  if ((int32_t)(noteUntil - millis()) > 0) {
    cv.fillRoundRect(8, h / 2 - 16, w - 16, 32, 6, TFT_MAROON);
    text(w / 2, h / 2, &fonts::Font2, TFT_WHITE, note, middle_center);
  }
  cv.pushSprite(0, 0);
}

static void serialPort() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'l') logging = !logging;          // stream readings as CSV
    if (c == 'i') {
      V3 b = tracker.bias();
      Serial.printf("knife-angle imu=%d cal=%d offset=%.4f,%.4f,%.4f gain=%.4f,%.4f,%.4f bias_dps=%.3f,%.3f,%.3f dt_us=%.1f screen=%d batt=%d\n",
        imuOk, calibrated, cal.offset.x, cal.offset.y, cal.offset.z, cal.gain.x, cal.gain.y, cal.gain.z,
        b.x * DEG, b.y * DEG, b.z * DEG, imu.dt() * 1e6f, screen, (int)M5.Power.getBatteryLevel());
    }
  }
  static uint32_t last = 0;
  if (logging && millis() - last >= 50) {
    last = millis();
    V3 u = tracker.up(), l = tracker.linear();
    Serial.printf("%lu,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%d,%.2f,%d\n", (unsigned long)last, u.x, u.y, u.z,
                  l.x, l.y, l.z, tracker.still(), live.feedback.shown, live.side);
  }
}

void setup() {
  auto cfg = M5.config();
  cfg.internal_mic = false;
  M5.begin(cfg);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);                    // never wait for a PC that is not listening
  prefs.begin("knife", false);
  target = constrain(prefs.getInt("target", 15), 5, 40);
  sound = prefs.getBool("sound", true);
  rotation_ = prefs.getInt("rot", 1) == 3 ? 3 : 1;
  AccelCal c;
  if (prefs.getBytesLength("cal") == sizeof c && prefs.getBytes("cal", &c, sizeof c) == sizeof c) { cal = c; calibrated = true; }
  M5.Display.setRotation(rotation_);
  M5.Display.setBrightness(160);
  cv.setColorDepth(16);
  cv.createSprite(M5.Display.width(), M5.Display.height());
  M5.BtnA.setHoldThresh(700);
  M5.BtnB.setHoldThresh(700);
  tone_.begin();
  imuOk = imu.begin();
  lastMove = millis();
}

void loop() {
  M5.update();
  serialPort();
  if (!imuOk) {
    cv.fillScreen(TFT_BLACK);
    text(6, 20, &fonts::Font2, TFT_RED, "Motion sensor not found");
    cv.pushSprite(0, 0);
    delay(500);
    imuOk = imu.begin();
    return;
  }
  if (!imu.read(onSample)) { started = false; live.feedback.valid = false; tracker.settle(2.5f); }
  buttons();
  captures();

  tone_.set(pitchHz(live.feedback.audio - target), screen == LIVE && sound && live.toneOn(tracker));

  static uint32_t lastDraw = 0;
  if (millis() - lastDraw >= 40) { lastDraw = millis(); draw(); }
  if (millis() - lastMove > OFF_AFTER_MS) M5.Power.powerOff();
  delay(1);
}
