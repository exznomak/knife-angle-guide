// Knife angle math. Plain C++ with no Arduino code, so test/sim.cpp runs exactly what the stick runs.
// All vectors are in the sensor's own frame. Accel in g, gyro in rad/s. "Up" is what a resting
// accelerometer reads.
#pragma once
#include <math.h>
#include <stdint.h>

namespace ka {

constexpr float DEG = 57.29577951f;

struct V3 {
  float x, y, z;
  constexpr V3(float x = 0, float y = 0, float z = 0) : x(x), y(y), z(z) {}
  V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  V3 operator*(float s) const { return {x * s, y * s, z * s}; }
};
inline float dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float norm(const V3& a) { return sqrtf(dot(a, a)); }
inline V3 unit(const V3& a) { float n = norm(a); return n > 1e-9f ? a * (1.0f / n) : V3{0, 0, 1}; }
// atan2 keeps full precision near 0 and 180 degrees, where acos does not.
inline float angleDeg(const V3& a, const V3& b) { return atan2f(norm(cross(a, b)), dot(a, b)) * DEG; }

// ---- Accelerometer calibration: offset and scale per axis from six resting poses.
struct AccelCal {
  V3 offset{0, 0, 0};
  V3 gain{1, 1, 1};
  V3 apply(const V3& r) const {
    return {(r.x - offset.x) * gain.x, (r.y - offset.y) * gain.y, (r.z - offset.z) * gain.z};
  }
};

// Which of the six sides is up: 0..5 = +x -x +y -y +z -z, or -1 if the stick leans over ~35 degrees.
inline int sideUp(const V3& a) {
  V3 u = unit(a);
  const float v[3] = {u.x, u.y, u.z};
  for (int i = 0; i < 3; i++)
    if (fabsf(v[i]) > 0.82f) return i * 2 + (v[i] < 0);
  return -1;
}

// Gravity is 1 g in every pose, so the poses do not have to be exactly square: solve
// A x^2 + B y^2 + C z^2 + D x + E y + F z = 1 for the six readings.
inline bool solveAccelCal(const V3 p[6], AccelCal& out) {
  double m[6][7];
  for (int i = 0; i < 6; i++) {
    double x = p[i].x, y = p[i].y, z = p[i].z;
    double row[7] = {x * x, y * y, z * z, x, y, z, 1.0};
    for (int j = 0; j < 7; j++) m[i][j] = row[j];
  }
  for (int c = 0; c < 6; c++) {
    int best = c;
    for (int r = c + 1; r < 6; r++) if (fabs(m[r][c]) > fabs(m[best][c])) best = r;
    if (fabs(m[best][c]) < 1e-4) return false;
    for (int j = 0; j < 7; j++) { double t = m[c][j]; m[c][j] = m[best][j]; m[best][j] = t; }
    for (int r = 0; r < 6; r++) {
      if (r == c) continue;
      double f = m[r][c] / m[c][c];
      for (int j = c; j < 7; j++) m[r][j] -= f * m[c][j];
    }
  }
  double s[6];
  for (int i = 0; i < 6; i++) s[i] = m[i][6] / m[i][i];
  double k = 1.0;
  for (int i = 0; i < 3; i++) {
    if (s[i] <= 0) return false;
    k += s[i + 3] * s[i + 3] / (4 * s[i]);
  }
  float o[3], g[3];
  for (int i = 0; i < 3; i++) {
    o[i] = (float)(-s[i + 3] / (2 * s[i]));
    g[i] = (float)sqrt(s[i] / k);
    if (fabsf(o[i]) > 0.15f || fabsf(g[i] - 1.0f) > 0.08f) return false;  // not a believable sensor
  }
  out.offset = {o[0], o[1], o[2]};
  out.gain = {g[0], g[1], g[2]};
  return true;
}

// Size of the gravity error for one resting reading, in thousandths of g.
inline float residualMg(const AccelCal& c, V3 raw) {
  return 1000 * fabsf(norm(c.apply(raw)) - 1);
}
constexpr float MAX_RESIDUAL_MG = 4;

// The whole calibration: six sides for the fit, then leaning poses for the check. The fit passes
// through its own six readings, so only a pose between two sides can show that one was wrong.
struct CalFlow {
  enum Event { NONE, FACE, FITTED, BAD_FIT, LEAN, PASS, FAIL };
  V3 pose[6];
  uint8_t have = 0, covered = 0;       // one bit for each side, numbered as in sideUp()
  AccelCal fit;
  float worst = 0;
  void reset() { have = covered = 0; worst = 0; }
  bool checking() const { return have == 63; }
  bool finished() const { return covered == 63; }
  static uint8_t leanSides(const V3& up) {
    V3 u = unit(up);
    const float v[3] = {u.x, u.y, u.z};
    uint8_t b = 0;
    if (sideUp(u) < 0)
      for (int i = 0; i < 3; i++) if (fabsf(v[i]) > .5f) b |= 1 << (i * 2 + (v[i] < 0));
    return b;
  }
  Event add(const V3& raw) {
    if (finished()) return NONE;
    if (!checking()) {
      int i = sideUp(raw);
      if (i < 0 || (have >> i & 1)) return NONE;
      pose[i] = raw; have |= 1 << i;
      if (!checking()) return FACE;
      if (solveAccelCal(pose, fit)) return FITTED;
      reset();
      return BAD_FIT;
    }
    uint8_t b = leanSides(fit.apply(raw));
    if (!(b & ~covered)) return NONE;
    worst = fmaxf(worst, residualMg(fit, raw));
    covered |= b;
    return !finished() ? LEAN : worst <= MAX_RESIDUAL_MG ? PASS : FAIL;
  }
};

// ---- Tracks "up" while the knife moves.
// The gyro turns the estimate; gravity only corrects it slowly. The correction passes through two
// low-pass stages, both turned by the gyro. One stage leaves an error that follows the stroke
// speed. Two stages leave an error that follows only the stroke position, which stays on the stone.
// While the knife moves, the steady gap between the two stages also shows how far the gyro's zero
// has drifted, so the bias keeps following the sensor's temperature without a pause.
class Tracker {
 public:
  static constexpr float TAU = 4.0f;         // s, each stage while sharpening
  static constexpr float TAU_SETTLE = 1.0f;  // s, after a flip and at the start of a rest
  static constexpr float TAU_FAST = 0.25f;   // s, once the rest is certain
  static constexpr float REST = 2.0f;        // s of quiet that makes a rest certain
  static constexpr float TAU_BIAS = 8.0f;    // s, bias correction while moving
  static constexpr int WINDOW = 80;          // samples (0.4 s at 200 Hz) used to decide "still"

  void reset(const V3& accel) {
    up_ = unit(accel); mid_ = up_; settle_ = 0; hold_ = 0; clearWindow();
  }
  void settle(float seconds) { settle_ = seconds; hold_ = seconds + TAU; }

  void update(const V3& a, const V3& gyroRaw, float dt) {
    trackStill(a, gyroRaw, dt);
    V3 w = gyroRaw - bias_;
    turn(up_, w, dt);
    turn(mid_, w, dt);
    float tau = resting() ? TAU_FAST : still_ || settle_ > 0 ? TAU_SETTLE : TAU;
    if (settle_ > 0) settle_ -= dt;
    if (hold_ > 0) hold_ -= dt;
    float k = dt / (tau + dt);
    mid_ = mid_ + (a - mid_) * k;     // not normalised: stroke acceleration must average to zero
    up_ = unit(up_ + (mid_ - up_) * k);
    if (!still_ && hold_ <= 0) bias_ = bias_ + cross(up_ - mid_, up_) * (dt / (TAU * TAU_BIAS));
    linear_ = a - up_;
    rate_ = norm(w);
  }

  V3 up() const { return up_; }
  V3 linear() const { return linear_; }      // acceleration without gravity, g
  V3 bias() const { return bias_; }
  float rate() const { return rate_; }       // rad/s
  bool still() const { return still_; }      // quiet now: good enough to average a reading
  bool resting() const { return still_ && stillTime_ >= REST; }   // not just a slow, smooth stroke
  bool settling() const { return settle_ > 0; }
  float stillSeconds() const { return stillTime_; }
  V3 rateVector(const V3& gyroRaw) const { return gyroRaw - bias_; }

  static void turn(V3& v, const V3& w, float dt) {   // exact rotation of a world-fixed vector
    float th = norm(w) * dt;
    if (th < 1e-9f) return;
    V3 k = unit(w) * -1.0f;
    float c = cosf(th), s = sinf(th);
    v = v * c + cross(k, v) * s + k * (dot(k, v) * (1 - c));
  }

 private:
  static constexpr float MAX_BIAS = 8 / DEG;     // any believable gyro offset
  static constexpr float SAME_BIAS = .05f / DEG; // one quiet window is enough within this
  void clearWindow() {
    first_ = sa_ = sg_ = off_ = V3{}; sa2_ = sg2_ = 0; n_ = cand_ = 0; still_ = false; stillTime_ = 0;
  }
  // Only sensor-scale changes get an immediate bias update. A slow tilt can
  // look quiet in a single window. Check gravity over 1.6 s between window
  // centres before accepting a small offset. Keep fast recovery for large steps.
  bool biasAgrees(const V3& ma, const V3& mg, float gyroVariance) {
    const float change = norm(mg - bias_);
    if (haveBias_ && change < SAME_BIAS) {
      cand_ = 0;
      bias_ = bias_ + (mg - bias_) * .2f;
      return true;
    }
    const bool slow = haveBias_ && change < .4f / DEG;
    const float gravityLimit = slow ? .0015f : .0025f;
    if (cand_ && norm(mg - candG_) < .25f / DEG && norm(ma - candA_) < gravityLimit) cand_++;
    else { cand_ = 1; candG_ = mg; candA_ = ma; }
    // Small residuals are quiet enough for capture even while the bias is
    // unconfirmed. Average over the interval to cancel hand tremor.
    candidateSum_ = cand_ == 1 ? mg : candidateSum_ + mg;
    if (cand_ < (slow ? 5 : 3)) return slow;
    constexpr float tremor = .25f / DEG;  // RMS above the resting sensor noise
    bias_ = (slow || gyroVariance > tremor * tremor) ? candidateSum_ * (1.f / cand_) : mg;
    haveBias_ = true; cand_ = 0;
    return true;
  }
  void trackStill(const V3& a, const V3& g, float dt) {
    // Leave still mode before the gravity correction follows a stroke. The smoothed offset
    // catches a gentle start that no single sample shows.
    if (still_) {
      off_ = off_ + (a - rest_ - off_) * (dt / .05f);
      if (norm(a - rest_) > .015f || norm(off_) > .003f || norm(g - bias_) > 3 / DEG) clearWindow();
    }
    if (n_ < WINDOW / 2) first_ = first_ + a;
    sa_ = sa_ + a; sg_ = sg_ + g; sa2_ += dot(a, a); sg2_ += dot(g, g);
    if (still_) stillTime_ += dt;
    if (++n_ < WINDOW) return;
    float inv = 1.0f / n_;
    V3 ma = sa_ * inv, mg = sg_ * inv;
    float va = fmaxf(0, sa2_ * inv - dot(ma, ma)), vg = fmaxf(0, sg2_ * inv - dot(mg, mg));
    // Quiet accel, gyro no worse than a resting hand, about 1 g, and gravity not turning.
    bool q = va < 0.008f * 0.008f && vg < 0.02f * 0.02f && fabsf(norm(ma) - 1.0f) < 0.06f &&
             norm(mg) < MAX_BIAS && norm(first_ * (4 * inv) - ma * 2) < .0025f;
    if (!q) cand_ = 0;
    q = q && biasAgrees(ma, mg, vg);
    if (q) {
      if (!still_) { rest_ = ma; off_ = V3{}; stillTime_ = n_ * dt; }
    } else {
      stillTime_ = 0;
    }
    still_ = q;
    first_ = sa_ = sg_ = V3{}; sa2_ = sg2_ = 0; n_ = 0;
  }
  V3 first_{}, rest_{}, off_{}, candA_{}, candG_{}, candidateSum_{};
  V3 up_{0, 0, 1}, mid_{0, 0, 1}, bias_{}, linear_{}, sa_{}, sg_{};
  float sa2_ = 0, sg2_ = 0, settle_ = 0, hold_ = 0, stillTime_ = 0, rate_ = 0;
  int n_ = 0, cand_ = 0;
  bool still_ = false, haveBias_ = false;
};

// ---- Average of a still period, for zeroing.
class StillAverage {
 public:
  void start() { sum_ = V3{}; n_ = 0; }
  void add(const V3& a) { sum_ = sum_ + a; n_++; }
  int count() const { return n_; }
  V3 mean() const { return sum_ * (1.0f / (n_ ? n_ : 1)); }
 private:
  V3 sum_{};
  int n_ = 0;
};

// ---- One-second reading, taken only while the stick is still. The delay skips the button press.
class Capture {
 public:
  void start() { on_ = true; done_ = false; wait_ = .4f; raw_.start(); cor_.start(); }
  void cancel() { on_ = done_ = false; }
  bool on() const { return on_; }
  bool idle() const { return !on_ && !done_; }
  void feed(const V3& raw, const V3& corrected, bool still, float dt) {
    if (!on_) return;
    if (wait_ > 0) { wait_ -= dt; return; }
    if (!still) { raw_.start(); cor_.start(); return; }
    raw_.add(raw); cor_.add(corrected);
    if (raw_.count() >= 200) { on_ = false; done_ = true; }
  }
  bool take() { bool d = done_; done_ = false; return d; }
  V3 raw() const { return raw_.mean(); }
  V3 up() const { return unit(cor_.mean()); }
 private:
  bool on_ = false, done_ = false;
  float wait_ = 0;
  StillAverage raw_, cor_;
};

// ---- Blade geometry. faceUp[s] is "up" while side s lies flat on the stone.
struct Blade {
  V3 faceUp[2], center;
  bool both = false;     // false: one side zeroed, angles are from the flat face, taper unknown
  float taper = 0;       // full wedge angle between the two sides, degrees

  void zeroA(const V3& up) { faceUp[0] = unit(up); both = false; taper = 0; }
  // Returns false when the second reading cannot be the other side of the same blade.
  bool zeroB(const V3& up) {
    faceUp[1] = unit(up);
    taper = 180.0f - angleDeg(faceUp[0], faceUp[1]);
    both = taper < 15.0f;
    if (both) center = unit(faceUp[0] - faceUp[1]);
    else taper = 0;
    return both;
  }
  int side(const V3& up) const { return both && dot(up, faceUp[1]) > dot(up, faceUp[0]); }
  // The angle between the blade side and the stone. It holds along a curved edge and at any heading.
  float lift(const V3& up, int s) const { return angleDeg(up, faceUp[s]); }
  // Edge angle on this side, measured from the middle of the blade.
  float edge(const V3& up, int s) const { return both ? angleDeg(up, s ? center * -1 : center) : lift(up, s); }
};

constexpr float GOOD = 1, NEAR = 2;
// Steady on target, then three semitones per degree, starting from the same note.
inline float pitchHz(float error) {
  float over = fminf(fmaxf(fabsf(error) - GOOD, 0), 4);
  return 660 * powf(2.f, (error < 0 ? -over : over) / 4);
}
inline int nextTarget(int target) { return target >= 40 ? 5 : target + 1; }
constexpr float STRAP_WAIT = 3;   // s of rest before a flat reading can be trusted
inline bool checkStrap(float lift, const Tracker& t) {
  return lift > .5f && lift < 4 && t.stillSeconds() >= STRAP_WAIT && !t.settling();
}
struct Feedback {
  float shown = 0, audio = 0;
  bool valid = false;
  void update(float edge, float dt, bool active) {
    if (!active || !valid) shown = audio = edge;
    else {
      shown += (edge - shown) * dt / (.065f + dt);
      audio += (edge - audio) * dt / (.035f + dt);
    }
    valid = active;
  }
};

// ---- Counts passes: one each time the stroke direction reverses.
class Strokes {
 public:
  void reset() { speed_ = 0; v_ = V3{}; ref_ = V3{}; }
  bool update(const V3& linear, const V3& up, const V3& w, float dt) {
    Tracker::turn(v_, w, dt);
    Tracker::turn(ref_, w, dt);
    V3 h = linear - up * dot(linear, up);
    v_ = v_ + h * (9.81f * dt);
    v_ = v_ * (1.0f - dt / 0.4f);          // forget slowly, so drift cannot build up
    float s = norm(v_);
    speed_ = s;
    if (s < 0.07f) return false;
    if (norm(ref_) < 0.5f) { ref_ = unit(v_); return true; }
    if (dot(v_, ref_) < -0.06f) { ref_ = unit(v_); return true; }
    return false;
  }
  float speed() const { return speed_; }
 private:
  V3 v_{}, ref_{};
  float speed_ = 0;
};

// ---- Running mean and spread.
struct Stats {
  uint32_t n = 0;
  double mean = 0, m2 = 0;
  void add(float x) { n++; double d = x - mean; mean += d / n; m2 += d * (x - mean); }
  float sd() const { return n > 1 ? (float)sqrt(m2 / (n - 1)) : 0; }
};

// ---- Everything that happens to a sample while sharpening.
struct Live {
  Blade blade;
  Feedback feedback;
  Strokes strokes;
  Stats stats[2];
  uint32_t passes[2] = {0, 0};
  int side = 0;
  void clear() { stats[0] = stats[1] = Stats{}; passes[0] = passes[1] = 0; begin(0); }
  void begin(int s) { side = s; flip_ = 0; skip_ = 0; feedback.valid = false; strokes.reset(); }
  static bool inUse(float lift) { return lift >= 4 && lift <= 50; }
  void sample(Tracker& t, const V3& gyro, float dt, float target) {
    V3 up = t.up();
    int s = blade.side(up);
    if (s == side) flip_ = 0;
    else if ((flip_ += dt) > .15f) { begin(s); t.settle(2.5f); }
    float edge = blade.edge(up, side);
    bool use = inUse(blade.lift(up, side)) && !t.settling();
    feedback.update(edge, dt, use);
    bool pass = strokes.update(t.linear(), up, t.rateVector(gyro), dt);
    if (!use) return;
    if (pass) passes[side]++;
    if (++skip_ < 10) return;
    skip_ = 0;
    if (strokes.speed() > .05f && fabsf(edge - target) < 10) stats[side].add(edge);
  }
  bool toneOn(const Tracker& t) const { return feedback.valid && !t.resting(); }
 private:
  float flip_ = 0;
  int skip_ = 0;
};

// ---- Level check with the reversal trick: read, turn the stick 180 degrees, read again.
// The stick's own case error flips sign between the readings and cancels.
struct Level {
  V3 caseUp{0, 0, 1};
  bool known = false;
  float solve(const V3& r1, const V3& r2) {
    caseUp = unit(unit(r1) + unit(r2));
    known = true;
    return angleDeg(r1, r2) * 0.5f;
  }
  float tilt(const V3& up) const { return angleDeg(up, caseUp); }
};

}  // namespace ka
