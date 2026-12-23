// Simulates a badly calibrated sensor on a knife being sharpened, and checks angle.h against the truth.
#include "../lib/angle/angle.h"
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
#include <algorithm>
#include <cstring>
using namespace ka;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

struct M { V3 r[3]; };  // rows; maps sensor frame -> world
static V3 mul(const M& m, V3 v) { return {dot(m.r[0], v), dot(m.r[1], v), dot(m.r[2], v)}; }
static V3 tmul(const M& m, V3 v) { return m.r[0] * v.x + m.r[1] * v.y + m.r[2] * v.z; }
static M mm(const M& a, const M& b) {
  M o; V3 c[3];
  for (int j = 0; j < 3; j++) { V3 e = {float(j == 0), float(j == 1), float(j == 2)}; c[j] = mul(a, mul(b, e)); }
  o.r[0] = {c[0].x, c[1].x, c[2].x}; o.r[1] = {c[0].y, c[1].y, c[2].y}; o.r[2] = {c[0].z, c[1].z, c[2].z};
  return o;
}
static M rot(V3 ax, float deg) {
  M o; V3 k = unit(ax); float t = deg / DEG, c = cosf(t), s = sinf(t); V3 col[3];
  for (int j = 0; j < 3; j++) { V3 e = {float(j == 0), float(j == 1), float(j == 2)};
    col[j] = e * c + cross(k, e) * s + k * (dot(k, e) * (1 - c)); }
  o.r[0] = {col[0].x, col[1].x, col[2].x}; o.r[1] = {col[0].y, col[1].y, col[2].y}; o.r[2] = {col[0].z, col[1].z, col[2].z};
  return o;
}

struct Sensor {
  std::mt19937 rng; std::normal_distribution<float> n{0, 1}; std::uniform_real_distribution<float> u{-1, 1};
  V3 off, gain, gb; float gs; M mis;
  Sensor(int seed, float maxBias) : rng(seed) {
    off = {u(rng) * .02f, u(rng) * .02f, u(rng) * .02f}; gain = {1 + u(rng) * .005f, 1 + u(rng) * .005f, 1 + u(rng) * .005f};
    gb = V3{u(rng), u(rng), u(rng)} * (maxBias / DEG); gs = 1 + u(rng) * .01f;
    mis = rot({u(rng), u(rng), u(rng)}, 0.3f);
  }
  float q(float v, float lsb) { return roundf(v / lsb) * lsb; }
  V3 accel(V3 a) { a = a + V3{n(rng), n(rng), n(rng)} * .0016f;
    return {q(a.x * gain.x + off.x, 1 / 8192.f), q(a.y * gain.y + off.y, 1 / 8192.f), q(a.z * gain.z + off.z, 1 / 8192.f)}; }
  V3 gyro(V3 w) { w = mul(mis, w) * gs + gb + V3{n(rng), n(rng), n(rng)} * (.07f / DEG); float l = 1000 / 32768.f / DEG;
    return {q(w.x, l), q(w.y, l), q(w.z, l)}; }
};
constexpr float DT = 1 / 200.f;

// "good": a typical sensor and a firm strap. "harsh": everything at its worst believable value.
struct Scenario {
  const char* name;
  float slope;      // stone, degrees
  float bias;       // largest gyro offset per axis, dps
  float drift;      // largest change of that offset per axis, dps per minute (about 10 C per minute)
  float tremor;     // 9 Hz hand tremor, peak degrees, also while zeroing
  float flex;       // strap flex, degrees per g of stroke acceleration
  float grit;       // vibration on the forward stroke only, one-sided spikes, g
};
static const Scenario SCENARIOS[] = {
  {"good", 0, .5f, 0, .003f, 0, 0},
  {"sloped stone", 1, .5f, 0, .003f, 0, 0},
  {"harsh", .2f, 3, .15f, .012f, .5f, .06f},
};

struct Result { float taperErr, active, display, audio, peak, settling, naive, meanErr, passes, flat, zeroTime; };

// World: z up, stroke along x, edge along y. Blade pose = stone * Rz(heading) * Ry(lift) * flip * mount.
// Runs the same calibration, capture and live code as the stick.
Result run(int seed, const Scenario& sc) {
  Sensor s(seed, sc.bias); auto U = [&](float a) { return s.u(s.rng) * a; };
  M mount = rot({U(1), U(1), U(1)}, 180 * U(1));          // arbitrary strap position
  V3 arm{U(.02f), .10f + U(.04f), .02f};                   // stick on the handle, m from the point that turns
  float taper = 2 + U(1.5f);                               // true wedge angle
  V3 drift = V3{U(1), U(1), U(1)} * (sc.drift / DEG / 60);

  CalFlow cf; CalFlow::Event ev = CalFlow::NONE;
  auto calPose = [&](V3 g) { StillAverage av; g = unit(g); for (int k = 0; k < 200; k++) av.add(s.accel(g)); ev = cf.add(av.mean()); };
  for (int i = 0; i < 6; i++) { float v[3] = {U(.15f), U(.15f), U(.15f)}; v[i / 2] = i % 2 ? -1 : 1; calPose({v[0], v[1], v[2]}); }
  CHECK(ev == CalFlow::FITTED, "cal seed %d", seed);
  for (V3 g : {V3{1, 1, 0}, V3{-1, 0, 1}, V3{0, -1, -1}}) calPose(g + V3{U(.1f), U(.1f), U(.1f)});
  CHECK(ev == CalFlow::PASS, "cal check seed %d: %.1f mg", seed, cf.worst);
  AccelCal cal = cf.fit;

  M st = rot({0, 1, 0}, sc.slope);
  auto knife = [&](int side, float lift, float head) {     // side B is turned over about the long axis
    M b = rot({0, 1, 0}, side ? 180 + taper : 0);
    return mm(rot({0, 0, 1}, head), mm(rot({0, 1, 0}, side ? lift : -lift), b)); };
  Tracker t; Capture cap; Live live; bool sharpening = false, first = true;
  M prev; V3 p1, p2, lastA; int age = 0; float now = 0;
  auto step = [&](M k, V3 linG) {
    k = mm(st, mm(rot({0, 1, 0}, sc.tremor * sinf(56.5f * now)), k)); now += DT;
    V3 pos = mul(k, arm);                                  // the stick swings when the knife turns
    if (age >= 2) linG = linG + (pos - p1 * 2 + p2) * (1 / (DT * DT * 9.81f));
    p2 = p1; p1 = pos; age++;
    M m = mm(k, mm(rot({0, 1, 0}, sc.flex * linG.x), mount));
    if (first) { prev = m; first = false; }
    V3 w{}; for (int j = 0; j < 3; j++) { V3 e = {float(j == 0), float(j == 1), float(j == 2)};
      w = w + cross(tmul(prev, e), tmul(m, e)); }          // body rate from the true pose change
    w = w * (-0.5f / DT); prev = m; s.gb = s.gb + drift * DT;
    V3 raw = s.accel(tmul(m, V3{0, 0, 1} + linG)), g = s.gyro(w);
    lastA = cal.apply(raw);
    if (age == 1) { t.reset(lastA); t.settle(2.5f); }
    t.update(lastA, g, DT); cap.feed(raw, lastA, t.still(), DT);
    if (sharpening) live.sample(t, g, DT, 15); };
  auto rest = [&](int side, float sec) { M m = knife(side, 0, 0); for (int i = 0; i < sec / DT; i++) step(m, {}); };
  auto lift = [&](int side, float a, float b, float sec) { int N = sec / DT;
    for (int i = 1; i <= N; i++) step(knife(side, a + (b - a) * (.5f - .5f * cosf(3.14159f * i / N)), 0), {}); };
  auto flip = [&](int to, float sec) { int N = sec / DT;
    for (int i = 1; i <= N; i++) { float f = .5f - .5f * cosf(3.14159f * i / N); step(rot({0, 1, 0}, (180 + taper) * (to ? f : 1 - f)), {}); } };
  Result R{};
  auto zero = [&](int side) { cap.start(); int i = 0; M m = knife(side, 0, 0);
    while (!cap.take() && i < 6000) { step(m, {}); i++; }
    CHECK(i < 6000, "stuck on hold still, seed %d", seed); R.zeroTime = fmaxf(R.zeroTime, i * DT); return cap.up(); };

  live.blade.zeroA(zero(0)); flip(1, 1.2f);
  CHECK(live.blade.zeroB(zero(1)), "zeroB seed %d", seed);
  live.clear(); live.begin(1); sharpening = true;
  R.taperErr = fabsf(live.blade.taper - taper);
  double e2 = 0, d2 = 0, a2 = 0, n2 = 0, s2 = 0; int n = 0, ns = 0; Stats tru[2]; float real = 0, lastLift = 15;
  lift(1, 0, 15, .6f);
  for (int side : {1, 0}) {
    if (!side) { lift(1, lastLift, 0, .45f); flip(0, .36f); lift(0, 0, 15, .5f); }
    float hz = .9f + U(.35f), amp = .06f + U(.02f), ph = U(3), ph2 = U(3);
    for (int i = 0; i < 60 / DT; i++) {
      float T = i * DT, w = 6.28318f * hz, ramp = fminf(1, T / .5f);
      float a = 15 + ramp * (1.5f * sinf(w * T + ph) + 1.0f * sinf(.31f * T * 6.28f + ph2));     // unsteady hand
      lastLift = a;
      float head = fminf(ramp, (60 - T) / .5f) * (25 * sinf(.2f * T * 6.28f) + 4 * sinf(w * T));
      float x = -amp * w * w * sinf(w * T) / 9.81f * ramp, y = .3f * x;                          // up to ~0.4 g
      V3 noise = V3{s.n(s.rng), s.n(s.rng), s.n(s.rng)} * .03f;
      if (cosf(w * T) > 0) { auto spike = [&] { return (-logf(.5f + .4999f * s.u(s.rng)) - 1) * sc.grit; }; noise = noise + V3{spike(), spike(), spike()}; }
      uint32_t before = live.stats[side].n;
      step(knife(side, a, head), V3{x, y, 0} + noise);
      CHECK(live.side == side || T < .3f, "wrong side seed %d", seed);
      float truth = a + taper / 2, er = live.blade.edge(t.up(), side) - truth;
      if (live.stats[side].n > before) tru[side].add(truth);
      if (!live.feedback.valid) { s2 += er * er; ns++; continue; }
      real += 2 * hz * DT; n++;
      e2 += er * er; d2 += pow(live.feedback.shown - truth, 2); a2 += pow(live.feedback.audio - truth, 2);
      R.peak = fmaxf(R.peak, fabsf(er));
      float nv = live.blade.edge(unit(lastA), side) - truth; n2 += nv * nv;
    }
    CHECK(live.toneOn(t), "tone off while sharpening, seed %d", seed);
  }
  R.active = sqrt(e2 / n); R.display = sqrt(d2 / n); R.audio = sqrt(a2 / n); R.naive = sqrt(n2 / n); R.settling = ns ? sqrt(s2 / ns) : 0;
  for (int k : {0, 1}) R.meanErr = fmaxf(R.meanErr, fabs(live.stats[k].mean - tru[k].mean));
  R.passes = (live.passes[0] + live.passes[1]) / real;
  lift(0, lastLift, 0, .6f); rest(0, STRAP_WAIT + 1.5f); R.flat = live.blade.lift(t.up(), 0);
  CHECK(!checkStrap(R.flat, t), "false strap warning, seed %d: %.2f", seed, R.flat);
  return R;
}

// Each of these failed in an earlier version.
static void review() {
  const V3 up{0, 0, 1};
  std::mt19937 rng(7); std::normal_distribution<float> N(0, 1);
  auto nz = [&](float a) { return V3{N(rng) * a, N(rng) * a, N(rng) * a}; };
  auto feed = [&](Tracker& t, V3 a, V3 dps, float sec) { for (int i = 0; i < sec / DT; i++) t.update(a + nz(.0016f), dps * (1 / DEG) + nz(.07f / DEG), DT); };
  for (float b : {.3f, 1.05f, 3.f, 6.f}) { Tracker t; t.reset(up); feed(t, up, {b, 0, 0}, 2); CHECK(t.still(), "bias %.2f dps never still", b); }
  { Tracker t; t.reset(up); feed(t, up, {0, 0, .6f}, 2); feed(t, up, {}, 2); CHECK(t.still() && norm(t.bias()) * DEG < .1f, "stuck after a wrong first bias"); }
  { Tracker t; t.reset(up); feed(t, up, {}, 3); feed(t, up, {2, 0, 0}, .4f); feed(t, up, {.6f, 0, 0}, 4); CHECK(t.still() && t.resting(), "bias step at rest"); }
  // Gyro zero moves 0.4 dps in a minute of strokes, then stays there. No pause at any time.
  { Tracker t; t.reset(up); feed(t, up, {}, 3); float peak = 0;
    for (int i = 0; i < 24000; i++) { V3 a{.25f * sinf(6.28f * i * DT), 0, 1};
      t.update(a + nz(.03f), V3{0, .4f * fminf(1, i / 12000.f) / DEG, 0} + nz(.07f / DEG), DT); peak = fmaxf(peak, angleDeg(t.up(), up)); }
    printf("0.4 dps drift with no pause: worst error %.2f deg\n", peak); CHECK(peak < .7f, "drift while moving"); }
  for (float hz : {.1f, .2f, .3f, .5f}) { Tracker t; t.reset(up); feed(t, up, {}, 3); int off = 0; float peak = 0;   // 5 cm, slow and smooth
    for (int i = 0; i < 8000; i++) { float w = 6.283f * hz; t.update(V3{-.05f * w * w / 9.81f * sinf(w * i * DT), 0, 1} + nz(.0016f), nz(.07f / DEG), DT);
      if (i > 1000) { off += t.resting(); peak = fmaxf(peak, angleDeg(t.up(), up)); } }
    printf("slow stroke %.1f Hz: tone off %.0f%%, worst error %.2f deg\n", hz, off / 70., peak);
    if (hz > .15f) CHECK(off == 0 && peak < .25f, "slow stroke"); }
  // The same gyro rates with fixed gravity really are bias. They must
  // still be learned, including a return to the original offset.
  for (float offset : {.1f, -.2f, .3f}) {
    Tracker t; t.reset(up);
    for (float rate : {0.f, offset, 0.f}) {
      feed(t, up, {rate,0,0}, 4);
      CHECK(t.resting() && norm(t.bias()*DEG - V3{rate,0,0}) < .03f &&
            angleDeg(up,t.up()) < .05f, "stationary bias %.2f dps", rate);
    }
  }
  // One side read wrong during calibration. How much gets past the check?
  float missed = 0; int caught = 0, all = 0;
  for (int k = 0; k < 6; k++) for (float mg : {-20.f, -12.f, -8.f, -4.f, 4.f, 8.f, 12.f, 20.f}) {
    auto face = [](int i) { V3 v{.08f, -.06f, .07f}; float* f = &v.x; f[i / 2] = i % 2 ? -1 : 1; return unit(v); };
    CalFlow c; CalFlow::Event e = CalFlow::NONE;
    for (int i = 0; i < 6; i++) { V3 v = face(i); if (i == k) (&v.x)[i / 2] *= 1 + mg / 1000; e = c.add(v); }
    for (V3 g : {V3{1, 1, 0}, V3{-1, 0, 1}, V3{0, -1, -1}}) e = c.add(unit(g));
    all++; if (e != CalFlow::PASS) { caught++; continue; }
    for (int d = 0; d < 360; d++) for (int ax = 0; ax < 3; ax++) { float v[3] = {}; v[ax] = sinf(d / DEG); v[(ax + 1) % 3] = cosf(d / DEG); V3 u{v[0], v[1], v[2]};
      missed = fmaxf(missed, angleDeg(c.fit.apply(u), u)); } }
  printf("calibration check: caught %d of %d bad sides, worst error let through %.2f deg\n", caught, all, missed);
  CHECK(missed < .4f, "calibration check too weak");
  CalFlow c; c.have = 63; CHECK(c.add({1, 0, 0}) == CalFlow::NONE, "a flat side must not count as a check");
  float jump = 0; for (float e = -4; e < 4; e += .01f) jump = fmaxf(jump, fabsf(12 * log2f(pitchHz(e + .01f) / pitchHz(e))));
  CHECK(jump < .05f && pitchHz(2) > 700, "pitch jumps %.2f semitones", jump);
}

// A deliberate roll must not become the gyro zero. Start at different points in
// the quiet window, then stop and check that a real rest is recognised again.
static void slowRoll() {
  const V3 up{0,0,1};
  for (float rate : {.1f, .2f, .3f, .5f}) {
    float worst = 0, learned = 0, measured = 0;
    int stuck = 0;
    for (int run = 0; run < 33; ++run) {
      Tracker t; t.reset(up);
      std::mt19937 rng(731 + run);
      std::normal_distribution<float> n(0,1);
      auto noise = [&](float scale) { return run ? V3{n(rng),n(rng),n(rng)} * scale : V3{}; };
      V3 axis = unit(run ? V3{float(run % 5 - 2), 1, 0} : V3{1,0,0});
      float speed = run % 2 ? -rate : rate;
      V3 bias = run ? V3{.4f,-.2f,.3f} : V3{};
      auto step = [&](V3 a, float w) {
        t.update(a + noise(.0016f), (bias + axis*w + noise(.07f)) * (1/DEG), DT);
      };
      for (int i=0; i<800+(run*17)%Tracker::WINDOW; ++i) step(up,0);
      V3 a;
      for (int i=1; i<=2000; ++i) {
        a = mul(rot(axis,-speed*i*DT),up);
        step(a,speed);
        worst = fmaxf(worst,angleDeg(a,t.up()));
        learned = fmaxf(learned,norm(t.bias()*DEG-bias));
      }
      if (!run) measured = angleDeg(up,t.up());
      for (int i=0; i<800; ++i) step(a,0);
      if (!t.resting()) ++stuck;
    }
    printf("Roll %.1f dps, true %.1f measured %.3f deg, noisy suite peak %.3f deg, bias error %.3f dps, stuck %d\n",
           rate,10*rate,measured,worst,learned,stuck);
    CHECK(worst < .15f && learned < .05f && !stuck, "slow roll %.1f dps", rate);
  }
}

static void transitions() {
  const V3 up{0,0,1};
  float peak = 0, oldPeak = 0;
  for (int phase = 0; phase < Tracker::WINDOW; ++phase) {
    Tracker t; t.reset(up);
    for (int i=0; i<400+phase; ++i) t.update(up, {}, DT);
    CHECK(t.still(), "initial rest");
    // Horizontal 10 cm travel, constant blade angle. Include the first sample.
    for (int i=0; i<400; ++i) {
      float ax = .2f*cosf(6.283185f*(i+.5f)*DT);
      t.update({ax,0,1}, {}, DT);
      if (!i) CHECK(!t.still(), "late exit at phase %d", phase);
      peak = fmaxf(peak, angleDeg(up,t.up()));
      CHECK(!checkStrap(1,t), "strap warning in motion");
    }
    for (int i=0; i<800; ++i) t.update(up, {}, DT);
    CHECK(t.still() && checkStrap(.6f,t) && !checkStrap(.4f,t), "rest check");
  }
  printf("80 stroke start phases, max tilt error %.3f deg\n",peak);
  CHECK(peak < .1f, "start transient");
  Tracker t; t.reset(up);
  for (int i=0;i<600;i++) t.update(up,{},DT);
  for (int i=1;i<=400;i++)
    t.update(mul(rot({1,0,0},-2*i*DT),up),{2/DEG,0,0},DT);
  CHECK(!t.still() && norm(t.bias())*DEG < .01f, "slow rotation learned as bias");
  t.reset(up);
  // Slowly varying gyro offset while stationary, as when warming up.
  for (int i=0;i<6000;i++) t.update(up,{.3f*i/6000/DEG,0,0},DT);
  CHECK(fabsf(t.bias().x*DEG-.3f)<.03f, "bias drift");
  AccelCal c;
  CHECK(residualMg(c,{0,0,1.002f}) < MAX_RESIDUAL_MG &&
        residualMg(c,{0,0,.99f}) > MAX_RESIDUAL_MG, "calibration check");
  Blade b;
  b.zeroA(mul(rot({0,1,0},2),up));
  CHECK(fabsf(b.edge(up,0)-2)<.001f,"one face");
  CHECK(b.zeroB(mul(rot({0,1,0},178),up)), "two faces");
  for (int side : {0,1}) for (int heading=0;heading<=90;heading+=5) {
    V3 u = mul(rot(up,heading),mul(rot({0,1,0},side ? 165 : 15),up));
    CHECK(b.side(u)==side && fabsf(b.edge(u,side)-15)<.001f,"tip angle");
  }
  Feedback f;
  float display=0,audio=0,old=15;
  for(int i=0;i<1000;i++) {
    float a=15+1.5f*sinf(6.283185f*i*DT);
    f.update(a,DT,true); old+=(a-old)*DT/.12f;
    if(i<200) continue;
    oldPeak=fmaxf(oldPeak,fabsf(old-a));
    display=fmaxf(display,fabsf(f.shown-a));
    audio=fmaxf(audio,fabsf(f.audio-a));
  }
  printf("1 Hz wobble, peak lag error old %.3f display %.3f audio %.3f deg\n",oldPeak,display,audio);
  CHECK(display<.6f && audio<.35f && audio<display,"feedback delay");
  f.update(90,DT,false); f.update(15,DT,true);
  CHECK(f.shown==15 && f.audio==15 && pitchHz(-1)==660 && pitchHz(1)==660 &&
        pitchHz(-1.1f)<660 && pitchHz(1.1f)>660, "feedback reset and tone");
  CHECK(nextTarget(30)==31 && nextTarget(40)==5,"target range");
}

static float at(std::vector<float> v, float q) { std::sort(v.begin(), v.end()); return v[(size_t)(q * (v.size() - 1))]; }
static void knives(const Scenario& sc) {
  std::vector<Result> all;
  for (int i = 1; i <= 40; i++) all.push_back(run(i, sc));
  auto get = [&](float Result::*f) { std::vector<float> v; for (auto& r : all) v.push_back(r.*f); return v; };
  auto p = [&](const char* n, float Result::*f) { auto v = get(f); printf("  %-28s %.3f / %.3f / %.3f\n", n, at(v, .5f), at(v, .95f), at(v, 1)); };
  printf("%s: 40 knives, 2 minutes each   median / 95%% / max (degrees)\n", sc.name);
  p("taper error", &Result::taperErr); p("error while sharpening", &Result::active); p("with display delay", &Result::display);
  p("with audio filter delay", &Result::audio); p("largest moment", &Result::peak); p("greyed out after a flip", &Result::settling);
  p("average-angle error", &Result::meanErr); p("flat check afterwards", &Result::flat); p("accelerometer only", &Result::naive);
  p("seconds to zero a side", &Result::zeroTime);
  auto c = get(&Result::passes); printf("  passes counted / real        %.2f to %.2f\n", at(c, 0), at(c, 1));
  bool harsh = sc.bias > 1;
  CHECK(at(get(&Result::active), .95f) < (harsh ? .5f : .3f), "%s: moving error", sc.name);
  CHECK(at(get(&Result::flat), 1) < .3f && at(get(&Result::taperErr), 1) < .2f, "%s: flat or taper", sc.name);
  CHECK(at(c, 0) > .9f && at(c, 1) < 1.1f, "%s: passes", sc.name);
}

// No argument runs everything. "checks" or a scenario number runs one part, so parts can run side by side.
int main(int argc, char** argv) {
  const char* only = argc > 1 ? argv[1] : nullptr;
  for (int i = 0; i < 3; i++) if (!only || atoi(only) == i + 1) knives(SCENARIOS[i]);
  if (only && strcmp(only, "checks")) { puts(fails ? "TESTS FAILED" : "PART PASSED"); return fails != 0; }
  slowRoll();
  transitions();
  review();
  // Level: 0.8 degree stone and a case that is itself 1 degree crooked.
  M c = rot({1, .4f, 0}, 1); V3 n = unit(tmul(rot({0, 1, 0}, .8f), {0, 0, 1}));
  Level L; float t = L.solve(mul(c, n), mul(c, tmul(rot({0, 0, 1}, 180), n)));
  printf("level: true 0.800, measured %.3f\n", t); CHECK(fabsf(t - .8f) < .02f, "level");
  AccelCal bad; V3 same[6]; for (auto& s : same) s = {0, 0, 1}; CHECK(!solveAccelCal(same, bad), "same pose accepted");
  puts(fails ? "TESTS FAILED" : "ALL TESTS PASSED"); return fails != 0;
}
