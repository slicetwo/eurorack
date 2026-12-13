// PC tests for stage 6: fill CV (each channel's CV jack adds to its hits).

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/fill_cv.h"
#include "marbles/euclid/pass_through.h"

using namespace marbles::euclid;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond, ...)                              \
  do {                                                \
    ++g_checks;                                       \
    if (!(cond)) {                                    \
      ++g_failures;                                   \
      if (g_failures <= 40) {                         \
        printf("FAIL %s:%d: ", __FILE__, __LINE__);   \
        printf(__VA_ARGS__);                          \
        printf("\n");                                 \
      }                                               \
    }                                                 \
  } while (0)

struct TRng {
  uint32_t s;
  explicit TRng(uint32_t seed) : s(seed ? seed : 1) {}
  uint32_t Next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
  float Float01() { return (Next() >> 8) * (1.0f / 16777216.0f); }
  int Range(int lo, int hi) { return lo + static_cast<int>(Next() % (hi - lo + 1)); }
};

static int Clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// ---- The CV to offset conversion ----

static void TestZeroAndFullScale() {
  for (int steps = 1; steps <= 32; ++steps) {
    for (int depth = 0; depth <= 100; depth += 5) {
      FillCv f;
      CHECK(f.Process(0.0f, depth, steps) == 0, "0 V gives no change (steps %d depth %d)", steps, depth);
      // Settle at full scale from zero, and from the other side.
      FillCv up;
      const int plus = up.Process(1.0f, depth, steps);
      FillCv down;
      const int minus = down.Process(-1.0f, depth, steps);
      const double exact = steps * depth / 100.0;
      CHECK(fabs(plus - exact) <= kFillHysteresis + 1e-4 && plus >= 0 && plus <= steps,
            "+5 V: %d, wanted about %.2f (steps %d depth %d)", plus, exact, steps, depth);
      CHECK(minus == -plus, "-5 V mirrors +5 V (steps %d depth %d)", steps, depth);
    }
  }
  // At full depth, +5 V moves by the whole step count.
  FillCv f;
  CHECK(f.Process(0.95f, 100, 16) == 16, "just under 5 V still reaches all steps");
  CHECK(f.Process(-0.95f, 100, 16) == -16, "and the other way");
  // Half depth: half the steps.
  FillCv h;
  CHECK(h.Process(1.0f, 50, 16) == 8, "half depth gives half");
  // Depth is limited to 0..100, whatever is passed in.
  FillCv d;
  CHECK(d.Process(1.0f, 150, 16) == 16, "depth above 100 counts as 100");
  FillCv d2;
  FillCv d3;
  CHECK(d2.Process(0.4f, 150, 16) == d3.Process(0.4f, 100, 16), "depth 150 acts as 100 (mid CV)");
  FillCv n;
  CHECK(n.Process(1.0f, -40, 16) == 0, "negative depth counts as 0");
  // Zero depth: CV does nothing.
  FillCv z;
  CHECK(z.Process(1.0f, 0, 16) == 0 && z.Process(-1.0f, 0, 16) == 0, "zero depth ignores CV");
}

static void TestMonotonicSweep() {
  for (int steps = 1; steps <= 32; ++steps) {
    for (int depth = 10; depth <= 100; depth += 30) {
      FillCv f;
      int prev = -1000;
      for (int i = -1100; i <= 1100; ++i) {
        const int o = f.Process(i / 1000.0f, depth, steps);
        CHECK(o >= prev, "offset never falls while the CV rises (steps %d depth %d i %d)", steps, depth, i);
        prev = o;
      }
      prev = 1000;
      for (int i = 1100; i >= -1100; --i) {
        const int o = f.Process(i / 1000.0f, depth, steps);
        CHECK(o <= prev, "offset never rises while the CV falls");
        prev = o;
      }
    }
  }
}

static void TestBoundsFuzz() {
  TRng rng(2024);
  FillCv f;
  for (int n = 0; n < 2000000; ++n) {
    float cv;
    switch (rng.Next() % 6) {
      case 0: cv = 0.0f / 0.0f; break;   // not a number
      case 1: cv = 1e30f; break;
      case 2: cv = -1e30f; break;
      default: cv = (rng.Float01() - 0.5f) * 4.0f; break;
    }
    const int depth = rng.Range(-20, 130);
    const int steps = rng.Range(0, 40);
    const int o = f.Process(cv, depth, steps);
    CHECK(o >= -steps && o <= steps, "offset %d outside +-%d", o, steps);
    CHECK(o == f.offset(), "offset() agrees");
  }
}

static void TestNoise() {
  TRng rng(77);
  // A quiet jack at 0 V (about 15 mV of noise) never moves any channel.
  for (int steps = 1; steps <= 32; ++steps) {
    FillCv f;
    int changes = 0;
    int prev = 0;
    for (int n = 0; n < 50000; ++n) {
      const float noise = (rng.Float01() - 0.5f) * 0.006f;
      const int o = f.Process(noise, 100, steps);
      if (o != prev) { ++changes; prev = o; }
    }
    CHECK(changes == 0, "noise at 0 V moved the value (steps %d)", steps);
  }
  // Sitting right at the point where rounding flips: tiny noise changes the
  // value at most once.
  FillCv f;
  const int steps = 20;
  f.Process(4.45f / (steps * kFillCvGain), 100, steps);  // settle from below
  int changes = 0;
  int prev = f.offset();
  for (int n = 0; n < 50000; ++n) {
    const float target = 4.5f + (rng.Float01() - 0.5f) * 0.1f;
    const int o = f.Process(target / (steps * kFillCvGain), 100, steps);
    if (o != prev) { ++changes; prev = o; }
  }
  CHECK(changes <= 1, "flutter at a rounding edge: %d changes", changes);
}

// ---- With the control surface ----

struct Rig {
  EuclidChannel ch[kNumChannels];
  ControlSurface cs;
  bool buttons[kNumButtons];
  float knobs[kNumChannels];
  uint32_t now;
  Rig() : now(1000) {
    cs.Init(ch);
    for (int b = 0; b < kNumButtons; ++b) buttons[b] = false;
    for (int c = 0; c < kNumChannels; ++c) knobs[c] = 0.0f;
    Step();
  }
  void Step() { now += 5; cs.Update(knobs, buttons, now); }
};

static float Raw(float pos) {
  return kKnobMargin + pos * (1.0f - 2.0f * kKnobMargin);
}

static void TestOffsetReachesChannel() {
  Rig rig;
  // Set channel 0 to 8 hits of 16.
  rig.knobs[0] = Raw(0.5f);
  for (int i = 0; i < 5; ++i) rig.Step();
  rig.ch[0].Refresh();
  CHECK(rig.ch[0].hits() == 8 && rig.ch[0].steps() == 16, "start at 8 of 16");
  rig.cs.SetFillOffset(0, 3);
  rig.ch[0].Refresh();
  CHECK(rig.ch[0].hits() == 11, "offset +3 gives 11, got %d", rig.ch[0].hits());
  rig.cs.SetFillOffset(0, -20);
  rig.ch[0].Refresh();
  CHECK(rig.ch[0].hits() == 0, "clamped at 0, got %d", rig.ch[0].hits());
  rig.cs.SetFillOffset(0, 20);
  rig.ch[0].Refresh();
  CHECK(rig.ch[0].hits() == 16, "clamped at steps, got %d", rig.ch[0].hits());
  rig.cs.SetFillOffset(0, 0);
  rig.ch[0].Refresh();
  CHECK(rig.ch[0].hits() == 8, "back to the knob's setting");
  // Other channels are untouched.
  rig.ch[1].Refresh();
  CHECK(rig.ch[1].hits() == 0, "channel 1 unaffected");
  // The pass-through chance follows the fill too.
  rig.cs.SetFillOffset(0, 4);
  CHECK(PassChance(&rig.ch[0]) == 12u * kPassAlways / 16u, "pass chance follows fill");
}

static void TestDepthPage() {
  Rig rig;
  CHECK(rig.cs.fill_depth(0) == 100, "default depth is 100");
  // Hold I and turn channel 0's knob to the middle: depth 50.
  rig.buttons[BUTTON_I] = true;
  rig.Step();
  CHECK(rig.cs.page() == PAGE_FILL, "I holds the fill page");
  rig.knobs[0] = Raw(1.0f);   // at the top: caught (depth already 100)
  rig.Step();
  rig.knobs[0] = Raw(0.5f);
  for (int i = 0; i < 5; ++i) rig.Step();
  CHECK(rig.cs.fill_depth(0) == 50, "depth now %d", rig.cs.fill_depth(0));
  CHECK(rig.cs.fill_depth(1) == 100, "other channels keep their depth");
  rig.buttons[BUTTON_I] = false;
  rig.Step();
  CHECK(rig.cs.fill_depth(0) == 50, "depth kept after release");
  // Turning the knob now changes hits, not depth.
  rig.knobs[0] = Raw(0.25f);
  for (int i = 0; i < 5; ++i) rig.Step();
  CHECK(rig.cs.fill_depth(0) == 50, "depth untouched by the hits page");
  // Depth feeds the fill conversion.
  FillCv f;
  CHECK(f.Process(1.0f, rig.cs.fill_depth(0), 16) == 8, "half depth halves the fill");
  // The depth page never touches a channel's gate or probability settings.
  CHECK(rig.ch[0].probability_pct() == 100 && rig.ch[0].gate_pct() == kStockGate &&
        rig.ch[0].random_pct() == 0, "no side effects on other settings");
}

// The fill CV never changes what the knobs do (pickup, stored values), whatever
// the offsets are doing.
static void TestKnobsUnaffected() {
  TRng rng(31337);
  Rig a, b;
  for (int n = 0; n < 300000; ++n) {
    if (rng.Next() % 40 == 0) {
      const int btn = rng.Next() % kNumButtons;
      a.buttons[btn] = !a.buttons[btn];
      b.buttons[btn] = a.buttons[btn];
    }
    if (rng.Next() % 3 == 0) {
      const int c = rng.Next() % kNumChannels;
      float k = (rng.Next() % 4 == 0) ? rng.Float01() : a.knobs[c] + (rng.Float01() - 0.5f) * 0.06f;
      if (k < 0.0f) k = 0.0f;
      if (k > 1.0f) k = 1.0f;
      a.knobs[c] = b.knobs[c] = k;
    }
    for (int c = 0; c < kNumChannels; ++c) {
      if (rng.Next() % 5 == 0) a.cs.SetFillOffset(c, rng.Range(-40, 40));
    }
    a.Step();
    b.Step();
    for (int c = 0; c < kNumChannels; ++c) {
      for (int p = 0; p < kNumPages; ++p)
        CHECK(a.cs.value(c, p) == b.cs.value(c, p), "stored value differs (channel %d page %d)", c, p);
      CHECK(a.cs.locked(c) == b.cs.locked(c), "pickup state differs");
      a.ch[c].Refresh();
      const int expected = Clamp(Clamp(b.cs.value(c, PAGE_HITS) + a.cs.fill_offset(c), 0, kMaxSteps), 0, a.ch[c].steps());
      CHECK(a.ch[c].hits() == expected, "hits %d, wanted %d", a.ch[c].hits(), expected);
      CHECK(a.ch[c].hits() >= 0 && a.ch[c].hits() <= a.ch[c].steps(), "hits within steps");
    }
    for (int bt = 0; bt < kNumButtons; ++bt)
      CHECK(a.cs.led(bt) == b.cs.led(bt), "LEDs unaffected by the fill");
  }
}

// One channel's offset never changes another channel's hits.
static void TestIndependent() {
  Rig rig;
  for (int c = 0; c < kNumChannels; ++c) rig.knobs[c] = Raw(0.5f);
  for (int i = 0; i < 5; ++i) rig.Step();
  int before[kNumChannels];
  for (int c = 0; c < kNumChannels; ++c) { rig.ch[c].Refresh(); before[c] = rig.ch[c].hits(); }
  for (int k = 0; k < kNumChannels; ++k) {
    for (int off = -20; off <= 20; off += 5) {
      rig.cs.SetFillOffset(k, off);
      for (int c = 0; c < kNumChannels; ++c) {
        rig.ch[c].Refresh();
        if (c != k) CHECK(rig.ch[c].hits() == before[c], "channel %d moved by channel %d's fill", c, k);
      }
    }
    rig.cs.SetFillOffset(k, 0);
  }
}

// An open jack reads a little off zero. Inside the dead zone nothing happens;
// full scale is still full scale; just outside the zone the effect starts.
static void TestDeadZone() {
  for (int steps = 1; steps <= 16; ++steps) {
    for (int depth = 0; depth <= 100; depth += 25) {
      FillCv f;
      for (int i = -400; i <= 400; ++i) {
        const float cv = i * 0.0001f;  // +-0.04, inside the zone even with the 1.06 gain
        CHECK(f.Process(cv, depth, steps) == 0, "cv %.4f inside the dead zone gives 0 (steps %d depth %d)", cv, steps, depth);
      }
    }
  }
  FillCv top, bottom;
  CHECK(top.Process(1.0f, 100, 16) == 16, "+full scale still reaches +steps");
  CHECK(bottom.Process(-1.0f, 100, 16) == -16, "-full scale still reaches -steps");
  FillCv g;
  CHECK(g.Process(0.5f, 100, 16) > 0, "a real CV still works");
  // Slow drift of an open jack around zero never moves the hits.
  FillCv n;
  for (int i = 0; i < 20000; ++i) {
    const float cv = 0.045f * sinf(i * 0.001f);
    CHECK(n.Process(cv, 100, 16) == 0, "drift %.4f stays at 0", cv);
  }
}

int main() {
  TestZeroAndFullScale();
  TestMonotonicSweep();
  TestBoundsFuzz();
  TestNoise();
  TestDeadZone();
  TestOffsetReachesChannel();
  TestDepthPage();
  TestKnobsUnaffected();
  TestIndependent();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL FILL TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
