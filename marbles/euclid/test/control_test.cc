// PC tests for the control surface: pages, pickup, LED feedback.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/gate_length.h"
#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/rng.h"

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

// A raw pot reading that stands for knob position `p` (0 to 1).
static float Raw(float p) {
  return kKnobMargin + p * (1.0f - 2.0f * kKnobMargin);
}

struct Rig {
  EuclidChannel channels[kNumChannels];
  ControlSurface cs;
  float raw[kNumChannels];
  bool buttons[kNumButtons];
  uint32_t now;

  Rig() : now(1000) {
    cs.Init(channels);
    for (int c = 0; c < kNumChannels; ++c) raw[c] = Raw(0.5f);
    for (int b = 0; b < kNumButtons; ++b) buttons[b] = false;
    Update();
  }
  void Update() {
    now += 1;
    cs.Update(raw, buttons, now);
  }
  void Set(int c, float pos) { raw[c] = Raw(pos); Update(); }
  // Turn a knob smoothly from where it is to `pos`.
  void Turn(int c, float pos) {
    float from = ControlSurface::KnobPosition(raw[c]);
    const int n = 400;
    for (int i = 1; i <= n; ++i) {
      raw[c] = Raw(from + (pos - from) * i / n);
      Update();
    }
  }
  void Press(int b) { buttons[b] = true; Update(); }
  void Release(int b) { buttons[b] = false; Update(); }
  int V(int c, int page) const { return cs.value(c, page); }
};

static int Popcount(uint32_t x) {
  int n = 0;
  while (x) { n += x & 1; x >>= 1; }
  return n;
}

static void TestKnobPosition() {
  CHECK(ControlSurface::KnobPosition(0.0f) == 0.0f, "0 maps to 0");
  CHECK(ControlSurface::KnobPosition(kKnobMargin) == 0.0f, "margin maps to 0");
  CHECK(ControlSurface::KnobPosition(1.0f) == 1.0f, "1 maps to 1");
  CHECK(ControlSurface::KnobPosition(1.0f - kKnobMargin) >= 0.999f, "top margin maps to 1");
  float previous = -1.0f;
  for (int i = 0; i <= 1000; ++i) {
    const float p = ControlSurface::KnobPosition(i / 1000.0f);
    CHECK(p >= previous, "monotone");
    CHECK(p >= 0.0f && p <= 1.0f, "range");
    previous = p;
  }
}

static void TestQuantize() {
  const int ranges[][2] = {{0, 1}, {0, 8}, {1, 32}, {0, 31}, {1, 99}, {0, 100}, {0, 16}};
  for (size_t r = 0; r < sizeof(ranges) / sizeof(ranges[0]); ++r) {
    const int lo = ranges[r][0], hi = ranges[r][1];
    // Slow sweep up: every value is visited once, in order, one at a time.
    int cur = lo;
    int last = cur;
    int visited = 1;
    for (int i = 0; i <= 20000; ++i) {
      cur = ControlSurface::Quantize(i / 20000.0f, lo, hi, cur);
      CHECK(cur >= last, "range %d..%d: not monotone", lo, hi);
      CHECK(cur - last <= 1, "range %d..%d: skipped from %d to %d", lo, hi, last, cur);
      if (cur != last) ++visited;
      last = cur;
    }
    CHECK(cur == hi, "range %d..%d: top reached %d", lo, hi, cur);
    CHECK(visited == hi - lo + 1, "range %d..%d: visited %d", lo, hi, visited);
    // And back down.
    for (int i = 20000; i >= 0; --i) {
      cur = ControlSurface::Quantize(i / 20000.0f, lo, hi, cur);
      CHECK(cur <= last, "down: monotone");
      last = cur;
    }
    CHECK(cur == lo, "range %d..%d: bottom reached %d", lo, hi, cur);
    // A noisy pot sitting still never changes the value.
    TRng rng(r + 5);
    for (int v = lo; v <= hi; ++v) {
      const float centre = hi > lo ? static_cast<float>(v - lo) / (hi - lo) : 0.0f;
      for (int k = 0; k < 200; ++k) {
        float p = centre + (rng.Float01() - 0.5f) * 0.004f;
        p = p < 0 ? 0 : (p > 1 ? 1 : p);
        CHECK(ControlSurface::Quantize(p, lo, hi, v) == v, "noise changed %d (range %d..%d)", v, lo, hi);
      }
    }
    // A tiny wobble right on the boundary between two values does not flicker.
    for (int v = lo; v < hi; ++v) {
      const float edge = (v - lo + 0.5f) / (hi - lo);
      int c = v;
      int changes = 0;
      for (int k = 0; k < 400; ++k) {
        const float p = edge + ((k & 1) ? 0.0015f : -0.0015f) / (hi - lo) * 10.0f;
        const int n = ControlSurface::Quantize(p < 0 ? 0 : (p > 1 ? 1 : p), lo, hi, c);
        if (n != c) { ++changes; c = n; }
      }
      CHECK(changes == 0, "flicker at boundary %d/%d", v, v + 1);
    }
  }
}

static void TestPowerUp() {
  Rig rig;
  for (int c = 0; c < kNumChannels; ++c) {
    EuclidChannel& ch = rig.channels[c];
    ch.Tick(0, 0);  // commits staged settings
    CHECK(ch.steps() == 16, "channel %d steps %d", c, ch.steps());
    CHECK(ch.hits() == 0, "channel %d hits %d", c, ch.hits());
    CHECK(ch.rotation() == 0, "rotation");
    CHECK(ch.gate_pct() == kStockGate, "gate");
    CHECK(ch.random_pct() == 0, "random");
    CHECK(ch.probability_pct() == 100, "probability");
    CHECK(rig.cs.locked(c), "knobs start locked");
  }
  for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "LED %d on at power-up", b);
  // The knobs are in the middle but nothing happens until they catch.
  for (int i = 0; i < 100; ++i) rig.Update();
  for (int c = 0; c < kNumChannels; ++c) CHECK(rig.V(c, PAGE_HITS) == 0, "hits moved without pickup");
}

static void TestHitsPickup() {
  // Knob starts above the stored value and is turned down: nothing changes
  // until it reaches the stored value (0 hits, the bottom).
  Rig rig;
  int changes = 0;
  const int before = rig.V(2, PAGE_HITS);
  float p = 0.5f;
  while (p > 0.0f) {
    p -= 0.001f;
    if (p < 0.0f) p = 0.0f;
    rig.Set(2, p);
    if (rig.V(2, PAGE_HITS) != before) ++changes;
  }
  CHECK(changes == 0, "hits changed before the knob reached the stored value");
  CHECK(!rig.cs.locked(2), "caught at the bottom");
  rig.Turn(2, 1.0f);
  CHECK(rig.V(2, PAGE_HITS) == 16, "full clockwise = all hits, got %d", rig.V(2, PAGE_HITS));
  rig.Turn(2, 0.5f);
  CHECK(rig.V(2, PAGE_HITS) == 8, "half = 8 hits, got %d", rig.V(2, PAGE_HITS));
  rig.Turn(2, 0.0f);
  CHECK(rig.V(2, PAGE_HITS) == 0, "full counter-clockwise = 0, got %d", rig.V(2, PAGE_HITS));
  // Other channels did not move.
  for (int c = 0; c < kNumChannels; ++c) {
    if (c != 2) CHECK(rig.V(c, PAGE_HITS) == 0, "channel %d changed", c);
  }
}

static void TestPickupFromBelowAndJump() {
  Rig rig;
  rig.Turn(0, 0.0f);   // catch at 0
  rig.Turn(0, 0.82f);  // 13 hits
  CHECK(rig.V(0, PAGE_HITS) == 13, "13 hits, got %d", rig.V(0, PAGE_HITS));
  // Give the gate length a middle value (it starts at the stock 1 percent),
  // then bring the knob back to the 13 hits at 0.8.
  rig.Press(BUTTON_GATE);
  CHECK(rig.V(0, PAGE_GATE) == kStockGate, "gate starts at the stock value");
  rig.Turn(0, 0.0f);
  rig.Turn(0, 0.495f);
  const int gate_mid = rig.V(0, PAGE_GATE);
  CHECK(gate_mid >= 49 && gate_mid <= 51, "gate set to the middle, got %d", gate_mid);
  rig.Release(BUTTON_GATE);
  rig.Turn(0, 0.82f);
  CHECK(rig.V(0, PAGE_HITS) == 13, "hits still 13, got %d", rig.V(0, PAGE_HITS));
  // Page change: the gate length is stored in the middle; the knob is at 0.8,
  // far from it, so it is locked and turning it toward the value changes
  // nothing until it gets there.
  rig.Press(BUTTON_GATE);
  CHECK(rig.cs.locked(0), "locked on page change");
  for (int i = 0; i < 100; ++i) rig.Set(0, 0.8f - 0.001f * i);
  CHECK(rig.cs.locked(0), "still locked at 0.7");
  CHECK(rig.V(0, PAGE_GATE) == gate_mid, "gate did not move while locked");
  rig.Turn(0, 0.2f);   // passes through 0.495
  CHECK(!rig.cs.locked(0), "caught after passing the stored value");
  CHECK(rig.V(0, PAGE_GATE) < 25, "then follows: %d", rig.V(0, PAGE_GATE));
  rig.Release(BUTTON_GATE);
  // Stored 0 percent random amount; knob at 0.2, locked; moving up never acts.
  rig.Press(BUTTON_RANDOM);
  CHECK(rig.cs.locked(0), "random page locked");
  rig.Turn(0, 0.9f);
  CHECK(rig.cs.locked(0), "moving away from the stored value stays locked");
  CHECK(rig.V(0, PAGE_RANDOM) == 0, "random amount unchanged");
  rig.Release(BUTTON_RANDOM);
  // Probability: stored 100 (top). Knob at 0.9 is below it. Reaching the top
  // catches.
  rig.Press(BUTTON_PROBABILITY);
  CHECK(rig.cs.locked(0), "probability page locked");
  rig.Set(0, 1.0f);
  CHECK(!rig.cs.locked(0), "caught at the top");
  CHECK(rig.V(0, PAGE_PROBABILITY) == 100, "probability unchanged at catch");
  rig.Turn(0, 0.5f);
  CHECK(rig.V(0, PAGE_PROBABILITY) >= 48 && rig.V(0, PAGE_PROBABILITY) <= 52, "probability follows, %d", rig.V(0, PAGE_PROBABILITY));
  rig.Release(BUTTON_PROBABILITY);
  // A single big jump across the stored value still catches, and the value
  // then stays within the size of the jump (no leap).
  rig.Set(0, 0.1f);
  rig.Press(BUTTON_GATE);   // stored gate is about 10 percent here
  const int stored = rig.V(0, PAGE_GATE);
  rig.Set(0, 0.9f);
  CHECK(!rig.cs.locked(0), "a jump across the stored value catches");
  CHECK(rig.V(0, PAGE_GATE) >= stored, "value follows the knob upward");
}

static void TestPageHoldsAndReleases() {
  Rig rig;
  rig.Turn(1, 0.0f);
  rig.Turn(1, 0.25f);  // 4 hits
  CHECK(rig.V(1, PAGE_HITS) == 4, "4 hits");
  // Steps page: hold t DEJA VU, bring the knob to 8 steps.
  rig.Press(BUTTON_STEPS);
  CHECK(rig.cs.page() == PAGE_STEPS, "steps page");
  CHECK(rig.V(1, PAGE_STEPS) == 16, "steps unchanged on entry");
  rig.Turn(1, 1.0f);            // 16 steps = catch point (top of the range)
  rig.Turn(1, 7.0f / 15.0f);    // 8 steps
  CHECK(rig.V(1, PAGE_STEPS) == 8, "steps 8, got %d", rig.V(1, PAGE_STEPS));
  rig.Release(BUTTON_STEPS);
  CHECK(rig.cs.page() == PAGE_HITS, "back to hits page");
  CHECK(rig.V(1, PAGE_HITS) == 4, "hits not disturbed by the steps page");
  CHECK(rig.V(1, PAGE_STEPS) == 8, "steps kept");
  // Back on the hits page the knob (now at the steps position) is locked.
  rig.Update();
  rig.channels[1].Tick(0, 0);
  CHECK(rig.channels[1].steps() == 8, "channel steps %d", rig.channels[1].steps());
  CHECK(rig.channels[1].hits() == 4, "channel hits %d", rig.channels[1].hits());
  CHECK(Popcount(rig.channels[1].mask()) == 4, "mask has 4 hits");
  // Hits range is now 0..8, so 4 hits is half way.
  rig.Turn(1, 0.5f);
  CHECK(rig.V(1, PAGE_HITS) == 4, "no change at the catch point");
  rig.Turn(1, 1.0f);
  CHECK(rig.V(1, PAGE_HITS) == 8, "hits now go up to the new step count, got %d", rig.V(1, PAGE_HITS));
}

static void TestStepsClampAndRestore() {
  Rig rig;
  rig.Turn(0, 0.0f);
  rig.Turn(0, 0.75f);  // 12 hits of 16
  CHECK(rig.V(0, PAGE_HITS) == 12, "12 hits");
  rig.Press(BUTTON_STEPS);
  rig.Turn(0, 1.0f);
  rig.Turn(0, 7.0f / 15.0f);  // 8 steps
  CHECK(rig.V(0, PAGE_STEPS) == 8, "8 steps");
  CHECK(rig.V(0, PAGE_HITS) == 8, "shown hits clamped to 8");
  rig.channels[0].Tick(0, 0);
  CHECK(rig.channels[0].hits() == 8, "channel hits clamped");
  rig.Turn(0, 1.0f);  // back to 16
  rig.Release(BUTTON_STEPS);
  CHECK(rig.V(0, PAGE_STEPS) == 16, "16 steps again, got %d", rig.V(0, PAGE_STEPS));
  CHECK(rig.V(0, PAGE_HITS) == 12, "hits restored to 12, got %d", rig.V(0, PAGE_HITS));
  rig.channels[0].Tick(0, 0);
  CHECK(rig.channels[0].hits() == 12, "channel hits restored");
}

static void TestRotationRange() {
  Rig rig;
  rig.Press(BUTTON_ROTATION);
  CHECK(rig.cs.page() == PAGE_ROTATION, "rotation page");
  rig.Turn(3, 0.0f);   // catch at 0
  rig.Turn(3, 1.0f);
  CHECK(rig.V(3, PAGE_ROTATION) == 15, "rotation max is steps - 1: %d", rig.V(3, PAGE_ROTATION));
  rig.Release(BUTTON_ROTATION);
  // One-step pattern: rotation can only be 0 and is always "caught".
  rig.Press(BUTTON_STEPS);
  rig.Turn(3, 1.0f);
  rig.Turn(3, 0.0f);
  CHECK(rig.V(3, PAGE_STEPS) == 1, "1 step");
  rig.Release(BUTTON_STEPS);
  rig.Press(BUTTON_ROTATION);
  CHECK(!rig.cs.locked(3), "single-value page is never locked");
  CHECK(rig.V(3, PAGE_ROTATION) == 0, "rotation 0 with one step");
}

static void TestEnds() {
  Rig rig;
  const int pages[] = {PAGE_STEPS, PAGE_GATE, PAGE_RANDOM, PAGE_PROBABILITY};
  const int buttons[] = {BUTTON_STEPS, BUTTON_GATE, BUTTON_RANDOM, BUTTON_PROBABILITY};
  const int los[] = {1, 1, 0, 0};
  const int his[] = {16, 99, 100, 100};
  for (int i = 0; i < 4; ++i) {
    rig.Press(buttons[i]);
    // Catch first, then go to both ends.
    float target = his[i] > los[i] ? static_cast<float>(rig.V(4, pages[i]) - los[i]) / (his[i] - los[i]) : 0;
    rig.Turn(4, target);
    rig.Turn(4, 0.0f);
    CHECK(rig.V(4, pages[i]) == los[i], "page %d bottom %d", pages[i], rig.V(4, pages[i]));
    rig.Turn(4, 1.0f);
    CHECK(rig.V(4, pages[i]) == his[i], "page %d top %d", pages[i], rig.V(4, pages[i]));
    rig.Release(buttons[i]);
  }
  // The values reach the channel.
  rig.channels[4].Tick(0, 0);
  CHECK(rig.channels[4].steps() == 16, "steps reach channel");
  CHECK(rig.channels[4].gate_pct() == 99, "gate reaches channel");
  CHECK(rig.channels[4].random_pct() == 100, "random reaches channel");
  CHECK(rig.channels[4].probability_pct() == 100, "probability reaches channel");
}

static void TestModifierPriority() {
  Rig rig;
  rig.Press(BUTTON_GATE);
  CHECK(rig.cs.page() == PAGE_GATE, "E");
  rig.Press(BUTTON_RANDOM);
  CHECK(rig.cs.page() == PAGE_RANDOM, "B pressed later wins");
  rig.Release(BUTTON_RANDOM);
  CHECK(rig.cs.page() == PAGE_GATE, "E still held");
  rig.Release(BUTTON_GATE);
  CHECK(rig.cs.page() == PAGE_HITS, "nothing held");
  rig.Press(BUTTON_GATE);
  rig.Press(BUTTON_RANDOM);
  rig.Release(BUTTON_GATE);
  CHECK(rig.cs.page() == PAGE_RANDOM, "B alone");
  rig.Release(BUTTON_RANDOM);
  // I is the fill CV depth page; EXT is not a page.
  rig.Press(BUTTON_I);
  CHECK(rig.cs.page() == PAGE_FILL, "I is the fill depth page");
  rig.Release(BUTTON_I);
  CHECK(rig.cs.page() == PAGE_HITS, "I released");
  rig.Press(BUTTON_EXT);
  CHECK(rig.cs.page() == PAGE_HITS, "EXT ignored");
  for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "LED %d on", b);
  // Holding E with EXT held: E still works.
  rig.Press(BUTTON_GATE);
  CHECK(rig.cs.page() == PAGE_GATE, "E works while EXT held");
}

static void TestLeds() {
  Rig rig;
  for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "idle off");
  rig.Press(BUTTON_STEPS);
  for (int b = 0; b < kNumButtons; ++b) {
    CHECK(rig.cs.led(b) == (b == BUTTON_STEPS ? kLedGreen : kLedOff), "held page LED only, button %d", b);
  }
  // Turn a knob that is waiting to catch: the LED blinks.
  rig.raw[0] = Raw(0.5f);
  rig.Update();
  rig.raw[0] = Raw(0.6f);
  rig.Update();
  int on = 0, off = 0;
  for (int i = 0; i < 400; ++i) {
    rig.Update();
    if (rig.cs.led(BUTTON_STEPS) == kLedGreen) ++on; else ++off;
  }
  CHECK(on > 100 && off > 100, "waiting knob makes the LED blink (on %d off %d)", on, off);
  CHECK(rig.cs.locked(0), "still locked");
  // Bring it back through the stored value (16 steps = the top of the knob): it catches,
  // the LED goes off briefly, then steady on.
  bool saw_flash = false;
  for (int i = 0; i < 300; ++i) {
    rig.raw[0] = Raw(0.6f + i * 0.0015f);
    rig.Update();
    if (!rig.cs.locked(0) && rig.cs.led(BUTTON_STEPS) == kLedOff) saw_flash = true;
  }
  CHECK(!rig.cs.locked(0), "caught");
  CHECK(saw_flash, "a catch shows a brief off flash");
  for (int i = 0; i < 300; ++i) rig.Update();
  CHECK(rig.cs.led(BUTTON_STEPS) == kLedGreen, "steady on after the flash");
  rig.Release(BUTTON_STEPS);
  for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "off after release");
}

static void TestNoisySteadyKnobs() {
  Rig rig;
  TRng rng(77);
  // Catch every knob at an awkward position on the hits page, then jitter.
  for (int c = 0; c < kNumChannels; ++c) {
    rig.Turn(c, 0.0f);
    rig.Turn(c, 0.3f + 0.1f * c);
  }
  int before[kNumChannels];
  for (int c = 0; c < kNumChannels; ++c) before[c] = rig.V(c, PAGE_HITS);
  for (int i = 0; i < 20000; ++i) {
    for (int c = 0; c < kNumChannels; ++c) {
      const float p = 0.3f + 0.1f * c + (rng.Float01() - 0.5f) * 0.004f;
      rig.raw[c] = Raw(p);
    }
    rig.Update();
  }
  for (int c = 0; c < kNumChannels; ++c) {
    CHECK(rig.V(c, PAGE_HITS) == before[c], "channel %d flickered from %d to %d", c, before[c], rig.V(c, PAGE_HITS));
  }
}

// A noisy knob (a worn pot, a noisy supply) must not make the hit count flicker
// or make a value hard to land on. Noise of up to 0.3 of a whole value either
// way: the hysteresis band (2 x 0.85 - 1 = 0.7 of a value) is wider than the
// 0.6 the noise can swing, so once a value changes it cannot change back.
static void TestHeavyKnobNoise() {
  const int ranges[][2] = {{0, 8}, {0, 16}, {0, 32}, {1, 32}, {0, 31}};
  for (size_t r = 0; r < sizeof(ranges) / sizeof(ranges[0]); ++r) {
    const int lo = ranges[r][0], hi = ranges[r][1];
    const float span = static_cast<float>(hi - lo);
    const float amp = 0.18f / span;          // 0.18 of a value, in knob travel
    TRng rng(900 + r);
    // Slow sweep up through the noise: never goes back, never skips.
    int cur = lo, last = lo, visited = 1;
    for (int i = 0; i <= 40000; ++i) {
      float pos = i / 40000.0f + (rng.Float01() - 0.5f) * 2.0f * amp;
      if (pos < 0.0f) pos = 0.0f;
      if (pos > 1.0f) pos = 1.0f;
      cur = ControlSurface::Quantize(pos, lo, hi, cur);
      CHECK(cur >= last, "range %d..%d: flickered back from %d to %d (sweep up)", lo, hi, last, cur);
      CHECK(cur - last <= 1, "range %d..%d: skipped %d to %d", lo, hi, last, cur);
      if (cur != last) ++visited;
      last = cur;
    }
    CHECK(cur == hi && visited == hi - lo + 1, "range %d..%d: top %d, visited %d", lo, hi, cur, visited);
    for (int i = 40000; i >= 0; --i) {
      float pos = i / 40000.0f + (rng.Float01() - 0.5f) * 2.0f * amp;
      if (pos < 0.0f) pos = 0.0f;
      if (pos > 1.0f) pos = 1.0f;
      cur = ControlSurface::Quantize(pos, lo, hi, cur);
      CHECK(cur <= last, "range %d..%d: flickered up from %d to %d (sweep down)", lo, hi, last, cur);
      last = cur;
    }
    CHECK(cur == lo, "range %d..%d: bottom %d", lo, hi, cur);
    // At rest anywhere, from either side: at most one change, never flicker.
    for (int dir = 0; dir < 2; ++dir) {
      for (int k = 0; k <= 400; ++k) {
        const float rest = k / 400.0f;
        int v = dir ? hi : lo;
        const int n = 400;
        for (int i = 1; i <= n; ++i) {      // arrive without noise
          const float from = dir ? 1.0f : 0.0f;
          v = ControlSurface::Quantize(from + (rest - from) * i / n, lo, hi, v);
        }
        int changes = 0;
        for (int i = 0; i < 300; ++i) {
          float pos = rest + (rng.Float01() - 0.5f) * 2.0f * amp;
          if (pos < 0.0f) pos = 0.0f;
          if (pos > 1.0f) pos = 1.0f;
          const int nv = ControlSurface::Quantize(pos, lo, hi, v);
          if (nv != v) ++changes;
          v = nv;
        }
        // A rest point within the noise of a threshold may tip over once;
        // it must never go back and forth.
        CHECK(changes <= 1, "range %d..%d at rest %.4f from %s: %d changes", lo, hi, rest, dir ? "above" : "below", changes);
      }
    }
  }
}

// Random button presses and knob moves. Invariants checked after every update.
static void TestFuzz() {
  for (uint32_t seed = 1; seed <= 150; ++seed) {
    TRng rng(seed * 2654435761u);
    Rig rig;
    float pos[kNumChannels];
    for (int c = 0; c < kNumChannels; ++c) pos[c] = ControlSurface::KnobPosition(rig.raw[c]);
    int values[kNumChannels][kNumPages];
    for (int i = 0; i < 4000; ++i) {
      for (int c = 0; c < kNumChannels; ++c)
        for (int p = 0; p < kNumPages; ++p) values[c][p] = rig.V(c, p);
      const int page_before = rig.cs.page();
      bool locked_before[kNumChannels];
      for (int c = 0; c < kNumChannels; ++c) locked_before[c] = rig.cs.locked(c);
      float old_pos[kNumChannels];
      bool moved[kNumChannels];
      for (int c = 0; c < kNumChannels; ++c) { old_pos[c] = pos[c]; moved[c] = false; }

      if (rng.Next() % 100 < 3) {
        const int b = rng.Range(0, kNumButtons - 1);
        rig.buttons[b] = !rig.buttons[b];
      }
      const uint32_t r = rng.Next() % 100;
      if (r < 50) {
        const int c = rng.Range(0, kNumChannels - 1);
        float p = pos[c] + (rng.Float01() - 0.5f) * 0.04f;
        p = p < 0 ? 0 : (p > 1 ? 1 : p);
        pos[c] = p;
        moved[c] = true;
      } else if (r < 52) {
        const int c = rng.Range(0, kNumChannels - 1);
        pos[c] = rng.Float01();
        moved[c] = true;
      }
      for (int c = 0; c < kNumChannels; ++c) rig.raw[c] = Raw(pos[c]);
      rig.Update();
      const bool page_changed = rig.cs.page() != page_before;

      for (int c = 0; c < kNumChannels; ++c) {
        for (int p = 0; p < kNumPages; ++p) {
          const int now = rig.V(c, p);
          // Hits and rotation are shown clamped, so compare only stored pages
          // that can legitimately change.
          if (p != rig.cs.page() && !(p == PAGE_HITS || p == PAGE_ROTATION)) {
            CHECK(now == values[c][p], "seed %u: page %d of channel %d changed while not shown", seed, p, c);
          }
        }
        const int p = rig.cs.page();
        const int now = rig.V(c, p);
        const bool changed = now != values[c][p];
        if (changed) {
          CHECK(!page_changed, "seed %u: value changed on a page change", seed);
          CHECK(!locked_before[c] || !rig.cs.locked(c), "seed %u: value changed while the knob was locked", seed);
          CHECK(moved[c], "seed %u: a knob that did not move changed channel %d", seed, c);
          int lo = 0, hi = 0;
          switch (p) {
            case PAGE_HITS: lo = 0; hi = rig.V(c, PAGE_STEPS); break;
            case PAGE_STEPS: lo = 1; hi = 32; break;
            case PAGE_ROTATION: lo = 0; hi = rig.V(c, PAGE_STEPS) - 1; break;
            case PAGE_GATE: lo = 1; hi = 99; break;
            default: lo = 0; hi = 100; break;
          }
          float dpos = pos[c] - old_pos[c];
          if (dpos < 0) dpos = -dpos;
          float dv = static_cast<float>(now - values[c][p]);
          if (dv < 0) dv = -dv;
          CHECK(dv <= dpos * (hi - lo) + 2.5f, "seed %u: value jumped by %.0f for a knob move of %.3f", seed, dv, dpos);
          CHECK(now >= lo && now <= hi, "seed %u: value %d out of range %d..%d", seed, now, lo, hi);
        }
      }
      // Other pages' stored values are never altered by a different page.
      for (int c = 0; c < kNumChannels; ++c) {
        CHECK(rig.V(c, PAGE_STEPS) >= 1 && rig.V(c, PAGE_STEPS) <= 32, "steps range");
        CHECK(rig.V(c, PAGE_GATE) >= 1 && rig.V(c, PAGE_GATE) <= 99, "gate range");
        CHECK(rig.V(c, PAGE_HITS) >= 0 && rig.V(c, PAGE_HITS) <= rig.V(c, PAGE_STEPS), "hits <= steps");
      }
    }
    // After running, the channels agree with the stored values.
    for (int c = 0; c < kNumChannels; ++c) {
      rig.channels[c].Tick(0, 0);
      CHECK(rig.channels[c].steps() == rig.V(c, PAGE_STEPS), "channel steps");
      CHECK(rig.channels[c].hits() == rig.V(c, PAGE_HITS), "channel hits %d vs %d", rig.channels[c].hits(), rig.V(c, PAGE_HITS));
      CHECK(rig.channels[c].gate_pct() == rig.V(c, PAGE_GATE), "channel gate");
      CHECK(rig.channels[c].random_pct() == rig.V(c, PAGE_RANDOM), "channel random");
      CHECK(rig.channels[c].probability_pct() == rig.V(c, PAGE_PROBABILITY), "channel prob");
    }
  }
}


// Knobs -> control surface -> clock -> channels -> gates, the same chain the
// firmware runs. Set 5 hits in 8 steps on channel 0 and 3 hits in 16 steps on
// channel 3, then count the gates over many bars.
static void TestEndToEnd() {
  Rig rig;
  // Channel 0: steps 8, hits 5.
  rig.Press(BUTTON_STEPS);
  rig.Turn(0, 1.0f);
  rig.Turn(0, 7.0f / 15.0f);
  rig.Release(BUTTON_STEPS);
  rig.Turn(0, 0.0f);
  rig.Turn(0, 5.0f / 8.0f);
  // Channel 3: 16 steps (the default), 3 hits.
  rig.Turn(3, 0.0f);
  rig.Turn(3, 3.0f / 16.0f);
  CHECK(rig.V(0, PAGE_STEPS) == 8 && rig.V(0, PAGE_HITS) == 5, "channel 0 set up: %d/%d", rig.V(0, PAGE_HITS), rig.V(0, PAGE_STEPS));
  CHECK(rig.V(3, PAGE_STEPS) == 16 && rig.V(3, PAGE_HITS) == 3, "channel 3 set up: %d/%d", rig.V(3, PAGE_HITS), rig.V(3, PAGE_STEPS));
  // Channel 1 has no hits and must stay silent.
  ClockManager clock;
  GateEngine engine;
  clock.set_internal_bpm(240.0f);
  int gates[kNumChannels] = {0};
  bool previous[kNumChannels] = {false};
  Rng rng;
  const int bars = 20;
  const uint32_t samples = static_cast<uint32_t>(bars * 16 * 8000);  // 240 BPM
  for (uint32_t i = 0; i < samples; ++i) {
    ClockInputs in = ClockInputs();
    ClockOutputs out;
    clock.Process(in, &out);
    for (int g = 0; g < kNumGroups; ++g) {
      if (!out.step[g]) continue;
      for (int c = g * 3; c < g * 3 + 3; ++c) {
        if (rig.channels[c].Tick(out.step_index[g], rng.Next())) {
          engine.Fire(c, ComputeGateLength(static_cast<uint32_t>(out.interval[g]),
                                           rig.channels[c].gate_pct(),
                                           rig.channels[c].random_pct(),
                                           rng.Float01()));
        }
      }
    }
    const uint8_t bits = engine.Process();
    for (int c = 0; c < kNumChannels; ++c) {
      const bool high = (bits >> c) & 1;
      if (high && !previous[c]) ++gates[c];
      previous[c] = high;
    }
  }
  // Ticks happen at the step rate; the first bar may start mid-way, so allow
  // one bar of slack either side.
  const int per_bar0 = 5 * 2;   // 5 hits per 8 steps, 16 steps per bar
  CHECK(gates[0] >= per_bar0 * (bars - 1) && gates[0] <= per_bar0 * (bars + 1), "channel 0 gates %d", gates[0]);
  CHECK(gates[3] >= 3 * (bars - 1) && gates[3] <= 3 * (bars + 1), "channel 3 gates %d", gates[3]);
  CHECK(gates[1] == 0 && gates[2] == 0 && gates[4] == 0 && gates[5] == 0, "silent channels fired: %d %d %d %d", gates[1], gates[2], gates[4], gates[5]);
}

static void TestRng() {
  Rng r;
  double sum = 0;
  int buckets[10] = {0};
  const int n = 200000;
  for (int i = 0; i < n; ++i) {
    const float f = r.Float01();
    CHECK(f >= 0.0f && f < 1.0f, "Float01 range");
    sum += f;
    ++buckets[static_cast<int>(f * 10)];
  }
  CHECK(fabs(sum / n - 0.5) < 0.01, "mean %f", sum / n);
  for (int b = 0; b < 10; ++b) CHECK(buckets[b] > n / 10 * 0.95 && buckets[b] < n / 10 * 1.05, "bucket %d: %d", b, buckets[b]);
  Rng z;
  z.Seed(0);
  CHECK(z.Next() != 0, "zero seed is safe");
  Rng a, b;
  a.Stir(123);
  CHECK(a.Next() != b.Next(), "stirring changes the sequence");
  Rng s;
  s.Seed(1);
  for (int i = 0; i < 1000000; ++i) { if (s.Next() == 0) { CHECK(false, "zero state"); break; } }
}

// The module's longest pattern is 16 steps: a bigger request is clamped, and a
// bigger value from an older saved record is clamped when applied.
static void TestSixteenStepLimit() {
  Rig rig;
  rig.channels[0].SetSteps(32);
  rig.channels[0].Tick(0, 0);
  CHECK(rig.channels[0].steps() == 16, "32 steps clamped to 16, got %d", rig.channels[0].steps());
  rig.channels[0].SetHits(40);
  rig.channels[0].Tick(1, 0);
  CHECK(rig.channels[0].hits() <= 16, "hits clamped");
  CHECK(kMaxSteps == 16 && kBuilderMaxSteps == 32, "limits");
  rig.Press(BUTTON_STEPS);
  rig.Turn(2, 1.0f);
  CHECK(rig.V(2, PAGE_STEPS) == 16, "knob top is 16 steps");
  rig.Turn(2, 0.0f);
  CHECK(rig.V(2, PAGE_STEPS) == 1, "knob bottom is 1 step");
  // 8 steps sits just under half-way, so it lands with the knob near the middle.
  rig.Turn(2, 1.0f);
  rig.Turn(2, 7.0f / 15.0f);
  CHECK(rig.V(2, PAGE_STEPS) == 8, "8 steps at 47%% of the travel");
  rig.Turn(2, 0.5f);
  CHECK(rig.V(2, PAGE_STEPS) == 8 || rig.V(2, PAGE_STEPS) == 9, "middle of the knob is 8 or 9");
}

// At power-up the hits follow the knobs, whatever was saved; everything else
// comes back from flash.
static void TestBootFollowsKnobs() {
  for (int trial = 0; trial < 3; ++trial) {
    EuclidChannel channels[kNumChannels];
    ControlSurface cs;
    cs.Init(channels);
    SavedSettings s = DefaultSettings();
    for (int c = 0; c < kNumChannels; ++c) {
      s.value[c][SAVED_HITS] = 8;
      s.value[c][SAVED_STEPS] = 16;
      s.value[c][SAVED_ROTATION] = 3;
      s.value[c][SAVED_GATE] = 40;
    }
    cs.Import(s);
    float knobs[kNumChannels];
    const float where[3] = {0.0f, 0.5f, 1.0f};
    for (int c = 0; c < kNumChannels; ++c) knobs[c] = Raw(where[trial]);
    bool buttons[kNumButtons] = {false};
    cs.Update(knobs, buttons, 1000);
    const int expected[3] = {0, 8, 16};
    for (int c = 0; c < kNumChannels; ++c) {
      CHECK(cs.value(c, PAGE_HITS) == expected[trial], "trial %d channel %d hits %d", trial, c, cs.value(c, PAGE_HITS));
      channels[c].Tick(0, 0);
      CHECK(channels[c].hits() == expected[trial], "channel really has %d hits, got %d", expected[trial], channels[c].hits());
      CHECK(cs.value(c, PAGE_STEPS) == 16 && cs.value(c, PAGE_ROTATION) == 3 && cs.value(c, PAGE_GATE) == 40, "other pages restored");
    }
    // The knobs are live right away: a small turn changes the hits normally.
    knobs[0] = Raw(where[trial] > 0.5f ? 0.5f : 1.0f);
    for (int i = 0; i < 50; ++i) cs.Update(knobs, buttons, 1001 + i);
    CHECK(cs.value(0, PAGE_HITS) != expected[trial], "knob works after boot");
  }
  // Holding a modifier at power-up: the knob is for that page, hits stay as saved.
  {
    EuclidChannel channels[kNumChannels];
    ControlSurface cs;
    cs.Init(channels);
    SavedSettings s = DefaultSettings();
    for (int c = 0; c < kNumChannels; ++c) s.value[c][SAVED_HITS] = 8;
    cs.Import(s);
    float knobs[kNumChannels];
    for (int c = 0; c < kNumChannels; ++c) knobs[c] = Raw(0.0f);
    bool buttons[kNumButtons] = {false};
    buttons[BUTTON_STEPS] = true;
    cs.Update(knobs, buttons, 1000);
    CHECK(cs.value(0, PAGE_HITS) == 8, "hits untouched when a modifier is held at power-up");
  }
}

static void TestHitsPickupLed() {
  Rig rig;
  // Hits 8 on knob 0 (16 steps: the middle of the knob); the knob starts locked at hits 0.
  rig.Turn(0, 0.0f);
  rig.Turn(0, 0.5f);
  CHECK(rig.V(0, PAGE_HITS) == 8, "hits 8");
  // Use the knob as a modifier: GATE held, knob moved away.
  rig.Press(BUTTON_GATE);
  rig.Turn(0, 0.9f);
  rig.Release(BUTTON_GATE);
  CHECK(rig.V(0, PAGE_HITS) == 8, "hits unchanged by the modifier");
  CHECK(rig.cs.locked(0), "hits knob locked after the modifier");
  // Not turned yet: no LED.
  for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "no LED before the knob is turned");
  // Turn it towards the stored value: the EXT LED shows red, fading to green.
  rig.Turn(0, 0.8f);
  const uint32_t far = rig.cs.led(BUTTON_EXT);
  CHECK(rig.cs.locked(0), "still locked");
  CHECK(far != kLedOff && far != kLedGreen && (far & 0xff00ffu) == 0, "far: dim green 0x%06x", static_cast<unsigned>(far));
  for (int b = 0; b < kNumButtons; ++b) {
    if (b != BUTTON_EXT) CHECK(rig.cs.led(b) == kLedOff, "only the EXT LED, button %d", b);
  }
  rig.Turn(0, 0.58f);
  const uint32_t near = rig.cs.led(BUTTON_EXT);
  CHECK(rig.cs.locked(0), "still locked near");
  // Green grows, red shrinks as the knob comes closer.
  CHECK(((near >> 8) & 0xff) > ((far >> 8) & 0xff), "brighter when closer (%06x -> %06x)", static_cast<unsigned>(far), static_cast<unsigned>(near));
  CHECK((near & 0xff00ffu) == 0 && near != kLedGreen, "close is bright but not the full catch level");
  // Catch it: a short green flash, then off, and the knob is live.
  bool saw_green = false;
  for (int i = 0; i < 200; ++i) {
    rig.raw[0] = Raw(0.58f - i * 0.0004f);
    rig.Update();
    if (!rig.cs.locked(0) && rig.cs.led(BUTTON_EXT) == kLedGreen) saw_green = true;
  }
  CHECK(!rig.cs.locked(0), "caught");
  CHECK(saw_green, "a catch flashes green");
  for (int i = 0; i < 400; ++i) rig.Update();
  for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "off after the flash, button %d", b);
  // Live again: turning changes the hits.
  rig.Turn(0, 1.0f);
  CHECK(rig.V(0, PAGE_HITS) == 16, "live after catching");
  for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "no LED while the knob is live, button %d", b);
  // Two knobs waiting: the nearer one decides.
  Rig r2;
  r2.Turn(0, 0.0f); r2.Turn(0, 0.5f); r2.Turn(1, 0.0f); r2.Turn(1, 0.25f);
  r2.Press(BUTTON_GATE); r2.Turn(0, 0.95f); r2.Turn(1, 0.95f); r2.Release(BUTTON_GATE);
  r2.Turn(0, 0.9f);               // far (0.4 from 0.5)
  const uint32_t one = r2.cs.led(BUTTON_EXT);
  r2.Turn(1, 0.35f);              // near (0.1 from 0.25)
  const uint32_t both = r2.cs.led(BUTTON_EXT);
  CHECK(((both >> 8) & 0xff) > ((one >> 8) & 0xff), "nearest waiting knob decides");
}

int main() {
  TestKnobPosition();
  TestQuantize();
  TestPowerUp();
  TestHitsPickup();
  TestPickupFromBelowAndJump();
  TestPageHoldsAndReleases();
  TestStepsClampAndRestore();
  TestRotationRange();
  TestEnds();
  TestModifierPriority();
  TestLeds();
  TestNoisySteadyKnobs();
  TestHeavyKnobNoise();
  TestFuzz();
  TestEndToEnd();
  TestSixteenStepLimit();
  TestBootFollowsKnobs();
  TestHitsPickupLed();
  TestRng();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL CONTROL TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
