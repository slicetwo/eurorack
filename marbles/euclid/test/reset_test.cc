// PC tests for stage 11: the reset-to-stock gesture (hold the t DEJA VU and X
// DEJA VU buttons together for 5 seconds).

#include <stdint.h>
#include <stdio.h>

#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/reset_gesture.h"
#include "marbles/euclid/settings_record.h"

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
  int Range(int lo, int hi) { return lo + static_cast<int>(Next() % (hi - lo + 1)); }
  float Float01() { return static_cast<float>(Next() % 100001) / 100000.0f; }
};

static float Raw(float pos) {
  return kKnobMargin + pos * (1.0f - 2.0f * kKnobMargin);
}

// ---- The timer ---------------------------------------------------------------

// Runs the gesture with both buttons (or one) held for `ms` milliseconds,
// 1 ms per step; returns how many times it fired and when first.
static int Hold(ResetGesture* g, uint32_t* now, bool t, bool x, uint32_t ms, uint32_t* first_ms) {
  int fires = 0;
  const uint32_t start = *now;
  for (uint32_t i = 0; i < ms; ++i) {
    *now += 1;
    g->Update(*now, t, x);
    if (g->fired()) {
      if (fires == 0 && first_ms) *first_ms = *now - start;
      ++fires;
    }
  }
  return fires;
}

static void TestTimer() {
  {  // fires once, at 5 seconds
    ResetGesture g; uint32_t now = 1000, first = 0;
    g.Update(now, false, false);
    const int fires = Hold(&g, &now, true, true, 20000, &first);
    CHECK(fires == 1, "fires once while held, fired %d", fires);
    CHECK(!g.counting(), "no longer counting once it has fired");
    CHECK(first == 5001, "fires 5000 ms after the first update with both held, got %u", first);
  }
  {  // not before 5 seconds
    ResetGesture g; uint32_t now = 1000, first = 0;
    const int fires = Hold(&g, &now, true, true, 4999, &first);
    CHECK(fires == 0, "nothing at 4999 ms");
    CHECK(g.counting(), "still counting");
    g.Update(now + 1, false, false);
    CHECK(!g.counting() && !g.fired(), "released early: nothing");
  }
  {  // one button alone never fires
    ResetGesture g; uint32_t now = 1000;
    CHECK(Hold(&g, &now, true, false, 30000, 0) == 0, "t alone");
    CHECK(Hold(&g, &now, false, true, 30000, 0) == 0, "X alone");
    CHECK(!g.counting(), "not counting for one button");
  }
  {  // letting go of one button restarts the count
    ResetGesture g; uint32_t now = 1000;
    CHECK(Hold(&g, &now, true, true, 3000, 0) == 0, "3 s");
    CHECK(Hold(&g, &now, true, false, 1, 0) == 0, "one released");
    CHECK(Hold(&g, &now, true, true, 3000, 0) == 0, "another 3 s does not add up");
    CHECK(Hold(&g, &now, true, true, 2001, 0) == 1, "5 s in one go fires");
  }
  {  // again after letting go of both
    ResetGesture g; uint32_t now = 1000;
    CHECK(Hold(&g, &now, true, true, 6000, 0) == 1, "first");
    CHECK(Hold(&g, &now, true, true, 6000, 0) == 0, "still held: no second");
    CHECK(Hold(&g, &now, false, false, 10, 0) == 0, "released");
    CHECK(Hold(&g, &now, true, true, 6000, 0) == 1, "second hold fires again");
  }
  {  // the order the buttons go down in does not matter
    ResetGesture g; uint32_t now = 1000;
    Hold(&g, &now, true, false, 700, 0);
    uint32_t first = 0;
    CHECK(Hold(&g, &now, true, true, 6000, &first) == 1, "x joins later");
    CHECK(first == 5001, "counted from when both were down, got %u", first);
  }
  {  // millisecond clock wrap
    ResetGesture g; uint32_t now = 0xFFFFFFFFu - 2000u; uint32_t first = 0;
    CHECK(Hold(&g, &now, true, true, 8000, &first) == 1, "fires across the wrap");
    CHECK(first == 5001, "5000 ms across the wrap, got %u", first);
  }
}

static void TestLedPattern() {
  ResetGesture g; uint32_t now = 1000;
  g.Update(now, false, false);
  g.Update(now + 1, true, true);
  const uint32_t t0 = now + 1;
  CHECK(g.CountdownLedOn(t0), "on at the start");
  CHECK(g.CountdownLedOn(t0 + 249), "on until 250");
  CHECK(!g.CountdownLedOn(t0 + 250), "off from 250");
  CHECK(!g.CountdownLedOn(t0 + 499), "off until 500");
  CHECK(g.CountdownLedOn(t0 + 500), "on again at 500");
  CHECK(!g.CountdownLedOn(t0 + 3750) && !g.CountdownLedOn(t0 + 3999), "still blinking before the last second");
  CHECK(g.CountdownLedOn(t0 + 4000) && g.CountdownLedOn(t0 + 4250) && g.CountdownLedOn(t0 + 4999), "steady in the last second");
  // Confirmation: half a second.
  now = t0;
  for (uint32_t i = 0; i < 5000; ++i) { ++now; g.Update(now, true, true); }
  CHECK(g.confirming(), "confirming right after it fires");
  const uint32_t fired_at = now;
  bool before = true;
  for (uint32_t i = 1; i <= 600; ++i) {
    g.Update(fired_at + i, true, true);
    if (i < 500 && !g.confirming()) before = false;
    if (i >= 500) CHECK(!g.confirming(), "confirmation over at %u ms", i);
  }
  CHECK(before, "confirmation lasts 500 ms");
}

// ---- The surface ---------------------------------------------------------------

struct Rig {
  EuclidChannel ch[kNumChannels];
  ControlSurface cs;
  float raw[kNumChannels];
  bool buttons[kNumButtons];
  uint32_t now;
  Rig() : now(1000) {
    cs.Init(ch);
    for (int c = 0; c < kNumChannels; ++c) raw[c] = Raw(0.5f);
    for (int b = 0; b < kNumButtons; ++b) buttons[b] = false;
    Step();
  }
  void Step() { now += 1; cs.Update(raw, buttons, now); }
  void SetKnobs(TRng* rng) {
    for (int c = 0; c < kNumChannels; ++c) raw[c] = Raw(rng->Float01());
  }
};

static SavedSettings Snapshot(const ControlSurface& cs) {
  SavedSettings s = DefaultSettings();
  cs.Export(&s);
  return s;
}

static SavedSettings RandomSettings(TRng* rng) {
  SavedSettings s = DefaultSettings();
  for (int c = 0; c < kNumChannels; ++c) {
    s.value[c][SAVED_HITS] = rng->Range(0, kMaxSteps);
    s.value[c][SAVED_STEPS] = rng->Range(kMinSteps, kMaxSteps);
    s.value[c][SAVED_ROTATION] = rng->Range(0, kMaxSteps - 1);
    s.value[c][SAVED_GATE] = rng->Range(1, 99);
    s.value[c][SAVED_RANDOM] = rng->Range(0, 100);
    s.value[c][SAVED_PROBABILITY] = rng->Range(0, 100);
    s.value[c][SAVED_FILL] = rng->Range(0, 100);
  }
  return s;
}

static void TestFrozenWhileBothHeld() {
  TRng rng(11);
  for (int n = 0; n < 60; ++n) {
    Rig rig;
    rig.cs.Import(RandomSettings(&rng));
    rig.SetKnobs(&rng);
    rig.Step();
    const bool t_first = (n & 1) != 0;
    rig.buttons[t_first ? BUTTON_STEPS : BUTTON_ROTATION] = true;
    rig.Step();
    rig.buttons[t_first ? BUTTON_ROTATION : BUTTON_STEPS] = true;
    rig.Step();
    const SavedSettings before = Snapshot(rig.cs);
    // Wiggle every knob all over its range while both are held.
    for (int i = 0; i < 3000; ++i) {
      rig.SetKnobs(&rng);
      rig.Step();
      if (i % 500 == 0) {
        const SavedSettings now_s = Snapshot(rig.cs);
        CHECK(SettingsEqual(before, now_s), "knobs do nothing while both are held");
      }
    }
    CHECK(SettingsEqual(before, Snapshot(rig.cs)), "unchanged after the wiggle");
    for (int c = 0; c < kNumChannels; ++c) CHECK(rig.cs.locked(c), "knob %d locked", c);
    for (int b = 0; b < kNumButtons; ++b) CHECK(rig.cs.led(b) == kLedOff, "no LED from the surface (%d)", b);
    CHECK(rig.cs.page() == PAGE_HITS, "page is hits");
  }
}

// One DEJA VU button on its own is still the steps (or rotation) page: the
// freeze is only for both together.
static void TestSingleButtonStillEdits() {
  for (int which = 0; which < 2; ++which) {
    Rig rig;
    rig.buttons[which ? BUTTON_ROTATION : BUTTON_STEPS] = true;
    const int page = which ? PAGE_ROTATION : PAGE_STEPS;
    rig.Step();
    const int stored = rig.cs.value(0, page);
    // Bring channel 0's knob to the stored value (catching it), then move on.
    const float target = which ? 0.0f : static_cast<float>(stored - kMinSteps) / (kMaxSteps - kMinSteps);
    for (int i = 0; i <= 200; ++i) { rig.raw[0] = Raw(0.5f + (target - 0.5f) * i / 200.0f); rig.Step(); }
    for (int i = 0; i <= 200; ++i) { rig.raw[0] = Raw(target + (0.9f - target) * i / 200.0f); rig.Step(); }
    CHECK(rig.cs.value(0, page) != stored, "knob edits the %s page with one button held", which ? "rotation" : "steps");
    CHECK(rig.cs.page() == page, "page is the one button's page");
  }
}

static void TestResetToStock() {
  TRng rng(23);
  for (int n = 0; n < 300; ++n) {
    Rig rig;
    rig.cs.Import(RandomSettings(&rng));
    rig.SetKnobs(&rng);
    rig.Step();
    const int offset = rng.Range(-6, 6);
    for (int c = 0; c < kNumChannels; ++c) rig.cs.SetFillOffset(c, offset);
    rig.cs.ResetToStock(rig.raw);
    const SavedSettings s = Snapshot(rig.cs);
    CHECK(SettingsValid(s), "valid after a reset");
    for (int c = 0; c < kNumChannels; ++c) {
      CHECK(s.value[c][SAVED_STEPS] == 16, "steps 16");
      CHECK(s.value[c][SAVED_ROTATION] == 0, "rotation 0");
      CHECK(s.value[c][SAVED_GATE] == 1, "gate 1 percent");
      CHECK(s.value[c][SAVED_RANDOM] == 0, "random 0");
      CHECK(s.value[c][SAVED_PROBABILITY] == 100, "probability 100");
      CHECK(s.value[c][SAVED_FILL] == 100, "depth 100");
      // Hits follow the knob: the value its position stands for, 0 to 16.
      const int expect = static_cast<int>(ControlSurface::KnobPosition(rig.raw[c]) * 16.0f + 0.5f);
      CHECK(s.value[c][SAVED_HITS] == expect, "hits follow the knob: %d vs %d", s.value[c][SAVED_HITS], expect);
      // The channel itself was updated.
      CHECK(rig.ch[c].steps() == 16, "channel steps");
      CHECK(rig.ch[c].gate_pct() == 1, "channel gate");
      CHECK(rig.ch[c].random_pct() == 0, "channel random");
      CHECK(rig.ch[c].probability_pct() == 100, "channel probability");
      CHECK(rig.cs.fill_offset(c) == offset, "fill CV offset is left alone");
    }
  }
  {  // with every knob at zero, a reset is exactly the power-up state
    Rig rig;
    TRng r(5);
    rig.cs.Import(RandomSettings(&r));
    for (int c = 0; c < kNumChannels; ++c) rig.raw[c] = Raw(0.0f);
    rig.cs.ResetToStock(rig.raw);
    CHECK(SettingsEqual(Snapshot(rig.cs), DefaultSettings()), "knobs at 0: the power-up settings");
  }
}

// The whole thing, as the module runs it.
static void TestFullGesture() {
  TRng rng(31);
  for (int n = 0; n < 100; ++n) {
    Rig rig;
    ResetGesture g;
    rig.cs.Import(RandomSettings(&rng));
    rig.SetKnobs(&rng);
    rig.Step();
    const bool t_first = (n & 1) != 0;
    const int release_t_first = (n >> 1) & 1;
    rig.buttons[t_first ? BUTTON_STEPS : BUTTON_ROTATION] = true;
    rig.Step();
    rig.buttons[t_first ? BUTTON_ROTATION : BUTTON_STEPS] = true;
    int fires = 0;
    for (int i = 0; i < 6000; ++i) {
      rig.Step();
      g.Update(rig.now, rig.buttons[BUTTON_STEPS], rig.buttons[BUTTON_ROTATION]);
      if (g.fired()) {
        ++fires;
        CHECK(i >= 4990 && i <= 5010, "fired near 5 s (%d)", i);
        rig.cs.ResetToStock(rig.raw);
      }
    }
    CHECK(fires == 1, "fired once, %d", fires);
    // Let go (in either order, a few ms apart).
    rig.buttons[release_t_first ? BUTTON_STEPS : BUTTON_ROTATION] = false;
    rig.Step(); rig.Step();
    rig.buttons[release_t_first ? BUTTON_ROTATION : BUTTON_STEPS] = false;
    for (int i = 0; i < 5; ++i) rig.Step();
    CHECK(rig.cs.page() == PAGE_HITS, "back on the hits page");
    // The hits follow the knobs at once: no catching needed.
    for (int c = 0; c < kNumChannels; ++c) {
      CHECK(!rig.cs.locked(c), "hits knob %d not locked after the reset", c);
      rig.raw[c] = Raw(1.0f);
    }
    rig.Step();
    for (int c = 0; c < kNumChannels; ++c) CHECK(rig.cs.value(c, PAGE_HITS) == 16, "hits follow at once (%d)", rig.cs.value(c, PAGE_HITS));
    for (int c = 0; c < kNumChannels; ++c) rig.raw[c] = Raw(0.5f);
    rig.Step();
    for (int c = 0; c < kNumChannels; ++c) CHECK(rig.cs.value(c, PAGE_HITS) == 8, "and back (%d)", rig.cs.value(c, PAGE_HITS));
  }
}

// Random pressing, turning and resetting never leaves an invalid state.
static void TestFuzz() {
  TRng rng(77);
  for (int n = 0; n < 200; ++n) {
    Rig rig;
    ResetGesture g;
    rig.cs.Import(RandomSettings(&rng));
    for (int i = 0; i < 4000; ++i) {
      if (rng.Range(0, 40) == 0) {
        const int b = rng.Range(0, kNumButtons - 1);
        rig.buttons[b] = !rig.buttons[b];
      }
      if (rng.Range(0, 3) == 0) rig.raw[rng.Range(0, kNumChannels - 1)] = Raw(rng.Float01());
      if (rng.Range(0, 200) == 0) {
        rig.buttons[BUTTON_STEPS] = true;
        rig.buttons[BUTTON_ROTATION] = true;
      }
      rig.Step();
      g.Update(rig.now, rig.buttons[BUTTON_STEPS], rig.buttons[BUTTON_ROTATION]);
      if (g.fired()) {
        rig.cs.ResetToStock(rig.raw);
        const SavedSettings s = Snapshot(rig.cs);
        for (int c = 0; c < kNumChannels; ++c) {
          CHECK(s.value[c][SAVED_STEPS] == 16 && s.value[c][SAVED_GATE] == 1 &&
                s.value[c][SAVED_PROBABILITY] == 100 && s.value[c][SAVED_RANDOM] == 0 &&
                s.value[c][SAVED_ROTATION] == 0 && s.value[c][SAVED_FILL] == 100,
                "stock after a fuzzed reset");
        }
      }
      const SavedSettings s = Snapshot(rig.cs);
      CHECK(SettingsValid(s), "always valid");
      for (int c = 0; c < kNumChannels; ++c) {
        CHECK(rig.cs.value(c, PAGE_HITS) <= rig.cs.value(c, PAGE_STEPS), "shown hits never exceed steps");
      }
    }
  }
}

// For every knob position (a fine sweep and every exact half-step tie), after a
// reset the hits knob counts as caught when the hits page comes back, and the
// stored hits equal what plain rounding gives.
static void TestCaughtAfterResetEverywhere() {
  const int kPositions = 20001;
  for (int i = 0; i < kPositions + 16; ++i) {
    float pos;
    if (i < kPositions) pos = i / static_cast<float>(kPositions - 1);
    else pos = (static_cast<float>(i - kPositions) + 0.5f) / 16.0f;  // exact ties
    if (pos > 1.0f) pos = 1.0f;
    Rig rig;
    for (int c = 0; c < kNumChannels; ++c) rig.raw[c] = Raw(pos);
    rig.Step();
    rig.cs.ResetToStock(rig.raw);
    // To another page and back, as releasing the two buttons does.
    rig.buttons[BUTTON_ROTATION] = true; rig.Step();
    rig.buttons[BUTTON_ROTATION] = false; rig.Step();
    CHECK(!rig.cs.locked(0), "caught after a reset at knob %.5f", pos);
  }
}

int main() {
  TestTimer();
  TestLedPattern();
  TestFrozenWhileBothHeld();
  TestSingleButtonStillEdits();
  TestResetToStock();
  TestFullGesture();
  TestCaughtAfterResetEverywhere();
  TestFuzz();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL RESET TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
