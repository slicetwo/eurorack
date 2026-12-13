// PC tests for stage 5d: LED brightness (software PWM) and the red-to-green
// pickup fade on the buttons that have red LEDs.

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/led_pwm.h"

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
};

static uint32_t RedOf(uint32_t c) { return (c >> 16) & 0xff; }
static uint32_t GreenOf(uint32_t c) { return (c >> 8) & 0xff; }

// ---- PWM ----

static void TestPwm() {
  // Duty over each 8 ms: level 0 never, 255 always, in between proportional.
  for (uint32_t level = 0; level < 256; ++level) {
    int red_on = 0, green_on = 0, both = 0;
    for (uint32_t ms = 0; ms < 8; ++ms) {
      const uint32_t out = LedPwmColor((level << 16) | (level << 8), 1000 + ms);
      if (out & 0xff0000) ++red_on;
      if (out & 0x00ff00) ++green_on;
      // Only the two bits the driver reads may ever be set, as full bytes.
      CHECK((out & ~0xffff00u) == 0, "stray bits %06x", out);
      CHECK((out & 0xff0000) == 0 || (out & 0xff0000) == 0xff0000, "red byte");
      CHECK((out & 0x00ff00) == 0 || (out & 0x00ff00) == 0x00ff00, "green byte");
      if ((out & 0xff0000) && (out & 0x00ff00)) ++both;
    }
    const int expected = static_cast<int>((level + 31) / 32);  // 0..8
    CHECK(red_on == expected, "level %u: red on %d of 8, wanted %d", level, red_on, expected);
    CHECK(green_on == expected, "level %u: green on %d of 8, wanted %d", level, green_on, expected);
    CHECK(both == expected, "level %u: both on %d", level, both);
    if (level == 0) CHECK(red_on == 0, "off is off");
    if (level == 255) CHECK(red_on == 8, "full is always on");
  }
  // Plain colours are unchanged.
  for (uint32_t ms = 0; ms < 64; ++ms) {
    CHECK(LedPwmColor(kLedGreen, ms) == 0x00ff00, "green stays green");
    CHECK(LedPwmColor(0xffff00, ms) == 0xffff00, "yellow stays yellow");
    CHECK(LedPwmColor(0xff0000, ms) == 0xff0000, "red stays red");
    CHECK(LedPwmColor(kLedOff, ms) == 0, "off stays off");
  }
  // The on-time is spread out: no half-brightness LED is on for more than 2
  // consecutive milliseconds.
  int run = 0, longest = 0;
  for (uint32_t ms = 0; ms < 64; ++ms) {
    if (LedPwmColor(0x008000, ms)) { ++run; if (run > longest) longest = run; }
    else run = 0;
  }
  CHECK(longest <= 2, "half brightness is spread out (longest run %d)", longest);
}

static void TestFadeColor() {
  CHECK(LedFadeColor(0.0f) == 0xff0000, "far is pure red");
  CHECK(LedFadeColor(1.0f) == 0x00ff00, "caught is pure green");
  CHECK(RedOf(LedFadeColor(0.5f)) == 255 && GreenOf(LedFadeColor(0.5f)) == 255,
        "middle is yellow");
  CHECK(LedFadeColor(-3.0f) == 0xff0000, "clamped below");
  CHECK(LedFadeColor(7.0f) == 0x00ff00, "clamped above");
  uint32_t prev_red = 255, prev_green = 0;
  for (int i = 0; i <= 1000; ++i) {
    const uint32_t c = LedFadeColor(i / 1000.0f);
    CHECK(RedOf(c) <= prev_red, "red never rises as the knob gets closer");
    CHECK(GreenOf(c) >= prev_green, "green never falls as the knob gets closer");
    CHECK(RedOf(c) == 255 || GreenOf(c) == 255, "one colour is always full");
    CHECK((c & 0xff) == 0, "no blue byte");
    prev_red = RedOf(c);
    prev_green = GreenOf(c);
  }
  // Orange on the way: red full, green partial.
  const uint32_t orange = LedFadeColor(0.25f);
  CHECK(RedOf(orange) == 255 && GreenOf(orange) > 60 && GreenOf(orange) < 200,
        "orange at a quarter");
}

// ---- The surface ----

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

// Raw knob reading that stands for a knob position (inverse of KnobPosition).
static float Raw(float pos) {
  return kKnobMargin + pos * (1.0f - 2.0f * kKnobMargin);
}

static void TestFadeOnGatePage() {
  Rig rig;
  // Start from a gate length of 50 percent (as if saved): the value sits in the
  // middle of the knob. (The stock value is 1 percent, at the bottom.)
  SavedSettings start = DefaultSettings();
  for (int c = 0; c < kNumChannels; ++c) start.value[c][SAVED_GATE] = 50;
  rig.cs.Import(start);
  rig.Step();
  rig.buttons[BUTTON_GATE] = true;
  rig.Step();
  CHECK(rig.cs.led(BUTTON_GATE) == kLedGreen, "green when nothing is waiting");
  // Turn channel 0's knob a little, far from the value: red.
  rig.knobs[0] = Raw(0.06f);
  rig.Step();
  uint32_t led = rig.cs.led(BUTTON_GATE);
  CHECK(rig.cs.locked(0), "knob waits");
  CHECK(RedOf(led) == 255 && GreenOf(led) < 90, "far knob is mostly red, got %06x", led);
  // Walk towards the value: the colour only ever moves towards green, and the
  // final catch is solid green with no blinking.
  uint32_t prev_red = 255, prev_green = 0;
  bool reached_yellowish = false;
  for (int i = 6; i <= 50; ++i) {
    rig.knobs[0] = Raw(i / 100.0f);
    rig.Step();
    led = rig.cs.led(BUTTON_GATE);
    if (rig.cs.locked(0)) {
      CHECK(RedOf(led) <= prev_red, "red falls while approaching (i=%d)", i);
      CHECK(GreenOf(led) >= prev_green, "green rises while approaching (i=%d)", i);
      prev_red = RedOf(led);
      prev_green = GreenOf(led);
      if (RedOf(led) == 255 && GreenOf(led) == 255) reached_yellowish = true;
    }
  }
  CHECK(reached_yellowish, "passes through yellow");
  CHECK(!rig.cs.locked(0), "caught");
  for (int i = 0; i < 100; ++i) {
    rig.Step();
    CHECK(rig.cs.led(BUTTON_GATE) == kLedGreen, "solid green after the catch");
  }
  // Other buttons stay off.
  for (int b = 0; b < kNumButtons; ++b)
    if (b != BUTTON_GATE) CHECK(rig.cs.led(b) == kLedOff, "other LED %d off", b);
}

// The I button (fill CV depth page) has a red LED and fades like E, B and M.
static void TestFadeOnFillPage() {
  Rig rig;
  rig.buttons[BUTTON_I] = true;  // depth starts at 100: the value is at the top
  rig.Step();
  CHECK(rig.cs.page() == PAGE_FILL, "I is the fill page");
  CHECK(rig.cs.led(BUTTON_I) == kLedGreen, "green when nothing waits");
  rig.knobs[0] = Raw(0.06f);   // far below the value
  rig.Step();
  uint32_t led = rig.cs.led(BUTTON_I);
  CHECK(rig.cs.locked(0) && RedOf(led) == 255 && GreenOf(led) < 40,
        "far knob is red, got %06x", led);
  uint32_t prev_green = 0;
  for (int i = 6; i <= 100; ++i) {
    rig.knobs[0] = Raw(i / 100.0f);
    rig.Step();
    led = rig.cs.led(BUTTON_I);
    if (rig.cs.locked(0)) {
      CHECK(GreenOf(led) >= prev_green, "greener while approaching");
      prev_green = GreenOf(led);
    }
  }
  CHECK(!rig.cs.locked(0), "caught");
  CHECK(rig.cs.led(BUTTON_I) == kLedGreen, "green after the catch");
}

static void TestNearestWins() {
  Rig rig;
  rig.buttons[BUTTON_PROBABILITY] = true;  // value 100: knob target is 1.0
  rig.Step();
  rig.knobs[0] = Raw(0.10f);  // far
  rig.knobs[1] = Raw(0.70f);  // nearer
  rig.Step();
  uint32_t both = rig.cs.led(BUTTON_PROBABILITY);
  Rig only_far;
  only_far.buttons[BUTTON_PROBABILITY] = true;
  only_far.Step();
  only_far.knobs[0] = Raw(0.10f);
  only_far.Step();
  Rig only_near;
  only_near.buttons[BUTTON_PROBABILITY] = true;
  only_near.Step();
  only_near.knobs[1] = Raw(0.70f);
  only_near.Step();
  CHECK(both == only_near.cs.led(BUTTON_PROBABILITY),
        "closest knob sets the colour (%06x vs %06x)", both,
        only_near.cs.led(BUTTON_PROBABILITY));
  CHECK(both != only_far.cs.led(BUTTON_PROBABILITY), "far knob does not set it");
  CHECK(GreenOf(both) > GreenOf(only_far.cs.led(BUTTON_PROBABILITY)),
        "nearer is greener");
}

static void TestGreenOnlyButtonsKeepBlinking() {
  Rig rig;
  rig.buttons[BUTTON_STEPS] = true;  // t DEJA VU: green-only LED
  rig.Step();
  rig.knobs[0] = Raw(0.1f);  // steps default 16 sits near the middle: far, same side
  int on = 0, off = 0;
  for (int i = 0; i < 100; ++i) {
    rig.Step();
    const uint32_t c = rig.cs.led(BUTTON_STEPS);
    CHECK(c == kLedGreen || c == kLedOff, "green-only LED never shows red: %06x", c);
    if (c == kLedGreen) ++on; else ++off;
  }
  CHECK(on > 5 && off > 5, "still blinks while waiting (%d on, %d off)", on, off);
  Rig rot;
  rot.knobs[0] = Raw(0.9f);
  rot.Step();
  rot.buttons[BUTTON_ROTATION] = true;  // X DEJA VU: also green-only
  rot.Step();
  rot.knobs[0] = Raw(0.8f);             // rotation 0 is far away: waiting
  int rot_on = 0, rot_off = 0;
  for (int i = 0; i < 100; ++i) {
    rot.Step();
    const uint32_t c = rot.cs.led(BUTTON_ROTATION);
    CHECK(c == kLedGreen || c == kLedOff, "rotation LED never red: %06x", c);
    if (c == kLedGreen) ++rot_on; else ++rot_off;
  }
  CHECK(rot.cs.locked(0) && rot_on > 5 && rot_off > 5, "rotation LED blinks while waiting");
}

static void TestFuzz() {
  TRng rng(12345);
  Rig rig;
  for (int n = 0; n < 400000; ++n) {
    if (rng.Next() % 40 == 0) {
      const int b = rng.Next() % kNumButtons;
      rig.buttons[b] = !rig.buttons[b];
    }
    if (rng.Next() % 3 == 0) {
      const int c = rng.Next() % kNumChannels;
      rig.knobs[c] = (rng.Next() % 4 == 0) ? rng.Float01()
                     : rig.knobs[c] + (rng.Float01() - 0.5f) * 0.06f;
      if (rig.knobs[c] < 0.0f) rig.knobs[c] = 0.0f;
      if (rig.knobs[c] > 1.0f) rig.knobs[c] = 1.0f;
    }
    rig.Step();
    for (int b = 0; b < kNumButtons; ++b) {
      const uint32_t c = rig.cs.led(b);
      CHECK((c & ~0xffff00u) == 0 && (c & 0xff) == 0, "colour has only red/green bytes");
      if (b == BUTTON_STEPS || b == BUTTON_ROTATION) {
        CHECK(c == kLedGreen || c == kLedOff, "green-only LED %d shows %06x", b, c);
      }
      if (b == BUTTON_EXT) CHECK(c == kLedOff || (c & 0xff00ffu) == 0, "EXT LED %d shows %06x", b, c);
    }
    int lit = 0;
    for (int b = 0; b < kNumButtons; ++b) if (rig.cs.led(b) != kLedOff) ++lit;
    CHECK(lit <= 1, "at most the held page's LED is lit (%d)", lit);
    if (rig.cs.page() == PAGE_HITS) {
      // Idle: only the hits-pickup LED (PROBABILITY) may be lit, and only
      // while some hits knob is still locked.
      for (int b = 0; b < kNumButtons; ++b) {
        if (b != kHitsPickupLed) CHECK(rig.cs.led(b) == kLedOff, "idle: LED %d off", b);
      }
      if (rig.cs.led(kHitsPickupLed) != kLedOff && rig.cs.led(kHitsPickupLed) != kLedGreen) {   // dim levels only while waiting
        bool any_locked = false;
        for (int c = 0; c < kNumChannels; ++c) if (rig.cs.locked(c)) any_locked = true;
        CHECK(any_locked, "pickup brightness only while a hits knob is locked");
      }
    }
    // With nothing waiting on a red-LED page, the LED is solid green.
    const int pb = ControlSurface::ButtonOfPage(rig.cs.page());
    if (rig.cs.page() != PAGE_HITS && pb != BUTTON_STEPS && pb != BUTTON_ROTATION) {
      bool any_locked = false;
      for (int c = 0; c < kNumChannels; ++c) if (rig.cs.locked(c)) any_locked = true;
      if (!any_locked) CHECK(rig.cs.led(pb) == kLedGreen, "nothing waiting: green");
    }
  }
}

static void TestHitsPickupBrightness() {
  // Brightness steps as the driver makes them: closer is never dimmer, the
  // dimmest is still visible, and nothing reaches the full catch level.
  int previous = 0;
  for (int i = 0; i <= 100; ++i) {
    const uint32_t color = ControlSurface::HitsPickupBrightness(i / 100.0f);
    CHECK((color & 0xff00ffu) == 0, "green only");
    int on = 0;
    for (uint32_t ms = 0; ms < 8; ++ms) if (LedPwmColor(color, 1000 + ms)) ++on;
    CHECK(on >= 1 && on <= 7, "closeness %d: %d of 8 ms on", i, on);
    CHECK(on >= previous, "brightness fell as the knob got closer (%d -> %d)", previous, on);
    previous = on;
  }
  CHECK(previous == 7, "closest level is 7 of 8, not %d", previous);
  CHECK(ControlSurface::HitsPickupBrightness(-5.0f) == ControlSurface::HitsPickupBrightness(0.0f), "clamps low");
  CHECK(ControlSurface::HitsPickupBrightness(9.0f) == ControlSurface::HitsPickupBrightness(1.0f), "clamps high");
}

int main() {
  TestPwm();
  TestFadeColor();
  TestFadeOnGatePage();
  TestFadeOnFillPage();
  TestNearestWins();
  TestGreenOnlyButtonsKeepBlinking();
  TestHitsPickupBrightness();
  TestFuzz();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL LED TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
