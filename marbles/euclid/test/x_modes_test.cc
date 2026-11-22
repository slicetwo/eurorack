// PC tests for stage 5c: the X clock modes, the LENGTH knob controller (tempo,
// T ratio and X ratio with pickup), the I button, and probability pass-through.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <vector>

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/length_control.h"
#include "marbles/euclid/mode_button.h"
#include "marbles/euclid/pass_through.h"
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

// ------------------------------------------------------------- length control

static float PosOfRatio(int r) { return r / 10.0f; }

static void TestLengthTempo() {
  LengthControl lc;
  // No T clock: the knob sets the tempo.
  float last_bpm = 0.0f;
  for (int i = 0; i <= 1000; ++i) {
    const float k = i / 1000.0f;
    const LengthOutput o = lc.Update(k, false, false);
    if (o.tempo_changed) {
      CHECK(fabs(o.bpm - TempoBpm(k)) < 0.001f, "bpm follows the knob");
      CHECK(o.bpm >= last_bpm - 0.001f, "tempo rises with the knob");
      last_bpm = o.bpm;
    }
    CHECK(!o.t_ratio_changed && !o.x_ratio_changed, "no ratio changes while setting tempo");
  }
  CHECK(fabs(last_bpm - 300.0f) < 0.5f, "top is 300 BPM, got %.2f", last_bpm);
  // The first update after power-up sets the tempo from the knob.
  LengthControl fresh;
  const LengthOutput first = fresh.Update(0.5f, false, false);
  CHECK(first.tempo_changed && fabs(first.bpm - 135.0f) < 0.01f, "centre is 135 BPM");
}

static void TestLengthTRatio() {
  LengthControl lc;
  int last = -1;
  int visited = 0;
  for (int i = 0; i <= 5000; ++i) {
    const float k = i / 5000.0f;
    const LengthOutput o = lc.Update(k, true, false);
    CHECK(!o.tempo_changed, "no tempo changes while a T clock is patched");
    CHECK(lc.t_ratio() >= last, "ratio rises with the knob");
    if (lc.t_ratio() != last) { ++visited; last = lc.t_ratio(); }
  }
  CHECK(last == kNumRatios - 1, "top is x4");
  CHECK(visited >= kNumRatios - 1, "every ratio visited (%d)", visited);
}

static void TestUnplugHold() {
  LengthControl lc;
  for (int i = 0; i < 100; ++i) lc.Update(0.4f, true, false);
  const int ratio = lc.t_ratio();
  CHECK(ratio != kUnityRatio, "ratio %d", ratio);
  // Unplugged: tempo is not touched until the knob moves.
  bool tempo_set = false;
  for (int i = 0; i < 200; ++i) {
    const LengthOutput o = lc.Update(0.4f + 0.0005f * (i % 3), false, false);
    if (o.tempo_changed) tempo_set = true;
  }
  CHECK(!tempo_set, "tempo is held after an unplug while the knob is still");
  const LengthOutput o = lc.Update(0.4f + 0.05f, false, false);
  CHECK(o.tempo_changed && fabs(o.bpm - TempoBpm(0.45f)) < 0.01f, "knob takes the tempo back");
  CHECK(lc.t_ratio() == kUnityRatio, "T ratio returns to x1 for internal tempo");
}

static void TestXRatioPickup() {
  LengthControl lc;
  for (int i = 0; i < 20; ++i) lc.Update(0.2f, true, false);   // T ratio from the knob
  const int t_before = lc.t_ratio();
  // Press I with the knob at 0.2: the X ratio (x1 = position 0.7) is locked.
  int x_changes = 0;
  for (int i = 0; i < 60; ++i) {
    const LengthOutput o = lc.Update(0.2f - i * 0.0002f, true, true);
    if (o.x_ratio_changed) ++x_changes;
    CHECK(!o.t_ratio_changed, "T ratio untouched while I is held");
  }
  CHECK(x_changes == 0, "X ratio does not move before the knob reaches it");
  // Turn away from the stored ratio: still locked.
  for (int i = 0; i < 100; ++i) {
    const LengthOutput o = lc.Update(0.2f - i * 0.001f, true, true);
    CHECK(!o.x_ratio_changed, "moving away stays locked");
  }
  // Now sweep up through 0.7: it catches, then follows.
  std::vector<int> seen;
  for (int i = 0; i <= 1000; ++i) {
    const float k = i / 1000.0f;
    const LengthOutput o = lc.Update(k, true, true);
    CHECK(!o.t_ratio_changed, "T ratio untouched during the sweep");
    if (o.x_ratio_changed) seen.push_back(o.x_ratio);
    if (k < 0.63f) CHECK(lc.x_ratio() == kUnityRatio, "X ratio unchanged before the catch at %.2f", k);
  }
  CHECK(lc.x_ratio() == kNumRatios - 1, "X ratio follows to x4, got %d", lc.x_ratio());
  CHECK(lc.t_ratio() == t_before, "T ratio never changed");
  for (size_t i = 1; i < seen.size(); ++i) CHECK(seen[i] == seen[i - 1] + 1 || seen[i] == seen[i - 1] - 1, "one ratio at a time");
}

static void TestJumpAcrossCatches() {
  // X ratio: I pressed with the knob at 0.1 (stored x1 is at 0.7). A single
  // large jump to 0.95 passes through the stored position and must catch.
  {
    LengthControl lc;
    for (int i = 0; i < 5; ++i) lc.Update(0.1f, true, false);
    for (int i = 0; i < 5; ++i) lc.Update(0.1f, true, true);
    CHECK(lc.x_ratio() == kUnityRatio, "locked at the start");
    const LengthOutput o = lc.Update(0.95f, true, true);
    CHECK(!lc.x_ratio() == false && lc.x_ratio() != kUnityRatio, "a jump across the stored value catches (x ratio %d)", lc.x_ratio());
    CHECK(o.x_ratio_changed, "and reports the change");
  }
  // The same going down.
  {
    LengthControl lc;
    for (int i = 0; i < 5; ++i) lc.Update(0.95f, true, false);
    for (int i = 0; i < 5; ++i) lc.Update(0.95f, true, true);
    CHECK(lc.x_ratio() == kUnityRatio, "locked above");
    lc.Update(0.05f, true, true);
    CHECK(lc.x_ratio() != kUnityRatio, "downward jump catches (x ratio %d)", lc.x_ratio());
  }
  // T ratio after releasing I.
  {
    LengthControl lc;
    for (int i = 0; i < 5; ++i) lc.Update(0.3f, true, false);
    const int t = lc.t_ratio();
    for (int i = 0; i < 5; ++i) lc.Update(0.9f, true, true);
    for (int i = 0; i < 5; ++i) lc.Update(0.9f, true, false);
    CHECK(lc.t_ratio() == t, "T ratio held");
    lc.Update(0.0f, true, false);   // single jump across the stored position
    CHECK(lc.t_ratio() != t, "T ratio catches on a jump (%d)", lc.t_ratio());
  }
}

static void TestReleasePickup() {
  LengthControl lc;
  for (int i = 0; i < 20; ++i) lc.Update(0.2f, true, false);
  const int t_ratio = lc.t_ratio();
  // Edit X ratio, ending with the knob at 0.9.
  for (int i = 0; i <= 700; ++i) lc.Update(0.2f + i * 0.001f, true, true);
  for (int i = 0; i <= 200; ++i) lc.Update(0.9f, true, true);
  CHECK(lc.t_ratio() == t_ratio, "T ratio intact after the edit");
  // Release I: the knob is at 0.9, far from the T ratio's position. Nothing
  // happens until the knob passes through it.
  int t_changes = 0;
  for (int i = 0; i < 100; ++i) {
    const LengthOutput o = lc.Update(0.9f - 0.0005f * i, true, false);
    if (o.t_ratio_changed) ++t_changes;
  }
  CHECK(t_changes == 0, "T ratio holds after I is released");
  bool caught = false;
  for (int i = 0; i <= 1000; ++i) {
    const float k = 0.85f - i * 0.00085f;
    const LengthOutput o = lc.Update(k, true, false);
    if (o.t_ratio_changed) caught = true;
    if (std::fabs(k - PosOfRatio(t_ratio)) > 0.07f && k > PosOfRatio(t_ratio)) {
      CHECK(lc.t_ratio() == t_ratio, "T ratio unchanged until the knob reaches it (%.2f)", k);
    }
    CHECK(!o.x_ratio_changed, "X ratio untouched when I is released");
  }
  CHECK(caught, "T ratio follows once the knob has passed through it");
}

static void TestReleaseTempoHold() {
  LengthControl lc;
  lc.Update(0.3f, false, false);
  // Hold I, edit the X ratio with the knob.
  bool tempo = false;
  for (int i = 0; i <= 300; ++i) {
    const LengthOutput o = lc.Update(0.3f + i * 0.002f, false, true);
    if (o.tempo_changed) tempo = true;
  }
  CHECK(!tempo, "tempo untouched while I is held");
  // Release: tempo stays until the knob moves a little.
  for (int i = 0; i < 100; ++i) {
    const LengthOutput o = lc.Update(0.9f + 0.0002f * (i % 3), false, false);
    CHECK(!o.tempo_changed, "tempo held after release");
  }
  const LengthOutput o = lc.Update(0.8f, false, false);
  CHECK(o.tempo_changed, "knob takes the tempo back");
}

static void TestTapHold() {
  LengthControl lc;
  lc.Update(0.3f, false, false);
  lc.HoldTempo(0.3f);
  for (int i = 0; i < 50; ++i) CHECK(!lc.Update(0.3f, false, false).tempo_changed, "tapped tempo held");
  CHECK(lc.Update(0.36f, false, false).tempo_changed, "knob takes over");
}

static void TestLengthFuzz() {
  for (uint32_t seed = 1; seed <= 200; ++seed) {
    TRng rng(seed * 6007);
    LengthControl lc;
    float knob = rng.Float01();
    bool patched = false, i_held = false;
    int t_prev = lc.t_ratio(), x_prev = lc.x_ratio();
    for (int n = 0; n < 4000; ++n) {
      bool plug_event = false;
      if (rng.Next() % 100 < 2) { patched = !patched; plug_event = true; }
      if (rng.Next() % 100 < 3) i_held = !i_held;
      knob += (rng.Float01() - 0.5f) * 0.04f;
      knob = knob < 0 ? 0 : (knob > 1 ? 1 : knob);
      const LengthOutput o = lc.Update(knob, patched, i_held);
      CHECK(lc.t_ratio() >= 0 && lc.t_ratio() < kNumRatios, "T ratio range");
      CHECK(lc.x_ratio() >= 0 && lc.x_ratio() < kNumRatios, "X ratio range");
      if (i_held) CHECK(!o.t_ratio_changed && !o.tempo_changed, "seed %u: I held but T or tempo changed", seed);
      if (!i_held) CHECK(!o.x_ratio_changed, "seed %u: X ratio changed with I not held", seed);
      if (patched) CHECK(!o.tempo_changed, "tempo changed with a T clock patched");
      // Ratios move one step at a time (apart from the reset to x1 when the
      // tempo takes the knob back, and the first move after plugging in).
      if (o.x_ratio_changed) CHECK(abs(lc.x_ratio() - x_prev) <= 1, "seed %u: X ratio jumped %d -> %d", seed, x_prev, lc.x_ratio());
      if (o.t_ratio_changed && patched && !plug_event && !i_held)
        CHECK(abs(lc.t_ratio() - t_prev) <= 1, "seed %u: T ratio jumped %d -> %d", seed, t_prev, lc.t_ratio());
      t_prev = lc.t_ratio();
      x_prev = lc.x_ratio();
    }
  }
}

// ---------------------------------------------------------------- mode button

static void TestModeButton() {
  ModeButton b;
  float knobs[kModeButtonKnobs];
  for (int i = 0; i < kModeButtonKnobs; ++i) knobs[i] = 0.5f;
  uint32_t now = 1000;
  auto press = [&](uint32_t hold) {
    for (uint32_t i = 0; i < hold; ++i) { ++now; b.Update(now, true, knobs); }
    ++now; b.Update(now, false, knobs);
    for (int i = 0; i < 50; ++i) { ++now; b.Update(now, false, knobs); }
  };
  CHECK(b.mode() == X_MODE_INDEPENDENT, "starts in mode 1");
  press(80);
  CHECK(b.mode() == X_MODE_PASS, "tap -> mode 2");
  press(80);
  CHECK(b.mode() == X_MODE_RESET, "tap -> mode 3");
  press(80);
  CHECK(b.mode() == X_MODE_INDEPENDENT, "tap -> back to mode 1");
  // The change flag is set only on the release of a tap.
  b.Update(now + 1, true, knobs);
  CHECK(!b.changed(), "no change on press");
  CHECK(b.held(), "held");
  b.Update(now + 20, false, knobs);
  CHECK(b.changed(), "change flagged on release");
  b.Update(now + 21, false, knobs);
  CHECK(!b.changed(), "flag lasts one call");
  now += 100;
  // A long hold is not a tap.
  const int mode = b.mode();
  press(900);
  CHECK(b.mode() == mode, "a long hold does not change the mode");
  // Turning any knob while held (channel knob or LENGTH) cancels the tap.
  for (int k = 0; k < kModeButtonKnobs; ++k) {
    for (int i = 0; i < 10; ++i) { ++now; b.Update(now, true, knobs); }
    knobs[k] = 0.6f;
    for (int i = 0; i < 10; ++i) { ++now; b.Update(now, true, knobs); }
    ++now; b.Update(now, false, knobs);
    for (int i = 0; i < 50; ++i) { ++now; b.Update(now, false, knobs); }
    knobs[k] = 0.5f;
    CHECK(b.mode() == mode, "knob %d turned while held: mode unchanged", k);
  }
  // Small jitter does not.
  for (int i = 0; i < 10; ++i) { ++now; b.Update(now, true, knobs); }
  knobs[3] = 0.51f;
  for (int i = 0; i < 10; ++i) { ++now; b.Update(now, true, knobs); }
  ++now; b.Update(now, false, knobs);
  knobs[3] = 0.5f;
  CHECK(b.mode() == (mode + 1) % kNumXModes, "jitter still a tap");
  b.set_mode(7);
  CHECK(b.mode() == X_MODE_INDEPENDENT, "bad mode falls back to 1");
}

// --------------------------------------------------------------- pass-through

static void TestPassThrough() {
  Rng rng;
  // A steady pulse train: 400 samples high every 4000.
  auto run = [&](uint32_t chance0, uint32_t chance1, uint32_t chance2, int pulses, int width,
                 int period, int counts[3], uint32_t* min_high, uint32_t* min_low, uint32_t* max_high) {
    PassThrough p;
    const uint32_t chance[3] = {chance0, chance1, chance2};
    counts[0] = counts[1] = counts[2] = 0;
    bool prev[3] = {false, false, false};
    uint32_t run_len[3] = {0, 0, 0};
    bool seen_gate[3] = {false, false, false};
    *min_high = *min_low = 0xffffffff;
    *max_high = 0;
    for (int n = 0; n < pulses * period; ++n) {
      const int t = n % period;
      const bool edge = t == 0;
      const bool high = t < width;
      const uint8_t bits = p.Process(edge, high, true, chance, &rng);
      for (int c = 0; c < 3; ++c) {
        const bool now = (bits >> c) & 1;
        if (now && !prev[c]) { ++counts[c]; if (seen_gate[c] && run_len[c] < *min_low) *min_low = run_len[c]; run_len[c] = 0; seen_gate[c] = true; }
        if (!now && prev[c]) { if (run_len[c] < *min_high) *min_high = run_len[c]; if (run_len[c] > *max_high) *max_high = run_len[c]; run_len[c] = 0; }
        ++run_len[c];
        prev[c] = now;
      }
    }
  };
  int counts[3];
  uint32_t mh, ml, xh;
  run(0, 0, 0, 100, 400, 4000, counts, &mh, &ml, &xh);
  CHECK(counts[0] == 0 && counts[1] == 0 && counts[2] == 0, "chance 0 never passes");
  run(kPassAlways, kPassAlways, kPassAlways, 100, 400, 4000, counts, &mh, &ml, &xh);
  CHECK(counts[0] == 100 && counts[1] == 100 && counts[2] == 100, "chance 100%% passes every pulse: %d %d %d", counts[0], counts[1], counts[2]);
  CHECK(mh == 400 && xh == 400, "output width mirrors the input (%u..%u)", mh, xh);
  run(kPassAlways, kPassAlways, kPassAlways, 100, 10, 4000, counts, &mh, &ml, &xh);
  CHECK(mh >= kMinGateSamples && xh >= kMinGateSamples, "short input pulses are stretched to 2 ms (%u)", mh);
  run(kPassAlways, kPassAlways, kPassAlways, 100, 3000, 4000, counts, &mh, &ml, &xh);
  CHECK(mh == 3000, "long pulse mirrored (%u)", mh);
  // Chances: 25% / 50% / 75% over many pulses, independent per channel.
  run(kPassAlways / 4, kPassAlways / 2, 3 * kPassAlways / 4, 20000, 400, 1000, counts, &mh, &ml, &xh);
  CHECK(fabs(counts[0] / 20000.0 - 0.25) < 0.02, "25%% -> %.3f", counts[0] / 20000.0);
  CHECK(fabs(counts[1] / 20000.0 - 0.50) < 0.02, "50%% -> %.3f", counts[1] / 20000.0);
  CHECK(fabs(counts[2] / 20000.0 - 0.75) < 0.02, "75%% -> %.3f", counts[2] / 20000.0);
  // Gaps and gates are never shorter than 2 ms, even for a very fast input.
  run(kPassAlways / 2, kPassAlways / 2, kPassAlways / 2, 20000, 20, 90, counts, &mh, &ml, &xh);
  CHECK(mh >= kMinGateSamples, "fast input: gate %u", mh);
  CHECK(ml >= kMinGapSamples, "fast input: gap %u", ml);
  // Disabled: all low. CutAll: low at once, and a pulse within the gap is lost.
  {
    PassThrough p;
    const uint32_t chance[3] = {kPassAlways, kPassAlways, kPassAlways};
    CHECK(p.Process(false, false, false, chance, &rng) == 0, "disabled is low");
    CHECK(p.Process(true, true, false, chance, &rng) == 0, "disabled ignores edges");
    p.Process(true, true, true, chance, &rng);
    for (int i = 0; i < 10; ++i) p.Process(false, true, true, chance, &rng);
    p.CutAll();
    CHECK(p.Process(false, true, true, chance, &rng) == 0, "CutAll: low at once");
    CHECK(p.Process(true, true, true, chance, &rng) == 0, "an edge right after a cut is dropped");
    for (int i = 0; i < 100; ++i) p.Process(false, false, true, chance, &rng);
    CHECK(p.Process(true, true, true, chance, &rng) != 0, "after the gap, pulses pass again");
  }
  // Random pulse trains: invariants.
  for (uint32_t seed = 1; seed <= 40; ++seed) {
    TRng r(seed * 811);
    PassThrough p;
    const uint32_t chance[3] = {kPassAlways / 3, kPassAlways / 2, kPassAlways};
    bool prev[3] = {false, false, false};
    uint32_t run_len[3] = {0, 0, 0};
    bool seen[3] = {false, false, false};
    bool in_high = false;
    int in_left = 0;
    for (int n = 0; n < 300000; ++n) {
      bool edge = false;
      if (in_left <= 0) {
        in_high = !in_high;
        in_left = in_high ? 1 + r.Range(0, 3000) : 1 + r.Range(0, 3000);
        edge = in_high;
      }
      --in_left;
      const uint8_t bits = p.Process(edge, in_high, true, chance, &rng);
      for (int c = 0; c < 3; ++c) {
        const bool now = (bits >> c) & 1;
        if (now != prev[c]) {
          if (prev[c]) CHECK(run_len[c] >= kMinGateSamples, "seed %u: gate %u", seed, run_len[c]);
          else if (seen[c]) CHECK(run_len[c] >= kMinGapSamples, "seed %u: gap %u", seed, run_len[c]);
          if (now) seen[c] = true;
          run_len[c] = 0;
        }
        ++run_len[c];
        prev[c] = now;
      }
    }
  }
}

// ---------------------------------------------------------------- clock modes

struct Train {
  uint32_t period;
  uint32_t phase;
  bool Edge(uint32_t s) const { return s >= phase && (s - phase) % period == 0; }
  bool High(uint32_t s) const { return s >= phase && (s - phase) % period < period / 4; }
};

struct ClockLog { std::vector<uint32_t> step[2]; std::vector<uint32_t> index[2]; };

static ClockLog RunClock(ClockManager* cm, uint32_t samples, const Train& t, const Train& x,
                         bool t_patched, bool x_patched) {
  ClockLog log;
  for (uint32_t s = 0; s < samples; ++s) {
    ClockInputs in = ClockInputs();
    in.t_patched = t_patched;
    in.x_patched = x_patched;
    in.t_edge = t_patched && t.Edge(s);
    in.t_high = t_patched && t.High(s);
    in.x_edge = x_patched && x.Edge(s);
    in.x_high = x_patched && x.High(s);
    ClockOutputs out;
    cm->Process(in, &out);
    for (int g = 0; g < 2; ++g) {
      if (out.step[g]) { log.step[g].push_back(s); log.index[g].push_back(out.step_index[g]); }
    }
  }
  return log;
}

static void TestClockModes() {
  const Train t = {8000, 1000};
  const Train x = {5000, 2300};
  // Mode 1, both patched: groups follow their own clocks.
  {
    ClockManager cm; cm.set_x_mode(X_MODE_INDEPENDENT);
    ClockLog l = RunClock(&cm, 400000, t, x, true, true);
    CHECK(abs(static_cast<int>(l.step[0].size()) - 50) <= 1, "T group follows T: %zu", l.step[0].size());
    CHECK(abs(static_cast<int>(l.step[1].size()) - 80) <= 1, "X group follows X: %zu", l.step[1].size());
  }
  // Mode 2: the X clock does not clock the X group; X follows T.
  {
    ClockManager cm; cm.set_x_mode(X_MODE_PASS);
    ClockLog l = RunClock(&cm, 400000, t, x, true, true);
    CHECK(abs(static_cast<int>(l.step[0].size()) - 50) <= 1, "T group follows T: %zu", l.step[0].size());
    CHECK(abs(static_cast<int>(l.step[1].size()) - 50) <= 1, "X group follows T in mode 2: %zu", l.step[1].size());
  }
  // Mode 3: X edges restart both groups; steps keep following T.
  {
    ClockManager cm; cm.set_x_mode(X_MODE_RESET);
    ClockLog l = RunClock(&cm, 400000, t, x, true, true);
    CHECK(abs(static_cast<int>(l.step[0].size()) - 50) <= 1, "T group steps follow T in mode 3: %zu", l.step[0].size());
    CHECK(abs(static_cast<int>(l.step[1].size()) - 50) <= 1, "X group steps follow T in mode 3: %zu", l.step[1].size());
    // After every X edge, the next step of each group has index 0.
    int checked = 0;
    for (uint32_t e = x.phase + 5000 * 3; e < 390000; e += 5000) {
      for (int g = 0; g < 2; ++g) {
        for (size_t i = 0; i < l.step[g].size(); ++i) {
          if (l.step[g][i] > e) {
            CHECK(l.index[g][i] == 0, "group %d: first step after the X edge at %u has index %u", g, e, l.index[g][i]);
            ++checked;
            break;
          }
        }
      }
    }
    CHECK(checked > 100, "checked %d resets", checked);
  }
  // Nothing in the X jack: all three modes give identical results (X follows T).
  {
    ClockLog ref;
    for (int mode = 0; mode < kNumXModes; ++mode) {
      ClockManager cm; cm.set_x_mode(mode);
      ClockLog l = RunClock(&cm, 300000, t, x, true, false);
      if (mode == 0) ref = l;
      CHECK(l.step[0] == ref.step[0] && l.step[1] == ref.step[1], "mode %d with X empty differs", mode);
      CHECK(l.index[0] == ref.index[0] && l.index[1] == ref.index[1], "mode %d indices differ", mode);
    }
  }
  // No clocks at all: internal for both groups, any mode.
  for (int mode = 0; mode < kNumXModes; ++mode) {
    ClockManager cm; cm.set_x_mode(mode); cm.set_internal_bpm(120.0f);
    ClockLog l = RunClock(&cm, 320000, t, x, false, false);
    CHECK(l.step[0] == l.step[1], "mode %d internal: groups differ", mode);
    CHECK(abs(static_cast<int>(l.step[0].size()) - 20) <= 1, "internal 120 BPM for 10 s: %zu", l.step[0].size());
  }
  // X ratio: X follows T at /2 and x2 in modes 1 (X empty) and 3.
  for (int mode : {0, 2}) {
    ClockManager cm; cm.set_x_mode(mode);
    cm.set_ratio(GROUP_X, 6);   // /2
    ClockLog l = RunClock(&cm, 400000, t, x, true, false);
    CHECK(abs(static_cast<int>(l.step[1].size()) - 25) <= 1, "mode %d X at /2 follows T: %zu", mode, l.step[1].size());
    CHECK(abs(static_cast<int>(l.step[0].size()) - 50) <= 1, "T unaffected: %zu", l.step[0].size());
  }
  {
    ClockManager cm;
    cm.set_ratio(GROUP_X, 8);   // x2
    ClockLog l = RunClock(&cm, 400000, t, x, true, false);
    CHECK(abs(static_cast<int>(l.step[1].size()) - 100) <= 2, "X at x2: %zu", l.step[1].size());
  }
  // X ratio with a patched X clock (mode 1): /2 of the X clock.
  {
    ClockManager cm;
    cm.set_ratio(GROUP_X, 6);
    ClockLog l = RunClock(&cm, 400000, t, x, true, true);
    CHECK(abs(static_cast<int>(l.step[1].size()) - 40) <= 1, "X clock /2: %zu", l.step[1].size());
  }
  // Switching mode while running: always sane, never stuck.
  for (uint32_t seed = 1; seed <= 30; ++seed) {
    TRng r(seed * 4177);
    ClockManager cm;
    uint32_t steps0 = 0, steps1 = 0;
    for (uint32_t s = 0; s < 400000; ++s) {
      if (s % 20000 == 0) cm.set_x_mode(r.Range(0, 2));
      ClockInputs in = ClockInputs();
      in.t_patched = true; in.x_patched = (s / 100000) % 2 == 0;
      in.t_edge = t.Edge(s); in.t_high = t.High(s);
      in.x_edge = in.x_patched && x.Edge(s); in.x_high = in.x_patched && x.High(s);
      ClockOutputs out; cm.Process(in, &out);
      steps0 += out.step[0]; steps1 += out.step[1];
    }
    CHECK(steps0 >= 45 && steps1 >= 45, "seed %u: groups stalled (%u, %u)", seed, steps0, steps1);
  }
}


// Regression: in pass-through mode the X channels are never ticked, so the knob
// settings must still reach the pass chance (hits staged but never committed
// used to leave the chance at its power-up value).
static void TestPassFollowsKnobs() {
  EuclidChannel ch[kNumChannels];
  ControlSurface surface;
  surface.Init(ch);
  PassThrough pass;
  TRng rng(7);
  Rng prng;
  prng.Seed(99);
  bool buttons[kNumButtons] = {false};
  const float levels[] = {0.0f, 0.5f, 1.0f};
  const double expected[] = {0.0, 0.5, 1.0};
  for (int l = 0; l < 3; ++l) {
    float knobs[kNumChannels];
    for (int c = 0; c < kNumChannels; ++c) knobs[c] = levels[l];
    for (int k = 0; k < 4; ++k) surface.Update(knobs, buttons, 1000 * (l + 1) + k);
    int passed[3] = {0, 0, 0};
    const int kPulses = 400;
    for (int n = 0; n < kPulses; ++n) {
      uint32_t chance[3];
      for (int c = 0; c < 3; ++c) chance[c] = PassChance(&ch[3 + c]);
      uint8_t seen = 0;
      for (int i = 0; i < 400; ++i) {   // 12.5 ms: pulse of 200 samples
        const bool high = i < 200;
        seen |= pass.Process(i == 0, high, true, chance, &prng);
      }
      for (int c = 0; c < 3; ++c) if (seen & (1 << c)) ++passed[c];
      (void)rng;
    }
    for (int c = 0; c < 3; ++c) {
      const double frac = static_cast<double>(passed[c]) / kPulses;
      CHECK(fabs(frac - expected[l]) < 0.12,
            "knob %.1f channel X%d passed %.2f, wanted %.2f",
            levels[l], c + 1, frac, expected[l]);
    }
  }
}

int main() {
  TestLengthTempo();
  TestLengthTRatio();
  TestUnplugHold();
  TestXRatioPickup();
  TestJumpAcrossCatches();
  TestReleasePickup();
  TestReleaseTempoHold();
  TestTapHold();
  TestLengthFuzz();
  TestModeButton();
  TestPassThrough();
  TestPassFollowsKnobs();
  TestClockModes();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL X MODE TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
