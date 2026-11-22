// PC tests for the clock engine: internal clock, ratios, patch combinations,
// unplugging, tempo changes, glitches. No hardware needed.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <vector>

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/internal_clock.h"
#include "marbles/euclid/knob_maps.h"
#include "marbles/euclid/ratio_clock.h"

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

struct Rng {
  uint32_t s;
  explicit Rng(uint32_t seed) : s(seed ? seed : 1) {}
  uint32_t Next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
  float Float01() { return (Next() >> 8) * (1.0f / 16777216.0f); }
  int Range(int lo, int hi) { return lo + static_cast<int>(Next() % (hi - lo + 1)); }
};

// A scripted external clock: rising edges at given sample positions, each
// high for `width` samples.
struct EdgeTrain {
  std::vector<uint32_t> edges;
  uint32_t width;
  size_t next;
  uint32_t high_until;
  EdgeTrain() : width(100), next(0), high_until(0) {}
  void Rewind() { next = 0; high_until = 0; }
  // Returns edge flag for sample s; sets level.
  bool Step(uint32_t s, bool* level) {
    bool edge = false;
    if (next < edges.size() && edges[next] == s) {
      edge = true;
      high_until = s + width;
      ++next;
    }
    *level = s < high_until;
    return edge;
  }
};

static EdgeTrain Steady(uint32_t period, uint32_t count, uint32_t start = 100) {
  EdgeTrain t;
  for (uint32_t i = 0; i < count; ++i) t.edges.push_back(start + i * period);
  return t;
}

static std::vector<uint32_t> Ticks(ClockManager* cm, EdgeTrain* t_train,
                                   EdgeTrain* x_train, bool t_patched,
                                   bool x_patched, uint32_t total, int group,
                                   uint32_t* steps_out = NULL) {
  std::vector<uint32_t> ticks;
  if (t_train) t_train->Rewind();
  if (x_train) x_train->Rewind();
  for (uint32_t s = 0; s < total; ++s) {
    ClockInputs in;
    bool lv;
    in.t_edge = t_train ? t_train->Step(s, &lv) : false;
    in.t_high = t_train ? lv : false;
    in.x_edge = x_train ? x_train->Step(s, &lv) : false;
    in.x_high = x_train ? lv : false;
    in.t_patched = t_patched;
    in.x_patched = x_patched;
    ClockOutputs out;
    cm->Process(in, &out);
    if (out.step[group]) {
      ticks.push_back(s);
      if (steps_out) steps_out[ticks.size() - 1] = out.step_index[group];
    }
  }
  return ticks;
}

static void TestKnobMaps() {
  CHECK(fabsf(TempoBpm(0.0f) - 30.0f) < 0.01f, "tempo at CCW");
  CHECK(fabsf(TempoBpm(0.5f) - 135.0f) < 0.01f, "tempo at centre");
  CHECK(fabsf(TempoBpm(0.49f) - 135.0f) < 0.01f, "tempo dead zone");
  CHECK(fabsf(TempoBpm(1.0f) - 300.0f) < 0.1f, "tempo at CW");
  float prev = 0;
  for (int i = 0; i <= 1000; ++i) {
    const float b = TempoBpm(i / 1000.0f);
    CHECK(b >= prev - 0.001f, "tempo not monotonic at %d", i);
    CHECK(b >= 29.9f && b <= 300.1f, "tempo out of range: %f", b);
    prev = b;
  }
  // Ratio: ends and centre.
  CHECK(RatioIndex(0.0f, -1) == 0, "ratio CCW is /16");
  CHECK(RatioIndex(1.0f, -1) == 10, "ratio CW is x4");
  for (int i = 0; i < kNumRatios; ++i) {
    CHECK(RatioIndex(i / 10.0f, -1) == i, "ratio %d not at its tick", i);
  }
  // x1 (index 7) sits near the 2 o'clock position of a 300 degree knob.
  const float angle = -150.0f + (7 / 10.0f) * 300.0f;
  CHECK(angle > 50.0f && angle < 70.0f, "x1 angle %f", angle);
  // Hysteresis: jittering around a boundary does not flip the index.
  int idx = RatioIndex(0.35f, -1);
  int flips = 0;
  for (int i = 0; i < 1000; ++i) {
    const float p = 0.35f + ((i % 2) ? 0.008f : -0.008f);
    const int n = RatioIndex(p, idx);
    if (n != idx) ++flips;
    idx = n;
  }
  CHECK(flips == 0, "ratio flickered %d times", flips);
  // Every position maps into range.
  int last = -1;
  for (int i = 0; i <= 10000; ++i) {
    last = RatioIndex(i / 10000.0f, last);
    CHECK(last >= 0 && last < kNumRatios, "ratio out of range");
  }
}

// Tempo is in beats; each beat is kStepsPerBeat steps (16th notes).
static void TestStepsPerBeat() {
  CHECK(kStepsPerBeat == 4, "16th-note steps");
  const float bpms[] = {30.0f, 120.0f, 135.0f, 300.0f};
  for (size_t b = 0; b < sizeof(bpms) / sizeof(bpms[0]); ++b) {
    InternalClock c;
    c.set_bpm(StepsPerMinute(bpms[b]));
    uint32_t edges = 0;
    for (uint32_t s = 0; s < 60 * 32000; ++s) if (c.Process()) ++edges;   // one minute
    const double expect = bpms[b] * kStepsPerBeat;
    CHECK(fabs(edges - expect) <= 1.0, "%.0f BPM: %u steps in a minute, expected %.0f", bpms[b], edges, expect);
  }
  InternalClock top; top.set_bpm(StepsPerMinute(kMaxBpm));
  CHECK(fabsf(top.period() - 1600.0f) < 0.5f, "300 BPM: 20 steps a second, period %.1f", top.period());
  InternalClock slow; slow.set_bpm(StepsPerMinute(kMinBpm));
  CHECK(fabsf(slow.period() - 16000.0f) < 0.5f, "30 BPM: 2 steps a second, period %.1f", slow.period());
  // The fastest step still leaves room for the 2 ms minimum gate (64 samples).
  CHECK(top.period() > 2.0f * 64.0f * 4.0f, "step long enough at the top");
}

static void TestInternalClock() {
  const float bpms[] = {30.0f, 60.0f, 120.0f, 135.0f, 200.0f, 300.0f};
  for (size_t b = 0; b < sizeof(bpms) / sizeof(bpms[0]); ++b) {
    InternalClock c;
    c.set_bpm(bpms[b]);
    const uint32_t seconds = 120;
    const uint32_t total = seconds * 32000;
    uint32_t edges = 0, last = 0, first_edge = 0;
    uint32_t min_gap = 0xffffffffu, max_gap = 0;
    uint32_t high = 0;
    for (uint32_t s = 0; s < total; ++s) {
      if (c.level()) ++high;
      if (c.Process()) {
        if (edges > 0) {
          const uint32_t gap = s - last;
          if (gap < min_gap) min_gap = gap;
          if (gap > max_gap) max_gap = gap;
        }
        if (edges == 0) first_edge = s;
        last = s;
        ++edges;
      }
    }
    const double expect = bpms[b] * seconds / 60.0;
    CHECK(fabs(edges - expect) <= 1.0, "%.0f BPM: %u edges in %us, expected %.1f", bpms[b], edges, seconds, expect);
    CHECK(max_gap - min_gap <= 1, "%.0f BPM: gap varies %u to %u", bpms[b], min_gap, max_gap);
    // Accuracy: the average period over the whole run must match the ideal
    // period to well under one sample.
    const double ideal = 60.0 * 32000.0 / bpms[b];
    const double average = static_cast<double>(last - first_edge) / (edges - 1);
    CHECK(fabs(average - ideal) < 1.0, "%.0f BPM: average period %.3f, ideal %.3f", bpms[b], average, ideal);
    const double duty = static_cast<double>(high) / total;
    CHECK(duty > 0.49 && duty < 0.51, "%.0f BPM: duty %.3f", bpms[b], duty);
  }
}

static void TestUnity() {
  ClockManager cm;
  EdgeTrain t = Steady(8000, 100);
  std::vector<uint32_t> ticks = Ticks(&cm, &t, NULL, true, false, 810000, GROUP_T);
  CHECK(ticks.size() == 100, "unity: %zu ticks for 100 edges", ticks.size());
  for (size_t i = 0; i < ticks.size() && i < t.edges.size(); ++i) {
    CHECK(ticks[i] == t.edges[i], "unity: tick %zu at %u, edge at %u", i, ticks[i], t.edges[i]);
  }
}

static void TestDivision() {
  const int idx[] = {0, 1, 2, 3, 4, 5, 6};
  const int divs[] = {16, 8, 7, 5, 4, 3, 2};
  for (int k = 0; k < 7; ++k) {
    ClockManager cm;
    cm.set_ratio(GROUP_T, idx[k]);
    EdgeTrain t = Steady(4000, 200);
    std::vector<uint32_t> ticks = Ticks(&cm, &t, NULL, true, false, 820000, GROUP_T);
    const int expect = (200 + divs[k] - 1) / divs[k];
    CHECK(static_cast<int>(ticks.size()) == expect, "/%d: %zu ticks, expected %d", divs[k], ticks.size(), expect);
    for (size_t i = 0; i < ticks.size(); ++i) {
      CHECK(ticks[i] == t.edges[i * divs[k]], "/%d: tick %zu at %u, expected %u", divs[k], i, ticks[i], t.edges[i * divs[k]]);
    }
  }
}

static void TestMultiplication() {
  const int muls[] = {2, 3, 4};
  for (int k = 0; k < 3; ++k) {
    ClockManager cm;
    cm.set_ratio(GROUP_T, kUnityRatio + muls[k] - 1);
    const uint32_t period = 12000;
    const uint32_t edges = 60;
    EdgeTrain t = Steady(period, edges);
    std::vector<uint32_t> ticks = Ticks(&cm, &t, NULL, true, false, edges * period + 20000, GROUP_T);
    // After the first two edges (when the interval is known), M steps per edge
    // interval, evenly spaced to within a sample or two.
    int count_after_lock = 0;
    std::vector<uint32_t> locked;
    for (size_t i = 0; i < ticks.size(); ++i) {
      if (ticks[i] >= t.edges[2]) locked.push_back(ticks[i]);
    }
    count_after_lock = static_cast<int>(locked.size());
    const int expect = muls[k] * (edges - 2);
    CHECK(abs(count_after_lock - expect) <= 1, "x%d: %d steps, expected %d", muls[k], count_after_lock, expect);
    for (size_t i = 1; i < locked.size(); ++i) {
      const int gap = static_cast<int>(locked[i] - locked[i - 1]);
      const int ideal = period / muls[k];
      CHECK(abs(gap - ideal) <= 2, "x%d: gap %d, ideal %d", muls[k], gap, ideal);
    }
    // Every edge produces a step on the same sample.
    for (uint32_t e = 2; e < edges; ++e) {
      bool found = false;
      for (size_t i = 0; i < locked.size(); ++i) if (locked[i] == t.edges[e]) found = true;
      CHECK(found, "x%d: no step on edge %u", muls[k], e);
    }
  }
}

static void TestJitteryClock() {
  // A clock with +-5 percent timing jitter: multiplication must still give M
  // steps per interval on average, with no double steps closer than 25 percent
  // of the ideal spacing.
  for (uint32_t seed = 1; seed <= 20; ++seed) {
    Rng rng(seed);
    for (int m = 2; m <= 4; ++m) {
      ClockManager cm;
      cm.set_ratio(GROUP_T, kUnityRatio + m - 1);
      const uint32_t period = 10000;
      EdgeTrain t;
      uint32_t pos = 100;
      for (int i = 0; i < 80; ++i) {
        t.edges.push_back(pos);
        const int jitter = static_cast<int>(period / 20);
        pos += static_cast<uint32_t>(static_cast<int>(period) + rng.Range(-jitter, jitter));
      }
      std::vector<uint32_t> ticks = Ticks(&cm, &t, NULL, true, false, pos + 20000, GROUP_T);
      const int expect = m * 78;
      int locked = 0;
      for (size_t i = 0; i < ticks.size(); ++i) if (ticks[i] >= t.edges[2]) ++locked;
      CHECK(abs(locked - expect) <= m + 1, "seed %u x%d: %d steps expected about %d", seed, m, locked, expect);
      for (size_t i = 1; i < ticks.size(); ++i) {
        if (ticks[i] < t.edges[2]) continue;
        CHECK(ticks[i] - ticks[i - 1] >= period / m / 4, "seed %u x%d: steps %u apart", seed, m, ticks[i] - ticks[i - 1]);
      }
    }
  }
}

static void TestTempoChange() {
  // Clock jumps from 8000 to 5000 samples per beat at x2: the step spacing
  // follows within one interval.
  ClockManager cm;
  cm.set_ratio(GROUP_T, kUnityRatio + 1);  // x2
  EdgeTrain t;
  uint32_t pos = 100;
  for (int i = 0; i < 20; ++i) { t.edges.push_back(pos); pos += 8000; }
  const uint32_t change = pos;
  for (int i = 0; i < 20; ++i) { t.edges.push_back(pos); pos += 5000; }
  std::vector<uint32_t> ticks = Ticks(&cm, &t, NULL, true, false, pos + 5000, GROUP_T);
  // Spacing after the change plus two intervals should be about 2500.
  int checked = 0;
  for (size_t i = 1; i < ticks.size(); ++i) {
    if (ticks[i - 1] > change + 10000) {
      const int gap = static_cast<int>(ticks[i] - ticks[i - 1]);
      CHECK(abs(gap - 2500) <= 3, "after tempo change gap %d, expected 2500", gap);
      ++checked;
    }
  }
  CHECK(checked > 20, "tempo change: only %d spacings checked", checked);
}

static void TestPatchCombinations() {
  const uint32_t total = 300000;
  // Both empty: both groups run on the internal clock and agree.
  {
    ClockManager cm;
    cm.set_internal_bpm(120.0f);
    ClockManager cm2;
    cm2.set_internal_bpm(120.0f);
    std::vector<uint32_t> a = Ticks(&cm, NULL, NULL, false, false, total, GROUP_T);
    std::vector<uint32_t> b = Ticks(&cm2, NULL, NULL, false, false, total, GROUP_X);
    CHECK(a == b, "both empty: groups disagree (%zu vs %zu ticks)", a.size(), b.size());
    CHECK(a.size() >= 18 && a.size() <= 20, "both empty: %zu ticks in 9.4 s at 120 BPM", a.size());
  }
  // T patched, X empty: X follows the raw T clock, identical tick times.
  {
    EdgeTrain t = Steady(9000, 40);
    ClockManager cm, cm2;
    std::vector<uint32_t> a = Ticks(&cm, &t, NULL, true, false, total, GROUP_T);
    std::vector<uint32_t> b = Ticks(&cm2, &t, NULL, true, false, total, GROUP_X);
    CHECK(a == b, "T only: X does not follow T");
    CHECK(a.size() == 34, "T only: %zu ticks", a.size());
  }
  // Both patched at different rates: each group follows its own clock.
  {
    EdgeTrain t = Steady(9000, 40);
    EdgeTrain x = Steady(5300, 60, 250);
    ClockManager cm;
    std::vector<uint32_t> a = Ticks(&cm, &t, &x, true, true, total, GROUP_T);
    ClockManager cm2;
    std::vector<uint32_t> b = Ticks(&cm2, &t, &x, true, true, total, GROUP_X);
    CHECK(a.size() == 34, "two clocks: T group %zu ticks", a.size());
    CHECK(b.size() == 57, "two clocks: X group %zu ticks", b.size());
    for (size_t i = 0; i < a.size(); ++i) CHECK(a[i] == t.edges[i], "two clocks: T tick %zu", i);
    for (size_t i = 0; i < b.size(); ++i) CHECK(b[i] == x.edges[i], "two clocks: X tick %zu", i);
  }
  // Independence: changing the X clock's rate changes nothing in the T group.
  {
    EdgeTrain t = Steady(9000, 40);
    EdgeTrain x1 = Steady(5300, 60, 250);
    EdgeTrain x2 = Steady(3100, 90, 97);
    ClockManager cm1, cm2;
    std::vector<uint32_t> a = Ticks(&cm1, &t, &x1, true, true, total, GROUP_T);
    std::vector<uint32_t> b = Ticks(&cm2, &t, &x2, true, true, total, GROUP_T);
    CHECK(a == b, "X clock rate changed the T group");
  }
  // X patched only: T runs on the internal clock, X on its own clock.
  {
    EdgeTrain x = Steady(7000, 40);
    ClockManager cm, cm2;
    cm.set_internal_bpm(120.0f);
    cm2.set_internal_bpm(120.0f);
    std::vector<uint32_t> a = Ticks(&cm, NULL, &x, false, true, total, GROUP_T);
    std::vector<uint32_t> b = Ticks(&cm2, NULL, &x, false, true, total, GROUP_X);
    CHECK(a.size() >= 18 && a.size() <= 20, "X only: T group %zu ticks", a.size());
    CHECK(b.size() == 40, "X only: X group %zu ticks", b.size());
  }
}

static void TestEmptyJackNoise() {
  // An empty jack reads the patch-detection probe: random edges. They must be
  // ignored completely.
  Rng rng(5);
  ClockManager cm;
  cm.set_internal_bpm(120.0f);
  uint32_t ticks_t = 0, ticks_x = 0;
  for (uint32_t s = 0; s < 320000; ++s) {
    ClockInputs in;
    in.t_edge = (s % 5 == 0) && (rng.Next() & 1);
    in.t_high = rng.Next() & 1;
    in.x_edge = (s % 5 == 0) && (rng.Next() & 1);
    in.x_high = rng.Next() & 1;
    in.t_patched = false;
    in.x_patched = false;
    ClockOutputs out;
    cm.Process(in, &out);
    ticks_t += out.step[GROUP_T];
    ticks_x += out.step[GROUP_X];
  }
  CHECK(ticks_t >= 19 && ticks_t <= 21, "noise: T group %u ticks in 10 s at 120 BPM", ticks_t);
  CHECK(ticks_x == ticks_t, "noise: groups differ (%u vs %u)", ticks_t, ticks_x);
}

static void TestMasterClock() {
  // Patched: Y mirrors the input level exactly.
  {
    EdgeTrain t = Steady(8000, 30);
    t.width = 1234;
    ClockManager cm;
    int mismatches = 0;
    for (uint32_t s = 0; s < 250000; ++s) {
      ClockInputs in;
      bool lv;
      in.t_edge = t.Step(s, &lv);
      in.t_high = lv;
      in.x_edge = false; in.x_high = false;
      in.t_patched = true; in.x_patched = false;
      ClockOutputs out;
      cm.Process(in, &out);
      if (out.master_high != lv) ++mismatches;
    }
    CHECK(mismatches == 0, "master: %d samples differ from the input", mismatches);
  }
  // Unpatched: Y is the internal clock, 50 percent duty, at the right rate.
  {
    ClockManager cm;
    cm.set_internal_bpm(135.0f);
    uint32_t high = 0, rises = 0;
    bool prev = false;
    const uint32_t total = 32000 * 60;
    for (uint32_t s = 0; s < total; ++s) {
      ClockInputs in = ClockInputs();
      ClockOutputs out;
      cm.Process(in, &out);
      if (out.master_high) ++high;
      if (out.master_high && !prev) ++rises;
      prev = out.master_high;
    }
    CHECK(abs(static_cast<int>(rises) - 135) <= 1, "master: %u rises in 60 s at 135 BPM", rises);
    CHECK(fabs(static_cast<double>(high) / total - 0.5) < 0.01, "master duty");
  }
  // X patched only: Y follows the internal clock (T is empty).
  {
    EdgeTrain x = Steady(7000, 30);
    ClockManager cm;
    cm.set_internal_bpm(120.0f);
    uint32_t rises = 0;
    bool prev = false;
    x.Rewind();
    for (uint32_t s = 0; s < 32000 * 10; ++s) {
      ClockInputs in;
      bool lv;
      in.t_edge = false; in.t_high = false;
      in.x_edge = x.Step(s, &lv); in.x_high = lv;
      in.t_patched = false; in.x_patched = true;
      ClockOutputs out;
      cm.Process(in, &out);
      if (out.master_high && !prev) ++rises;
      prev = out.master_high;
    }
    CHECK(rises >= 19 && rises <= 21, "master with X only: %u rises in 10 s at 120 BPM", rises);
  }
}

static void TestUnplug() {
  // T clock at 100 BPM-ish (period 19200) runs for 6 s. The cable is pulled
  // and the module notices 15 ms later (about 480 samples), as the real patch
  // detection does. The steps must carry on at the same tempo, in phase.
  for (int variant = 0; variant < 2; ++variant) {
    const uint32_t period = 19200;
    const uint32_t last_edge_index = 10;
    EdgeTrain t = Steady(period, last_edge_index + 1, 1000);  // edges 0..10
    const uint32_t last_edge = t.edges.back();
    const uint32_t pull = last_edge + 3000;       // cable pulled
    const uint32_t noticed = pull + 480;          // patched flag drops
    ClockManager cm;
    cm.set_ratio(GROUP_T, variant == 0 ? kUnityRatio : 6);  // x1 or /2
    std::vector<uint32_t> ticks;
    t.Rewind();
    const uint32_t total = last_edge + period * 8;
    for (uint32_t s = 0; s < total; ++s) {
      ClockInputs in;
      bool lv;
      in.t_edge = (s < pull) ? t.Step(s, &lv) : false;
      in.t_high = false;
      in.x_edge = false; in.x_high = false;
      in.t_patched = s < noticed;
      in.x_patched = false;
      ClockOutputs out;
      cm.Process(in, &out);
      if (out.step[GROUP_T]) ticks.push_back(s);
    }
    const uint32_t step_period = variant == 0 ? period : period * 2;
    // No gap longer than one step period (plus a sample or two), no extra
    // steps, and the internal steps land on the continued grid.
    for (size_t i = 1; i < ticks.size(); ++i) {
      if (ticks[i - 1] >= t.edges[2]) {
        const int gap = static_cast<int>(ticks[i] - ticks[i - 1]);
        CHECK(abs(gap - static_cast<int>(step_period)) <= 3, "unplug variant %d: gap %d, expected %u", variant, gap, step_period);
      }
    }
    // The continuation stays on the external beat grid: the next edge after the
    // last external edge would have been at last_edge + period.
    bool on_grid = false;
    for (size_t i = 0; i < ticks.size(); ++i) {
      if (ticks[i] > last_edge + 100) {
        const int d = static_cast<int>(ticks[i]) - static_cast<int>(last_edge);
        const int rem = d % static_cast<int>(period);
        on_grid = (rem <= 4 || static_cast<int>(period) - rem <= 4);
        break;
      }
    }
    CHECK(on_grid, "unplug variant %d: first internal step is off the external grid", variant);
    // x1: 11 steps from the external clock, then one per period for the 7
    // whole periods that fit in the run. /2: 6 external steps, then 3.
    const size_t expected_steps = variant == 0 ? 18 : 9;
    CHECK(ticks.size() == expected_steps, "unplug variant %d: %zu steps, expected %zu", variant, ticks.size(), expected_steps);
  }
}

static void TestClockStops() {
  // The clock stops while still patched: no free-running steps beyond the
  // multiplied steps of the last interval.
  for (int m = 1; m <= 4; ++m) {
    ClockManager cm;
    cm.set_ratio(GROUP_T, kUnityRatio + m - 1);
    EdgeTrain t = Steady(8000, 10);
    std::vector<uint32_t> ticks = Ticks(&cm, &t, NULL, true, false, 8000 * 40, GROUP_T);
    int after = 0;
    for (size_t i = 0; i < ticks.size(); ++i) if (ticks[i] > t.edges.back() + 5) ++after;
    CHECK(after <= m - 1, "clock stop x%d: %d steps after the last edge", m, after);
  }
  // Division: nothing after the last edge at all.
  ClockManager cm;
  cm.set_ratio(GROUP_T, 4);  // /4
  EdgeTrain t = Steady(8000, 9);
  std::vector<uint32_t> ticks = Ticks(&cm, &t, NULL, true, false, 8000 * 60, GROUP_T);
  CHECK(ticks.size() == 3, "/4 over 9 edges: %zu steps", ticks.size());
}

static void TestResetAndStepIndex() {
  ClockManager cm;
  EdgeTrain t = Steady(8000, 20);
  uint32_t steps[64];
  t.Rewind();
  std::vector<uint32_t> ticks;
  uint32_t n = 0;
  for (uint32_t s = 0; s < 8000 * 22; ++s) {
    ClockInputs in;
    bool lv;
    in.t_edge = t.Step(s, &lv); in.t_high = lv;
    in.x_edge = false; in.x_high = false;
    in.t_patched = true; in.x_patched = false;
    if (s == t.edges[10] + 3000) cm.ResetGroups();
    ClockOutputs out;
    cm.Process(in, &out);
    if (out.step[GROUP_T]) steps[n++] = out.step_index[GROUP_T];
  }
  CHECK(n == 20, "reset test: %u steps", n);
  for (uint32_t i = 0; i < 11; ++i) CHECK(steps[i] == i, "step index %u is %u", i, steps[i]);
  CHECK(steps[11] == 0, "after reset the next step is %u, expected 0", steps[11]);
  for (uint32_t i = 12; i < n; ++i) CHECK(steps[i] == i - 11, "after reset step %u is %u", i, steps[i]);

  // Reset with division: the very next edge is a step again.
  ClockManager cm2;
  cm2.set_ratio(GROUP_T, 4);  // /4
  EdgeTrain t2 = Steady(8000, 20);
  t2.Rewind();
  std::vector<uint32_t> tk;
  for (uint32_t s = 0; s < 8000 * 22; ++s) {
    ClockInputs in;
    bool lv;
    in.t_edge = t2.Step(s, &lv); in.t_high = lv;
    in.x_edge = false; in.x_high = false;
    in.t_patched = true; in.x_patched = false;
    if (s == t2.edges[5] + 100) cm2.ResetGroups();
    ClockOutputs out;
    cm2.Process(in, &out);
    if (out.step[GROUP_T]) tk.push_back(s);
  }
  // Edges 0, 4 step; reset after edge 5 so edge 6 steps, then 10, 14, 18.
  const uint32_t expect[] = {t2.edges[0], t2.edges[4], t2.edges[6], t2.edges[10], t2.edges[14], t2.edges[18]};
  CHECK(tk.size() == 6, "reset with /4: %zu steps", tk.size());
  for (size_t i = 0; i < tk.size() && i < 6; ++i) CHECK(tk[i] == expect[i], "reset with /4: step %zu at %u, expected %u", i, tk[i], expect[i]);
}

static void TestPatchingInAndOut() {
  // Patch a clock in and out repeatedly: step counters never reset and no
  // stray steps appear in the gaps. Random edge noise appears while empty.
  Rng rng(11);
  ClockManager cm;
  cm.set_internal_bpm(120.0f);
  uint32_t max_step = 0;
  uint32_t steps = 0;
  bool patched = false;
  EdgeTrain t;
  uint32_t period = 9000;
  uint32_t next_edge = 0;
  uint32_t last_step_sample = 0;
  uint32_t max_gap = 0;
  for (uint32_t s = 0; s < 32000 * 60; ++s) {
    if (s % 64000 == 0) patched = !patched;
    ClockInputs in;
    in.t_patched = patched;
    in.x_patched = false;
    in.t_edge = false;
    in.t_high = false;
    in.x_edge = false; in.x_high = false;
    if (patched) {
      if (s >= next_edge) { in.t_edge = true; next_edge = s + period; }
      in.t_high = (s + period - next_edge) < 200;
    } else {
      in.t_edge = (s % 5 == 0) && (rng.Next() & 1);  // probe noise
      next_edge = s + 1;
    }
    ClockOutputs out;
    cm.Process(in, &out);
    if (out.step[GROUP_T]) {
      ++steps;
      if (out.step_index[GROUP_T] > max_step) max_step = out.step_index[GROUP_T];
      if (last_step_sample && s - last_step_sample > max_gap) max_gap = s - last_step_sample;
      last_step_sample = s;
    }
  }
  CHECK(max_step + 1 == steps, "patching in and out: step index %u after %u steps", max_step, steps);
  CHECK(max_gap < 32000, "patching in and out: gap of %u samples between steps", max_gap);
}

// A stray extra edge a few samples after each real edge (contact bounce,
// ringing) must not change the result at any ratio.
static void TestGlitchEdges() {
  const int ratios[] = {2, 6, kUnityRatio, kUnityRatio + 1, kUnityRatio + 3};
  for (size_t r = 0; r < sizeof(ratios) / sizeof(ratios[0]); ++r) {
    EdgeTrain clean = Steady(9000, 60);
    EdgeTrain dirty = Steady(9000, 60);
    dirty.edges.clear();
    for (size_t i = 0; i < clean.edges.size(); ++i) {
      dirty.edges.push_back(clean.edges[i]);
      dirty.edges.push_back(clean.edges[i] + 3);  // bounce
    }
    ClockManager a, b;
    a.set_ratio(GROUP_T, ratios[r]);
    b.set_ratio(GROUP_T, ratios[r]);
    std::vector<uint32_t> ta = Ticks(&a, &clean, NULL, true, false, 9000 * 62, GROUP_T);
    std::vector<uint32_t> tb = Ticks(&b, &dirty, NULL, true, false, 9000 * 62, GROUP_T);
    CHECK(ta == tb, "ratio %d: a bounce after each edge changes the steps (%zu vs %zu)", ratios[r], ta.size(), tb.size());
  }
}

static void TestExp2AndTempoAccuracy() {
  // Exp2 against the standard library over the range that matters.
  double worst = 0;
  for (int i = -400; i <= 400; ++i) {
    const float x = i * 0.01f;
    const double ref = pow(2.0, x);
    const double err = fabs(Exp2(x) - ref) / ref;
    if (err > worst) worst = err;
  }
  CHECK(worst < 5e-5, "Exp2 worst relative error %g", worst);
  CHECK(Exp2(0.0f) == 1.0f, "Exp2(0)");
  CHECK(fabsf(Exp2(10.0f) - 1024.0f) < 0.05f, "Exp2(10)");
  CHECK(fabsf(Exp2(-3.0f) - 0.125f) < 1e-5f, "Exp2(-3)");
  // TempoBpm against the exact formula.
  double worst_t = 0;
  for (int i = 0; i <= 1000; ++i) {
    const double p = i / 1000.0;
    double ref;
    if (p > 0.48 && p < 0.52) ref = 135.0;
    else if (p < 0.5) ref = 30.0 * pow(135.0 / 30.0, p / 0.5);
    else ref = 135.0 * pow(300.0 / 135.0, (p - 0.5) / 0.5);
    const double err = fabs(TempoBpm(static_cast<float>(p)) - ref) / ref;
    if (err > worst_t) worst_t = err;
  }
  CHECK(worst_t < 2e-4, "TempoBpm worst relative error %g", worst_t);
}

// Pulling a cable: for the 10 to 20 ms before the module notices (the patched
// flag is still set), the empty jack echoes the module's random patch-detection
// probe: random levels that change only at 5-sample block boundaries. The steps
// must carry on at the old tempo, on the old beat grid, with no extra steps.
static void TestUnplugWithProbeNoise() {
  const int ratios[] = {kUnityRatio, 6, 4, kUnityRatio + 1, kUnityRatio + 3};
  const uint32_t periods[] = {6400, 9600, 19200, 40000};
  int runs = 0;
  for (uint32_t seed = 1; seed <= 60; ++seed) {
    Rng rng(seed * 7919);
    const int ratio = ratios[seed % 5];
    const uint32_t period = periods[(seed / 5) % 4];
    const int div = kRatios[ratio].divide, mul = kRatios[ratio].multiply;
    ClockManager cm;
    cm.set_ratio(GROUP_T, ratio);
    const uint32_t n_edges = 16 * div + 4;
    EdgeTrain t = Steady(period, n_edges, 1000);
    const uint32_t last_edge = t.edges.back();
    const uint32_t pull = last_edge + 1 + rng.Next() % (period / 2);
    const uint32_t noticed = pull + 200 + rng.Next() % 500;
    std::vector<uint32_t> ticks;
    t.Rewind();
    bool level = false;
    const uint32_t total = last_edge + period * (12 * div);
    for (uint32_t s = 0; s < total; ++s) {
      ClockInputs in;
      in.x_edge = false; in.x_high = false; in.x_patched = false;
      in.t_patched = s < noticed;
      bool lv;
      if (s < pull) {
        in.t_edge = t.Step(s, &lv);
        in.t_high = lv;
      } else {
        // Probe echo: a random level per 5-sample block.
        bool edge = false;
        if (s % 5 == 0) {
          const bool next = rng.Next() & 1;
          edge = next && !level;
          level = next;
        }
        in.t_edge = edge;
        in.t_high = level;
      }
      ClockOutputs out;
      cm.Process(in, &out);
      if (out.step[GROUP_T]) ticks.push_back(s);
    }
    // Step spacing after the unplug: the old step interval, to a few samples.
    const double step_period = static_cast<double>(period) * div / mul;
    int after = 0;
    for (size_t i = 1; i < ticks.size(); ++i) {
      if (ticks[i - 1] > last_edge + period) {
        ++after;
        const double gap = ticks[i] - ticks[i - 1];
        CHECK(fabs(gap - step_period) <= 4.0, "seed %u ratio %d: gap %.0f, expected %.0f", seed, ratio, gap, step_period);
      }
    }
    const int expected_after = static_cast<int>((12.0 * div) * mul / div) - 3;
    CHECK(after >= expected_after - 2, "seed %u ratio %d: only %d steps after the unplug, expected about %d", seed, ratio, after, expected_after);
    ++runs;
  }
  CHECK(runs == 60, "runs");
}

int main() {
  TestKnobMaps();
  TestExp2AndTempoAccuracy();
  TestInternalClock();
  TestStepsPerBeat();
  TestUnity();
  TestDivision();
  TestMultiplication();
  TestJitteryClock();
  TestTempoChange();
  TestPatchCombinations();
  TestEmptyJackNoise();
  TestMasterClock();
  TestUnplug();
  TestClockStops();
  TestResetAndStepIndex();
  TestPatchingInAndOut();
  TestGlitchEdges();
  TestUnplugWithProbeNoise();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) {
    printf("ALL CLOCK TESTS PASSED\n");
    return 0;
  }
  return 1;
}
