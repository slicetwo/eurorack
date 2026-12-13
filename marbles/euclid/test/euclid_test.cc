// PC tests for the Euclidean engine. No hardware needed.
//
// Build and run from the repository root:
//   make -f marbles/euclid/test/makefile
//
// Every check prints nothing when it passes. Failures print a line starting
// with FAIL. The program ends with a summary and exits non-zero on failure.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/euclid_pattern.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/gate_length.h"
#include "marbles/euclid/stage3_signals.h"

using namespace marbles::euclid;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond, ...)                                  \
  do {                                                    \
    ++g_checks;                                           \
    if (!(cond)) {                                        \
      ++g_failures;                                       \
      if (g_failures <= 40) {                             \
        printf("FAIL %s:%d: ", __FILE__, __LINE__);       \
        printf(__VA_ARGS__);                              \
        printf("\n");                                     \
      }                                                   \
    }                                                     \
  } while (0)

// Deterministic random numbers for tests (xorshift32).
struct Rng {
  uint32_t s;
  explicit Rng(uint32_t seed) : s(seed ? seed : 1) {}
  uint32_t Next() {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
  }
  float Float01() { return (Next() >> 8) * (1.0f / 16777216.0f); }
  int Range(int lo, int hi) { return lo + static_cast<int>(Next() % (hi - lo + 1)); }
};

static std::string Str(uint32_t mask, int steps) {
  std::string s;
  for (int i = 0; i < steps; ++i) s += PatternHit(mask, i) ? 'x' : '.';
  return s;
}

static int Popcount(uint32_t v) {
  int c = 0;
  while (v) { c += v & 1; v >>= 1; }
  return c;
}

// Rotation of a steps-long pattern.
static uint32_t Rot(uint32_t mask, int steps, int r) {
  const uint32_t full = steps == 32 ? 0xffffffffu : ((1u << steps) - 1);
  r %= steps;
  if (r == 0) return mask;
  return ((mask << r) | (mask >> (steps - r))) & full;
}

static bool SameNecklace(uint32_t a, uint32_t b, int steps) {
  for (int r = 0; r < steps; ++r) {
    if (Rot(a, steps, r) == b) return true;
  }
  return false;
}

// Independent reference: the Bresenham / "floor" formulation of an Euclidean
// rhythm. It is known to give the same rhythms as Bjorklund up to rotation.
static uint32_t BresenhamPattern(int hits, int steps) {
  uint32_t m = 0;
  for (int i = 0; i < steps; ++i) {
    if ((i * hits) % steps < hits) m |= 1u << i;
  }
  return m;
}

// Maximally even: the gaps between circularly consecutive hits differ by at
// most one step.
static bool MaximallyEven(uint32_t mask, int steps) {
  std::vector<int> pos;
  for (int i = 0; i < steps; ++i) if (PatternHit(mask, i)) pos.push_back(i);
  if (pos.size() < 2) return true;
  int min_gap = steps, max_gap = 0;
  for (size_t i = 0; i < pos.size(); ++i) {
    const int next = pos[(i + 1) % pos.size()];
    int gap = next - pos[i];
    if (gap <= 0) gap += steps;
    if (gap < min_gap) min_gap = gap;
    if (gap > max_gap) max_gap = gap;
  }
  return max_gap - min_gap <= 1;
}

static void TestKnownPatterns() {
  struct Known { int hits, steps; const char* expect; };
  // Standard Euclidean rhythms (Toussaint 2005) as produced by Bjorklund.
  const Known known[] = {
    {0, 8, "........"},
    {8, 8, "xxxxxxxx"},
    {1, 4, "x..."},
    {2, 5, "x.x.."},
    {3, 8, "x..x..x."},
    {5, 8, "x.xx.xx."},
    {4, 8, "x.x.x.x."},
    {5, 12, "x..x.x..x.x."},
  };
  for (size_t i = 0; i < sizeof(known) / sizeof(known[0]); ++i) {
    const std::string got = Str(BuildPattern(known[i].hits, known[i].steps, 0), known[i].steps);
    CHECK(got == known[i].expect, "E(%d,%d) expected %s got %s",
          known[i].hits, known[i].steps, known[i].expect, got.c_str());
  }
}

static void TestAllPatterns() {
  for (int steps = 1; steps <= 32; ++steps) {
    const uint32_t full = steps == 32 ? 0xffffffffu : ((1u << steps) - 1);
    for (int hits = 0; hits <= steps; ++hits) {
      const uint32_t m = BuildPattern(hits, steps, 0);
      CHECK(Popcount(m) == hits, "E(%d,%d): %d hits, expected %d", hits, steps, Popcount(m), hits);
      CHECK((m & ~full) == 0, "E(%d,%d): bits set beyond step count", hits, steps);
      CHECK(MaximallyEven(m, steps), "E(%d,%d) not maximally even: %s", hits, steps, Str(m, steps).c_str());
      CHECK(SameNecklace(m, BresenhamPattern(hits, steps), steps),
            "E(%d,%d) differs from the independent reference: %s", hits, steps, Str(m, steps).c_str());
      if (hits > 0 && hits < steps) {
        // A rhythm with at least one hit: some rotation puts a hit on step 0.
        CHECK(PatternHit(m, 0), "E(%d,%d) does not start on a hit", hits, steps);
      }
    }
  }
}

static void TestRotation() {
  for (int steps = 1; steps <= 32; ++steps) {
    for (int hits = 0; hits <= steps; ++hits) {
      const uint32_t base = BuildPattern(hits, steps, 0);
      for (int r = 0; r < steps; ++r) {
        const uint32_t m = BuildPattern(hits, steps, r);
        CHECK(Popcount(m) == hits, "rotation changed hit count E(%d,%d) r=%d", hits, steps, r);
        CHECK(m == Rot(base, steps, r), "rotation wrong E(%d,%d) r=%d", hits, steps, r);
        // Rotating back by steps - r restores the original.
        CHECK(Rot(m, steps, steps - r) == base, "rotation not reversible E(%d,%d) r=%d", hits, steps, r);
      }
      // Rotation is taken modulo the step count, and negative values work.
      CHECK(BuildPattern(hits, steps, steps) == base, "rotation by steps != 0");
      CHECK(BuildPattern(hits, steps, -1) == Rot(base, steps, steps - 1), "negative rotation");
    }
  }
}

static void TestClamping() {
  CHECK(BuildPattern(5, 0, 0) == 1u, "steps below 1 clamp to 1");
  CHECK(BuildPattern(99, 8, 0) == 0xffu, "hits above steps clamp to steps");
  CHECK(BuildPattern(-3, 8, 0) == 0, "negative hits clamp to 0");
  CHECK(BuildPattern(4, 99, 0) == BuildPattern(4, 32, 0), "steps above 32 clamp to 32");
}

static void TestGateLength() {
  Rng rng(1234);
  const uint32_t interval = 4000;  // 125 ms
  // B = 0 always gives exactly E.
  for (int e = 1; e <= 99; ++e) {
    for (int i = 0; i < 20; ++i) {
      const uint32_t len = ComputeGateLength(interval, e, 0, rng.Float01());
      uint32_t expect = static_cast<uint32_t>(interval * e / 100.0 + 0.5);
      if (expect < kMinGateSamples) expect = kMinGateSamples;  // 2 ms floor
      if (expect > interval - kMinGapSamples) expect = interval - kMinGapSamples;  // 2 ms gap
      CHECK(len == expect || len + 1 == expect || len == expect + 1,
            "E=%d B=0 gave %u expected about %u", e, len, expect);
    }
  }
  // E = 25, B = 50: between 25 and about 62 percent, average about 43.
  double sum = 0;
  uint32_t lo = 0xffffffff, hi = 0;
  const int n = 20000;
  for (int i = 0; i < n; ++i) {
    const uint32_t len = ComputeGateLength(interval, 25, 50, rng.Float01());
    sum += len;
    if (len < lo) lo = len;
    if (len > hi) hi = len;
  }
  const double mean_pct = sum / n / interval * 100.0;
  CHECK(lo >= 1000 - 2, "min length %u below 25 percent", lo);
  CHECK(hi <= 2495 + 5, "max length %u above about 62 percent", hi);
  CHECK(mean_pct > 41.5 && mean_pct < 44.5, "mean %.1f percent, expected about 43", mean_pct);
  // E = 25, B = 100 reaches up to 99 percent but no further.
  uint32_t hi100 = 0;
  for (int i = 0; i < n; ++i) {
    const uint32_t len = ComputeGateLength(interval, 25, 100, rng.Float01());
    if (len > hi100) hi100 = len;
  }
  CHECK(hi100 <= interval - kMinGapSamples, "length %u leaves no gap before the next interval", hi100);
  // Fast clocks: never shorter than 2 ms when there is room, never longer
  // than interval minus 1 ms.
  for (uint32_t iv = 1; iv < 400; ++iv) {
    for (int i = 0; i < 20; ++i) {
      const uint32_t len = ComputeGateLength(iv, 1 + rng.Range(0, 98), rng.Range(0, 100), rng.Float01());
      CHECK(len >= 1, "zero-length gate at interval %u", iv);
      CHECK(len < iv || iv == 1, "gate %u not shorter than interval %u", len, iv);
      if (iv >= kMinGateSamples + kMinGapSamples) {
        CHECK(len >= kMinGateSamples && len <= iv - kMinGapSamples,
              "gate %u outside [1 ms, interval-1 ms] at interval %u", len, iv);
      }
    }
  }
}

// Watches a gate waveform and checks the rules.
struct GateWatch {
  bool high;
  uint32_t high_run;
  uint32_t low_run;
  uint32_t min_high;      // shortest complete high
  uint32_t min_low_gap;   // shortest low between two highs
  uint32_t high_count;
  bool seen_high;
  GateWatch() : high(false), high_run(0), low_run(0), min_high(0xffffffff),
                min_low_gap(0xffffffff), high_count(0), seen_high(false) {}
  void Step(bool v) {
    if (v) {
      if (!high) {
        if (seen_high && low_run < min_low_gap) min_low_gap = low_run;
        ++high_count;
        high_run = 0;
        seen_high = true;
      }
      ++high_run;
      low_run = 0;
    } else {
      if (high && high_run < min_high) min_high = high_run;
      ++low_run;
    }
    high = v;
  }
};

static void TestGateEngineBasic() {
  GateEngine g;
  // A 100-sample gate fired at sample 10 is high for exactly 100 samples,
  // starting on sample 10.
  uint32_t first = 0xffffffff, count = 0;
  for (uint32_t s = 0; s < 300; ++s) {
    if (s == 10) g.Fire(0, 100);
    const uint8_t out = g.Process();
    if (out & 1) { if (first == 0xffffffff) first = s; ++count; }
    CHECK((out & ~1) == 0, "other channels moved");
  }
  CHECK(first == 10, "gate started on sample %u, expected 10", first);
  CHECK(count == 100, "gate lasted %u samples, expected 100", count);

  // Retrigger while high: the old gate is cut, at least a 1 ms gap follows.
  GateEngine h;
  GateWatch w;
  for (uint32_t s = 0; s < 1000; ++s) {
    if (s == 0) h.Fire(2, 500);
    if (s == 100) h.Fire(2, 200);  // arrives while still high
    w.Step((h.Process() >> 2) & 1);
  }
  CHECK(w.high_count == 2, "expected 2 gates, saw %u", w.high_count);
  CHECK(w.min_low_gap >= kMinGapSamples, "gap %u shorter than 2 ms", w.min_low_gap);
}

// Full simulation: two clock groups at different rates, six channels with
// random settings, random parameter changes during playback.
static void TestSimulation(uint32_t seed, bool change_params) {
  Rng rng(seed);
  EuclidChannel ch[kNumChannels];
  GateEngine engine;
  GateWatch watch[kNumChannels];

  const uint32_t interval_t = 800 + rng.Next() % 6000;   // about 4 to 40 Hz
  const uint32_t interval_x = 800 + rng.Next() % 6000;
  uint32_t step_t = 0, step_x = 0;

  for (int i = 0; i < kNumChannels; ++i) {
    ch[i].SetSteps(rng.Range(1, 32));
    ch[i].SetHits(rng.Range(0, 32));
    ch[i].SetRotation(rng.Range(0, 31));
    ch[i].set_gate_pct(rng.Range(1, 99));
    ch[i].set_random_pct(rng.Range(0, 100));
    ch[i].set_probability_pct(rng.Range(0, 100));
  }

  // Count expected hits for one fixed channel to compare with the output.
  const uint32_t total = 200000;  // about 6 seconds
  std::vector<uint32_t> fired_ticks[kNumChannels];
  uint32_t last_tick_t = 0, last_tick_x = 0;

  for (uint32_t s = 0; s < total; ++s) {
    if (change_params && rng.Next() % 700 == 0) {
      const int c = rng.Range(0, kNumChannels - 1);
      switch (rng.Range(0, 5)) {
        case 0: ch[c].SetHits(rng.Range(0, 32)); break;
        case 1: ch[c].SetSteps(rng.Range(1, 32)); break;
        case 2: ch[c].SetRotation(rng.Range(0, 31)); break;
        case 3: ch[c].set_gate_pct(rng.Range(1, 99)); break;
        case 4: ch[c].set_random_pct(rng.Range(0, 100)); break;
        case 5: ch[c].set_probability_pct(rng.Range(0, 100)); break;
      }
    }

    const bool tick_t = (s % interval_t) == 0;
    const bool tick_x = (s % interval_x) == 0;
    if (tick_t) { last_tick_t = s; }
    if (tick_x) { last_tick_x = s; }

    for (int c = 0; c < kNumChannels; ++c) {
      const bool is_t = c < 3;
      const bool tick = is_t ? tick_t : tick_x;
      if (!tick) continue;
      const uint32_t step = is_t ? step_t : step_x;
      const uint32_t interval = is_t ? interval_t : interval_x;
      const uint32_t r = rng.Next();
      if (ch[c].Tick(step, r)) {
        const uint32_t len = ComputeGateLength(
            interval, ch[c].gate_pct(), ch[c].random_pct(), rng.Float01());
        engine.Fire(c, len);
        fired_ticks[c].push_back(s);
      }
    }
    if (tick_t) ++step_t;
    if (tick_x) ++step_x;

    const uint8_t out = engine.Process();
    for (int c = 0; c < kNumChannels; ++c) watch[c].Step((out >> c) & 1);
  }
  (void)last_tick_t; (void)last_tick_x;

  for (int c = 0; c < kNumChannels; ++c) {
    // Every fired step produced exactly one gate (no merged or lost gates),
    // except gates that were still running at the end of the run.
    CHECK(watch[c].high_count == fired_ticks[c].size() ||
          watch[c].high_count + 1 == fired_ticks[c].size(),
          "seed %u ch %d: %zu steps fired but %u gates seen",
          seed, c, fired_ticks[c].size(), watch[c].high_count);
    // Gaps between gates are always at least 1 ms.
    if (watch[c].high_count > 1) {
      CHECK(watch[c].min_low_gap >= kMinGapSamples,
            "seed %u ch %d: gap of %u samples between gates", seed, c, watch[c].min_low_gap);
    }
    // Any gate that was not cut short lasts at least 1 ms. (Gates are cut
    // only if a later tick comes while high, which the clamp prevents here.)
    if (watch[c].high_count > 0 && watch[c].min_high != 0xffffffff) {
      CHECK(watch[c].min_high >= kMinGateSamples,
            "seed %u ch %d: gate of %u samples", seed, c, watch[c].min_high);
    }
  }
}

// The two clock groups must not influence each other: running the T group
// alone gives the same gates for channels 0 to 2 as running both.
static void TestGroupIndependence() {
  for (uint32_t seed = 1; seed <= 20; ++seed) {
    Rng setup(seed);
    EuclidChannel ch[kNumChannels];
    for (int i = 0; i < kNumChannels; ++i) {
      ch[i].SetSteps(setup.Range(2, 32));
      ch[i].SetHits(setup.Range(0, 32));
      ch[i].SetRotation(setup.Range(0, 31));
    }
    const uint32_t interval_t = 1200;
    uint32_t outputs[2][3000];
    for (int variant = 0; variant < 2; ++variant) {
      EuclidChannel local[kNumChannels];
      for (int i = 0; i < kNumChannels; ++i) {
        local[i] = ch[i];
      }
      GateEngine engine;
      uint32_t step_t = 0, step_x = 0;
      const uint32_t interval_x = variant == 0 ? 1700 : 900;  // X rate differs
      for (uint32_t s = 0; s < 3000; ++s) {
        if (s % interval_t == 0) {
          for (int c = 0; c < 3; ++c) {
            if (local[c].Tick(step_t, 0)) engine.Fire(c, 300);
          }
          ++step_t;
        }
        if (s % interval_x == 0) {
          for (int c = 3; c < 6; ++c) {
            if (local[c].Tick(step_x, 0)) engine.Fire(c, 300);
          }
          ++step_x;
        }
        outputs[variant][s] = engine.Process() & 0x07;  // T channels only
      }
    }
    CHECK(memcmp(outputs[0], outputs[1], sizeof(outputs[0])) == 0,
          "seed %u: X clock rate changed T channel output", seed);
  }
}

// Pattern changes take effect at the next tick, and the group's step counter
// is never reset by them.
static void TestStagedChanges() {
  EuclidChannel c;
  c.SetSteps(8);
  c.SetHits(3);
  c.SetRotation(0);
  c.Tick(0, 0);  // commit
  const uint32_t before = c.mask();
  c.SetHits(5);
  CHECK(c.mask() == before, "pattern changed before the next tick");
  c.Tick(1, 0);
  CHECK(c.mask() == BuildPattern(5, 8, 0), "pattern not updated at next tick");

  // Reducing steps below the stored hit count clamps hits; raising steps
  // again does not bring the old hit count back (it was clamped).
  c.SetHits(7);
  c.SetSteps(4);
  c.Tick(2, 0);
  CHECK(c.hits() == 4 && c.steps() == 4, "hits not clamped to steps");

  // Probability extremes.
  EuclidChannel p;
  p.SetSteps(1);
  p.SetHits(1);
  p.set_probability_pct(0);
  int fired0 = 0, fired100 = 0;
  Rng rng(9);
  for (int i = 0; i < 1000; ++i) fired0 += p.Tick(i, rng.Next()) ? 1 : 0;
  p.set_probability_pct(100);
  for (int i = 0; i < 1000; ++i) fired100 += p.Tick(i, rng.Next()) ? 1 : 0;
  CHECK(fired0 == 0, "probability 0 fired %d times", fired0);
  CHECK(fired100 == 1000, "probability 100 fired %d of 1000", fired100);
  p.set_probability_pct(50);
  int fired50 = 0;
  for (int i = 0; i < 20000; ++i) fired50 += p.Tick(i, rng.Next()) ? 1 : 0;
  CHECK(fired50 > 9500 && fired50 < 10500, "probability 50 fired %d of 20000", fired50);
}


// An external clock that speeds up: the gate length is computed from the
// previous interval (all the module can know), so the next tick can arrive
// while the gate is still high. Every step must still produce one gate, with
// a real low gap before it.
static void TestSpeedingClock() {
  for (uint32_t seed = 1; seed <= 40; ++seed) {
    Rng rng(seed);
    GateEngine engine;
    GateWatch watch;
    uint32_t interval = 4000 + rng.Next() % 4000;
    uint32_t fired = 0;
    uint32_t next_tick = 0;
    uint32_t prev_interval = interval;
    const int base = rng.Range(40, 99);
    for (uint32_t s = 0; s < 120000; ++s) {
      if (s == next_tick) {
        // Gate length uses the PREVIOUS interval; the next interval is shorter.
        const uint32_t len = ComputeGateLength(prev_interval, base, 0, 0.5f);
        engine.Fire(0, len);
        ++fired;
        prev_interval = interval;
        interval = interval * 3 / 4 + rng.Next() % 200;
        if (interval < 200) interval = 4000 + rng.Next() % 4000;  // start over
        next_tick = s + interval;
      }
      watch.Step(engine.Process() & 1);
    }
    CHECK(watch.high_count == fired || watch.high_count + 1 == fired,
          "seed %u: %u steps but %u gates on a speeding clock", seed, fired, watch.high_count);
    CHECK(watch.min_low_gap >= kMinGapSamples,
          "seed %u: gap of %u samples on a speeding clock", seed, watch.min_low_gap);
  }
}

// Stage 3 proof-of-life signals: counts, timing and alignment of all seven
// outputs over several pattern repeats.
static void TestStage3Signals() {
  Stage3Signals sig;
  sig.Init();
  const uint32_t pattern = Stage3Signals::kInterval * Stage3Signals::kPatternSteps;
  const int repeats = 6;
  const uint32_t total = pattern * repeats;

  int rises[7] = {0};
  uint32_t high_samples[7] = {0};
  uint32_t first_rise[7];
  uint32_t run[7] = {0};
  bool prev[7] = {false};
  for (int i = 0; i < 7; ++i) first_rise[i] = 0xffffffffu;
  uint32_t min_run = 0xffffffffu, max_run = 0;
  int bad_start = 0;

  for (uint32_t s = 0; s < total; ++s) {
    const uint8_t bits = sig.Next();
    for (int c = 0; c < 7; ++c) {
      const bool v = (bits >> c) & 1;
      if (v) {
        ++high_samples[c];
        ++run[c];
      }
      if (v && !prev[c]) {
        ++rises[c];
        if (first_rise[c] == 0xffffffffu) first_rise[c] = s;
        // Every rising edge must fall on a step boundary.
        if (s % Stage3Signals::kInterval != 0) ++bad_start;
      }
      if (!v && prev[c] && c < 6) {
        if (run[c] < min_run) min_run = run[c];
        if (run[c] > max_run) max_run = run[c];
      }
      if (!v) run[c] = 0;
      prev[c] = v;
    }
  }
  for (int c = 0; c < 6; ++c) {
    CHECK(rises[c] == (c + 1) * repeats,
          "stage 3 channel %d: %d gates, expected %d", c + 1, rises[c], (c + 1) * repeats);
    CHECK(first_rise[c] == 0, "stage 3 channel %d first gate at sample %u, expected 0", c + 1, first_rise[c]);
  }
  // Master clock: one rise per step, high half of the time.
  CHECK(rises[6] == Stage3Signals::kPatternSteps * repeats, "stage 3 master: %d rises", rises[6]);
  CHECK(high_samples[6] == total / 2, "stage 3 master high for %u of %u samples", high_samples[6], total);
  CHECK(bad_start == 0, "stage 3: %d gates started off a step boundary", bad_start);
  CHECK(min_run == 4000 && max_run == 4000, "stage 3 gate lengths %u to %u samples, expected 4000", min_run, max_run);
}

// The random gate can reach the next hit of the pattern, not just the next step.
static void TestRandomGateWindow() {
  Rng rng(777);
  const uint32_t interval = 4000;
  // Window 1 is exactly the old behaviour.
  for (int i = 0; i < 2000; ++i) {
    const int e = rng.Range(1, 99), b = rng.Range(0, 100);
    const float r = rng.Float01();
    CHECK(ComputeGateLength(interval, e, b, r, 1) == ComputeGateLength(interval, e, b, r),
          "window 1 differs from the default");
  }
  // Random amount 0: the window does not matter.
  for (int w = 1; w <= 16; ++w) {
    CHECK(ComputeGateLength(interval, 30, 0, 0.9f, w) == ComputeGateLength(interval, 30, 0, 0.9f, 1),
          "random 0 changed with window %d", w);
  }
  // Random 100: lengths spread from the base to 99 percent of the window.
  for (int w = 2; w <= 16; w *= 2) {
    uint32_t lo = 0xffffffff, hi = 0;
    for (int i = 0; i < 20000; ++i) {
      const uint32_t len = ComputeGateLength(interval, 25, 100, rng.Float01(), w);
      if (len < lo) lo = len;
      if (len > hi) hi = len;
    }
    const double window = static_cast<double>(interval) * w;
    CHECK(lo >= 1000 - 2 && lo <= 1000 + 60, "window %d: min %u, expected about the 25 percent base", w, lo);
    CHECK(hi <= window * 0.99 + 2 && hi >= window * 0.97, "window %d: max %u, expected about %.0f", w, hi, window * 0.99);
    CHECK(hi <= interval * w - kMinGapSamples, "window %d leaves no gap", w);
  }
  // Random 50: the middle of the way.
  uint32_t hi50 = 0;
  for (int i = 0; i < 20000; ++i) {
    const uint32_t len = ComputeGateLength(interval, 25, 50, rng.Float01(), 8);
    if (len > hi50) hi50 = len;
  }
  const double expect50 = 1000 + 0.5 * (0.99 * 32000 - 1000);
  CHECK(hi50 <= expect50 + 5 && hi50 >= expect50 - 400, "random 50 max %u, expected about %.0f", hi50, expect50);

  // StepsToNextHit: the gaps of every pattern add up to its length, and
  // match a plain scan.
  for (int steps = 1; steps <= kMaxSteps; ++steps) {
    for (int hits = 0; hits <= steps; ++hits) {
      for (int rot = 0; rot < steps; rot += (steps > 8 ? 3 : 1)) {
        EuclidChannel ch;
        ch.SetSteps(steps); ch.SetHits(hits); ch.SetRotation(rot);
        ch.Tick(0, 0);  // commit
        if (hits == 0) continue;
        int sum = 0;
        for (int p = 0; p < steps; ++p) {
          if (!PatternHit(ch.mask(), p)) continue;
          const int k = ch.StepsToNextHit(static_cast<uint32_t>(p));
          sum += k;
          int scan = 1;
          while (!PatternHit(ch.mask(), (p + scan) % steps)) ++scan;
          CHECK(k == scan && k >= 1 && k <= steps, "steps %d hits %d rot %d at %d: %d vs %d", steps, hits, rot, p, k, scan);
        }
        CHECK(sum == steps, "gaps of %d/%d rot %d sum to %d, not %d", hits, steps, rot, sum, steps);
      }
    }
  }
  // The two examples: 8 hits in 16 steps are 2 apart, 2 hits in 16 are 8 apart, one hit 16.
  {
    EuclidChannel a; a.SetSteps(16); a.SetHits(8); a.Tick(0, 0);
    CHECK(a.StepsToNextHit(0) == 2, "8/16 gap");
    EuclidChannel b; b.SetSteps(16); b.SetHits(2); b.Tick(0, 0);
    CHECK(b.StepsToNextHit(0) == 8, "2/16 gap");
    EuclidChannel c; c.SetSteps(16); c.SetHits(1); c.Tick(0, 0);
    CHECK(c.StepsToNextHit(0) == 16, "1/16 gap");
  }

  // Through the real engine: 8 hits in 16 steps, random 100, gates up to almost
  // two steps long, never touching the next gate, with a real gap before it.
  {
    EuclidChannel ch; ch.SetSteps(16); ch.SetHits(8); ch.set_gate_pct(10); ch.set_random_pct(100);
    GateEngine engine; GateWatch w;
    uint32_t longest = 0, cur = 0;
    for (uint32_t step = 0; step < 400; ++step) {
      if (ch.Tick(step, 0)) {
        engine.Fire(0, ComputeGateLength(interval, ch.gate_pct(), ch.random_pct(), rng.Float01(), ch.StepsToNextHit(step)));
      }
      for (uint32_t s = 0; s < interval; ++s) {
        const bool v = (engine.Process() & 1) != 0;
        w.Step(v);
        if (v) { ++cur; if (cur > longest) longest = cur; } else cur = 0;
      }
    }
    CHECK(longest > interval * 3 / 2 && longest <= interval * 2 - kMinGapSamples, "longest gate %u samples", longest);
    CHECK(w.min_low_gap >= kMinGapSamples, "gap %u before the next gate", w.min_low_gap);
    CHECK(w.high_count == 200, "expected 200 gates, saw %u", w.high_count);
  }
  // Fill modulation: the pattern gets denser while a long gate is high. The old
  // gate is cut cleanly; there is still a real gap and no extra gates.
  {
    EuclidChannel ch; ch.SetSteps(16); ch.SetHits(2); ch.set_gate_pct(10); ch.set_random_pct(100);
    GateEngine engine; GateWatch w;
    for (uint32_t step = 0; step < 320; ++step) {
      if (step % 7 == 3) ch.SetHits(1 + static_cast<int>(step % 13));   // the fill CV moving
      if (ch.Tick(step, 0)) {
        engine.Fire(0, ComputeGateLength(interval, ch.gate_pct(), ch.random_pct(), 0.999f, ch.StepsToNextHit(step)));
      }
      for (uint32_t s = 0; s < interval; ++s) w.Step((engine.Process() & 1) != 0);
    }
    CHECK(w.min_low_gap >= kMinGapSamples, "fill change: gap %u", w.min_low_gap);
    CHECK(w.min_high >= kMinGateSamples, "fill change: runt gate %u", w.min_high);
  }
}

int main() {
  TestKnownPatterns();
  TestAllPatterns();
  TestRotation();
  TestClamping();
  TestGateLength();
  TestRandomGateWindow();
  TestGateEngineBasic();
  TestStagedChanges();
  TestGroupIndependence();
  TestSpeedingClock();
  TestStage3Signals();
  for (uint32_t seed = 1; seed <= 60; ++seed) TestSimulation(seed, false);
  for (uint32_t seed = 100; seed <= 160; ++seed) TestSimulation(seed, true);

  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) {
    printf("ALL TESTS PASSED\n");
    return 0;
  }
  return 1;
}
