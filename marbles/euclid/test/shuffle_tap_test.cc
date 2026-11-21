// PC tests for the output shuffle, the clean-cut gate engine addition, and tap
// tempo.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/shuffle.h"
#include "marbles/euclid/tap_tempo.h"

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

static int Popcount(uint32_t x) {
  int n = 0;
  while (x) { n += x & 1; x >>= 1; }
  return n;
}

// ---------------------------------------------------------------- permutation

static void TestPermute() {
  for (int pos = 0; pos < kNumShufflePositions; ++pos) {
    CHECK(PermuteBits(0, pos) == 0, "empty stays empty");
    for (int bits = 0; bits < 64; ++bits) {
      const uint8_t out = PermuteBits(static_cast<uint8_t>(bits), pos);
      CHECK(Popcount(out) == Popcount(bits), "bit count kept (pos %d bits %d)", pos, bits);
      for (int c = 0; c < kNumChannels; ++c) {
        const bool in = (bits >> c) & 1;
        const bool at = (out >> ((c + pos) % kNumChannels)) & 1;
        CHECK(in == at, "channel %d must land on jack %d (pos %d)", c, (c + pos) % kNumChannels, pos);
      }
      CHECK(out < 64, "only six jacks");
    }
  }
  for (int bits = 0; bits < 64; ++bits) CHECK(PermuteBits(static_cast<uint8_t>(bits), 0) == bits, "position 0 is identity");
  // The examples from the spec, at position 5: T1 on X3, T2 on T1, T3 on T2,
  // X1 on T3, X2 on X1, X3 on X2.
  CHECK(PermuteBits(1 << 0, 5) == (1 << 5), "T1 -> X3");
  CHECK(PermuteBits(1 << 1, 5) == (1 << 0), "T2 -> T1");
  CHECK(PermuteBits(1 << 2, 5) == (1 << 1), "T3 -> T2");
  CHECK(PermuteBits(1 << 3, 5) == (1 << 2), "X1 -> T3");
  CHECK(PermuteBits(1 << 4, 5) == (1 << 3), "X2 -> X1");
  CHECK(PermuteBits(1 << 5, 5) == (1 << 4), "X3 -> X2");
  // And position 1 moves each pattern one jack along.
  CHECK(PermuteBits(1 << 0, 1) == (1 << 1), "T1 -> T2 at position 1");
  CHECK(PermuteBits(1 << 5, 1) == (1 << 0), "X3 -> T1 at position 1");
  // Composition.
  for (int a = 0; a < 6; ++a) for (int b = 0; b < 6; ++b) for (int bits = 0; bits < 64; ++bits) {
    CHECK(PermuteBits(PermuteBits(static_cast<uint8_t>(bits), a), b) ==
          PermuteBits(static_cast<uint8_t>(bits), (a + b) % 6), "composition");
  }
}

// ------------------------------------------------------------------ selector

static void TestSelector() {
  // Sweep up slowly: every position visited once, in order.
  {
    ShuffleSelector s;
    int last = 0, visited = 1;
    for (int i = 0; i <= 100000; ++i) {
      const int p = s.Process(i / 100000.0f);
      CHECK(p >= last, "not monotone going up");
      CHECK(p - last <= 1, "skipped a position going up");
      if (p != last) ++visited;
      last = p;
    }
    CHECK(last == 5, "top reached %d", last);
    CHECK(visited == 6, "visited %d positions", visited);
    for (int i = 100000; i >= 0; --i) {
      const int p = s.Process(i / 100000.0f);
      CHECK(p <= last, "not monotone going down");
      CHECK(last - p <= 1, "skipped going down");
      last = p;
    }
    CHECK(last == 0, "bottom reached %d", last);
  }
  // The extremes of a real knob reach the end positions.
  {
    ShuffleSelector s;
    CHECK(s.Process(0.0f) == 0, "0 -> 0");
    CHECK(s.Process(1.0f) == 5, "1 -> 5");
    ShuffleSelector t;
    CHECK(t.Process(0.02f) == 0, "margin low");
    CHECK(t.Process(0.98f) == 5, "margin high");
  }
  // A noisy knob or CV that sits still does not flutter, anywhere, including
  // exactly on a zone boundary.
  for (int k = 0; k <= 12; ++k) {
    const float centre = 0.02f + 0.96f * (k / 12.0f);
    ShuffleSelector s;
    s.Process(centre);
    const int start = s.position();
    TRng rng(k + 1);
    int changes = 0;
    int last = start;
    for (int i = 0; i < 20000; ++i) {
      const float v = centre + (rng.Float01() - 0.5f) * 0.008f;
      const int p = s.Process(v < 0 ? 0 : (v > 1 ? 1 : v));
      if (p != last) { ++changes; last = p; }
    }
    CHECK(changes == 0, "flutter at %.3f: %d changes", centre, changes);
  }
  // The six zones are about equal in width.
  {
    ShuffleSelector s;
    float edge[6] = {0};
    int last = 0;
    for (int i = 0; i <= 100000; ++i) {
      const float v = i / 100000.0f;
      const int p = s.Process(v);
      if (p != last) { edge[p] = v; last = p; }
    }
    for (int p = 1; p < 6; ++p) {
      const float expected = 0.02f + 0.96f * p / 6.0f;
      CHECK(fabs(edge[p] - expected) < 0.04f, "zone %d starts at %.3f, expected about %.3f", p, edge[p], expected);
    }
  }
}

// ------------------------------------------------------------------- cut all

struct Watch {
  bool high;
  uint32_t run;        // length of the current high or low run
  uint32_t min_high;
  uint32_t min_low;
  bool seen_low_after_high;
  Watch() : high(false), run(0), min_high(0xffffffff), min_low(0xffffffff), seen_low_after_high(false) {}
  void Step(bool now) {
    if (now == high) { ++run; return; }
    if (high) { if (run < min_high) min_high = run; seen_low_after_high = true; }
    else if (seen_low_after_high) { if (run < min_low) min_low = run; }
    high = now;
    run = 1;
  }
};

static void TestCutAll() {
  // Gates fired at random times, with CutAll at random times: on every
  // channel the low gap before any new gate is at least kMinGapSamples.
  for (uint32_t seed = 1; seed <= 60; ++seed) {
    TRng rng(seed * 7717);
    GateEngine e;
    Watch w[kNumChannels];
    for (uint32_t s = 0; s < 400000; ++s) {
      if (rng.Next() % 3000 == 0) e.CutAll();
      for (int c = 0; c < kNumChannels; ++c) {
        if (rng.Next() % 2500 == 0) {
          e.Fire(c, 64 + rng.Next() % 2400);
        }
      }
      const uint8_t bits = e.Process();
      for (int c = 0; c < kNumChannels; ++c) w[c].Step((bits >> c) & 1);
    }
    for (int c = 0; c < kNumChannels; ++c) {
      CHECK(w[c].min_low >= kMinGapSamples, "seed %u channel %d: gap of %u samples after a cut", seed, c, w[c].min_low);
    }
  }
  // Right after CutAll, everything is low, and nothing waiting survives it.
  {
    GateEngine e;
    for (int c = 0; c < kNumChannels; ++c) e.Fire(c, 5000);
    for (int i = 0; i < 100; ++i) e.Process();
    for (int c = 0; c < kNumChannels; ++c) e.Fire(c, 5000);  // cuts, then waits
    e.CutAll();
    for (int i = 0; i < 200; ++i) CHECK(e.Process() == 0, "all low after CutAll (sample %d)", i);
  }
  // A gate fired right after CutAll waits for the full gap.
  {
    GateEngine e;
    e.Fire(0, 500);
    for (int i = 0; i < 100; ++i) e.Process();
    e.CutAll();
    e.Fire(0, 500);
    int first_high = -1;
    for (int i = 0; i < 400 && first_high < 0; ++i) {
      if (e.Process() & 1) first_high = i;
    }
    CHECK(first_high >= static_cast<int>(kMinGapSamples), "new gate after a cut started after %d samples", first_high);
    CHECK(first_high <= static_cast<int>(kMinGapSamples) + 1, "and not much later (%d)", first_high);
  }
}

// ------------------------------------------- shuffle changes in a running rig

// Six channels with distinct hit counts, driven by a steady step clock. The
// shuffle position changes at random ticks, the way the firmware does it:
// CutAll, then the new position, then the tick's own gates.
static void TestShuffleInRig() {
  for (uint32_t seed = 1; seed <= 30; ++seed) {
    TRng rng(seed * 104729);
    EuclidChannel ch[kNumChannels];
    for (int c = 0; c < kNumChannels; ++c) {
      ch[c].Init();
      ch[c].SetSteps(16);
      ch[c].SetHits(c + 1);
      ch[c].set_gate_pct(10 + 12 * c);
    }
    GateEngine engine;
    Watch jack[kNumChannels];
    int position = 0;
    int pending = 0;
    const uint32_t interval = 4000 + rng.Next() % 6000;
    uint32_t step = 0;
    // Per-jack gate counts during a stable stretch, to check placement.
    int counts[kNumChannels] = {0};
    int stable_position = -1;
    int stable_ticks = 0;
    uint32_t quiet_until = 0;
    const uint32_t samples = interval * 16 * 40;
    for (uint32_t s = 0; s < samples; ++s) {
      const bool tick = (s % interval) == 0;
      if (tick) {
        if (rng.Next() % 100 < 7) pending = rng.Range(0, 5);
        if (pending != position) {
          engine.CutAll();
          quiet_until = s + kMinGapSamples;
          position = pending;
          stable_position = position;
          stable_ticks = 0;
          for (int c = 0; c < kNumChannels; ++c) counts[c] = 0;
        }
        for (int c = 0; c < kNumChannels; ++c) {
          if (ch[c].Tick(step, 0)) {
            engine.Fire(c, ComputeGateLength(interval, ch[c].gate_pct(), 0, 0.0f));
          }
        }
        ++step;
        ++stable_ticks;
      }
      const uint8_t bits = PermuteBits(engine.Process(), position);
      if (s < quiet_until) {
        CHECK(bits == 0, "seed %u: a jack was high %u samples after a shuffle change", seed, s - (quiet_until - kMinGapSamples));
      }
      static uint8_t last_bits = 0;
      const uint8_t rising = bits & static_cast<uint8_t>(~last_bits);
      last_bits = bits;
      for (int c = 0; c < kNumChannels; ++c) {
        jack[c].Step((bits >> c) & 1);
        if ((rising >> c) & 1) ++counts[c];
      }
      // After a full 16-step pass at one position, jack (c + position) has
      // seen exactly c + 1 gates (the cut tick may lose a gate, so allow
      // a stretch that started a whole pass earlier).
      if (stable_ticks == 16 * 4 && (s % interval) == interval - 1) {
        for (int c = 0; c < kNumChannels; ++c) {
          const int j = (c + stable_position) % kNumChannels;
          CHECK(counts[j] >= (c + 1) * 4 - 1 && counts[j] <= (c + 1) * 4 + 1,
                "seed %u: pattern %d should be on jack %d: %d gates in 64 steps, expected %d",
                seed, c, j, counts[j], (c + 1) * 4);
        }
        stable_ticks += 1;  // check once per stretch
      }
    }
    for (int j = 0; j < kNumChannels; ++j) {
      CHECK(jack[j].min_low >= kMinGapSamples, "seed %u jack %d: gap %u", seed, j, jack[j].min_low);
      CHECK(jack[j].min_high >= kMinGateSamples, "seed %u jack %d: gate %u", seed, j, jack[j].min_high);
    }
  }
}

// ------------------------------------------------------------------ tap tempo

struct Tapper {
  TapTempo t;
  float knobs[6];
  uint32_t now;
  int tempo_events;
  float last_bpm;
  int taps;
  explicit Tapper(uint32_t start = 1000) : now(start), tempo_events(0), last_bpm(0), taps(0) {
    for (int i = 0; i < 6; ++i) knobs[i] = 0.5f;
  }
  void Run(uint32_t ms, bool pressed, bool enabled = true) {
    for (uint32_t i = 0; i < ms; ++i) {
      ++now;
      t.Update(now, pressed, knobs, enabled);
      if (t.tempo_updated()) { ++tempo_events; last_bpm = t.bpm(); }
      if (t.tap()) ++taps;
    }
  }
  // One tap: press for `hold` ms, release, then wait `gap` ms.
  void Tap(uint32_t hold, uint32_t gap, bool enabled = true) {
    Run(hold, true, enabled);
    Run(gap, false, enabled);
  }
};

static void TestTapTempo() {
  {  // Steady 500 ms taps: 120 BPM from the second tap on.
    Tapper k;
    k.Tap(60, 440);
    CHECK(k.taps == 1, "first tap counted");
    CHECK(k.tempo_events == 0, "first tap gives no tempo");
    k.Tap(60, 440);
    CHECK(k.tempo_events == 1, "second tap gives tempo");
    CHECK(fabs(k.last_bpm - 120.0f) < 0.5f, "120 BPM, got %.2f", k.last_bpm);
    for (int i = 0; i < 5; ++i) k.Tap(60, 440);
    CHECK(fabs(k.last_bpm - 120.0f) < 0.5f, "still 120 BPM, got %.2f", k.last_bpm);
  }
  {  // Slightly uneven taps are averaged.
    Tapper k;
    const uint32_t gaps[] = {440, 460, 420, 480, 440};
    k.Tap(60, gaps[0]);
    for (int i = 1; i < 5; ++i) k.Tap(60, gaps[i]);
    CHECK(fabs(k.last_bpm - 120.0f) < 6.0f, "about 120 BPM, got %.2f", k.last_bpm);
  }
  {  // After a long pause a new series starts: the first tap gives no tempo.
    Tapper k;
    k.Tap(60, 440); k.Tap(60, 440);
    const int events = k.tempo_events;
    k.Run(3000, false);
    k.Tap(60, 440);
    CHECK(k.tempo_events == events, "tap after a long pause only starts a series");
    k.Tap(60, 440);
    CHECK(k.tempo_events == events + 1, "next tap gives a tempo");
    CHECK(fabs(k.last_bpm - 120.0f) < 0.5f, "120 BPM again");
  }
  {  // A long pause forgets the earlier taps completely.
    Tapper k;
    for (int i = 0; i < 6; ++i) k.Tap(60, 440);      // 500 ms
    k.Run(4000, false);
    k.Tap(60, 540);                                  // new series
    k.Tap(60, 540);                                  // 600 ms
    CHECK(fabs(k.last_bpm - 100.0f) < 0.6f, "old taps forgotten: %.2f BPM, expected 100", k.last_bpm);
  }
  {  // Bounce: two releases 50 ms apart count once.
    Tapper k;
    k.Tap(60, 10);
    k.Tap(30, 500);   // a second release only 40 ms after the first: bounce
    CHECK(k.tempo_events == 0, "bounce gives no tempo");
    CHECK(k.taps == 1, "bounce is not a tap");
    k.Tap(60, 440);   // 600 ms after the first tap
    CHECK(k.tempo_events == 1, "real next tap works");
    CHECK(fabs(k.last_bpm - 100.0f) < 0.5f, "100 BPM, got %.2f", k.last_bpm);
  }
  {  // Holding the button is not a tap.
    Tapper k;
    k.Tap(60, 440);
    k.Tap(900, 100);
    CHECK(k.tempo_events == 0, "a long hold is not a tap");
  }
  {  // Turning a knob while held cancels the tap.
    Tapper k;
    k.Tap(60, 440);
    k.Run(10, true);
    k.knobs[2] = 0.6f;
    k.Run(40, true);
    k.Run(400, false);
    CHECK(k.tempo_events == 0, "tap with a turned knob is ignored");
    CHECK(k.taps == 1, "and does not count as a tap");
    // Later taps work normally, from a clean start.
    k.Tap(60, 440);
    CHECK(k.taps == 2, "next tap counted");
  }
  {  // Tiny knob jitter does not cancel a tap.
    Tapper k;
    k.Tap(60, 440);
    k.Run(10, true);
    k.knobs[1] = 0.505f;
    k.Run(30, true);
    k.Run(440, false);
    CHECK(k.taps == 2, "small jitter still a tap");
  }
  {  // Disabled (T clock patched): ignored.
    Tapper k;
    k.Tap(60, 440, false);
    k.Tap(60, 440, false);
    CHECK(k.taps == 0 && k.tempo_events == 0, "taps ignored when disabled");
  }
  {  // A change of tempo takes effect at once (outlier restarts the series).
    Tapper k;
    for (int i = 0; i < 6; ++i) k.Tap(60, 440);
    CHECK(fabs(k.last_bpm - 120.0f) < 0.5f, "120");
    k.Tap(60, 940);   // interval of 1000 ms
    k.Tap(60, 940);
    CHECK(fabs(k.last_bpm - 60.0f) < 0.5f, "now 60 BPM, got %.2f", k.last_bpm);
  }
  {  // Limits: 200 ms is 300 BPM, 2000 ms is 30 BPM.
    Tapper a;
    a.Tap(30, 170); a.Tap(30, 170);
    CHECK(fabs(a.last_bpm - 300.0f) < 1.0f, "300 BPM, got %.2f", a.last_bpm);
    Tapper b;
    b.Tap(30, 1970); b.Tap(30, 1970);
    CHECK(fabs(b.last_bpm - 30.0f) < 0.5f, "30 BPM, got %.2f", b.last_bpm);
  }
  {  // The clock counter can wrap around without trouble.
    Tapper k(0xfffffe00u);
    k.Tap(60, 440); k.Tap(60, 440); k.Tap(60, 440);
    CHECK(k.tempo_events == 2 && fabs(k.last_bpm - 120.0f) < 0.5f, "wrap: %d events %.2f", k.tempo_events, k.last_bpm);
  }
  {  // LED flashes on a tap.
    Tapper k;
    k.Run(100, false);
    CHECK(!k.t.led(k.now), "LED off at rest");
    k.Run(60, true);
    k.Run(1, false);
    CHECK(k.t.led(k.now), "LED on right after a tap");
    k.Run(200, false);
    CHECK(!k.t.led(k.now), "LED off again");
  }
  // Fuzz: random presses never produce a tempo outside 30..300 or a NaN.
  for (uint32_t seed = 1; seed <= 200; ++seed) {
    TRng rng(seed * 31337);
    Tapper k(rng.Next());
    for (int i = 0; i < 300; ++i) {
      k.Run(rng.Next() % 900 + 1, true);
      k.Run(rng.Next() % 3000 + 1, false);
      if (k.tempo_events) {
        CHECK(k.last_bpm >= 30.0f && k.last_bpm <= 300.0f, "bpm %f out of range", k.last_bpm);
      }
    }
  }
}

static void TestRestartInternal() {
  ClockManager cm;
  cm.set_internal_bpm(60.0f);   // 32000 samples per beat
  ClockInputs in = ClockInputs();
  ClockOutputs out;
  for (int i = 0; i < 10000; ++i) cm.Process(in, &out);   // part way through a beat
  cm.RestartInternal();
  cm.Process(in, &out);
  CHECK(out.step[0] && out.step[1], "restart makes the very next sample a step on both groups");
  int steps = 0;
  for (int i = 0; i < 31990; ++i) { cm.Process(in, &out); steps += out.step[0]; }
  CHECK(steps == 0, "no further step until a full beat later (%d)", steps);
  for (int i = 0; i < 20; ++i) { cm.Process(in, &out); steps += out.step[0]; }
  CHECK(steps == 1, "next step one beat after the restart (%d)", steps);
}

int main() {
  TestPermute();
  TestSelector();
  TestCutAll();
  TestShuffleInRig();
  TestTapTempo();
  TestRestartInternal();
  printf("%d checks, %d failures\n", g_checks, g_failures);
  if (g_failures == 0) printf("ALL SHUFFLE AND TAP TESTS PASSED\n");
  return g_failures == 0 ? 0 : 1;
}
