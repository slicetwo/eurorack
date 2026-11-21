// Internal clock: a free-running clock used when no external clock is patched.
//
// All times are in samples at 32 kHz. One edge per period; the level is high
// for the first half of each period.
//
// The phase is a 32-bit whole-number accumulator that wraps once per period.
// Unlike a floating-point phase, its rounding error does not grow with the
// period, so slow tempos stay accurate (error below about 8 parts per million).

#ifndef MARBLES_EUCLID_INTERNAL_CLOCK_H_
#define MARBLES_EUCLID_INTERNAL_CLOCK_H_

#include <stdint.h>

#include "marbles/euclid/gate_length.h"

namespace marbles {
namespace euclid {

class InternalClock {
 public:
  InternalClock() { Init(); }

  void Init() {
    set_period(16000.0f);  // 120 BPM until told otherwise.
    phase_ = 0xffffffffu;  // The first call to Process() produces an edge.
  }

  void set_period(float samples) {
    if (samples < 64.0f) samples = 64.0f;
    if (samples > 8.0e6f) samples = 8.0e6f;
    period_ = samples;
    increment_ = static_cast<uint32_t>(4294967296.0f / samples + 0.5f);
  }

  void set_bpm(float bpm) {
    if (bpm < 1.0f) bpm = 1.0f;
    set_period(60.0f * static_cast<float>(kSampleRate) / bpm);
  }

  float period() const { return period_; }
  bool level() const { return phase_ < 0x80000000u; }

  // Continue from a known moment: `elapsed` samples have passed since the
  // last edge, at the current period.
  void SetElapsedSinceEdge(float elapsed) {
    float p = elapsed / period_;
    while (p >= 1.0f) p -= 1.0f;
    if (p < 0.0f) p = 0.0f;
    if (p > 0.9999f) p = 0.9999f;
    phase_ = static_cast<uint32_t>(p * 4294967296.0f);
  }

  // Make the next call to Process() produce an edge (used to line the beat up
  // with a tap).
  void Restart() { phase_ = 0xffffffffu; }

  // Advance one sample. Returns true on the sample where an edge occurs.
  bool Process() {
    const uint32_t previous = phase_;
    phase_ += increment_;
    return phase_ < previous;  // wrapped
  }

 private:
  float period_;
  uint32_t increment_;
  uint32_t phase_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_INTERNAL_CLOCK_H_
