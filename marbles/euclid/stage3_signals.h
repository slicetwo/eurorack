// Stage 3 proof-of-life signals.
//
// A fixed test pattern for checking that all seven outputs can make clean
// gates on the real module. It has no user controls.
//
// Timing: one step every 8000 samples (250 ms at 32 kHz), so 4 steps per
// second. A pattern is 8 steps long (2 seconds).
//
//   Channel 1 (T1): 1 hit  in 8 steps
//   Channel 2 (T2): 2 hits in 8 steps
//   Channel 3 (T3): 3 hits in 8 steps
//   Channel 4 (X1): 4 hits in 8 steps
//   Channel 5 (X2): 5 hits in 8 steps
//   Channel 6 (X3): 6 hits in 8 steps
//   Master (Y):     a 4 Hz clock, high for half of every step
//
// Every gate is 50 percent of the step (125 ms). All channels start on the
// same sample as the master clock, so on a scope with one input the rising
// edges of all outputs should line up with Y's.
//
// No hardware dependencies: the module code only maps the returned bits to
// its outputs.

#ifndef MARBLES_EUCLID_STAGE3_SIGNALS_H_
#define MARBLES_EUCLID_STAGE3_SIGNALS_H_

#include <stdint.h>

#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/gate_length.h"

namespace marbles {
namespace euclid {

class Stage3Signals {
 public:
  static const uint32_t kInterval = 8000;     // samples per step
  static const uint32_t kMasterHigh = 4000;   // Y high for half a step
  static const int kPatternSteps = 8;

  // Not a constructor on purpose: the module calls this explicitly the first
  // time it is needed.
  void Init() {
    for (int c = 0; c < kNumChannels; ++c) {
      channels_[c].Init();
      channels_[c].SetSteps(kPatternSteps);
      channels_[c].SetHits(c + 1);
      channels_[c].SetRotation(0);
      channels_[c].set_probability_pct(100);
    }
    engine_.Init();
    counter_ = 0;
    step_ = 0;
  }

  // Returns the output states for the next sample, one bit per output:
  // bits 0 to 5 are channels 1 to 6, bit 6 is the master clock.
  uint8_t Next() {
    if (counter_ == 0) {
      const uint32_t length = ComputeGateLength(kInterval, 50, 0, 0.0f);
      for (int c = 0; c < kNumChannels; ++c) {
        if (channels_[c].Tick(step_, 0)) {
          engine_.Fire(c, length);
        }
      }
      ++step_;
    }
    uint8_t bits = engine_.Process();
    if (counter_ < kMasterHigh) {
      bits |= static_cast<uint8_t>(1 << 6);
    }
    ++counter_;
    if (counter_ >= kInterval) {
      counter_ = 0;
    }
    return bits;
  }

 private:
  EuclidChannel channels_[kNumChannels];
  GateEngine engine_;
  uint32_t counter_;
  uint32_t step_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_STAGE3_SIGNALS_H_
