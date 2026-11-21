// Gate timing for up to six channels, counted in samples.
//
// Usage, once per sample (32 kHz):
//   1. For every channel whose step fires on this sample, call Fire().
//   2. Call Process(); it returns one bit per channel, 1 = gate high.
//
// Rules the engine enforces:
//   * A gate lasts exactly the number of samples it was given.
//   * There is always a real low gap before a new gate: at least
//     kMinGapSamples (2 ms). If a clock tick arrives while a gate is still
//     high (the clock sped up), the old gate is cut at once. If it arrives
//     just after a gate ended, the new gate waits for the remainder of the
//     gap. So there is never an accidental retrigger or a runt gap.

#ifndef MARBLES_EUCLID_GATE_ENGINE_H_
#define MARBLES_EUCLID_GATE_ENGINE_H_

#include <stdint.h>

#include "marbles/euclid/gate_length.h"

namespace marbles {
namespace euclid {

const int kNumChannels = 6;

class GateEngine {
 public:
  GateEngine() { Init(); }

  void Init() {
    for (int i = 0; i < kNumChannels; ++i) {
      remaining_[i] = 0;
      delay_[i] = 0;
      pending_length_[i] = 0;
      low_run_[i] = kMinGapSamples;  // Start idle: the first gate is immediate.
    }
  }

  // Start a gate of `length` samples on `channel`.
  //
  // If the output has been low for at least kMinGapSamples, the gate begins at
  // the next call to Process(). Otherwise (the previous gate is still high, or
  // ended too recently) the gate waits until the output has been low for a
  // full kMinGapSamples.
  void Fire(int channel, uint32_t length) {
    if (length < 1) length = 1;
    if (remaining_[channel] > 0) {
      // Still high: cut it now.
      remaining_[channel] = 0;
      low_run_[channel] = 0;
    }
    if (delay_[channel] > 0) {
      // A gap is already running: replace the gate waiting behind it.
      pending_length_[channel] = length;
    } else if (low_run_[channel] < kMinGapSamples) {
      delay_[channel] = kMinGapSamples - low_run_[channel];
      pending_length_[channel] = length;
    } else {
      remaining_[channel] = length;
    }
  }

  // End every gate right now and start the minimum low gap on every channel,
  // including gates that were waiting behind a gap. Used when the output
  // shuffle changes, so no jack ever sees a gate move onto it half way.
  void CutAll() {
    for (int i = 0; i < kNumChannels; ++i) {
      remaining_[i] = 0;
      delay_[i] = 0;
      pending_length_[i] = 0;
      low_run_[i] = 0;
    }
  }

  // Advance one sample. Returns the gate states, bit i = channel i.
  uint8_t Process() {
    uint8_t out = 0;
    for (int i = 0; i < kNumChannels; ++i) {
      if (delay_[i] > 0) {
        --delay_[i];
        if (delay_[i] == 0) {
          remaining_[i] = pending_length_[i];
        }
        CountLow(i);
      } else if (remaining_[i] > 0) {
        out |= static_cast<uint8_t>(1 << i);
        --remaining_[i];
        low_run_[i] = 0;
      } else {
        CountLow(i);
      }
    }
    return out;
  }

 private:
  void CountLow(int i) {
    if (low_run_[i] < 0xffff) ++low_run_[i];
  }

  uint32_t remaining_[kNumChannels];
  uint32_t delay_[kNumChannels];
  uint32_t pending_length_[kNumChannels];
  uint32_t low_run_[kNumChannels];  // Samples the output has been low.
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_GATE_ENGINE_H_
