// X clock mode 2: probability pass-through.
//
// Each X output looks at the incoming X clock. At every rising edge it decides,
// with that channel's chance, whether to pass the pulse. A passed pulse follows
// the incoming gate (the output stays high while the input is high), but is
// never shorter than kMinGateSamples (2 ms). After a pulse there is always at
// least kMinGapSamples of low before the next one, so a very fast input can
// lose pulses but never produces runt gaps. There is no pattern, so irregular
// clocks work.
//
// Bits: bit 0 is X1, bit 1 is X2, bit 2 is X3.

#ifndef MARBLES_EUCLID_PASS_THROUGH_H_
#define MARBLES_EUCLID_PASS_THROUGH_H_

#include <stdint.h>

#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/gate_length.h"
#include "marbles/euclid/rng.h"

namespace marbles {
namespace euclid {

const int kNumPassChannels = 3;
const uint32_t kPassAlways = 65536;  // chance scale: 0 = never, 65536 = always

// The chance that a pulse passes on a channel: hits / steps. The channel is
// refreshed first because, in pass-through mode, it is never ticked, so its
// staged knob settings would otherwise never be applied.
inline uint32_t PassChance(EuclidChannel* channel) {
  channel->Refresh();
  return static_cast<uint32_t>(channel->hits()) * kPassAlways /
         static_cast<uint32_t>(channel->steps());
}

class PassThrough {
 public:
  PassThrough() { Init(); }

  void Init() {
    for (int c = 0; c < kNumPassChannels; ++c) {
      high_[c] = false;
      hold_[c] = 0;
      low_run_[c] = kMinGapSamples;
    }
  }

  // End every pulse now (used when the output shuffle changes).
  void CutAll() {
    for (int c = 0; c < kNumPassChannels; ++c) {
      high_[c] = false;
      hold_[c] = 0;
      low_run_[c] = 0;
    }
  }

  // Once per sample. `chance[c]` is 0 to kPassAlways. When `enabled` is false
  // all outputs are low. Returns the output bits.
  uint8_t Process(bool edge, bool input_high, bool enabled,
                  const uint32_t* chance, Rng* rng) {
    uint8_t out = 0;
    for (int c = 0; c < kNumPassChannels; ++c) {
      if (!enabled) {
        high_[c] = false;
        hold_[c] = 0;
        low_run_[c] = kMinGapSamples;
        continue;
      }
      if (edge && !high_[c] && low_run_[c] >= kMinGapSamples) {
        bool pass = chance[c] >= kPassAlways;
        if (!pass && chance[c] > 0) pass = (rng->Next() >> 16) < chance[c];
        if (pass) {
          high_[c] = true;
          hold_[c] = kMinGateSamples;
        }
      }
      if (high_[c]) {
        if (hold_[c] > 0) {
          --hold_[c];
        } else if (!input_high) {
          high_[c] = false;
          low_run_[c] = 0;
        }
      }
      if (high_[c]) {
        out |= static_cast<uint8_t>(1 << c);
      } else if (low_run_[c] < 0xffff) {
        ++low_run_[c];
      }
    }
    return out;
  }

 private:
  bool high_[kNumPassChannels];
  uint32_t hold_[kNumPassChannels];
  uint32_t low_run_[kNumPassChannels];
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_PASS_THROUGH_H_
