// Output shuffle. The DEJA VU knob (plus its CV) picks one of six positions.
// At position 0 every pattern plays on its own jack. Each further position
// moves every pattern one jack along the chain
//   T1 -> T2 -> T3 -> X1 -> X2 -> X3 -> T1
// so at position 5, T1's pattern plays on X3, T2's on T1, T3's on T2, and so
// on. Y is not affected.
//
// Channel order everywhere is T1, T2, T3, X1, X2, X3 = bits 0 to 5.

#ifndef MARBLES_EUCLID_SHUFFLE_H_
#define MARBLES_EUCLID_SHUFFLE_H_

#include <stdint.h>

#include "marbles/euclid/gate_engine.h"

namespace marbles {
namespace euclid {

const int kNumShufflePositions = 6;
static const float kShuffleEndMargin = 0.02f;    // dead zone at each end of the knob
static const float kShuffleHysteresis = 0.15f;  // fraction of one zone

// Moves the pattern of channel c to jack (c + position) mod 6.
inline uint8_t PermuteBits(uint8_t bits, int position) {
  uint8_t out = 0;
  for (int c = 0; c < kNumChannels; ++c) {
    if ((bits >> c) & 1) {
      out |= static_cast<uint8_t>(1 << ((c + position) % kNumChannels));
    }
  }
  return out;
}

// Turns a knob value (0 to 1) into a position 0 to 5. The knob range is split
// into six equal zones. A small dead zone at each end of the knob makes the
// extremes reachable, and moving into the next zone must go a little past the
// boundary, so a noisy knob or CV does not flutter between two positions.
class ShuffleSelector {
 public:
  ShuffleSelector() { Init(); }

  void Init() { position_ = 0; }

  int position() const { return position_; }

  int Process(float value) {
    float p = (value - kShuffleEndMargin) / (1.0f - 2.0f * kShuffleEndMargin);
    p = p < 0.0f ? 0.0f : (p > 1.0f ? 1.0f : p);
    const float zone = p * static_cast<float>(kNumShufflePositions);
    const float low = static_cast<float>(position_) - kShuffleHysteresis;
    const float high = static_cast<float>(position_ + 1) + kShuffleHysteresis;
    if (zone < low || zone > high) {
      int z = static_cast<int>(zone);
      if (z < 0) z = 0;
      if (z >= kNumShufflePositions) z = kNumShufflePositions - 1;
      position_ = z;
    }
    return position_;
  }

 private:
  int position_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_SHUFFLE_H_
