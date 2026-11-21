// Knob position (0 to 1) to value maps for the LENGTH knob.

#ifndef MARBLES_EUCLID_KNOB_MAPS_H_
#define MARBLES_EUCLID_KNOB_MAPS_H_

#include <math.h>

#include "marbles/euclid/ratio_clock.h"

namespace marbles {
namespace euclid {

const float kMinBpm = 30.0f;
const float kCentreBpm = 135.0f;
const float kMaxBpm = 300.0f;

// Internal tempo: 30 BPM fully CCW, 135 BPM at centre, 300 BPM fully CW. Each
// half is exponential. A small dead zone around centre lands on exactly 135.
inline float TempoBpm(float position) {
  if (position < 0.0f) position = 0.0f;
  if (position > 1.0f) position = 1.0f;
  if (position > 0.48f && position < 0.52f) return kCentreBpm;
  if (position < 0.5f) {
    return kMinBpm * powf(kCentreBpm / kMinBpm, position / 0.5f);
  }
  return kCentreBpm * powf(kMaxBpm / kCentreBpm, (position - 0.5f) / 0.5f);
}

// Ratio index 0 to 10 (/16 to x4). Positions are spread evenly, so ratio i is
// centred on position i / 10, matching the ticks printed on the panel.
// `previous` is the last index returned (use -1 for none); the knob must move
// a little past the halfway point before the index changes.
inline int RatioIndex(float position, int previous) {
  if (position < 0.0f) position = 0.0f;
  if (position > 1.0f) position = 1.0f;
  const float x = position * 10.0f;
  if (previous >= 0 && previous < kNumRatios) {
    float d = x - static_cast<float>(previous);
    if (d < 0.0f) d = -d;
    if (d < 0.62f) return previous;
  }
  int index = static_cast<int>(x + 0.5f);
  if (index < 0) index = 0;
  if (index >= kNumRatios) index = kNumRatios - 1;
  return index;
}

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_KNOB_MAPS_H_
