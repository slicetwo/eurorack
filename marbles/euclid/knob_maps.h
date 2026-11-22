// Knob position (0 to 1) to value maps for the LENGTH knob.

#ifndef MARBLES_EUCLID_KNOB_MAPS_H_
#define MARBLES_EUCLID_KNOB_MAPS_H_

#include <stdint.h>

#include "marbles/euclid/ratio_clock.h"

namespace marbles {
namespace euclid {

const float kMinBpm = 30.0f;
const float kCentreBpm = 135.0f;
const float kMaxBpm = 300.0f;

// The tempo knob and tap tempo are in beats per minute (quarter notes); every
// beat is this many steps, so a step is a 16th note like on most sequencers.
// Change this one number to change the step rate (1 = a step per beat).
const int kStepsPerBeat = 4;

// Internal clock rate, in steps per minute, for a tempo in beats per minute.
inline float StepsPerMinute(float bpm) {
  return bpm * static_cast<float>(kStepsPerBeat);
}

// 2 to the power x, for x between -100 and 100. Self-contained on purpose: the
// module's firmware is linked without the standard math library, so powf() and
// friends are not available. Accurate to about 2 parts in 100000.
inline float Exp2(float x) {
  if (x < -100.0f) x = -100.0f;
  if (x > 100.0f) x = 100.0f;
  int whole = static_cast<int>(x);
  if (x < 0.0f && static_cast<float>(whole) != x) --whole;  // floor
  const float fraction = x - static_cast<float>(whole);      // 0 to just under 1
  // 2^fraction as a degree-6 series of e^(fraction * ln 2).
  const float poly = 1.0f + fraction * (0.69314718f + fraction * (0.24022651f +
      fraction * (0.05550411f + fraction * (0.00961813f +
      fraction * (0.00133336f + fraction * 0.00015403f)))));
  // Multiply by 2^whole by building the float's exponent directly.
  union { float f; uint32_t u; } scale;
  int e = whole + 127;
  if (e < 1) e = 1;
  if (e > 254) e = 254;
  scale.u = static_cast<uint32_t>(e) << 23;
  return poly * scale.f;
}

// log2(135 / 30) and log2(300 / 135).
const float kLog2LowHalf = 2.169925f;
const float kLog2HighHalf = 1.152003f;

// Internal tempo: 30 BPM fully CCW, 135 BPM at centre, 300 BPM fully CW. Each
// half is exponential. A small dead zone around centre lands on exactly 135.
inline float TempoBpm(float position) {
  if (position < 0.0f) position = 0.0f;
  if (position > 1.0f) position = 1.0f;
  if (position > 0.48f && position < 0.52f) return kCentreBpm;
  if (position < 0.5f) {
    return kMinBpm * Exp2(kLog2LowHalf * (position / 0.5f));
  }
  return kCentreBpm * Exp2(kLog2HighHalf * ((position - 0.5f) / 0.5f));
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
