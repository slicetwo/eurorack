// Gate length calculation.
//
// All times are in samples at the module's 32 kHz output rate.
//
// A channel has two settings:
//   base_pct   (E): gate length as a percentage of the clock interval, 1..99.
//   random_pct (B): how much of the room above E may be used, 0..100.
//
// Each gate gets a length chosen uniformly between E and
// E + (B * room), where room is the distance from E up to 99 percent.
//   E = 25, B = 0   -> always 25 percent.
//   E = 25, B = 50  -> between 25 and about 62 percent.
//   E = 25, B = 100 -> between 25 and 99 percent.
//
// The result is clamped so a gate is never shorter than kMinGateSamples (1 ms)
// and always ends at least kMinGapSamples (1 ms) before the next clock
// interval would begin.

#ifndef MARBLES_EUCLID_GATE_LENGTH_H_
#define MARBLES_EUCLID_GATE_LENGTH_H_

#include <stdint.h>

namespace marbles {
namespace euclid {

const uint32_t kSampleRate = 32000;
const uint32_t kMinGateSamples = 32;  // 1 ms
const uint32_t kMinGapSamples = 32;   // 1 ms

// `interval` is the clock interval in samples. `random01` is a uniform random
// number in [0, 1).
inline uint32_t ComputeGateLength(
    uint32_t interval,
    int base_pct,
    int random_pct,
    float random01) {
  if (base_pct < 1) base_pct = 1;
  if (base_pct > 99) base_pct = 99;
  if (random_pct < 0) random_pct = 0;
  if (random_pct > 100) random_pct = 100;

  const float room = static_cast<float>(99 - base_pct);
  const float pct =
      static_cast<float>(base_pct) +
      random01 * (static_cast<float>(random_pct) * 0.01f) * room;
  float length = pct * 0.01f * static_cast<float>(interval);

  // Very fast clocks: not enough room for a 1 ms gate and a 1 ms gap. Use
  // half the interval so the gate still has a gap after it.
  if (interval < kMinGateSamples + kMinGapSamples) {
    uint32_t half = interval / 2;
    return half < 1 ? 1 : half;
  }

  const float min_length = static_cast<float>(kMinGateSamples);
  const float max_length = static_cast<float>(interval - kMinGapSamples);
  if (length < min_length) length = min_length;
  if (length > max_length) length = max_length;
  return static_cast<uint32_t>(length + 0.5f);
}

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_GATE_LENGTH_H_
