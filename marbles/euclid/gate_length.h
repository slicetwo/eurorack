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
// The result is clamped so a gate is never shorter than kMinGateSamples (2 ms)
// and always ends at least kMinGapSamples (2 ms) before the next clock
// interval would begin.

#ifndef MARBLES_EUCLID_GATE_LENGTH_H_
#define MARBLES_EUCLID_GATE_LENGTH_H_

#include <stdint.h>

namespace marbles {
namespace euclid {

const uint32_t kSampleRate = 32000;
const uint32_t kMinGateSamples = 64;  // 2 ms
const uint32_t kMinGapSamples = 64;   // 2 ms

// `interval` is the clock interval (one step) in samples. `random01` is a
// uniform random number in [0, 1).
//
// The gate starts at `base_pct` of one step. The random amount (`random_pct`,
// 0 to 100) lets it grow towards 99 percent of the time to the channel's next
// hit, `window_steps` steps away: with 8 hits in 16 steps a gate can reach
// nearly two steps, with 2 hits nearly eight, so steps can sound tied together.
// `window_steps` = 1 gives the old behaviour (at most 99 percent of one step).
inline uint32_t ComputeGateLength(
    uint32_t interval,
    int base_pct,
    int random_pct,
    float random01,
    int window_steps = 1) {
  if (base_pct < 1) base_pct = 1;
  if (base_pct > 99) base_pct = 99;
  if (random_pct < 0) random_pct = 0;
  if (random_pct > 100) random_pct = 100;
  if (window_steps < 1) window_steps = 1;

  const uint32_t window = interval * static_cast<uint32_t>(window_steps);

  // Very fast clocks: not enough room for a 2 ms gate and a 2 ms gap. Use
  // half the window so the gate still has a gap after it.
  if (window < kMinGateSamples + kMinGapSamples) {
    uint32_t half = window / 2;
    return half < 1 ? 1 : half;
  }

  const float base = static_cast<float>(base_pct) * 0.01f * static_cast<float>(interval);
  const float limit = 0.99f * static_cast<float>(window);
  const float room = limit > base ? limit - base : 0.0f;
  float length = base + random01 * (static_cast<float>(random_pct) * 0.01f) * room;

  const float min_length = static_cast<float>(kMinGateSamples);
  const float max_length = static_cast<float>(window - kMinGapSamples);
  if (length < min_length) length = min_length;
  if (length > max_length) length = max_length;
  return static_cast<uint32_t>(length + 0.5f);
}

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_GATE_LENGTH_H_
