// Software brightness for the button LEDs. The LED driver can only switch each
// colour fully on or off, so intensity is made by switching quickly: a colour
// stored as 0xRRGGBB (only the red and green bytes are used) is on for a
// share of every 8 ms proportional to its byte. 0xff is always on and 0 is
// always off, so plain colours behave exactly as before.

#ifndef MARBLES_EUCLID_LED_PWM_H_
#define MARBLES_EUCLID_LED_PWM_H_

#include <stdint.h>

namespace marbles {
namespace euclid {

// The result has 0xff in a colour's byte while that colour is on this
// millisecond, which is what the LED driver tests.
inline uint32_t LedPwmColor(uint32_t color, uint32_t now_ms) {
  // Spread the on-time over the 8 ms (bit-reversed phase) to avoid visible
  // flicker at low intensities.
  static const uint8_t kPhase[8] = {0, 4, 2, 6, 1, 5, 3, 7};
  const uint32_t threshold = static_cast<uint32_t>(kPhase[now_ms & 7]) * 32;
  const uint32_t red = (color >> 16) & 0xff;
  const uint32_t green = (color >> 8) & 0xff;
  uint32_t out = 0;
  if (red > threshold) out |= 0xff0000;
  if (green > threshold) out |= 0x00ff00;
  return out;
}

// A colour between red (closeness 0) and green (closeness 1), passing through
// orange and yellow: red fades out above the middle, green fades in below it.
inline uint32_t LedFadeColor(float closeness) {
  if (closeness < 0.0f) closeness = 0.0f;
  if (closeness > 1.0f) closeness = 1.0f;
  float g = closeness * 2.0f;
  float r = (1.0f - closeness) * 2.0f;
  if (g > 1.0f) g = 1.0f;
  if (r > 1.0f) r = 1.0f;
  const uint32_t gb = static_cast<uint32_t>(g * 255.0f + 0.5f);
  const uint32_t rb = static_cast<uint32_t>(r * 255.0f + 0.5f);
  return (rb << 16) | (gb << 8);
}

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_LED_PWM_H_
