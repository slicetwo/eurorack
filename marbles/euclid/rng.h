// A small random number generator for gate lengths and probability.
// Pure arithmetic: no hardware, no math library.

#ifndef MARBLES_EUCLID_RNG_H_
#define MARBLES_EUCLID_RNG_H_

#include <stdint.h>

namespace marbles {
namespace euclid {

class Rng {
 public:
  Rng() { Seed(0x2545f491u); }

  void Seed(uint32_t seed) { state_ = seed ? seed : 1u; }

  // Mix in a little outside noise (for example the knob readings), so the
  // sequence differs from one power-up to the next.
  void Stir(uint32_t noise) {
    state_ ^= noise * 2654435761u;
    if (state_ == 0) state_ = 1u;
  }

  uint32_t Next() {
    state_ ^= state_ << 13;
    state_ ^= state_ >> 17;
    state_ ^= state_ << 5;
    return state_;
  }

  // Uniform in [0, 1).
  float Float01() {
    return static_cast<float>(Next() >> 8) * (1.0f / 16777216.0f);
  }

 private:
  uint32_t state_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_RNG_H_
