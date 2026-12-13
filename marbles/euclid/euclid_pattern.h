// Euclidean rhythm patterns.
//
// Pure C++, no hardware dependencies, no heap, no exceptions: it compiles
// unchanged for the module and for the PC test program.
//
// A pattern is a 32-bit mask. Bit i set means "step i fires". Bit 0 is the
// first step.

#ifndef MARBLES_EUCLID_EUCLID_PATTERN_H_
#define MARBLES_EUCLID_EUCLID_PATTERN_H_

#include <stdint.h>

namespace marbles {
namespace euclid {

const int kMinSteps = 1;
// The module's step limit (knobs, channels). The pattern builder itself still
// handles up to kBuilderMaxSteps, and old saved settings with up to that many
// steps are still accepted (they are clamped to kMaxSteps when applied).
const int kMaxSteps = 16;
const int kBuilderMaxSteps = 32;

// Builds the Euclidean pattern for `hits` hits spread over `steps` steps
// (Bjorklund's algorithm), then rotates it `rotation` steps later in time.
//
// Inputs are clamped: steps to 1..32 (kBuilderMaxSteps), hits to 0..steps. Rotation is taken
// modulo steps, and negative values rotate the other way.
//
// Only the lowest `steps` bits of the result can be set.
uint32_t BuildPattern(int hits, int steps, int rotation);

// True if the pattern fires at `position` (0 .. steps-1).
inline bool PatternHit(uint32_t mask, int position) {
  return ((mask >> position) & 1) != 0;
}

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_EUCLID_PATTERN_H_
