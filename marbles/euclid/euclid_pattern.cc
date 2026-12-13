#include "marbles/euclid/euclid_pattern.h"

namespace marbles {
namespace euclid {

namespace {

// A short run of steps, written most-significant-bit first: the first step of
// the run is the highest of the `length` bits used.
struct Run {
  uint32_t bits;
  int length;
};

inline Run Concat(const Run& a, const Run& b) {
  Run r;
  r.bits = (a.bits << b.length) | b.bits;
  r.length = a.length + b.length;
  return r;
}

inline int Min(int a, int b) { return a < b ? a : b; }

// Bjorklund's algorithm. Start with `hits` runs "1" and `steps - hits` runs
// "0". Repeatedly pair a run of the first group with a run of the second
// group; whichever group has leftovers becomes the new second group. Stop
// when the smaller of the two groups has one or no member. The pattern is all
// the first-group runs followed by all the second-group runs.
//
// The result is a maximally even pattern. It is returned as a "natural"
// Bjorklund bit string with its first step at bit 0 (before any rotation).
uint32_t Bjorklund(int hits, int steps) {
  Run a[kBuilderMaxSteps];
  Run b[kBuilderMaxSteps];
  int na = hits;
  int nb = steps - hits;
  for (int i = 0; i < na; ++i) {
    a[i].bits = 1;
    a[i].length = 1;
  }
  for (int i = 0; i < nb; ++i) {
    b[i].bits = 0;
    b[i].length = 1;
  }

  while (Min(na, nb) > 1) {
    const int n = Min(na, nb);
    for (int i = 0; i < n; ++i) {
      a[i] = Concat(a[i], b[i]);
    }
    if (na > nb) {
      // Leftover first-group runs become the new second group.
      const int leftover = na - nb;
      for (int i = 0; i < leftover; ++i) {
        b[i] = a[n + i];
      }
      nb = leftover;
      na = n;
    } else {
      // Leftover second-group runs stay the second group.
      const int leftover = nb - na;
      for (int i = 0; i < leftover; ++i) {
        b[i] = b[n + i];
      }
      nb = leftover;
    }
  }

  // Lay the runs out in time: step 0 is bit 0 of the result.
  uint32_t mask = 0;
  int position = 0;
  for (int i = 0; i < na + nb; ++i) {
    const Run& run = i < na ? a[i] : b[i - na];
    for (int j = run.length - 1; j >= 0; --j) {
      if ((run.bits >> j) & 1) {
        mask |= static_cast<uint32_t>(1) << position;
      }
      ++position;
    }
  }
  return mask;
}

}  // namespace

uint32_t BuildPattern(int hits, int steps, int rotation) {
  if (steps < kMinSteps) steps = kMinSteps;
  if (steps > kBuilderMaxSteps) steps = kBuilderMaxSteps;
  if (hits < 0) hits = 0;
  if (hits > steps) hits = steps;

  const uint32_t full =
      steps == 32 ? 0xffffffffu : ((static_cast<uint32_t>(1) << steps) - 1);
  if (hits == 0) return 0;
  if (hits == steps) return full;

  uint32_t mask = Bjorklund(hits, steps);

  // Rotate later in time by `rotation` steps, wrapping within `steps` steps.
  rotation %= steps;
  if (rotation < 0) rotation += steps;
  if (rotation != 0) {
    mask = ((mask << rotation) | (mask >> (steps - rotation))) & full;
  }
  return mask;
}

}  // namespace euclid
}  // namespace marbles
