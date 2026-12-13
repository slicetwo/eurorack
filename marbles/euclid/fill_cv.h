// Fill CV: each channel's CV jack adds to that channel's hits.
//
// The CV is bipolar. 0 V leaves the knob's hits alone, +5 V adds up to the
// channel's step count and -5 V takes away up to that many; the result is
// clamped between 0 hits and the step count. The channel's depth (0 to 100
// percent) scales the CV. A small hysteresis keeps a noisy jack from flickering
// between two neighbouring values.
//
// The CV arrives from the firmware's input reader as a calibrated number where
// +-1 stands for +-5 V (on the T RATE jack the reader's unit is 12 per volt, so
// +-60). The firmware divides that out before calling Process().

#ifndef MARBLES_EUCLID_FILL_CV_H_
#define MARBLES_EUCLID_FILL_CV_H_

#include <stdint.h>

namespace marbles {
namespace euclid {

// The original firmware multiplies these CVs by about 1.06 so that the full
// parameter swing is reached before the input op-amp clips. Same here.
static const float kFillCvGain = 1.06f;
// A value changes only when the exact result is this far (in whole hits) from
// the current one, which is a little more than the half where rounding flips.
static const float kFillHysteresis = 0.6f;
// An open jack can read a little above or below 0 V. Anything within this
// distance of zero (0.05 of 5 V, so 0.25 V) counts as zero; beyond it the
// scale is stretched so that +-5 V still reaches full effect.
static const float kFillDeadZone = 0.05f;

class FillCv {
 public:
  FillCv() { Init(); }

  void Init() { offset_ = 0; }

  int offset() const { return offset_; }

  // `cv` is normalised: +-1 is +-5 V. Returns the number of hits to add
  // (negative to take away), always between -steps and +steps.
  int Process(float cv, int depth_pct, int steps) {
    if (!(cv == cv)) cv = 0.0f;  // not a number
    cv *= kFillCvGain;
    if (cv > 1.0f) cv = 1.0f;
    if (cv < -1.0f) cv = -1.0f;
    if (cv > -kFillDeadZone && cv < kFillDeadZone) {
      cv = 0.0f;
    } else if (cv > 0.0f) {
      cv = (cv - kFillDeadZone) / (1.0f - kFillDeadZone);
    } else {
      cv = (cv + kFillDeadZone) / (1.0f - kFillDeadZone);
    }
    if (depth_pct < 0) depth_pct = 0;
    if (depth_pct > 100) depth_pct = 100;
    if (steps < 0) steps = 0;
    const float target =
        cv * static_cast<float>(depth_pct) * 0.01f * static_cast<float>(steps);
    float d = target - static_cast<float>(offset_);
    if (d < 0.0f) d = -d;
    if (d > kFillHysteresis) {
      offset_ = static_cast<int>(target + (target < 0.0f ? -0.5f : 0.5f));
    }
    if (offset_ > steps) offset_ = steps;
    if (offset_ < -steps) offset_ = -steps;
    return offset_;
  }

 private:
  int offset_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_FILL_CV_H_
