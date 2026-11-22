// The LENGTH knob. What it does depends on the situation:
//
//   I button held             sets the X group's ratio (/16 ... x4)
//   T clock patched           sets the T group's ratio
//   no T clock                sets the internal tempo (30 to 300 BPM)
//
// Nothing may jump when the meaning of the knob changes:
//   * After the I button is released, the T ratio stays where it was until the
//     knob passes through that ratio's position (pickup).
//   * Pressing I starts the X ratio the same way: the X ratio stays until the
//     knob reaches it.
//   * After a clock is unplugged, or a tempo is tapped, the tempo stays until
//     the knob has moved a little.
//   * After I is released with no T clock, the tempo stays until the knob
//     has moved a little.

#ifndef MARBLES_EUCLID_LENGTH_CONTROL_H_
#define MARBLES_EUCLID_LENGTH_CONTROL_H_

#include <stdint.h>

#include "marbles/euclid/knob_maps.h"

namespace marbles {
namespace euclid {

struct LengthOutput {
  bool tempo_changed;
  float bpm;
  bool t_ratio_changed;
  int t_ratio;
  bool x_ratio_changed;
  int x_ratio;
};

static const float kLengthMoveThreshold = 0.03f;    // knob travel that takes the tempo back
static const float kLengthTempoStep = 0.002f;       // knob change that updates the tempo

class LengthControl {
 public:
  LengthControl() { Init(); }

  void Init() {
    t_ratio_ = kUnityRatio;
    x_ratio_ = kUnityRatio;
    tempo_active_ = true;
    anchor_ = 0.0f;
    applied_knob_ = -1.0f;
    previous_patched_ = false;
    previous_i_held_ = false;
    t_locked_ = false;
    x_locked_ = false;
    prev_pos_ = 0.0f;
  }

  // Start with a saved X ratio (before the first Update).
  void SetXRatio(int ratio) {
    x_ratio_ = (ratio < 0 || ratio >= kNumRatios) ? kUnityRatio : ratio;
  }

  int t_ratio() const { return t_ratio_; }
  int x_ratio() const { return x_ratio_; }

  // After a tap tempo: keep the tapped tempo until the knob moves.
  void HoldTempo(float knob) {
    tempo_active_ = false;
    anchor_ = knob;
  }

  // Call once per block with the knob position (0 to 1), whether a T clock is
  // patched, and whether the I button is held.
  LengthOutput Update(float knob, bool t_patched, bool i_held) {
    LengthOutput out = LengthOutput();
    out.bpm = 0.0f;
    out.t_ratio = t_ratio_;
    out.x_ratio = x_ratio_;

    // A clock was just unplugged: keep its tempo until the knob is moved.
    if (previous_patched_ && !t_patched) {
      tempo_active_ = false;
      anchor_ = knob;
    }
    // A clock was just plugged in: the ratio follows the knob straight away.
    if (!previous_patched_ && t_patched) t_locked_ = false;
    previous_patched_ = t_patched;

    if (i_held) {
      if (!previous_i_held_) {
        x_locked_ = true;
        prev_pos_ = knob;
      }
      EditXRatio(knob, &out);
    } else {
      if (previous_i_held_) {
        // Released: whatever the knob now means must not jump.
        if (t_patched) {
          t_locked_ = true;
          prev_pos_ = knob;
        } else {
          tempo_active_ = false;
          anchor_ = knob;
        }
      }
      if (t_patched) {
        FollowTRatio(knob, &out);
      } else {
        FollowTempo(knob, &out);
      }
    }
    previous_i_held_ = i_held;
    return out;
  }

 private:
  static float Target(int ratio) { return static_cast<float>(ratio) / 10.0f; }

  // True once the knob is inside the zone of `ratio` (the same test that
  // decides whether the ratio would change, so catching can never move it),
  // or has passed through it since the last call.
  bool Caught(float knob, int ratio) const {
    if (RatioIndex(knob, ratio) == ratio) return true;
    const float target = Target(ratio);
    return (prev_pos_ - target) * (knob - target) < 0.0f;
  }

  void EditXRatio(float knob, LengthOutput* out) {
    if (x_locked_ && Caught(knob, x_ratio_)) x_locked_ = false;
    prev_pos_ = knob;
    if (!x_locked_) {
      const int index = RatioIndex(knob, x_ratio_);
      if (index != x_ratio_) {
        x_ratio_ = index;
        out->x_ratio_changed = true;
        out->x_ratio = index;
      }
    }
  }

  void FollowTRatio(float knob, LengthOutput* out) {
    if (t_locked_ && Caught(knob, t_ratio_)) t_locked_ = false;
    prev_pos_ = knob;
    if (!t_locked_) {
      const int index = RatioIndex(knob, t_ratio_);
      if (index != t_ratio_) {
        t_ratio_ = index;
        out->t_ratio_changed = true;
        out->t_ratio = index;
      }
    }
  }

  void FollowTempo(float knob, LengthOutput* out) {
    float d = knob - anchor_;
    if (d < 0.0f) d = -d;
    if (!tempo_active_ && d > kLengthMoveThreshold) {
      tempo_active_ = true;
      if (t_ratio_ != kUnityRatio) {
        t_ratio_ = kUnityRatio;
        out->t_ratio_changed = true;
        out->t_ratio = t_ratio_;
      }
      applied_knob_ = -1.0f;
    }
    if (tempo_active_) {
      float step = knob - applied_knob_;
      if (step < 0.0f) step = -step;
      if (step > kLengthTempoStep) {
        applied_knob_ = knob;
        out->tempo_changed = true;
        out->bpm = TempoBpm(knob);
      }
    }
  }

  int t_ratio_;
  int x_ratio_;
  bool tempo_active_;
  float anchor_;
  float applied_knob_;
  bool previous_patched_;
  bool previous_i_held_;
  bool t_locked_;
  bool x_locked_;
  float prev_pos_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_LENGTH_CONTROL_H_
