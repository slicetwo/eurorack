// The I button: a tap cycles the X clock mode 1 -> 2 -> 3 -> 1. Holding it
// (and turning the LENGTH knob) is the X ratio edit, which is not a tap. A tap
// is a quick press and release with no knob turned in between.

#ifndef MARBLES_EUCLID_MODE_BUTTON_H_
#define MARBLES_EUCLID_MODE_BUTTON_H_

#include <stdint.h>

#include "marbles/euclid/clock_manager.h"

namespace marbles {
namespace euclid {

static const uint32_t kModeTapMaxHoldMs = 600;
static const float kModeKnobTravel = 0.03f;
static const int kModeButtonKnobs = 7;  // six channel knobs and the LENGTH knob

class ModeButton {
 public:
  ModeButton() { Init(); }

  void Init() {
    mode_ = X_MODE_INDEPENDENT;
    pressed_ = false;
    turned_ = false;
    press_ms_ = 0;
    changed_ = false;
    for (int i = 0; i < kModeButtonKnobs; ++i) at_press_[i] = 0.0f;
  }

  int mode() const { return mode_; }
  void set_mode(int mode) {
    mode_ = (mode < 0 || mode >= kNumXModes) ? X_MODE_INDEPENDENT : mode;
  }
  bool changed() const { return changed_; }
  bool held() const { return pressed_; }
  bool turned() const { return turned_; }

  // `knobs` has kModeButtonKnobs entries.
  void Update(uint32_t now_ms, bool pressed, const float* knobs) {
    changed_ = false;
    if (pressed && !pressed_) {
      pressed_ = true;
      turned_ = false;
      press_ms_ = now_ms;
      for (int i = 0; i < kModeButtonKnobs; ++i) at_press_[i] = knobs[i];
    } else if (pressed) {
      for (int i = 0; i < kModeButtonKnobs; ++i) {
        float d = knobs[i] - at_press_[i];
        if (d < 0.0f) d = -d;
        if (d > kModeKnobTravel) turned_ = true;
      }
    } else if (!pressed && pressed_) {
      pressed_ = false;
      if (!turned_ && now_ms - press_ms_ <= kModeTapMaxHoldMs) {
        mode_ = (mode_ + 1) % kNumXModes;
        changed_ = true;
      }
    }
  }

 private:
  int mode_;
  bool pressed_;
  bool turned_;
  uint32_t press_ms_;
  bool changed_;
  float at_press_[kModeButtonKnobs];
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_MODE_BUTTON_H_
