// Stage 11: the "back to stock" gesture. Hold the t DEJA VU and X DEJA VU
// buttons together for 5 seconds. Pure logic, tested on a PC.
//
//   * Nothing happens if either button is released before 5 seconds.
//   * It fires once per hold: to do it again, let go of both and press again.
//   * While both are held the two buttons' LEDs blink (steady for the last
//     second), and the knobs do nothing (the control surface freezes them).
//   * When it fires, every LED lights for half a second.

#ifndef MARBLES_EUCLID_RESET_GESTURE_H_
#define MARBLES_EUCLID_RESET_GESTURE_H_

#include <stdint.h>

namespace marbles {
namespace euclid {

static const uint32_t kResetHoldMs = 5000;
static const uint32_t kResetBlinkHalfMs = 250;     // countdown blink
static const uint32_t kResetSteadyFromMs = 4000;   // steady for the last second
static const uint32_t kResetConfirmMs = 500;       // all LEDs on after it fires

class ResetGesture {
 public:
  ResetGesture() { Init(); }

  void Init() {
    both_ = false;
    done_ = false;
    fired_ = false;
    since_ms_ = 0;
    confirm_until_ms_ = 0;
    confirming_ = false;
  }

  // Call once per block with the two buttons' states.
  void Update(uint32_t now_ms, bool t_button, bool x_button) {
    fired_ = false;
    const bool both = t_button && x_button;
    if (both && !both_) {
      since_ms_ = now_ms;
      done_ = false;
    }
    both_ = both;
    if (both_ && !done_ && now_ms - since_ms_ >= kResetHoldMs) {
      fired_ = true;
      done_ = true;
      confirming_ = true;
      confirm_until_ms_ = now_ms + kResetConfirmMs;
    }
    if (confirming_ && static_cast<int32_t>(confirm_until_ms_ - now_ms) <= 0) {
      confirming_ = false;
    }
  }

  // True on the one call in which the 5 seconds are up.
  bool fired() const { return fired_; }

  // Both buttons held and the reset has not happened yet.
  bool counting() const { return both_ && !done_; }

  // Whether the two buttons' LEDs are on during the countdown.
  bool CountdownLedOn(uint32_t now_ms) const {
    const uint32_t held = now_ms - since_ms_;
    if (held >= kResetSteadyFromMs) return true;
    return ((held / kResetBlinkHalfMs) & 1) == 0;
  }

  // True for half a second after the reset: every LED shows it.
  bool confirming() const { return confirming_; }

 private:
  bool both_;
  bool done_;
  bool fired_;
  bool confirming_;
  uint32_t since_ms_;
  uint32_t confirm_until_ms_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_RESET_GESTURE_H_
