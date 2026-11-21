// Tap tempo on the EXT button.
//
// A tap is a quick press and release with no knob turned in between. The tempo
// is the average of the last few tap intervals. A gap of more than 2 seconds
// starts a new series; the first tap of a series only starts the count. Taps
// closer than 0.2 s apart (faster than 300 BPM) are ignored, so contact bounce
// cannot start nonsense. Taps are ignored while `enabled` is false (an external
// T clock is patched).

#ifndef MARBLES_EUCLID_TAP_TEMPO_H_
#define MARBLES_EUCLID_TAP_TEMPO_H_

#include <stdint.h>

#include "marbles/euclid/knob_maps.h"

namespace marbles {
namespace euclid {

static const uint32_t kTapMinIntervalMs = 200;    // 300 BPM
static const uint32_t kTapMaxIntervalMs = 2000;   // 30 BPM
static const uint32_t kTapMaxHoldMs = 600;        // longer than this is not a tap
static const float kTapKnobTravel = 0.03f;        // a knob moved this far cancels the tap
static const float kTapOutlier = 0.35f;           // interval this far from the average restarts the series
static const uint32_t kTapLedMs = 80;
static const int kTapHistory = 4;

class TapTempo {
 public:
  TapTempo() { Init(); }

  void Init() {
    pressed_ = false;
    turned_ = false;
    press_ms_ = 0;
    have_last_ = false;
    last_tap_ms_ = 0;
    count_ = 0;
    bpm_ = kCentreBpm;
    tempo_updated_ = false;
    tap_ = false;
    led_until_ms_ = 0;
    for (int i = 0; i < kNumKnobsWatched; ++i) knob_at_press_[i] = 0.0f;
    for (int i = 0; i < kTapHistory; ++i) intervals_[i] = 0;
  }

  // Call regularly. `knobs` are the six channel knobs (0 to 1), `pressed` is
  // the EXT button, `enabled` is false when taps must be ignored.
  // After the call, tempo_updated() is true if this call completed a tap that
  // gives a tempo; tap() is true if it completed any tap (including the first
  // of a series).
  void Update(uint32_t now_ms, bool pressed, const float* knobs, bool enabled) {
    tempo_updated_ = false;
    tap_ = false;
    if (pressed && !pressed_) {
      pressed_ = true;
      turned_ = false;
      press_ms_ = now_ms;
      for (int i = 0; i < kNumKnobsWatched; ++i) knob_at_press_[i] = knobs[i];
    } else if (pressed) {
      for (int i = 0; i < kNumKnobsWatched; ++i) {
        float d = knobs[i] - knob_at_press_[i];
        if (d < 0.0f) d = -d;
        if (d > kTapKnobTravel) turned_ = true;
      }
    } else if (!pressed && pressed_) {
      pressed_ = false;
      const uint32_t held = now_ms - press_ms_;
      if (enabled && !turned_ && held <= kTapMaxHoldMs) RegisterTap(now_ms);
    }
  }

  bool tempo_updated() const { return tempo_updated_; }
  bool tap() const { return tap_; }
  float bpm() const { return bpm_; }

  // True for a moment after each completed tap, for the EXT button LED.
  bool led(uint32_t now_ms) const {
    return static_cast<int32_t>(led_until_ms_ - now_ms) > 0;
  }

 private:
  static const int kNumKnobsWatched = 6;

  void RegisterTap(uint32_t now_ms) {
    if (have_last_) {
      const uint32_t interval = now_ms - last_tap_ms_;
      if (interval < kTapMinIntervalMs) return;  // bounce: ignore entirely
      if (interval <= kTapMaxIntervalMs) {
        AddInterval(interval);
        float sum = 0.0f;
        for (int i = 0; i < count_; ++i) sum += static_cast<float>(intervals_[i]);
        const float average = sum / static_cast<float>(count_);
        float bpm = 60000.0f / average;
        if (bpm < kMinBpm) bpm = kMinBpm;
        if (bpm > kMaxBpm) bpm = kMaxBpm;
        bpm_ = bpm;
        tempo_updated_ = true;
      } else {
        count_ = 0;  // too long since the last tap: start a new series
      }
    }
    have_last_ = true;
    last_tap_ms_ = now_ms;
    tap_ = true;
    led_until_ms_ = now_ms + kTapLedMs;
  }

  void AddInterval(uint32_t interval) {
    if (count_ > 0) {
      float sum = 0.0f;
      for (int i = 0; i < count_; ++i) sum += static_cast<float>(intervals_[i]);
      const float average = sum / static_cast<float>(count_);
      float d = static_cast<float>(interval) - average;
      if (d < 0.0f) d = -d;
      if (d > kTapOutlier * average) count_ = 0;  // tempo change: start again
    }
    if (count_ == kTapHistory) {
      for (int i = 1; i < kTapHistory; ++i) intervals_[i - 1] = intervals_[i];
      --count_;
    }
    intervals_[count_++] = interval;
  }

  bool pressed_;
  bool turned_;
  uint32_t press_ms_;
  bool have_last_;
  uint32_t last_tap_ms_;
  uint32_t intervals_[kTapHistory];
  int count_;
  float bpm_;
  bool tempo_updated_;
  bool tap_;
  uint32_t led_until_ms_;
  float knob_at_press_[kNumKnobsWatched];
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_TAP_TEMPO_H_
