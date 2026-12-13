// The control surface: six channel knobs, the modifier buttons, and the button
// LEDs. Pure logic with no hardware access, so it is tested on a PC.
//
// Pages. With no modifier held, a channel's knob sets its number of hits.
// Holding a modifier button turns the same knob into another setting of that
// channel:
//
//   (nothing)            hits, 0 up to the channel's step count
//   t DEJA VU button     steps, 1 to 16
//   X DEJA VU button     rotation, 0 to steps - 1
//   E (upper left)       gate length, 1 to 99 percent
//   B (lower left)       random gate length amount, 0 to 100 percent
//   M (upper right)      gate probability, 0 to 100 percent
//
//   I                    fill CV depth, 0 to 100 percent (default 100)
//
// EXT is not a page (it is tap tempo). Tapping I changes the X clock mode; that
// and the LENGTH knob's job while I is held are handled outside this class.
//
// Fill CV: each channel can have an offset (set with SetFillOffset) that is
// added to the hits its knob sets. The knob's own value is kept separately, so
// the pickup behaviour is not affected.
//
// Pickup. Each channel keeps one stored value per page. Whenever the page
// changes (a modifier is pressed or released), every knob is locked. A locked
// knob changes nothing until it reaches, or passes through, the stored value of
// the current page. So nothing ever jumps.
//
// LED feedback (the modifier button's own LED, only while it is held):
//   steady green  the page is active, nothing is waiting
// Buttons with a red LED (E, B, M) show a knob that is waiting to catch its
// value as a colour: red when it is far away, fading through orange and
// yellow to green as it comes close; at the value the LED is green. With
// several knobs waiting, the closest one sets the colour.
// Buttons with a green-only LED (t DEJA VU, X DEJA VU) instead show:
//   fast blink    a knob has been turned but is still waiting to catch its value
//   brief off     a knob just caught its value
// LEDs of buttons that are not held stay off.
//
// Power-up values (the "stock" settings): 16 steps and no hits on every
// channel, rotation 0, gate length 1 percent (the shortest, so triggers),
// random length 0, probability 100 percent, fill CV depth 100 percent.
//
// Holding the t DEJA VU and X DEJA VU buttons together freezes every knob (see
// reset_gesture.h); ResetToStock() then puts everything back to the stock
// values, with the hits following the knobs.

#ifndef MARBLES_EUCLID_CONTROL_SURFACE_H_
#define MARBLES_EUCLID_CONTROL_SURFACE_H_

#include <stdint.h>

#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/led_pwm.h"
#include "marbles/euclid/settings_record.h"

namespace marbles {
namespace euclid {

enum Page {
  PAGE_HITS,
  PAGE_STEPS,
  PAGE_ROTATION,
  PAGE_GATE,
  PAGE_RANDOM,
  PAGE_PROBABILITY,
  PAGE_FILL,
  kNumPages
};

// The saved-settings record stores pages in this same order.
static_assert(kNumPages == kSavedPages, "saved pages match the control surface pages");
static_assert(static_cast<int>(PAGE_HITS) == static_cast<int>(SAVED_HITS) &&
              static_cast<int>(PAGE_STEPS) == static_cast<int>(SAVED_STEPS) &&
              static_cast<int>(PAGE_ROTATION) == static_cast<int>(SAVED_ROTATION) &&
              static_cast<int>(PAGE_GATE) == static_cast<int>(SAVED_GATE) &&
              static_cast<int>(PAGE_RANDOM) == static_cast<int>(SAVED_RANDOM) &&
              static_cast<int>(PAGE_PROBABILITY) == static_cast<int>(SAVED_PROBABILITY) &&
              static_cast<int>(PAGE_FILL) == static_cast<int>(SAVED_FILL), "page order");

// Same order as the firmware's Switch and Led enums.
enum Button {
  BUTTON_STEPS,     // t DEJA VU
  BUTTON_GATE,      // E
  BUTTON_RANDOM,    // B
  BUTTON_ROTATION,  // X DEJA VU
  BUTTON_PROBABILITY,  // M
  BUTTON_I,
  BUTTON_EXT,
  kNumButtons
};

// Tuning constants.
static const float kKnobMargin = 0.02f;          // dead zone at each end of a knob
static const float kMovedThreshold = 0.03f;      // knob travel that counts as "turned"
static const float kQuantizeHysteresis = 0.7f;  // in whole values
static const uint32_t kCatchFlashMs = 120;
// The LED that shows how far a locked hits knob is from its stored value. It
// is green only, so distance is shown as brightness (dim = far, bright =
// close). The LED driver makes 8 brightness steps; the top one is kept for
// the catch flash.
static const int kHitsPickupLed = BUTTON_EXT;
// Hits are close together (a step is a few percent of the knob), so that
// page fades over a shorter distance than the others.
static const float kHitsFadeRange = 0.3f;
static const uint32_t kBlinkHalfPeriodMs = 60;
// A waiting knob this far (in knob travel, 0..1) from its value, or further,
// shows pure red.
static const float kFadeRange = 0.5f;

const uint32_t kLedOff = 0;
const uint32_t kLedGreen = 0x00ff00;

class ControlSurface {
 public:
  ControlSurface() : channels_(0) {}

  // `channels` points to kNumChannels channels, which the surface drives.
  void Init(EuclidChannel* channels) {
    channels_ = channels;
    for (int c = 0; c < kNumChannels; ++c) {
      value_[c][PAGE_HITS] = 0;
      value_[c][PAGE_STEPS] = 16;
      value_[c][PAGE_ROTATION] = 0;
      value_[c][PAGE_GATE] = kStockGate;
      value_[c][PAGE_RANDOM] = 0;
      value_[c][PAGE_PROBABILITY] = 100;
      value_[c][PAGE_FILL] = 100;
      fill_offset_[c] = 0;
      locked_[c] = true;
      moved_[c] = false;
      prev_pos_[c] = 0.0f;
      entry_pos_[c] = 0.0f;
      for (int p = 0; p < kNumPages; ++p) Apply(c, p);
    }
    for (int b = 0; b < kNumButtons; ++b) {
      was_pressed_[b] = false;
      press_order_[b] = 0;
      led_[b] = kLedOff;
    }
    order_counter_ = 0;
    page_ = PAGE_HITS;
    first_update_ = true;
    boot_follow_ = false;
    flash_until_ms_ = 0;
  }

  // Call regularly (once per audio block is fine). `knobs` are the six raw
  // knob positions, 0 to 1, in channel order. `buttons` are the debounced
  // button states, true while pressed. `now_ms` is a millisecond clock.
  void Update(const float* knobs, const bool* buttons, uint32_t now_ms) {
    // Which modifier is held? If several are, the most recently pressed one.
    int page = PAGE_HITS;
    uint32_t newest = 0;
    for (int b = 0; b < kNumButtons; ++b) {
      if (buttons[b] && !was_pressed_[b]) press_order_[b] = ++order_counter_;
      was_pressed_[b] = buttons[b];
      const int p = PageOfButton(b);
      if (p != PAGE_HITS && buttons[b] && press_order_[b] > newest) {
        newest = press_order_[b];
        page = p;
      }
    }
    // Both DEJA VU buttons together are the reset gesture: every knob is
    // frozen (and locked, so nothing jumps afterwards), whatever it is doing.
    if (buttons[BUTTON_STEPS] && buttons[BUTTON_ROTATION]) {
      page_ = PAGE_HITS;
      first_update_ = false;
      for (int c = 0; c < kNumChannels; ++c) {
        const float pos = KnobPosition(knobs[c]);
        locked_[c] = true;
        moved_[c] = false;
        entry_pos_[c] = pos;
        prev_pos_[c] = pos;
      }
      for (int b = 0; b < kNumButtons; ++b) led_[b] = kLedOff;
      return;
    }

    const bool page_changed = first_update_ || page != page_;
    // Right after power-up (and with no modifier held) the hits follow the
    // knobs as they are, whatever hits were saved. The other pages come back
    // from flash, but hits are plain knob positions, so a knob at 0 must mean
    // no gates at power-up.
    const bool boot_follow = boot_follow_ && page == PAGE_HITS;
    boot_follow_ = false;
    page_ = page;
    first_update_ = false;

    bool waiting = false;
    float nearest = 1.0f;  // distance of the closest waiting knob
    for (int c = 0; c < kNumChannels; ++c) {
      const float pos = KnobPosition(knobs[c]);
      int lo, hi;
      Range(c, page_, &lo, &hi);
      if (boot_follow) {
        int h = lo + static_cast<int>(pos * static_cast<float>(hi - lo) + 0.5f);
        if (h > hi) h = hi;
        if (h != value_[c][PAGE_HITS]) {
          value_[c][PAGE_HITS] = h;
          Apply(c, PAGE_HITS);
        }
      }
      const int stored = Effective(c, page_);

      if (page_changed) {
        locked_[c] = true;
        moved_[c] = false;
        entry_pos_[c] = pos;
        prev_pos_[c] = pos;
      }

      bool caught_now = false;
      float distance = 1.0f;
      if (locked_[c]) {
        float target = 0.0f;
        float tolerance = 1.0f;  // a page with a single value is always caught
        if (hi > lo) {
          target = static_cast<float>(stored - lo) / static_cast<float>(hi - lo);
          // Half a value either side: close enough that following the knob
          // from here cannot change the value.
          tolerance = 0.5f / static_cast<float>(hi - lo);
        }
        const float before = prev_pos_[c] - target;
        const float after = pos - target;
        distance = Abs(after);
        if (Abs(after) <= tolerance || before * after < 0.0f) {
          locked_[c] = false;
          caught_now = true;
        } else if (Abs(pos - entry_pos_[c]) > kMovedThreshold) {
          moved_[c] = true;
        }
      }

      if (!locked_[c]) {
        const int v = Quantize(pos, lo, hi, stored);
        if (v != stored) {
          value_[c][page_] = v;
          Apply(c, page_);
        }
      }
      if (caught_now && moved_[c]) {
        flash_until_ms_ = now_ms + kCatchFlashMs;
        moved_[c] = false;
      }
      if (locked_[c] && moved_[c]) {
        waiting = true;
        if (distance < nearest) nearest = distance;
      }
      prev_pos_[c] = pos;
    }

    for (int b = 0; b < kNumButtons; ++b) led_[b] = kLedOff;
    if (page_ != PAGE_HITS) {
      uint32_t color = kLedGreen;
      if (HasRedLed(ButtonOfPage(page_))) {
        if (waiting) color = LedFadeColor(1.0f - nearest / kFadeRange);
      } else if (waiting) {
        color = ((now_ms / kBlinkHalfPeriodMs) & 1) ? kLedGreen : kLedOff;
      } else if (static_cast<int32_t>(flash_until_ms_ - now_ms) > 0) {
        color = kLedOff;
      }
      led_[ButtonOfPage(page_)] = color;
    } else if (waiting) {
      // Hits page, after a modifier was let go: a hits knob that is still
      // locked and has been turned shows how far it is from its stored value
      // on the EXT LED (dim far away, brighter close).
      led_[kHitsPickupLed] = HitsPickupBrightness(1.0f - nearest / kHitsFadeRange);
    } else if (static_cast<int32_t>(flash_until_ms_ - now_ms) > 0) {
      // A hits knob just caught its stored value: one short green flash.
      led_[kHitsPickupLed] = kLedGreen;
    }
  }

  // The stored value of every page for every channel, as saved to flash (the
  // raw values: hits and rotation are not clamped to the step count). The X
  // clock mode and ratio are not part of this class; the caller fills them in.
  void Export(SavedSettings* out) const {
    for (int c = 0; c < kNumChannels; ++c) {
      for (int p = 0; p < kSavedPages; ++p) {
        out->value[c][p] = static_cast<uint8_t>(value_[c][p]);
      }
    }
  }

  // Load stored values (from flash) and apply them. Call before the first
  // Update(); the knobs then stay locked until they reach these values.
  void Import(const SavedSettings& in) {
    for (int c = 0; c < kNumChannels; ++c) {
      for (int p = 0; p < kSavedPages; ++p) value_[c][p] = in.value[c][p];
      for (int p = 0; p < kNumPages; ++p) Apply(c, p);
      locked_[c] = true;
      moved_[c] = false;
    }
    first_update_ = true;
    boot_follow_ = true;
  }

  // Back to the stock settings (see the header comment). The hits follow the
  // knobs as they are now (`knobs` are the raw positions, as for Update()). The
  // fill CV offset is a live signal and is left alone.
  void ResetToStock(const float* knobs) {
    for (int c = 0; c < kNumChannels; ++c) {
      value_[c][PAGE_STEPS] = kStockSteps;
      value_[c][PAGE_ROTATION] = 0;
      value_[c][PAGE_GATE] = kStockGate;
      value_[c][PAGE_RANDOM] = 0;
      value_[c][PAGE_PROBABILITY] = 100;
      value_[c][PAGE_FILL] = 100;
      // The nearest hit count to where the knob is (plain rounding, no
      // hysteresis: the knob must count as caught on the hits page afterwards).
      value_[c][PAGE_HITS] = static_cast<int>(
          KnobPosition(knobs[c]) * static_cast<float>(kStockSteps) + 0.5f);
      for (int p = 0; p < kNumPages; ++p) Apply(c, p);
      locked_[c] = true;
      moved_[c] = false;
      prev_pos_[c] = KnobPosition(knobs[c]);
      entry_pos_[c] = prev_pos_[c];
    }
  }

  // Hits added to a channel by its fill CV (can be negative). The channel's
  // hits become the knob's hits plus this, kept between 0 and its steps.
  void SetFillOffset(int channel, int offset) {
    if (offset != fill_offset_[channel]) {
      fill_offset_[channel] = offset;
      Apply(channel, PAGE_HITS);
    }
  }
  int fill_offset(int channel) const { return fill_offset_[channel]; }
  int fill_depth(int channel) const { return Effective(channel, PAGE_FILL); }

  // Green brightness for a closeness of 0 (far) to 1 (close): 1/8 to 7/8 of
  // full, in the steps the LED driver can make. Full brightness is the catch.
  static uint32_t HitsPickupBrightness(float closeness) {
    if (closeness < 0.0f) closeness = 0.0f;
    if (closeness > 1.0f) closeness = 1.0f;
    const uint32_t duty = 1u + static_cast<uint32_t>(closeness * 6.99f);
    return (duty * 32u) << 8;
  }

  uint32_t led(int button) const { return led_[button]; }
  int page() const { return page_; }
  bool locked(int channel) const { return locked_[channel]; }

  // The stored value of a page for a channel (hits and rotation are shown
  // clamped to what the current step count allows).
  int value(int channel, int page) const { return Effective(channel, page); }

  // Knob position after trimming a small dead zone at each end, so that the
  // extremes of a real pot (which may not read exactly 0 or 1) are reachable.
  static float KnobPosition(float raw) {
    float p = (raw - kKnobMargin) / (1.0f - 2.0f * kKnobMargin);
    return p < 0.0f ? 0.0f : (p > 1.0f ? 1.0f : p);
  }

  // The value a knob position stands for, with hysteresis around the current
  // value so a noisy pot does not flicker between neighbours.
  static int Quantize(float pos, int lo, int hi, int current) {
    if (hi <= lo) return lo;
    const float raw = static_cast<float>(lo) + pos * static_cast<float>(hi - lo);
    const float d = raw - static_cast<float>(current);
    if (d > kQuantizeHysteresis || d < -kQuantizeHysteresis) {
      int v = static_cast<int>(raw + 0.5f);
      if (v < lo) v = lo;
      if (v > hi) v = hi;
      return v;
    }
    return current;
  }

  static int PageOfButton(int button) {
    switch (button) {
      case BUTTON_STEPS: return PAGE_STEPS;
      case BUTTON_ROTATION: return PAGE_ROTATION;
      case BUTTON_GATE: return PAGE_GATE;
      case BUTTON_RANDOM: return PAGE_RANDOM;
      case BUTTON_PROBABILITY: return PAGE_PROBABILITY;
      case BUTTON_I: return PAGE_FILL;
      default: return PAGE_HITS;
    }
  }

  // The E, B and M LEDs have red as well as green (t DEJA VU and X DEJA VU are
  // green only). Only page buttons are asked.
  static bool HasRedLed(int button) {
    return button != BUTTON_STEPS && button != BUTTON_ROTATION;
  }

  static int ButtonOfPage(int page) {
    switch (page) {
      case PAGE_STEPS: return BUTTON_STEPS;
      case PAGE_ROTATION: return BUTTON_ROTATION;
      case PAGE_GATE: return BUTTON_GATE;
      case PAGE_RANDOM: return BUTTON_RANDOM;
      case PAGE_PROBABILITY: return BUTTON_PROBABILITY;
      default: return BUTTON_I;  // PAGE_FILL
    }
  }

 private:
  static float Abs(float x) { return x < 0.0f ? -x : x; }

  int Steps(int channel) const { return value_[channel][PAGE_STEPS]; }

  void Range(int channel, int page, int* lo, int* hi) const {
    switch (page) {
      case PAGE_HITS: *lo = 0; *hi = Steps(channel); break;
      case PAGE_STEPS: *lo = kMinSteps; *hi = kMaxSteps; break;
      case PAGE_ROTATION: *lo = 0; *hi = Steps(channel) - 1; break;
      case PAGE_GATE: *lo = 1; *hi = 99; break;
      case PAGE_RANDOM: *lo = 0; *hi = 100; break;
      default: *lo = 0; *hi = 100; break;
    }
  }

  int Effective(int channel, int page) const {
    int lo, hi;
    Range(channel, page, &lo, &hi);
    const int v = value_[channel][page];
    return v > hi ? hi : (v < lo ? lo : v);
  }

  void Apply(int channel, int page) {
    EuclidChannel& ch = channels_[channel];
    const int v = value_[channel][page];
    switch (page) {
      case PAGE_HITS: {
        // The knob's hits as the step count allows them, plus the fill.
        // (The channel keeps the result between 0 and its step count.)
        ch.SetHits(Effective(channel, PAGE_HITS) + fill_offset_[channel]);
        break;
      }
      case PAGE_FILL: break;  // read by the fill CV code, no channel setting
      case PAGE_STEPS:
        ch.SetSteps(v);
        Apply(channel, PAGE_HITS);  // hits are limited by the step count
        break;
      case PAGE_ROTATION: ch.SetRotation(v); break;
      case PAGE_GATE: ch.set_gate_pct(v); break;
      case PAGE_RANDOM: ch.set_random_pct(v); break;
      default: ch.set_probability_pct(v); break;
    }
  }

  EuclidChannel* channels_;
  int value_[kNumChannels][kNumPages];
  int fill_offset_[kNumChannels];
  bool locked_[kNumChannels];
  bool moved_[kNumChannels];
  float prev_pos_[kNumChannels];
  float entry_pos_[kNumChannels];
  bool was_pressed_[kNumButtons];
  uint32_t press_order_[kNumButtons];
  uint32_t order_counter_;
  uint32_t led_[kNumButtons];
  uint32_t flash_until_ms_;
  int page_;
  bool first_update_;
  bool boot_follow_;   // set by Import(): the first Update() takes the hits from the knobs
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_CONTROL_SURFACE_H_
