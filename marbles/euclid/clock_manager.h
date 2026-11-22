// Clock management for the two groups of channels.
//
// Group 0 (T) drives channels 1 to 3. Group 1 (X) drives channels 4 to 6.
//
// Where each group gets its clock:
//
//   T clock | X clock | T group      | X group
//   --------+---------+--------------+------------------------------
//   empty   | empty   | internal     | internal
//   patched | empty   | T clock      | T clock (the raw T clock)
//   patched | patched | T clock      | X clock
//   empty   | patched | internal     | X clock
//
// The master clock output follows the T clock when it is patched, and the
// internal clock otherwise (undivided and unmultiplied).
//
// Each group has its own ratio (divide or multiply) and its own step counter.
// Step counters are free-running: they are never reset by parameter changes,
// only by an explicit ResetGroups().
//
// When a clock is unplugged, the group carries on at the last measured tempo,
// in phase with the last edge, until the internal tempo is set again.
//
// Everything is counted in samples at 32 kHz. Call Process() once per sample.
// External edges are ignored whenever the matching jack is not patched, because
// an empty jack reads the module's patch-detection probe, not a real clock.

#ifndef MARBLES_EUCLID_CLOCK_MANAGER_H_
#define MARBLES_EUCLID_CLOCK_MANAGER_H_

#include <stdint.h>

#include "marbles/euclid/internal_clock.h"
#include "marbles/euclid/ratio_clock.h"

namespace marbles {
namespace euclid {

enum ClockGroupIndex {
  GROUP_T = 0,
  GROUP_X = 1,
  kNumGroups = 2
};

// What the X clock jack does once a cable is in it (see the I button):
//   INDEPENDENT: it clocks the X group.
//   PASS:        it does not clock anything here; each X output passes the
//                incoming pulses with a probability (done outside this class).
//   RESET:       each edge restarts both groups, so the next tick of each plays
//                step 1. The X group follows T.
// With nothing in the jack, all three behave the same: X follows T.
enum XClockMode {
  X_MODE_INDEPENDENT = 0,
  X_MODE_PASS = 1,
  X_MODE_RESET = 2,
  kNumXModes = 3
};

struct ClockInputs {
  bool t_edge;     // rising edge on the T clock jack this sample
  bool t_high;     // level of the T clock jack this sample
  bool x_edge;
  bool x_high;
  bool t_patched;  // jack has a cable in it
  bool x_patched;
};

struct ClockOutputs {
  bool step[kNumGroups];          // a step happens on this sample
  uint32_t step_index[kNumGroups];  // step number (valid when step is true)
  float interval[kNumGroups];     // interval between steps, samples
  bool master_high;               // master clock output level
};

class ClockManager {
 public:
  ClockManager() { Init(); }

  void Init() {
    internal_.Init();
    for (int g = 0; g < kNumGroups; ++g) {
      ratio_[g].Init();
      step_counter_[g] = 0;
      source_[g] = SOURCE_INTERNAL;
    }
    previous_t_patched_ = false;
    previous_x_patched_ = false;
    x_mode_ = X_MODE_INDEPENDENT;
  }

  void set_x_mode(int mode) {
    x_mode_ = (mode < 0 || mode >= kNumXModes) ? X_MODE_INDEPENDENT : mode;
  }
  int x_mode() const { return x_mode_; }

  void set_internal_bpm(float bpm) { internal_.set_bpm(bpm); }
  // The next sample starts a new internal beat (to line up with a tap).
  void RestartInternal() { internal_.Restart(); }
  float internal_period() const { return internal_.period(); }
  void set_ratio(int group, int index) { ratio_[group].set_ratio(index); }

  // Restart both groups: the next step of each plays step 0.
  void ResetGroups() {
    for (int g = 0; g < kNumGroups; ++g) {
      step_counter_[g] = 0;
      ratio_[g].Reset();
    }
  }

  void Process(const ClockInputs& in, ClockOutputs* out) {
    // The internal clock always runs, so it is in phase when it is needed.
    const bool internal_edge = internal_.Process();

    // Only in the independent mode does the X clock jack clock the X group.
    const bool x_clocks_group = in.x_patched && x_mode_ == X_MODE_INDEPENDENT;

    Source wanted[kNumGroups];
    wanted[GROUP_T] = in.t_patched ? SOURCE_T : SOURCE_INTERNAL;
    wanted[GROUP_X] = x_clocks_group ? SOURCE_X
                    : (in.t_patched ? SOURCE_T : SOURCE_INTERNAL);

    // Reset mode: an X clock edge restarts both groups.
    if (x_mode_ == X_MODE_RESET && in.x_patched && in.x_edge) {
      ResetGroups();
    }

    // A group that loses its external clock keeps the last measured tempo.
    // Adopt it before the group switches over (T has priority).
    if (previous_t_patched_ && !in.t_patched) {
      AdoptTempo(GROUP_T);
    } else if (previous_x_patched_ && !x_clocks_group &&
               wanted[GROUP_X] == SOURCE_INTERNAL) {
      AdoptTempo(GROUP_X);
    }
    previous_t_patched_ = in.t_patched;
    previous_x_patched_ = x_clocks_group;

    for (int g = 0; g < kNumGroups; ++g) {
      if (wanted[g] != source_[g]) {
        // Losing an external clock to the internal one is seamless: the
        // tempo and the division counter carry on. Any other change of
        // source starts afresh, and the first edge plays a step.
        const bool seamless =
            wanted[g] == SOURCE_INTERNAL && source_[g] != SOURCE_INTERNAL;
        source_[g] = wanted[g];
        if (!seamless) ratio_[g].Resync();
      }
    }

    for (int g = 0; g < kNumGroups; ++g) {
      bool edge = false;
      switch (source_[g]) {
        case SOURCE_T: edge = in.t_patched && in.t_edge; break;
        case SOURCE_X: edge = x_clocks_group && in.x_edge; break;
        case SOURCE_INTERNAL: edge = internal_edge; break;
      }
      out->step[g] = ratio_[g].Process(edge);
      if (out->step[g]) {
        out->step_index[g] = step_counter_[g]++;
      } else {
        out->step_index[g] = 0;
      }
      float interval = ratio_[g].step_interval();
      if (interval <= 0.0f) {
        // Not measured yet: use the internal tempo as the best guess.
        interval = internal_.period() *
            static_cast<float>(ratio_[g].divide()) /
            static_cast<float>(ratio_[g].multiply());
      }
      out->interval[g] = interval;
    }

    out->master_high = in.t_patched ? in.t_high : internal_.level();
  }

 private:
  enum Source { SOURCE_INTERNAL, SOURCE_T, SOURCE_X };

  // Take the measured tempo of an external group as the internal tempo, in
  // phase with its last edge.
  void AdoptTempo(int group) {
    const float period = ratio_[group].period();
    if (period > 0.0f) {
      internal_.set_period(period);
      internal_.SetElapsedSinceEdge(
          static_cast<float>(ratio_[group].since_edge()));
    }
  }

  InternalClock internal_;
  RatioClock ratio_[kNumGroups];
  uint32_t step_counter_[kNumGroups];
  Source source_[kNumGroups];
  bool previous_t_patched_;
  bool previous_x_patched_;
  int x_mode_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_CLOCK_MANAGER_H_
