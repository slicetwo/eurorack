// Turns a stream of clock edges into steps, dividing or multiplying by a
// ratio.
//
// Ratios (index 0 to 10): /16 /8 /7 /5 /4 /3 /2 x1 x2 x3 x4.
//
// Division counts incoming edges. Multiplication measures the interval
// between edges and inserts evenly spaced extra steps, using the measured
// interval as its prediction. Edges that come closer together than
// kMinEdgeGap samples are treated as glitches and ignored.
//
// Noise protection: once the clock's interval is known, an edge that arrives
// far sooner than expected (under a quarter of the interval) is ignored, as is
// any run of them, unless several such edges in a row agree with each other
// (a real, much faster clock). This matters when a cable is pulled: for the
// 10 to 20 ms before the module notices, the empty jack echoes the module's
// random patch-detection signal, which looks like a burst of fast random edges.

#ifndef MARBLES_EUCLID_RATIO_CLOCK_H_
#define MARBLES_EUCLID_RATIO_CLOCK_H_

#include <stdint.h>

#include "marbles/euclid/gate_length.h"

namespace marbles {
namespace euclid {

struct Ratio {
  int divide;
  int multiply;
};

const int kNumRatios = 11;
const int kUnityRatio = 7;
static const Ratio kRatios[kNumRatios] = {
  {16, 1}, {8, 1}, {7, 1}, {5, 1}, {4, 1}, {3, 1}, {2, 1},
  {1, 1},
  {1, 2}, {1, 3}, {1, 4}
};

class RatioClock {
 public:
  RatioClock() { Init(); }

  void Init() {
    divide_ = 1;
    multiply_ = 1;
    count_ = 0;
    period_ = 0.0f;
    since_edge_ = 0;
    have_edge_ = false;
    since_raw_ = kMaxInterval;
    candidate_ = 0.0f;
    have_candidate_ = false;
    reject_run_ = 0;
    reject_interval_ = 0;
    next_sub_ = 1;
    set_ratio(kUnityRatio);
    Reset();
  }

  void set_ratio(int index) {
    if (index < 0) index = 0;
    if (index >= kNumRatios) index = kNumRatios - 1;
    divide_ = kRatios[index].divide;
    multiply_ = kRatios[index].multiply;
    if (count_ >= divide_) count_ = divide_ - 1;
    if (next_sub_ > multiply_) next_sub_ = multiply_;
    // Before any edge has been seen, the first edge plays a step.
    if (!have_edge_) count_ = divide_ - 1;
  }

  // The next incoming edge produces a step, and no extra steps are pending.
  void Reset() {
    count_ = divide_ - 1;
    next_sub_ = multiply_;
  }

  // Forget the measured interval, for example when the source changes.
  // The first edge from the new source plays a step.
  void Resync() {
    have_edge_ = false;
    period_ = 0.0f;
    since_edge_ = 0;
    next_sub_ = multiply_;
    count_ = divide_ - 1;
    since_raw_ = kMaxInterval;
    have_candidate_ = false;
    reject_run_ = 0;
  }

  int divide() const { return divide_; }
  int multiply() const { return multiply_; }

  // Measured interval between incoming edges in samples, or 0 if unknown.
  float period() const { return period_; }
  uint32_t since_edge() const { return since_edge_; }

  // Interval between steps in samples, or 0 if unknown.
  float step_interval() const {
    if (period_ <= 0.0f) return 0.0f;
    return period_ * static_cast<float>(divide_) / static_cast<float>(multiply_);
  }

  // Call once per sample. `edge` is true on the sample of a rising edge.
  // Returns true on a sample where a step should happen.
  bool Process(bool edge) {
    bool step = false;
    if (since_edge_ < kMaxInterval) ++since_edge_;
    if (since_raw_ < kMaxInterval) ++since_raw_;

    if (edge && have_edge_ && since_edge_ < kMinEdgeGap) {
      edge = false;  // glitch
    }

    if (edge) {
      const uint32_t raw = since_raw_;
      since_raw_ = 0;
      if (have_edge_ && since_edge_ < kMaxInterval) {
        if (!AcceptInterval(static_cast<float>(since_edge_),
                            static_cast<float>(raw))) {
          edge = false;  // far too soon: noise, ignored entirely
        }
      } else {
        period_ = 0.0f;  // first edge, or the clock was stopped for a long time
        have_candidate_ = false;
      }
    }

    if (edge) {
      have_edge_ = true;
      since_edge_ = 0;
      ++count_;
      if (count_ >= divide_) {
        count_ = 0;
        step = true;
      }
      next_sub_ = 1;
    } else if (multiply_ > 1 && next_sub_ < multiply_ && period_ > 0.0f &&
               static_cast<float>(since_edge_) >=
                   static_cast<float>(next_sub_) * period_ /
                       static_cast<float>(multiply_)) {
      step = true;
      ++next_sub_;
    }
    return step;
  }

 private:
  static const uint32_t kMinEdgeGap = 8;
  static const uint32_t kMaxInterval = 5 * kSampleRate;  // 5 s
  static const int kAgreeingEdges = 8;

  // Decide whether an edge is real. `interval` is the time since the last
  // accepted edge, `raw` the time since the last edge of any kind. If the edge
  // is real, update the measured period and return true.
  bool AcceptInterval(float interval, float raw) {
    if (period_ <= 0.0f) {
      period_ = interval;
      return true;
    }
    if (interval < 0.25f * period_ || raw < 0.1f * period_) {
      // Much faster than the established clock, or part of a burst. Real only
      // if several edges in a row come at about the same new, shorter interval.
      if (reject_run_ > 0) {
        const float ref = static_cast<float>(reject_interval_);
        float diff = raw - ref;
        if (diff < 0.0f) diff = -diff;
        if (diff < 0.15f * ref && raw >= static_cast<float>(kMinEdgeGap)) {
          ++reject_run_;
        } else {
          reject_run_ = 1;
        }
      } else {
        reject_run_ = 1;
      }
      reject_interval_ = static_cast<uint32_t>(raw);
      if (reject_run_ >= kAgreeingEdges) {
        period_ = raw;
        reject_run_ = 0;
        have_candidate_ = false;
        return true;
      }
      return false;
    }
    reject_run_ = 0;
    float diff = interval - period_;
    if (diff < 0.0f) diff = -diff;
    if (diff > 0.25f * period_) {
      // A different tempo, or a stray edge. The edge itself plays, but the
      // tempo only changes once a second interval agrees with this one.
      float cdiff = interval - candidate_;
      if (cdiff < 0.0f) cdiff = -cdiff;
      if (have_candidate_ && cdiff < 0.15f * candidate_) {
        period_ = interval;
        have_candidate_ = false;
      } else {
        candidate_ = interval;
        have_candidate_ = true;
      }
    } else {
      have_candidate_ = false;
      period_ = 0.5f * period_ + 0.5f * interval;
    }
    return true;
  }

  int divide_;
  int multiply_;
  int count_;
  int next_sub_;
  float period_;
  uint32_t since_edge_;
  uint32_t since_raw_;
  float candidate_;
  bool have_candidate_;
  uint32_t reject_interval_;
  int reject_run_;
  bool have_edge_;
};

}  // namespace euclid
}  // namespace marbles

#endif  // MARBLES_EUCLID_RATIO_CLOCK_H_
