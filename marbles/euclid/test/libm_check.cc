// Not a test to run: a translation unit that uses the firmware-side engine
// code. The makefile compiles it and checks that the result does not call any
// standard math library function, because the module's firmware is linked
// without that library.

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/rng.h"
#include "marbles/euclid/shuffle.h"
#include "marbles/euclid/tap_tempo.h"
#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/gate_length.h"
#include "marbles/euclid/knob_maps.h"
#include "marbles/euclid/stage3_signals.h"

using namespace marbles::euclid;

float libm_check_entry(float knob, uint32_t n) {
  float acc_extra = 0.0f;
  static ClockManager clock;
  static Stage3Signals signals;
  static EuclidChannel channel;
  static GateEngine engine;
  static ControlSurface surface;
  static Rng rng;
  static EuclidChannel channels[kNumChannels];
  surface.Init(channels);
  float knobs[kNumChannels] = {knob, knob, knob, knob, knob, knob};
  bool buttons[kNumButtons] = {false, false, false, false, false, false, false};
  surface.Update(knobs, buttons, n);
  rng.Stir(n);
  static ShuffleSelector selector;
  static TapTempo tap;
  tap.Update(n, false, knobs, true);
  acc_extra += static_cast<float>(selector.Process(knob)) + tap.bpm() +
      static_cast<float>(PermuteBits(static_cast<uint8_t>(n), 3));
  engine.CutAll();
  clock.RestartInternal();
  acc_extra = rng.Float01() + static_cast<float>(surface.page());
  float acc = TempoBpm(knob) + static_cast<float>(RatioIndex(knob, 3));
  clock.set_internal_bpm(acc);
  ClockInputs in = ClockInputs();
  ClockOutputs out;
  for (uint32_t i = 0; i < n; ++i) {
    clock.Process(in, &out);
    acc += static_cast<float>(signals.Next());
    if (channel.Tick(out.step_index[0], 0)) {
      engine.Fire(0, ComputeGateLength(static_cast<uint32_t>(out.interval[0]), 50, 20, knob));
    }
    acc += static_cast<float>(engine.Process());
  }
  return acc + acc_extra;
}
