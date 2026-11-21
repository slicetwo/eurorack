// Not a test to run: a translation unit that uses the firmware-side engine
// code. The makefile compiles it and checks that the result does not call any
// standard math library function, because the module's firmware is linked
// without that library.

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/gate_length.h"
#include "marbles/euclid/knob_maps.h"
#include "marbles/euclid/stage3_signals.h"

using namespace marbles::euclid;

float libm_check_entry(float knob, uint32_t n) {
  static ClockManager clock;
  static Stage3Signals signals;
  static EuclidChannel channel;
  static GateEngine engine;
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
  return acc;
}
