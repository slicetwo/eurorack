// Not a test to run: a translation unit that uses the firmware-side engine
// code. The makefile compiles it and checks that the result does not call any
// standard math library function, because the module's firmware is linked
// without that library.

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/fill_cv.h"
#include "marbles/euclid/flash_probe.h"
#include "marbles/euclid/led_pwm.h"
#include "marbles/euclid/length_control.h"
#include "marbles/euclid/mode_button.h"
#include "marbles/euclid/pass_through.h"
#include "marbles/euclid/rng.h"
#include "marbles/euclid/settings_record.h"
#include "marbles/euclid/settings_saver.h"
#include "marbles/euclid/storage_led.h"
#include "marbles/euclid/reset_gesture.h"
#include "marbles/euclid/settings_store.h"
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
  static LengthControl length;
  static ModeButton mode_button;
  static PassThrough pass;
  const LengthOutput lo = length.Update(knob, n & 1, n & 2);
  acc_extra += lo.bpm + static_cast<float>(lo.t_ratio + lo.x_ratio);
  float seven[kModeButtonKnobs] = {knob, knob, knob, knob, knob, knob, knob};
  mode_button.Update(n, n & 4, seven);
  clock.set_x_mode(mode_button.mode());
  const uint32_t chance[3] = {kPassAlways, 100, 0};
  acc_extra += static_cast<float>(pass.Process(n & 1, n & 2, true, chance, &rng));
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
