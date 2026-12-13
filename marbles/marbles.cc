// Copyright 2015 Emilie Gillet.
// 
// Author: Emilie Gillet (emilie.o.gillet@gmail.com)
// 
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
// 
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
// 
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
// 
// See http://creativecommons.org/licenses/MIT/ for more information.

#include <stm32f4xx_conf.h>

#include "marbles/drivers/clock_inputs.h"
#include "marbles/drivers/dac.h"
#include "marbles/drivers/debug_pin.h"
#include "marbles/drivers/debug_port.h"
#include "marbles/drivers/gate_outputs.h"
#include "marbles/drivers/rng.h"
#include "marbles/drivers/system.h"

#include "marbles/ramp/ramp_extractor.h"
#include "marbles/random/random_generator.h"
#include "marbles/random/random_stream.h"
#include "marbles/random/t_generator.h"
#include "marbles/random/x_y_generator.h"

#include "marbles/euclid/clock_manager.h"
#include "marbles/euclid/control_surface.h"
#include "marbles/euclid/rng.h"
#include "marbles/euclid/shuffle.h"
#include "marbles/euclid/fill_cv.h"
#include "marbles/euclid/flash_probe.h"
#include "marbles/euclid/length_control.h"
#include "marbles/euclid/mode_button.h"
#include "marbles/euclid/pass_through.h"
#include "marbles/euclid/reset_gesture.h"
#include "marbles/euclid/settings_record.h"
#include "marbles/euclid/settings_saver.h"
#include "marbles/euclid/settings_store.h"
#include "marbles/euclid/storage_led.h"
#include "marbles/euclid/tap_tempo.h"
#include "marbles/euclid/stage_config.h"
#include "marbles/euclid/euclid_channel.h"
#include "marbles/euclid/gate_engine.h"
#include "marbles/euclid/knob_maps.h"
#include "marbles/euclid/stage3_signals.h"

#include "marbles/clock_self_patching_detector.h"
#include "marbles/cv_reader.h"
#include "marbles/io_buffer.h"
#include "marbles/note_filter.h"
#include "marbles/resources.h"
#include "marbles/scale_recorder.h"
#include "marbles/settings.h"
#include "marbles/ui.h"

#include "stmlib/dsp/dsp.h"
#include "stmlib/dsp/hysteresis_quantizer.h"
#include "stmlib/dsp/units.h"

// Test builds. Choose at most one; with neither, the original behaviour is
// unchanged.
//   EUCLID_STAGE3: fixed test pattern on all seven outputs, internal clock.
//   EUCLID_STAGE4: the same patterns, driven by the real clock system
//                  (T and X clock inputs, internal clock, ratios).
//   EUCLID_STAGE5: the stage 4 clock system plus the control surface.
// #define EUCLID_STAGE3 1
// (The stage is chosen in marbles/euclid/stage_config.h.)

#define PROFILE_INTERRUPT 0
#define PROFILE_RENDER 0

using namespace marbles;
using namespace std;
using namespace stmlib;

const bool test_adc_noise = false;

const int kSampleRate = 32000;
const int kGateDelay = 2;

ClockInputs clock_inputs;
ClockSelfPatchingDetector self_patching_detector[kNumGateOutputs];
CvReader cv_reader;
Dac dac;
DebugPort debug_port;
GateOutputs gate_outputs;
HysteresisQuantizer2 deja_vu_length_quantizer;
IOBuffer io_buffer;
NoteFilter note_filter;
Rng rng;
ScaleRecorder scale_recorder;
Settings settings;
Ui ui;

RandomGenerator random_generator;
RandomStream random_stream;
TGenerator t_generator;
XYGenerator xy_generator;

// Default interrupt handlers.
extern "C" {

int __errno;

void NMI_Handler() { }
void HardFault_Handler() { while (1); }
void MemManage_Handler() { while (1); }
void BusFault_Handler() { while (1); }
void UsageFault_Handler() { while (1); }
void SVC_Handler() { }
void DebugMon_Handler() { }
void PendSV_Handler() { }

void SysTick_Handler() {
  IWDG_ReloadCounter();
  ui.Poll();
  if (settings.freshly_baked()) {
    if (debug_port.readable()) {
      uint8_t command = debug_port.Read();
      uint8_t response = ui.HandleFactoryTestingRequest(command);
      debug_port.Write(response);
    }
  }
}

}

IOBuffer::Slice FillBuffer(size_t size) {
  if (PROFILE_INTERRUPT) {
    TIC;
  }
  IOBuffer::Slice s = io_buffer.NextSlice(size);
  
  gate_outputs.Write(s);
  clock_inputs.Read(s, size);

  if (io_buffer.new_block()) {
    cv_reader.Copy(&s.block->adc_value[0]);
    clock_inputs.ReadNormalization(s.block);
  }

  if (rng.readable()) {
    random_stream.Write(rng.data());
  }

  if (PROFILE_INTERRUPT) {
    TOC;
  }
  
  return s;
}

inline uint16_t DacCode(int index, float voltage) {
  CONSTRAIN(voltage, -5.0f, 5.0f);
  const float scale = settings.calibration_data().dac_scale[index];
  const float offset = settings.calibration_data().dac_offset[index];
  return ClipU16(static_cast<int32_t>(voltage * scale + offset));
}

void ProcessTest(IOBuffer::Block* block, size_t size) {
  float parameters[kNumParameters];
  GateFlags hidden_gates[kNumParameters];
  static float phase;
  cv_reader.Process(false, &block->adc_value[0], parameters, hidden_gates);
  for (size_t i = 0; i < size; ++i) {
    phase += 100.0f / static_cast<float>(kSampleRate);
    if (phase >= 1.0f) {
      phase -= 1.0f;
    }
    block->cv_output[0][i] = DacCode(
        0, 4.0 * Interpolate(lut_sine, phase, 256.0f));
    block->cv_output[1][i] = DacCode(
        1, -8.0f * phase + 4.0f);
    block->cv_output[2][i] = DacCode(
        2, (phase < 0.5f ? phase : 1.0f - phase) * 16.0f - 4.0f);
    block->cv_output[3][i] = DacCode(
        3, phase < 0.5f ? -4.0f : 4.0f);

    for (int j = 0; j < 4; ++j) {
      uint16_t dac_code = ui.output_test_forced_dac_code(j);
      if (dac_code) {
        block->cv_output[j][i] = dac_code;
      }
    }
    
    block->gate_output[0][i] = block->input_patched[0]
        ? block->input[0][i]
        : phase < 0.2f;
    block->gate_output[1][i] = phase < 0.5f;
    block->gate_output[2][i] = block->input_patched[1]
        ? block->input[1][i]
        : phase < 0.8f;
  }
}

Ratio y_divider_ratios[] = {
  { 1, 64 },
  { 1, 48 },
  { 1, 32 },
  { 1, 24 },
  { 1, 16 },
  { 1, 12 },
  { 1, 8 },
  { 1, 6 },
  { 1, 4 },
  { 1, 3 },
  { 1, 2 },
  { 1, 1 },
};

int loop_length[] = {
  1,
  2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
  3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
  4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4,
  5, 5, 5, 5,
  6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
  7, 7,
  8, 8, 8, 8, 8, 8, 8, 8, 8,
  10, 10, 10,
  12, 12, 12, 12, 12, 12, 12,
  14, 14,
  16
};
GateFlags hidden_gates[kNumParameters];
float parameters[kNumParameters];
float ramp_buffer[kBlockSize * 4];
bool gates[kBlockSize * 2];
float voltages[kBlockSize * 4];
Ramps ramps;
GroupSettings x, y;
bool gate_delay_tail[kNumGateOutputs][kGateDelay];

float SineOscillator(float voltage) {
  static float phase = 0.0f;
  CONSTRAIN(voltage, -5.0f, 5.0f);
  float frequency = stmlib::SemitonesToRatio(voltage * 12.0f) * 220.0f / kSampleRate;
  phase += frequency;
  if (phase >= 1.0f) {
    phase -= 1.0f;
  }
  return 5.0f * Interpolate(lut_sine, phase, 256.0f);
}

void Process(IOBuffer::Block* block, size_t size) {
  if (PROFILE_RENDER) {
    TIC;
  }

  // Filter CV values (3.5%)
  cv_reader.Process(
      settings.explicit_reset(),
      &block->adc_value[0],
      parameters,
      hidden_gates);
  
  float deja_vu = parameters[ADC_CHANNEL_DEJA_VU_AMOUNT];
  
  //  Deadband near 12 o'clock for the deja vu parameter.
  const float d = fabsf(deja_vu - 0.5f);
  if (d > 0.03f) {
    ui.set_deja_vu_lock(false);
  } else if (d < 0.02f) {
    ui.set_deja_vu_lock(true);
  }
  if (deja_vu < 0.47f) {
    deja_vu *= 1.06382978723f;
  } else if (deja_vu > 0.53f) {
    deja_vu = 0.5f + (deja_vu - 0.53f) * 1.06382978723f;
  } else {
    deja_vu = 0.5f;
  }
  
  GateFlags* t_clock = block->input[0];
  GateFlags* xy_clock = block->input[1];
  
  // Determine the clock source for the XY section (2%)
  ClockSource xy_clock_source = CLOCK_SOURCE_INTERNAL_T1_T2_T3;
  if (block->input_patched[1]) {
    xy_clock_source = CLOCK_SOURCE_EXTERNAL;
    size_t best_score = 8;
    for (size_t i = 0; i < kNumGateOutputs; ++i) {
      size_t score = self_patching_detector[i].Process(block, size);
      if (score >= best_score) {
        xy_clock_source = ClockSource(CLOCK_SOURCE_INTERNAL_T1 + i);
        best_score = score;
      }
    }
  }
  
  // Generate gates for T-section (16%).
  ramps.master = &ramp_buffer[0];
  ramps.external = &ramp_buffer[kBlockSize];
  ramps.slave[0] = &ramp_buffer[kBlockSize * 2];
  ramps.slave[1] = &ramp_buffer[kBlockSize * 3];
  
  const State& state = settings.state();
  int deja_vu_length = deja_vu_length_quantizer.Lookup(
      loop_length,
      parameters[ADC_CHANNEL_DEJA_VU_LENGTH]);
  
  bool t_section_reset = settings.explicit_reset() && \
      hidden_gates[ADC_CHANNEL_T_JITTER] & GATE_FLAG_RISING;
  
  t_generator.set_model(TGeneratorModel(state.t_model));
  t_generator.set_range(TGeneratorRange(state.t_range));
  t_generator.set_rate(parameters[ADC_CHANNEL_T_RATE]);
  t_generator.set_bias(parameters[ADC_CHANNEL_T_BIAS]);
  t_generator.set_jitter(parameters[ADC_CHANNEL_T_JITTER]);
  t_generator.set_deja_vu(
      state.t_deja_vu == DEJA_VU_LOCKED
          ? 0.5f
          : (state.t_deja_vu == DEJA_VU_ON ? deja_vu : 0.0f));
  t_generator.set_length(deja_vu_length);
  t_generator.set_pulse_width_mean(float(state.t_pulse_width_mean) / 256.0f);
  t_generator.set_pulse_width_std(float(state.t_pulse_width_std) / 256.0f);
  t_generator.Process(
      block->input_patched[0],
      &t_section_reset,
      t_clock,
      ramps,
      gates,
      size);

  // Generate voltages for X-section (40%).
  float note_cv_1 = cv_reader.channel(ADC_CHANNEL_X_SPREAD).scaled_raw_cv();
  float note_cv_2 = cv_reader.channel(ADC_CHANNEL_X_SPREAD_2).scaled_raw_cv();
  float note_cv = 0.5f * (note_cv_1 + note_cv_2);
  float u = note_filter.Process(0.5f * (note_cv + 1.0f));
  
  if (test_adc_noise) {
    static float note_lp = 0.0f;
    float note = note_cv_1;
    ONE_POLE(note_lp, note, 0.0001f);
    float cents = (note - note_lp) * 1200.0f * 5.0f;
    fill(&voltages[0], &voltages[4 * size], cents);
  } else if (ui.recording_scale()) {
    float voltage = (u - 0.5f) * 10.0f;
    for (size_t i = 0; i < size; ++i) {
      GateFlags gate = block->input_patched[1]
          ? block->input[1][i]
          : GATE_FLAG_LOW;
      if (gate & GATE_FLAG_RISING) {
        scale_recorder.NewNote(voltage);
      }
      if (gate & GATE_FLAG_HIGH) {
        scale_recorder.UpdateVoltage(voltage);
      }
      if (gate & GATE_FLAG_FALLING) {
        scale_recorder.AcceptNote();
      }
    }
    fill(&voltages[0], &voltages[4 * size], voltage);
  } else {
    x.control_mode = ControlMode(state.x_control_mode);
    x.voltage_range = VoltageRange(state.x_range % 3);
    x.register_mode = state.x_register_mode;
    x.register_value = u;
    cv_reader.set_attenuverter(
        ADC_CHANNEL_X_SPREAD, state.x_register_mode ? 0.5f : 1.0f);
  
    x.spread = parameters[ADC_CHANNEL_X_SPREAD];
    x.bias = parameters[ADC_CHANNEL_X_BIAS];
    x.steps = parameters[ADC_CHANNEL_X_STEPS];
    x.deja_vu = state.x_deja_vu == DEJA_VU_LOCKED
        ? 0.5f
        : (state.x_deja_vu == DEJA_VU_ON ? deja_vu : 0.0f);
    x.length = deja_vu_length;
    x.ratio.p = 1;
    x.ratio.q = 1;
  
    y.control_mode = CONTROL_MODE_IDENTICAL;
    y.voltage_range = VoltageRange(state.y_range);
    y.register_mode = false;
    y.register_value = 0.0f;
    y.spread = float(state.y_spread) / 256.0f;
    y.bias = float(state.y_bias) / 256.0f;
    y.steps = float(state.y_steps) / 256.0f;
    y.deja_vu = 0.0f;
    y.length = 1;
    y.ratio = y_divider_ratios[
        static_cast<uint16_t>(state.y_divider) * 12 >> 8];
    
    if (settings.dirty_scale_index() != -1) {
      int i = settings.dirty_scale_index();
      xy_generator.LoadScale(i, settings.persistent_data().scale[i]);
      settings.set_dirty_scale_index(-1);
    }
    
    y.scale_index = x.scale_index = state.x_scale;
    
    bool x_section_reset = settings.explicit_reset() && \
        hidden_gates[ADC_CHANNEL_X_STEPS] & GATE_FLAG_RISING;
    if (xy_clock_source != CLOCK_SOURCE_EXTERNAL) {
      x_section_reset |= t_section_reset;
    }

    xy_generator.Process(
        xy_clock_source,
        x,
        y,
        &x_section_reset,
        xy_clock,
        ramps,
        voltages,
        size);
  }
  
  const float* v = voltages;
  const bool* g = gates;
  for (size_t i = 0; i < size; ++i) {
    //block->cv_output[1][i] = DacCode(1, SineOscillator(*v++));
    block->cv_output[1][i] = DacCode(1, *v++);
    block->cv_output[2][i] = DacCode(2, *v++);
    block->cv_output[3][i] = DacCode(3, *v++);
    block->cv_output[0][i] = DacCode(0, *v++);
    block->gate_output[0][i + kGateDelay] = *g++;
    block->gate_output[1][i + kGateDelay] = ramps.master[i] < 0.5f;
    block->gate_output[2][i + kGateDelay] = *g++;
  }
  
  for (size_t i = 0; i < kNumGateOutputs; ++i) {
    for (size_t j = 0; j < kGateDelay; ++j) {
      block->gate_output[i][j] = gate_delay_tail[i][j];
      gate_delay_tail[i][j] = block->gate_output[i][size + j];
    }
  }
  
  if (PROFILE_RENDER) {
    TOC;
  }
}

#ifdef EUCLID_STAGE3
euclid::Stage3Signals stage3_signals;
bool stage3_ready = false;

// Stage 3 proof-of-life: all seven outputs carry the fixed test pattern from
// euclid/stage3_signals.h. T1 to T3 use the gate outputs (with the same
// 2-sample delay the original uses so they line up with the DAC outputs).
// X1 to X3 and Y are driven through the DAC at 0 V (low) and +5 V (high).
void ProcessStage3(IOBuffer::Block* block, size_t size) {
  float stage3_parameters[kNumParameters];
  GateFlags stage3_hidden_gates[kNumParameters];
  // Keep the CV reader running so the user interface stays consistent.
  cv_reader.Process(
      false, &block->adc_value[0], stage3_parameters, stage3_hidden_gates);

  if (!stage3_ready) {
    stage3_signals.Init();
    stage3_ready = true;
  }

  for (size_t i = 0; i < size; ++i) {
    const uint8_t bits = stage3_signals.Next();
    block->gate_output[0][i + kGateDelay] = (bits & 0x01) != 0;
    block->gate_output[1][i + kGateDelay] = (bits & 0x02) != 0;
    block->gate_output[2][i + kGateDelay] = (bits & 0x04) != 0;
    block->cv_output[0][i] = DacCode(0, (bits & 0x08) ? 5.0f : 0.0f);
    block->cv_output[1][i] = DacCode(1, (bits & 0x10) ? 5.0f : 0.0f);
    block->cv_output[2][i] = DacCode(2, (bits & 0x20) ? 5.0f : 0.0f);
    block->cv_output[3][i] = DacCode(3, (bits & 0x40) ? 5.0f : 0.0f);
  }

  for (size_t i = 0; i < kNumGateOutputs; ++i) {
    for (size_t j = 0; j < kGateDelay; ++j) {
      block->gate_output[i][j] = gate_delay_tail[i][j];
      gate_delay_tail[i][j] = block->gate_output[i][size + j];
    }
  }
}
#endif  // EUCLID_STAGE3

#ifdef EUCLID_STAGE4
// Stage 4: the clock system. Channels 1 to 6 play fixed patterns (8 steps, 1 to
// 6 hits). The T group (channels 1 to 3) and the X group (channels 4 to 6) get
// their steps from euclid::ClockManager:
//   * nothing patched: internal clock, tempo from the LENGTH knob
//     (30 to 300 BPM, 135 at centre)
//   * T clock patched: both groups follow it; the LENGTH knob sets the T
//     group's ratio (/16 to x4)
//   * T and X clocks patched: T group follows T, X group follows X
// Y is the input clock (or the internal clock when T is empty).
euclid::ClockManager stage4_clock;
euclid::EuclidChannel stage4_channels[euclid::kNumChannels];
euclid::GateEngine stage4_engine;
bool stage4_ready = false;
int stage4_ratio = euclid::kUnityRatio;
bool stage4_tempo_active = true;
bool stage4_previous_t_patched = false;
float stage4_anchor = 0.0f;
float stage4_applied_knob = -1.0f;

void ProcessStage4(IOBuffer::Block* block, size_t size) {
  float stage4_parameters[kNumParameters];
  GateFlags stage4_hidden_gates[kNumParameters];
  cv_reader.Process(
      false, &block->adc_value[0], stage4_parameters, stage4_hidden_gates);

  if (!stage4_ready) {
    stage4_clock.Init();
    stage4_engine.Init();
    for (int c = 0; c < euclid::kNumChannels; ++c) {
      stage4_channels[c].Init();
      stage4_channels[c].SetSteps(8);
      stage4_channels[c].SetHits(c + 1);
      stage4_channels[c].SetRotation(0);
    }
    stage4_clock.set_internal_bpm(euclid::kCentreBpm);
    stage4_ready = true;
  }

  // The LENGTH knob, once per block.
  const bool t_patched = block->input_patched[0];
  const float knob = cv_reader.channel(ADC_CHANNEL_DEJA_VU_LENGTH).unscaled_pot();
  if (t_patched) {
    stage4_ratio = euclid::RatioIndex(knob, stage4_ratio);
    stage4_clock.set_ratio(euclid::GROUP_T, stage4_ratio);
  } else {
    if (stage4_previous_t_patched) {
      // A clock was just unplugged: keep its tempo until the knob is moved.
      stage4_tempo_active = false;
      stage4_anchor = knob;
    }
    if (!stage4_tempo_active && fabsf(knob - stage4_anchor) > 0.03f) {
      stage4_tempo_active = true;
      stage4_ratio = euclid::kUnityRatio;
      stage4_clock.set_ratio(euclid::GROUP_T, stage4_ratio);
      stage4_applied_knob = -1.0f;
    }
    if (stage4_tempo_active && fabsf(knob - stage4_applied_knob) > 0.002f) {
      stage4_applied_knob = knob;
      stage4_clock.set_internal_bpm(euclid::TempoBpm(knob));
    }
  }
  stage4_previous_t_patched = t_patched;

  for (size_t i = 0; i < size; ++i) {
    euclid::ClockInputs in;
    in.t_edge = (block->input[0][i] & GATE_FLAG_RISING) != 0;
    in.t_high = (block->input[0][i] & GATE_FLAG_HIGH) != 0;
    in.x_edge = (block->input[1][i] & GATE_FLAG_RISING) != 0;
    in.x_high = (block->input[1][i] & GATE_FLAG_HIGH) != 0;
    in.t_patched = block->input_patched[0];
    in.x_patched = block->input_patched[1];

    euclid::ClockOutputs clock;
    stage4_clock.Process(in, &clock);

    for (int g = 0; g < euclid::kNumGroups; ++g) {
      if (!clock.step[g]) continue;
      const uint32_t length = euclid::ComputeGateLength(
          static_cast<uint32_t>(clock.interval[g]), 50, 0, 0.0f);
      for (int c = g * 3; c < g * 3 + 3; ++c) {
        if (stage4_channels[c].Tick(clock.step_index[g], 0)) {
          stage4_engine.Fire(c, length);
        }
      }
    }
    const uint8_t bits = stage4_engine.Process();

    block->gate_output[0][i + kGateDelay] = (bits & 0x01) != 0;
    block->gate_output[1][i + kGateDelay] = (bits & 0x02) != 0;
    block->gate_output[2][i + kGateDelay] = (bits & 0x04) != 0;
    // Output layout: Four, Five, Six on the three DAC jacks next to the T
    // jacks, and the master clock on the last DAC jack.
    block->cv_output[0][i] = DacCode(0, (bits & 0x08) ? 5.0f : 0.0f);
    block->cv_output[1][i] = DacCode(1, (bits & 0x10) ? 5.0f : 0.0f);
    block->cv_output[2][i] = DacCode(2, (bits & 0x20) ? 5.0f : 0.0f);
    block->cv_output[3][i] = DacCode(3, clock.master_high ? 5.0f : 0.0f);
  }

  for (size_t i = 0; i < kNumGateOutputs; ++i) {
    for (size_t j = 0; j < kGateDelay; ++j) {
      block->gate_output[i][j] = gate_delay_tail[i][j];
      gate_delay_tail[i][j] = block->gate_output[i][size + j];
    }
  }
}
#endif  // EUCLID_STAGE4

#ifdef EUCLID_STAGE5
// Stage 5: the clock system of stage 4, with the control surface on top.
//   * Channel knobs set hits; hold a modifier button to set another setting of
//     that channel (steps, rotation, gate length, random gate length,
//     probability). See marbles/euclid/control_surface.h.
//   * Every channel starts with 16 steps and no hits.
//   * The LENGTH knob sets the tempo, or the T clock ratio when T is patched.
//   * Tap I: cycles the X clock mode (green: X clocks the X channels,
//     yellow: X passes through with probability, red: X resets both groups).
//     Hold I and turn LENGTH: the X group clock ratio.
//   * Fill CV: each channel's CV jack adds to that channel's hits (+5 V adds up
//     to the step count). Hold I and turn a channel knob: that channel's CV
//     depth (0 to 100 percent).
//   * The DEJA VU knob and its CV shuffle which jack each pattern plays on.
//   * EXT is tap tempo (while no T clock is patched).
euclid::ClockManager stage5_clock;
euclid::EuclidChannel stage5_channels[euclid::kNumChannels];
euclid::GateEngine stage5_engine;
euclid::ControlSurface stage5_surface;
euclid::Rng stage5_rng;
euclid::ShuffleSelector stage5_selector;
euclid::TapTempo stage5_tap;
int stage5_shuffle = 0;  // position in use
bool stage5_ready = false;
euclid::LengthControl stage5_length;
euclid::ModeButton stage5_mode;
euclid::PassThrough stage5_pass;
euclid::FillCv stage5_fill[euclid::kNumChannels];
bool stage5_pass_was_on = false;
// Stage 11: hold the t DEJA VU and X DEJA VU buttons together for 5 seconds
// to put every saved setting back to stock.
euclid::ResetGesture stage5_reset;

// Stage 9b: settings storage (marbles/euclid/settings_store.h). The settings
// live in flash sector 11, the last 128 KB sector of the 1 MB chip. Nothing
// else is ever written, and the calibration sector is never touched.
extern "C" char _etext, _sdata, _edata;

struct Stage5Flash {
  static uint32_t Address(uint32_t word) {
    return euclid::kStorageSectorStart + 4 * word;
  }
  uint32_t Read(uint32_t word) const {
    return *reinterpret_cast<const volatile uint32_t*>(Address(word));
  }
  static void ClearFlags() {
    FLASH_ClearFlag(
        FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
        FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  }
  // Reads must see what was just written or erased, not an old cached copy.
  static void ResetDataCache() {
    FLASH_DataCacheCmd(DISABLE);
    FLASH_DataCacheReset();
    FLASH_DataCacheCmd(ENABLE);
  }
  bool Program(uint32_t word, uint32_t value) {
    FLASH_Unlock();
    ClearFlags();
    const FLASH_Status status = FLASH_ProgramWord(Address(word), value);
    FLASH_Lock();
    ResetDataCache();
    return status == FLASH_COMPLETE;
  }
  // Slow (a second or two). Only called at power-up, from Init().
  bool EraseAll() {
    IWDG_ReloadCounter();
    FLASH_Unlock();
    ClearFlags();
    const FLASH_Status status = FLASH_EraseSector(11 * 8, VoltageRange_3);
    FLASH_Lock();
    ResetDataCache();
    IWDG_ReloadCounter();
    return status == FLASH_COMPLETE;
  }
};

typedef euclid::SettingsStore<Stage5Flash> Stage5Store;
Stage5Flash stage5_flash;
Stage5Store stage5_store;
euclid::SettingsSaver<Stage5Store> stage5_saver;
euclid::BootStorage stage5_boot = euclid::BOOT_NO_ROOM;
uint32_t stage5_boot_ms = 0;
uint32_t stage5_last_save_ms = 0;
bool stage5_saved_once = false;

// Runs once at power-up from Init(), before the audio starts.
void Stage5StorageInit() {
  IWDG_ReloadCounter();
  const uint32_t flash_kb =
      *reinterpret_cast<const volatile uint16_t*>(euclid::kFlashSizeRegister);
  const uint32_t image_end = static_cast<uint32_t>(
      reinterpret_cast<uintptr_t>(&_etext) +
      (reinterpret_cast<uintptr_t>(&_edata) - reinterpret_cast<uintptr_t>(&_sdata)));
  const bool has_room =
      flash_kb >= euclid::kStorageNeededFlashKb &&
      image_end <= euclid::kStorageSectorStart;
  if (has_room) {
    stage5_store.Init(&stage5_flash);
  } else {
    stage5_store.InitDisabled();
  }
  stage5_boot = euclid::BootStorageOf(stage5_store.status(), has_room);
}

// The six channel knobs, in channel order: T1, T2, T3, X1, X2, X3.
const int stage5_knob_channel[euclid::kNumChannels] = {
  ADC_CHANNEL_T_RATE,
  ADC_CHANNEL_T_BIAS,
  ADC_CHANNEL_T_JITTER,
  ADC_CHANNEL_X_SPREAD,
  ADC_CHANNEL_X_BIAS,
  ADC_CHANNEL_X_STEPS,
};

// The CV jack that feeds each channel's fill. The panel lays them out as
// One, Two, Five, Six on the upper row and Three, Four on the next, so the
// jacks are no longer in channel order: channel 1 reads the jack that sits
// beside the T2 knob, channel 2 the T3 jack, channel 3 the T1 jack, and
// channels 5 and 6 swap.
const int stage5_fill_jack[euclid::kNumChannels] = {
  ADC_CHANNEL_T_BIAS,
  ADC_CHANNEL_T_JITTER,
  ADC_CHANNEL_T_RATE,
  ADC_CHANNEL_X_SPREAD,
  ADC_CHANNEL_X_STEPS,
  ADC_CHANNEL_X_BIAS,
};

void ProcessStage5(IOBuffer::Block* block, size_t size) {
  float stage5_parameters[kNumParameters];
  GateFlags stage5_hidden_gates[kNumParameters];
  cv_reader.Process(
      false, &block->adc_value[0], stage5_parameters, stage5_hidden_gates);

  if (!stage5_ready) {
    stage5_clock.Init();
    stage5_engine.Init();
    for (int c = 0; c < euclid::kNumChannels; ++c) {
      stage5_channels[c].Init();
    }
    stage5_surface.Init(stage5_channels);
    stage5_selector.Init();
    stage5_tap.Init();
    stage5_length.Init();
    stage5_mode.Init();
    stage5_pass.Init();
    stage5_reset.Init();
    for (int c = 0; c < euclid::kNumChannels; ++c) stage5_fill[c].Init();
    stage5_shuffle = 0;
    stage5_clock.set_internal_bpm(euclid::StepsPerMinute(euclid::kCentreBpm));
    // Saved settings (loaded in Init): the knobs stay locked until they reach
    // the saved values.
    stage5_boot_ms = ui.euclid_milliseconds();
    if (stage5_store.have_saved()) {
      const euclid::SavedSettings& saved = stage5_store.settings();
      stage5_surface.Import(saved);
      stage5_mode.set_mode(saved.x_mode);
      stage5_clock.set_x_mode(stage5_mode.mode());
      stage5_length.SetXRatio(saved.x_ratio);
      stage5_clock.set_ratio(euclid::GROUP_X, stage5_length.x_ratio());
    }
    stage5_saver.Init(&stage5_store, stage5_store.settings());
    stage5_ready = true;
  }

  // Knobs and buttons, once per block.
  float knobs[euclid::kNumChannels];
  uint32_t noise = 0;
  for (int c = 0; c < euclid::kNumChannels; ++c) {
    knobs[c] = cv_reader.channel(stage5_knob_channel[c]).unscaled_pot();
    noise += static_cast<uint32_t>(knobs[c] * 65535.0f);
  }
  stage5_rng.Stir(noise);
  bool buttons[euclid::kNumButtons];
  for (int b = 0; b < euclid::kNumButtons; ++b) {
    buttons[b] = ui.euclid_pressed(b);
  }
  stage5_surface.Update(knobs, buttons, ui.euclid_milliseconds());

  // The reset gesture (the surface has frozen the knobs while both buttons are
  // held). At 5 seconds: every setting goes back to stock, the X clock to the
  // independent mode and the X ratio to x1. The saver stores the result a few
  // seconds later like any other change.
  stage5_reset.Update(
      ui.euclid_milliseconds(),
      buttons[euclid::BUTTON_STEPS], buttons[euclid::BUTTON_ROTATION]);
  if (stage5_reset.fired()) {
    stage5_surface.ResetToStock(knobs);
    if (stage5_mode.mode() != euclid::X_MODE_INDEPENDENT) {
      stage5_mode.set_mode(euclid::X_MODE_INDEPENDENT);
      stage5_clock.set_x_mode(euclid::X_MODE_INDEPENDENT);
      stage5_engine.CutAll();
      stage5_pass.CutAll();
    }
    stage5_length.SetXRatio(euclid::kUnityRatio);
    stage5_clock.set_ratio(euclid::GROUP_X, euclid::kUnityRatio);
  }

  // Fill CV: the calibrated CV of each channel's jack, with +-5 V as +-1. (The
  // T RATE jack is scaled by the reader to 12 per volt, so +-60.)
  for (int c = 0; c < euclid::kNumChannels; ++c) {
    float cv = cv_reader.channel(stage5_fill_jack[c]).cv();
    if (stage5_fill_jack[c] == ADC_CHANNEL_T_RATE) cv *= (1.0f / 60.0f);
    stage5_surface.SetFillOffset(
        c,
        stage5_fill[c].Process(
            cv,
            stage5_surface.fill_depth(c),
            stage5_surface.value(c, euclid::PAGE_STEPS)));
  }
  for (int b = 0; b < euclid::kNumButtons; ++b) {
    ui.euclid_set_led(b, stage5_surface.led(b));
  }

  const bool t_patched = block->input_patched[0];
  const float length_knob =
      cv_reader.channel(ADC_CHANNEL_DEJA_VU_LENGTH).unscaled_pot();

  // Output shuffle: the DEJA VU knob plus its CV (as the original firmware
  // adds them) picks one of six positions. It is applied at the next clock
  // tick, below.
  const int stage5_shuffle_wanted =
      stage5_selector.Process(stage5_parameters[ADC_CHANNEL_DEJA_VU_AMOUNT]);

  // Tap tempo on the EXT button, only while no T clock is patched. A tap sets
  // the internal tempo and lines the beat up with the tap; like an unplugged
  // clock, the tapped tempo stays until the LENGTH knob is moved.
  const uint32_t stage5_ms = ui.euclid_milliseconds();
  stage5_tap.Update(
      stage5_ms, buttons[euclid::BUTTON_EXT], knobs, !t_patched);
  if (stage5_tap.tempo_updated()) {
    stage5_clock.set_internal_bpm(euclid::StepsPerMinute(stage5_tap.bpm()));
    stage5_clock.RestartInternal();
    stage5_length.HoldTempo(length_knob);
  }
  // Tap tempo blinks the EXT LED; otherwise it shows the control surface's
  // hits-pickup brightness (dim when a locked hits knob is far from its value).
  ui.euclid_set_led(
      euclid::BUTTON_EXT,
      stage5_tap.led(stage5_ms) ? euclid::kLedGreen
                                : stage5_surface.led(euclid::BUTTON_EXT));
  // A completed save flashes the EXT LED once.
  if (stage5_saved_once &&
      euclid::SaveBlipShowing(stage5_ms - stage5_last_save_ms)) {
    ui.euclid_set_led(euclid::BUTTON_EXT, euclid::kLedGreen);
  }

  // The I button: a tap cycles the X clock mode. While it is held, the
  // LENGTH knob sets the X group ratio instead of the tempo / T ratio.
  float mode_knobs[euclid::kModeButtonKnobs];
  for (int c = 0; c < euclid::kNumChannels; ++c) mode_knobs[c] = knobs[c];
  mode_knobs[euclid::kNumChannels] = length_knob;
  stage5_mode.Update(stage5_ms, buttons[euclid::BUTTON_I], mode_knobs);
  if (stage5_mode.changed()) {
    stage5_clock.set_x_mode(stage5_mode.mode());
    stage5_engine.CutAll();
    stage5_pass.CutAll();
  }
  // The I LED shows the X clock mode. While I is held and a depth knob is
  // still waiting to catch its value, it shows the pickup colour instead.
  uint32_t stage5_i_led = euclid::kLedGreen;
  switch (stage5_mode.mode()) {
    case euclid::X_MODE_PASS: stage5_i_led = 0xffff00; break;
    case euclid::X_MODE_RESET: stage5_i_led = 0xff0000; break;
    default: break;
  }
  const uint32_t stage5_i_pickup = stage5_surface.led(euclid::BUTTON_I);
  if (stage5_i_pickup != euclid::kLedOff &&
      stage5_i_pickup != euclid::kLedGreen) {
    stage5_i_led = stage5_i_pickup;
  }
  // For the first seconds after power-up the I LED says how storage came up.
  const uint32_t stage5_boot_elapsed = stage5_ms - stage5_boot_ms;
  if (euclid::BootShowing(stage5_boot_elapsed)) {
    stage5_i_led = euclid::BootLed(stage5_boot, stage5_boot_elapsed);
  }
  ui.euclid_set_led(euclid::BUTTON_I, stage5_i_led);

  // The reset gesture's own LEDs: the two DEJA VU buttons blink while the
  // 5 seconds run (steady in the last second); every LED lights when it fires.
  if (stage5_reset.confirming()) {
    for (int b = 0; b < euclid::kNumButtons; ++b) {
      ui.euclid_set_led(b, euclid::kLedGreen);
    }
  } else if (stage5_reset.counting()) {
    const uint32_t stage5_reset_led =
        stage5_reset.CountdownLedOn(stage5_ms) ? euclid::kLedGreen : euclid::kLedOff;
    ui.euclid_set_led(euclid::BUTTON_STEPS, stage5_reset_led);
    ui.euclid_set_led(euclid::BUTTON_ROTATION, stage5_reset_led);
  }

  // The LENGTH knob: internal tempo, the T clock ratio when T is patched, or
  // (with I held) the X group ratio.
  const euclid::LengthOutput stage5_len = stage5_length.Update(
      length_knob, t_patched, stage5_mode.held());
  if (stage5_len.tempo_changed) {
    stage5_clock.set_internal_bpm(euclid::StepsPerMinute(stage5_len.bpm));
  }
  if (stage5_len.t_ratio_changed) {
    stage5_clock.set_ratio(euclid::GROUP_T, stage5_len.t_ratio);
  }
  if (stage5_len.x_ratio_changed) {
    stage5_clock.set_ratio(euclid::GROUP_X, stage5_len.x_ratio);
  }

  // Save the settings a few seconds after the last change, one flash word per
  // block. Nothing is written while nothing changes.
  euclid::SavedSettings stage5_now;
  stage5_surface.Export(&stage5_now);
  stage5_now.x_mode = static_cast<uint8_t>(stage5_mode.mode());
  stage5_now.x_ratio = static_cast<uint8_t>(stage5_length.x_ratio());
  if (stage5_saver.Update(stage5_ms, stage5_now)) {
    stage5_saved_once = true;
    stage5_last_save_ms = stage5_ms;
  }

  // X pass-through mode: the X clock jack is passed to the X channels, each
  // with a chance of hits / steps.
  const bool stage5_pass_on =
      stage5_mode.mode() == euclid::X_MODE_PASS && block->input_patched[1];
  if (stage5_pass_on != stage5_pass_was_on) {
    // Patching or unplugging X in pass mode: end every gate cleanly.
    stage5_engine.CutAll();
    stage5_pass.CutAll();
    stage5_pass_was_on = stage5_pass_on;
  }
  uint32_t stage5_chance[3];
  for (int c = 0; c < 3; ++c) {
    stage5_chance[c] = euclid::PassChance(&stage5_channels[3 + c]);
  }

  for (size_t i = 0; i < size; ++i) {
    euclid::ClockInputs in;
    in.t_edge = (block->input[0][i] & GATE_FLAG_RISING) != 0;
    in.t_high = (block->input[0][i] & GATE_FLAG_HIGH) != 0;
    in.x_edge = (block->input[1][i] & GATE_FLAG_RISING) != 0;
    in.x_high = (block->input[1][i] & GATE_FLAG_HIGH) != 0;
    in.t_patched = block->input_patched[0];
    in.x_patched = block->input_patched[1];

    euclid::ClockOutputs clock;
    stage5_clock.Process(in, &clock);

    // A change of shuffle position happens on a clock tick: every gate ends,
    // every channel then waits out the minimum low gap, so no jack ever sees
    // a gate move onto it half way.
    if ((clock.step[0] || clock.step[1]) &&
        stage5_shuffle != stage5_shuffle_wanted) {
      stage5_engine.CutAll();
      stage5_pass.CutAll();
      stage5_shuffle = stage5_shuffle_wanted;
    }

    for (int g = 0; g < euclid::kNumGroups; ++g) {
      if (!clock.step[g]) continue;
      for (int c = g * 3; c < g * 3 + 3; ++c) {
        if (g == euclid::GROUP_X && stage5_pass_on) continue;
        euclid::EuclidChannel& channel = stage5_channels[c];
        if (channel.Tick(clock.step_index[g], stage5_rng.Next())) {
          const uint32_t length = euclid::ComputeGateLength(
              static_cast<uint32_t>(clock.interval[g]),
              channel.gate_pct(),
              channel.random_pct(),
              stage5_rng.Float01(),
              channel.StepsToNextHit(clock.step_index[g]));
          stage5_engine.Fire(c, length);
        }
      }
    }
    const uint8_t pass_bits = stage5_pass.Process(
        (block->input[1][i] & GATE_FLAG_RISING) != 0,
        (block->input[1][i] & GATE_FLAG_HIGH) != 0,
        stage5_pass_on, stage5_chance, &stage5_rng);
    uint8_t engine_bits = stage5_engine.Process();
    if (stage5_pass_on) {
      // X channels carry the passed-through clock, not the patterns.
      engine_bits = static_cast<uint8_t>((engine_bits & 0x07) |
                                         (pass_bits << 3));
    }
    const uint8_t bits = euclid::PermuteBits(engine_bits, stage5_shuffle);

    block->gate_output[0][i + kGateDelay] = (bits & 0x01) != 0;
    block->gate_output[1][i + kGateDelay] = (bits & 0x02) != 0;
    block->gate_output[2][i + kGateDelay] = (bits & 0x04) != 0;
    // Output layout: Four, Five, Six on the three DAC jacks next to the T
    // jacks, and the master clock on the last DAC jack.
    block->cv_output[0][i] = DacCode(0, (bits & 0x08) ? 5.0f : 0.0f);
    block->cv_output[1][i] = DacCode(1, (bits & 0x10) ? 5.0f : 0.0f);
    block->cv_output[2][i] = DacCode(2, (bits & 0x20) ? 5.0f : 0.0f);
    block->cv_output[3][i] = DacCode(3, clock.master_high ? 5.0f : 0.0f);
  }

  for (size_t i = 0; i < kNumGateOutputs; ++i) {
    for (size_t j = 0; j < kGateDelay; ++j) {
      block->gate_output[i][j] = gate_delay_tail[i][j];
      gate_delay_tail[i][j] = block->gate_output[i][size + j];
    }
  }
}
#endif  // EUCLID_STAGE5

void Init() {
  System sys;
  sys.Init(true);
  settings.Init();
  
  clock_inputs.Init();
  dac.Init(kSampleRate, 1);
  rng.Init();
  note_filter.Init();
  gate_outputs.Init();
  io_buffer.Init();
    
  deja_vu_length_quantizer.Init(
      sizeof(loop_length) / sizeof(int), 0.25f, false);
  cv_reader.Init(settings.mutable_calibration_data());
  scale_recorder.Init();
  ui.Init(&settings, &cv_reader, &scale_recorder, &clock_inputs);
  
  if (settings.freshly_baked()) {
    settings.ProgramOptionBytes();
    if (PROFILE_INTERRUPT || PROFILE_RENDER) {
      DebugPin::Init();
    } else {
      debug_port.Init();
    }
  }
  
  random_generator.Init(1);
  random_stream.Init(&random_generator);
  t_generator.Init(&random_stream, static_cast<float>(kSampleRate));
  xy_generator.Init(&random_stream, static_cast<float>(kSampleRate));

  for (size_t i = 0; i < kNumScales; ++i) {
    xy_generator.LoadScale(i, settings.persistent_data().scale[i]);
  }
  
  for (size_t i = 0; i < kNumGateOutputs; ++i) {
    self_patching_detector[i].Init(i);
  }
  
#if defined(EUCLID_STAGE5)
  Stage5StorageInit();  // may take a second or two if the sector is full
#endif
  sys.StartTimers();
  dac.Start(&FillBuffer);
}

int main(void) {
  Init();
  while (1) {
    ui.DoEvents();
#if defined(EUCLID_STAGE5)
    io_buffer.Process(&ProcessStage5);
#elif defined(EUCLID_STAGE4)
    io_buffer.Process(&ProcessStage4);
#elif defined(EUCLID_STAGE3)
    io_buffer.Process(&ProcessStage3);
#else
    io_buffer.Process(ui.output_test_mode() ? &ProcessTest : &Process);
#endif
  }
}
