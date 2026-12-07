// Body command -> four XIAO ESP32-S3 ESC outputs (-1000..+1000 per motor).
// Supports the physical 4-fan centerline blimp layout (Black deck Lift Z,
// Yellow rear tail Yaw, Yellow mid-aft Forward/Brake, White front Capture/Score)
// with 3D bidirectional or 1D unidirectional ESC mapping, asymmetric curved-prop
// scaling, sensorless min-spin floor, zero-crossing dwell, and staggered reversals.
#ifndef DTR_ACTUATOR_HAL_H
#define DTR_ACTUATOR_HAL_H

#include <math.h>
#include <stdint.h>

#include "dtr_auto_guidance.h"
#include "dtr_config.h"

namespace dtr {

struct MotorOutputs {
  // Signed milli-throttle: -1000..+1000 (0 = neutral/stopped).
  // Unidirectional channels only emit 0..1000.
  int16_t m[kMotorCount] = {0, 0, 0, 0};
  bool zero() const { return !m[0] && !m[1] && !m[2] && !m[3]; }
};

inline int16_t to_signed_milli(float v) {
  const float c = clampf(v, -1.0f, 1.0f);
  return static_cast<int16_t>(lroundf(c * 1000.0f));
}

inline uint16_t to_milli(float v) {
  const float c = clampf(v, 0.0f, 1.0f);
  return static_cast<uint16_t>(lroundf(c * 1000.0f));
}

// Compute normalized pre-conditioned commands in [-1, 1] per motor channel.
inline void mix_raw(const BodyCmd& c, float out[kMotorCount], bool apply_hover_trim = false) {
#if DTR_AIRFRAME_4FAN
  const float lift_lo = kMotorBidirectional[MOTOR_LIFT] ? -1.0f : 0.0f;
  const float yaw_lo = kMotorBidirectional[MOTOR_YAW] ? -1.0f : 0.0f;
  const float fwd_lo = kMotorBidirectional[MOTOR_FORWARD] ? -1.0f : 0.0f;
  const float cap_lo = kMotorBidirectional[MOTOR_CAPTURE] ? -1.0f : 0.0f;

  // Front white capture fan sits directly inline ahead of the mid-aft yellow
  // forward fan: apply empirical counter-thrust feedforward while capturing/blowing.
  const float fan_cmd = (c.fan != 0.0f) ? c.fan : (c.fan_on ? kFanThrottle : 0.0f);
  float coupling_ff = 0.0f;
  if (fan_cmd > kMotorDeadband && kFanThrottle > 0.0f) {
    coupling_ff = kFrontFanSuctionCounterX * clampf(fan_cmd / kFanThrottle, 0.0f, 1.0f);
  } else if (fan_cmd < -kMotorDeadband && kFanBlowThrottle < 0.0f) {
    coupling_ff = kFrontFanBlowCounterX * clampf(fan_cmd / kFanBlowThrottle, 0.0f, 1.0f);
  }

  out[MOTOR_LIFT] = clampf(c.up + (apply_hover_trim ? kHoverTrimZ : 0.0f), lift_lo, 1.0f);
  out[MOTOR_YAW] = clampf(c.yaw + c.right, yaw_lo, 1.0f);
  out[MOTOR_FORWARD] = clampf(c.forward + coupling_ff, fwd_lo, 1.0f);
  out[MOTOR_CAPTURE] = clampf(fan_cmd, cap_lo, 1.0f);
#else
  (void)apply_hover_trim;
  const float diff = clampf(c.right + c.yaw, -1.0f, 1.0f);
  float up = clampf(c.up > 0.0f ? c.up : 0.0f, 0.0f, 1.0f);
  if (up + fabsf(diff) > 1.0f) up = 1.0f - fabsf(diff);
  const float fan_cmd = (c.fan != 0.0f) ? c.fan : (c.fan_on ? kFanThrottle : 0.0f);
  out[MOTOR_LEFT] = clampf(up + diff, 0.0f, 1.0f);
  out[MOTOR_RIGHT] = clampf(up - diff, 0.0f, 1.0f);
  out[MOTOR_FORWARD] = clampf(c.forward > 0.0f ? c.forward : 0.0f, 0.0f, 1.0f);
  out[MOTOR_AUX] = clampf(fan_cmd > 0.0f ? fan_cmd : 0.0f, 0.0f, 1.0f);
#endif
}

// Stateless per-channel micro-brushless shaping:
// - asymmetric k_fwd / k_rev gain for cambered 3-blade props
// - deadband around neutral
// - sensorless minimum spin floor so high-KV motors don't cog/stutter
inline float shape_motor(int ch, float raw) {
  if (ch < 0 || ch >= kMotorCount) return 0.0f;
  if (!kMotorBidirectional[ch] && raw < 0.0f) raw = 0.0f;
  const float mag = fabsf(raw);
  if (mag < kMotorDeadband) return 0.0f;
  const float scale = raw >= 0.0f ? kMotorFwdScale[ch] : kMotorRevScale[ch];
  const float scaled = clampf(mag * scale, 0.0f, 1.0f);
  const float norm = (scaled - kMotorDeadband) / (1.0f - kMotorDeadband);
  const float shaped = kMotorMinSpin[ch] + clampf(norm, 0.0f, 1.0f) * (1.0f - kMotorMinSpin[ch]);
  return raw >= 0.0f ? shaped : -shaped;
}

// Stateless mixer snapshot (used by diagnostics and unit tests).
inline MotorOutputs mix(const BodyCmd& c, bool apply_hover_trim = false) {
  float raw[kMotorCount];
  mix_raw(c, raw, apply_hover_trim);
  MotorOutputs out;
  for (int i = 0; i < kMotorCount; ++i) {
#if DTR_AIRFRAME_4FAN
    out.m[i] = to_signed_milli(shape_motor(i, raw[i]));
#else
    out.m[i] = to_signed_milli(raw[i]);
#endif
  }
  return out;
}

// Stateful zero-crossing dwell + cross-motor reversal stagger.
// Prevents sensorless ESC desyncs and simultaneous reversal voltage dips.
class MotorConditioner {
 public:
  void reset() {
    for (int i = 0; i < kMotorCount; ++i) {
      active_dir_[i] = 0;
      last_dir_[i] = 0;
      pending_dir_[i] = 0;
      zero_since_ms_[i] = 0;
    }
    has_reversal_ = false;
    last_reversal_ms_ = 0;
  }

  MotorOutputs step(const BodyCmd& c, bool apply_hover_trim, uint32_t now) {
    float raw[kMotorCount];
    mix_raw(c, raw, apply_hover_trim);
    MotorOutputs out;
    for (int i = 0; i < kMotorCount; ++i) {
#if DTR_AIRFRAME_4FAN
      const float shaped = shape_motor(i, raw[i]);
#else
      const float shaped = raw[i];
#endif
      const int8_t want_dir = shaped > 0.0f ? 1 : (shaped < 0.0f ? -1 : 0);
      if (want_dir == 0) {
        if (active_dir_[i] != 0) {
          zero_since_ms_[i] = now;
          active_dir_[i] = 0;
        }
        pending_dir_[i] = 0;
        out.m[i] = 0;
        continue;
      }
      if (active_dir_[i] != 0 && want_dir != active_dir_[i]) {
        // Direct sign flip: hold neutral for kZeroCrossDwellMs before reversing.
        active_dir_[i] = 0;
        pending_dir_[i] = want_dir;
        zero_since_ms_[i] = now;
        out.m[i] = 0;
        continue;
      }
      if (active_dir_[i] == 0 && last_dir_[i] != 0 && want_dir == -last_dir_[i]) {
        // Reversing either directly or after passing through the +/-deadband at zero.
        const bool dwell_ok = elapsed_ms(now, zero_since_ms_[i], kZeroCrossDwellMs);
        const bool stagger_ok = !has_reversal_ || elapsed_ms(now, last_reversal_ms_, kReversalStaggerMs);
        if (!dwell_ok || !stagger_ok) {
          pending_dir_[i] = want_dir;
          out.m[i] = 0;
          continue;
        }
        active_dir_[i] = want_dir;
        last_dir_[i] = want_dir;
        pending_dir_[i] = 0;
        has_reversal_ = true;
        last_reversal_ms_ = now;
        out.m[i] = to_signed_milli(shaped);
        continue;
      }
      pending_dir_[i] = 0;
      active_dir_[i] = want_dir;
      last_dir_[i] = want_dir;
      out.m[i] = to_signed_milli(shaped);
    }
    return out;
  }

  bool dwelling(int ch) const { return ch >= 0 && ch < kMotorCount && pending_dir_[ch] != 0; }

 private:
  int8_t active_dir_[kMotorCount] = {0, 0, 0, 0};
  int8_t last_dir_[kMotorCount] = {0, 0, 0, 0};
  int8_t pending_dir_[kMotorCount] = {0, 0, 0, 0};
  uint32_t zero_since_ms_[kMotorCount] = {0, 0, 0, 0};
  bool has_reversal_ = false;
  uint32_t last_reversal_ms_ = 0;
};

// Map signed milli-throttle (-1000..+1000) to ESC pulse width in microseconds.
inline uint32_t pulse_us_for_channel(int ch, int16_t milli) {
  const int32_t clamped = milli < -1000 ? -1000 : (milli > 1000 ? 1000 : milli);
  const int32_t inv = (ch >= 0 && ch < kMotorCount && kMotorInvert[ch] < 0) ? -1 : 1;
  const int32_t signed_m = clamped * inv;
  if (ch >= 0 && ch < kMotorCount && kMotorBidirectional[ch]) {
    const int32_t us = static_cast<int32_t>(PWM_3D_NEUTRAL_US) +
                       (signed_m * static_cast<int32_t>(PWM_3D_HALF_SPAN_US)) / 1000;
    return static_cast<uint32_t>(us < 1000 ? 1000 : (us > 2000 ? 2000 : us));
  }
  const uint32_t v = signed_m <= 0 ? 0u : static_cast<uint32_t>(signed_m);
  return PWM_MIN_US + v * static_cast<uint32_t>(PWM_MAX_US - PWM_MIN_US) / 1000u;
}

inline uint32_t pulse_us_for(int16_t milli) { return pulse_us_for_channel(0, milli); }
inline uint32_t idle_pulse_us_for_channel(int ch) { return pulse_us_for_channel(ch, 0); }
inline uint32_t duty_for_pulse_us(uint32_t us) { return us * (1u << PWM_BITS) / PWM_PERIOD_US; }

class ActuatorHal {
 public:
  virtual ~ActuatorHal() {}
  virtual bool begin() = 0;               // false = outputs not ready, arming inhibited
  virtual bool write(const MotorOutputs& o) = 0;
  // Drive every channel to idle (1500 us in 3D mode, 1000 us in 1D mode).
  // True only when every channel confirmed idle; false means at least one
  // needed the independent cutoff (see hwFault()).
  virtual bool disable() = 0;
  virtual bool hwFault() const { return false; }  // latched until restart
  virtual const char* name() const = 0;
};

// Records writes; optional injected failures. Used by host tests.
class FakeHal : public ActuatorHal {
 public:
  bool begin() override { return begin_ok; }
  bool write(const MotorOutputs& o) override {
    last = o;
    ++writes;
    return write_ok;
  }
  bool disable() override {
    last = MotorOutputs();
    ++disables;
    if (!disable_ok) hw_fault = true;
    return disable_ok;
  }
  bool hwFault() const override { return hw_fault; }
  const char* name() const override { return "fake"; }
  bool begin_ok = true;
  bool write_ok = true;
  bool disable_ok = true;
  bool hw_fault = false;
  MotorOutputs last;
  uint32_t writes = 0, disables = 0;
};

// Serial-only bench checkout: never touches LEDC, outputs are only remembered.
class DryRunHal : public ActuatorHal {
 public:
  bool begin() override { return true; }
  bool write(const MotorOutputs& o) override {
    last = o;
    return true;
  }
  bool disable() override {
    last = MotorOutputs();
    return true;
  }
  const char* name() const override { return "dry-run"; }
  MotorOutputs last;
};

#if defined(ARDUINO)
// Arduino-ESP32 3.x LEDC: ledcAttach(pin, freq, bits) / ledcWrite(pin, duty).
class LedcPwmHal : public ActuatorHal {
 public:
  bool begin() override {
    bool ok = true;
    for (int i = 0; i < kMotorCount; ++i) {
      attached_[i] = ledcAttach(static_cast<uint8_t>(ESC_PIN[i]), PWM_HZ, PWM_BITS);
      has_duty_[i] = false;
      last_duty_[i] = 0;
      if (!attached_[i]) ok = false;
    }
    MotorOutputs idle;
    if (!write(idle)) ok = false;
    return ok;
  }
  // Any failed ledcWrite() drops that channel to idle at once (or cuts it);
  // `last` holds only what each channel is known to output.
  bool write(const MotorOutputs& o) override {
    bool ok = true;
    for (int i = 0; i < kMotorCount; ++i) {
      const uint32_t duty = duty_for_pulse_us(pulse_us_for_channel(i, o.m[i]));
      if (attached_[i] && has_duty_[i] && last_duty_[i] == duty) {
        last.m[i] = o.m[i];
        continue;
      }
      if (attached_[i] && ledcWrite(pin(i), duty)) {
        last.m[i] = o.m[i];
        last_duty_[i] = duty;
        has_duty_[i] = true;
        continue;
      }
      ok = false;
      idle_channel(i);
    }
    return ok;
  }
  bool disable() override {
    bool idle = true;
    for (int i = 0; i < kMotorCount; ++i) {
      if (!idle_channel(i)) idle = false;
    }
    return idle && !hw_fault_;
  }
  bool hwFault() const override { return hw_fault_; }
  const char* name() const override { return "ledc"; }
  MotorOutputs last;

 private:
  static uint8_t pin(int i) { return static_cast<uint8_t>(ESC_PIN[i]); }
  // Idle pulse (1500 us in 3D, 1000 us in 1D), or independent cutoff on failure.
  bool idle_channel(int i) {
    last.m[i] = 0;
    const uint32_t duty = duty_for_pulse_us(idle_pulse_us_for_channel(i));
    if (attached_[i] && ledcWrite(pin(i), duty)) {
      last_duty_[i] = duty;
      has_duty_[i] = true;
      return true;
    }
    hard_cut(i);
    return false;
  }
  // Detach LEDC and hold the signal LOW: no pulses, so the ESC drops out on signal loss.
  void hard_cut(int i) {
    if (attached_[i]) ledcDetach(pin(i));
    attached_[i] = false;
    has_duty_[i] = false;
    pinMode(pin(i), OUTPUT);
    digitalWrite(pin(i), LOW);
    hw_fault_ = true;
  }
  bool attached_[kMotorCount] = {false, false, false, false};
  uint32_t last_duty_[kMotorCount] = {0, 0, 0, 0};
  bool has_duty_[kMotorCount] = {false, false, false, false};
  bool hw_fault_ = false;
};
#endif

}  // namespace dtr

#endif  // DTR_ACTUATOR_HAL_H
