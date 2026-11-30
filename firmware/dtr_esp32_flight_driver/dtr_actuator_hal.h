// Body command -> four XIAO ESP32-S3 ESC outputs (0..1000 per motor).
#ifndef DTR_ACTUATOR_HAL_H
#define DTR_ACTUATOR_HAL_H

#include <math.h>
#include <stdint.h>

#include "dtr_auto_guidance.h"
#include "dtr_config.h"

namespace dtr {

struct MotorOutputs {
  uint16_t m[kMotorCount] = {0, 0, 0, 0};  // 0..1000 of the PWM_MIN_US..PWM_MAX_US span
  bool zero() const { return !m[0] && !m[1] && !m[2] && !m[3]; }
};

inline uint16_t to_milli(float v) {
  const float c = clampf(v, 0.0f, 1.0f);
  return static_cast<uint16_t>(lroundf(c * 1000.0f));
}

// diff = clamp(right + yaw); left = up + diff; right = up - diff; up is reduced
// first when up + |diff| > 1 so the yaw/lateral differential is preserved.
inline MotorOutputs mix(const BodyCmd& c) {
  const float diff = clampf(c.right + c.yaw, -1.0f, 1.0f);
  float up = clampf(c.up > 0.0f ? c.up : 0.0f, 0.0f, 1.0f);
  if (up + fabsf(diff) > 1.0f) up = 1.0f - fabsf(diff);
  MotorOutputs out;
  out.m[MOTOR_LEFT] = to_milli(up + diff);
  out.m[MOTOR_RIGHT] = to_milli(up - diff);
  out.m[MOTOR_FORWARD] = to_milli(c.forward > 0.0f ? c.forward : 0.0f);
  out.m[MOTOR_AUX] = to_milli(c.fan_on ? kFanThrottle : 0.0f);
  return out;
}

inline uint32_t pulse_us_for(uint16_t milli) {
  const uint32_t v = milli > 1000 ? 1000u : milli;
  return PWM_MIN_US + v * static_cast<uint32_t>(PWM_MAX_US - PWM_MIN_US) / 1000u;
}
inline uint32_t duty_for_pulse_us(uint32_t us) { return us * (1u << PWM_BITS) / PWM_PERIOD_US; }

class ActuatorHal {
 public:
  virtual ~ActuatorHal() {}
  virtual bool begin() = 0;               // false = outputs not ready, arming inhibited
  virtual bool write(const MotorOutputs& o) = 0;
  // Drive every channel to idle. True only when every channel confirmed idle;
  // false means at least one needed the independent cutoff (see hwFault()).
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
      if (attached_[i] && ledcWrite(pin(i), duty_for_pulse_us(pulse_us_for(o.m[i])))) {
        last.m[i] = o.m[i];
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
  // Idle pulse, or the independent cutoff when LEDC cannot confirm it.
  bool idle_channel(int i) {
    last.m[i] = 0;
    if (attached_[i] && ledcWrite(pin(i), duty_for_pulse_us(PWM_MIN_US))) return true;
    hard_cut(i);
    return false;
  }
  // Detach LEDC and hold the signal LOW: no pulses, so the ESC sees no throttle.
  void hard_cut(int i) {
    if (attached_[i]) ledcDetach(pin(i));
    attached_[i] = false;
    pinMode(pin(i), OUTPUT);
    digitalWrite(pin(i), LOW);
    hw_fault_ = true;
  }
  bool attached_[kMotorCount] = {false, false, false, false};
  bool hw_fault_ = false;
};
#endif

}  // namespace dtr

#endif  // DTR_ACTUATOR_HAL_H
