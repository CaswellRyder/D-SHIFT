// Translates fresh live E2 guidance (source 'V') into a body-frame command.
// Pure logic, no Arduino dependency. All gains live in dtr_config.h.
#ifndef DTR_AUTO_GUIDANCE_H
#define DTR_AUTO_GUIDANCE_H

#include <math.h>
#include <stdint.h>

#include "dtr_config.h"
#include "dtr_flight_protocol.h"

namespace dtr {

// Normalized body command. forward/right/up/yaw/fan in [-1, 1]; yaw is +right,
// fan is +suction / -blow. neutral() inspects only the four motion axes so a
// stationary capture hold (neutral motion + fan running) stays distinguishable.
struct BodyCmd {
  float forward = 0.0f;
  float right = 0.0f;
  float up = 0.0f;
  float yaw = 0.0f;
  float fan = 0.0f;
  bool fan_on = false;
  bool neutral() const { return forward == 0.0f && right == 0.0f && up == 0.0f && yaw == 0.0f; }
};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float signf(float v) { return v > 0.0f ? 1.0f : (v < 0.0f ? -1.0f : 0.0f); }

class AutoGuidance {
 public:
  void reset() {
    search_active_ = false;
    search_step_ = kNoStep;
    coast_active_ = false;
    reset_yaw_rate();
  }

  // `fresh` is the arbiter's verdict on the E2 stream (session, epoch, timeout).
  BodyCmd update(const E2Frame& g, bool fresh, uint32_t now) {
    BodyCmd out;
    if (!fresh || g.source != kSourceVision || g.cmd > static_cast<uint8_t>(Cmd::AVOID)) {
      reset();
      return out;
    }
    const Cmd cmd = g.command();
    if (cmd != Cmd::SEARCH) {
      search_active_ = false;
      search_step_ = kNoStep;
    }
    if (cmd != Cmd::ENTER) coast_active_ = false;

    const bool yaw_valid = g.has(E2_YAW_VALID);
    const bool elev_valid = g.has(E2_ELEV_VALID);
    const float yaw_deg = yaw_valid ? static_cast<float>(g.yaw_cd) / 100.0f : 0.0f;
    const float elev_cm = elev_valid ? static_cast<float>(g.elev_cm) : 0.0f;
    // A sighting is live when the Pi says the follow is fresh or it is recent.
    const bool live = g.has(E2_FOLLOW_FRESH) || g.age_ms <= kTrackFreshAgeMs;
    const bool fan_requested = g.has(E2_FAN_REQUESTED);

    const bool tracks_yaw =
        (cmd == Cmd::TRACK || cmd == Cmd::FAN_ON || (cmd == Cmd::ENTER && g.has(E2_FOLLOW_FRESH))) &&
        live && yaw_valid;
    if (!tracks_yaw) reset_yaw_rate();

    switch (cmd) {
      case Cmd::SEARCH:
        out.yaw = search_yaw(g, now);
        set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        break;
      case Cmd::TRACK:
        // Never chase a frozen sighting: no motion unless the sighting is live.
        if (live) {
          if (yaw_valid) out.yaw = yaw_cmd_damped(yaw_deg, 1.0f, g.label, now);
          if (elev_valid) out.up = up_cmd(elev_cm, 1.0f);
          if (yaw_valid) out.forward = kTrackForward * yaw_gate(yaw_deg) * approach_scale(g);
        }
        set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        break;
      case Cmd::LOST:
        set_fan(out, (fan_requested && g.phase_enum() == Phase::CAPTURE) ? kFanThrottle : 0.0f);
        break;
      case Cmd::FAN_ON:
        if (live) {
          if (yaw_valid) out.yaw = yaw_cmd_damped(yaw_deg, kFanCenterGainScale, g.label, now);
          if (elev_valid) out.up = up_cmd(elev_cm, kFanCenterGainScale);
          if (yaw_valid) out.forward = kFanForward * yaw_gate(yaw_deg);
        }
        set_fan(out, kFanThrottle);
        break;
      case Cmd::ENTER:
        if (g.has(E2_FOLLOW_FRESH) && yaw_valid) {
          coast_active_ = false;
          out.yaw = yaw_cmd_damped(yaw_deg, 1.0f, g.label, now);
          if (elev_valid) out.up = up_cmd(elev_cm, 1.0f);
          out.forward = kEnterForward * yaw_gate(yaw_deg);
          set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        } else {
          // Target frozen/clipped at hoop entry: coast straight for kEnterCoastMs,
          // then pulse reverse blow in GOAL phase to eject the captured balloon.
          if (!coast_active_) {
            coast_active_ = true;
            coast_start_ = now;
          }
          if (!elapsed_ms(now, coast_start_, kEnterCoastMs)) {
            out.forward = kEnterCoastForward;
            set_fan(out, fan_requested ? kFanThrottle : 0.0f);
          } else if (g.phase_enum() == Phase::GOAL && fan_requested &&
                     !elapsed_ms(now, coast_start_, kEnterCoastMs + kEnterBlowMs)) {
            set_fan(out, kFanBlowThrottle);
          } else {
            set_fan(out, 0.0f);
          }
        }
        break;
      case Cmd::AVOID:
        // Turn away from the wrong-color goal; left when the bearing is unknown.
        out.yaw = (yaw_valid && yaw_deg < 0.0f) ? kAvoidYaw : -kAvoidYaw;
        set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        break;
    }
    out.forward = clampf(out.forward, -kAutoAuthority, kAutoAuthority);
    out.right = clampf(out.right, -kAutoAuthority, kAutoAuthority);
    out.up = clampf(out.up, -kAutoAuthority, kAutoAuthority);
    out.yaw = clampf(out.yaw, -kAutoAuthority, kAutoAuthority);
    return out;
  }

  bool searching() const { return search_active_; }
  uint32_t search_step() const { return search_step_; }
  bool search_exhausted(uint32_t now) const {
    return search_active_ &&
           static_cast<uint32_t>(now - search_start_) / (kSearchTurnMs + kSearchObserveMs) >= kSearchMaxSteps;
  }
  bool coasting() const { return coast_active_; }
  float yaw_rate_deg_s() const { return yaw_rate_filt_; }

  static float yaw_cmd(float yaw_deg, float scale) {
    const float a = fabsf(yaw_deg);
    if (a <= kYawDeadbandDeg) return 0.0f;
    return clampf(signf(yaw_deg) * (a - kYawDeadbandDeg) * kYawKpPerDeg * scale, -kYawMaxCmd, kYawMaxCmd);
  }
  static float up_cmd(float elev_cm, float scale) {
    const float a = fabsf(elev_cm);
    if (a <= kElevDeadbandCm) return 0.0f;
    return clampf(signf(elev_cm) * (a - kElevDeadbandCm) * kElevKpPerCm * scale, -kUpMaxCmd, kUpMaxCmd);
  }
  // 1 when centered, falling linearly to 0 at the yaw gate.
  static float yaw_gate(float yaw_deg) {
    const float a = fabsf(yaw_deg);
    return a >= kYawGateDeg ? 0.0f : 1.0f - a / kYawGateDeg;
  }
  static float approach_scale(const E2Frame& g) {
    if (!g.has(E2_TRAVEL_VALID)) return 1.0f;
    return clampf(static_cast<float>(g.travel_cm) / kApproachSlowCm, kApproachMinScale, 1.0f);
  }

 private:
  static constexpr uint32_t kNoStep = 0xFFFFFFFFu;

  static void set_fan(BodyCmd& out, float level) {
    out.fan = clampf(level, -1.0f, 1.0f);
    out.fan_on = fabsf(out.fan) > 1e-4f;
  }

  void reset_yaw_rate() {
    has_prev_yaw_ = false;
    yaw_rate_filt_ = 0.0f;
    prev_yaw_deg_ = 0.0f;
    prev_yaw_ms_ = 0;
    prev_label_ = kLabelNone;
  }

  // Proportional yaw plus lightly filtered vision-rate damping (damps blimp
  // heading overshoot when no IMU gyro is installed).
  float yaw_cmd_damped(float yaw_deg, float scale, uint8_t label, uint32_t now) {
    float d_term = 0.0f;
    if (has_prev_yaw_ && label == prev_label_) {
      const uint32_t dt_ms = static_cast<uint32_t>(now - prev_yaw_ms_);
      if (dt_ms >= kYawRateMinDtMs && dt_ms <= kYawRateMaxDtMs) {
        const float raw_rate = (yaw_deg - prev_yaw_deg_) * 1000.0f / static_cast<float>(dt_ms);
        yaw_rate_filt_ = kYawRateFilterAlpha * raw_rate + (1.0f - kYawRateFilterAlpha) * yaw_rate_filt_;
        prev_yaw_deg_ = yaw_deg;
        prev_yaw_ms_ = now;
        d_term = clampf(kYawKdPerDegS * scale * yaw_rate_filt_, -kYawDampMaxCmd, kYawDampMaxCmd);
      } else if (dt_ms > kYawRateMaxDtMs) {
        yaw_rate_filt_ = 0.0f;
        prev_yaw_deg_ = yaw_deg;
        prev_yaw_ms_ = now;
      }
    } else {
      has_prev_yaw_ = true;
      yaw_rate_filt_ = 0.0f;
      prev_yaw_deg_ = yaw_deg;
      prev_yaw_ms_ = now;
      prev_label_ = label;
    }
    if (fabsf(yaw_deg) <= kYawDeadbandDeg) return 0.0f;
    const float p_term = yaw_cmd(yaw_deg, scale);
    return clampf(p_term + d_term, -kYawMaxCmd, kYawMaxCmd);
  }

  // Bounded turn-and-observe sweep. Repeated SEARCH frames never restart it.
  float search_yaw(const E2Frame& g, uint32_t now) {
    if (!search_active_) {
      search_active_ = true;
      search_start_ = now;
      search_step_ = kNoStep;
    }
    const uint32_t period = kSearchTurnMs + kSearchObserveMs;
    const uint32_t t = static_cast<uint32_t>(now - search_start_);
    const uint32_t step = t / period;
    if (step >= kSearchMaxSteps) return 0.0f;  // sweep exhausted: hold neutral
    if (step != search_step_) {
      search_step_ = step;  // direction is latched per step
      search_dir_ = g.has(E2_SEARCH_RIGHT) ? 1.0f : -1.0f;
    }
    return (t % period) < kSearchTurnMs ? search_dir_ * kSearchYaw : 0.0f;
  }

  bool search_active_ = false;
  uint32_t search_start_ = 0;
  uint32_t search_step_ = kNoStep;
  float search_dir_ = -1.0f;
  bool coast_active_ = false;
  uint32_t coast_start_ = 0;
  bool has_prev_yaw_ = false;
  float prev_yaw_deg_ = 0.0f;
  uint32_t prev_yaw_ms_ = 0;
  float yaw_rate_filt_ = 0.0f;
  uint8_t prev_label_ = kLabelNone;
};

}  // namespace dtr

#endif  // DTR_AUTO_GUIDANCE_H
