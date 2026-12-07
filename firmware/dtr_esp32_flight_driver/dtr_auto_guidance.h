// Translates fresh live E2 guidance (source 'V') into a body-frame command.
// Pure logic, no Arduino dependency. All gains live in dtr_config.h.
#ifndef DTR_AUTO_GUIDANCE_H
#define DTR_AUTO_GUIDANCE_H

#include <math.h>
#include <stdint.h>

#include "dtr_bno055.h"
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
    cancel_launch();
    search_active_ = false;
    search_step_ = kNoStep;
    coast_active_ = false;
    enter_bearing_ready_ = false;
    reset_yaw_rate();
    has_imu_rate_ = false;
    imu_yaw_rate_filt_ = 0.0f;
    imu_active_ = false;
  }

  void start_launch(uint32_t now) {
    launch_active_ = true;
    launch_start_ = now;
  }
  void cancel_launch() { launch_active_ = false; }
  bool launching() const { return launch_active_; }

  // `fresh` is the arbiter's verdict on the E2 stream (session, epoch, timeout).
  // When `imu.valid` is true, 50 Hz BNO055 gyro yaw-rate damping replaces the
  // fallback vision-bearing derivative and brakes residual spin during pauses/coasts.
  BodyCmd update(const E2Frame& g, bool fresh, uint32_t now, const ImuSample& imu = ImuSample()) {
    BodyCmd out;
    if (!fresh || g.source != kSourceVision || g.cmd > static_cast<uint8_t>(Cmd::AVOID)) {
      reset();
      return out;
    }
    if (imu.valid) {
      imu_yaw_rate_filt_ =
          has_imu_rate_ ? (kImuYawRateFilterAlpha * imu.yaw_rate_deg_s +
                           (1.0f - kImuYawRateFilterAlpha) * imu_yaw_rate_filt_)
                        : imu.yaw_rate_deg_s;
      has_imu_rate_ = true;
      imu_active_ = true;
    } else {
      has_imu_rate_ = false;
      imu_yaw_rate_filt_ = 0.0f;
      imu_active_ = false;
    }
    if (launch_active_) {
      if (!elapsed_ms(now, launch_start_, kAutoLaunchClimbMs)) {
        out.forward = kAutoLaunchForward;
        out.up = kAutoLaunchUp;
        if (imu.valid) out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
        return bound_axes(out);
      }
      cancel_launch();
    }
    const Cmd cmd = g.command();
    if (cmd != Cmd::SEARCH) {
      search_active_ = false;
      search_step_ = kNoStep;
    }
    if (cmd != Cmd::ENTER) {
      coast_active_ = false;
      enter_bearing_ready_ = false;
    }

    const bool yaw_valid = g.has(E2_YAW_VALID);
    const bool elev_valid = g.has(E2_ELEV_VALID);
    const float yaw_deg = yaw_valid ? static_cast<float>(g.yaw_cd) / 100.0f : 0.0f;
    const float elev_cm = elev_valid ? static_cast<float>(g.elev_cm) : 0.0f;
    // Newly confirmed detections qualify by age. FOLLOW_FRESH extends that
    // window for optical tracking. Explicit loss overrides either signal.
    const bool live = g.lost_100ms == kNotLost &&
                      (g.has(E2_FOLLOW_FRESH) || g.age_ms <= kTrackFreshAgeMs);
    const bool fan_requested = g.has(E2_FAN_REQUESTED);

    const bool tracks_yaw = (cmd == Cmd::TRACK || cmd == Cmd::FAN_ON || cmd == Cmd::ENTER) &&
                            live && yaw_valid;
    if (!tracks_yaw) reset_yaw_rate();

    switch (cmd) {
      case Cmd::SEARCH:
        search_patrol(out, g, now);
        if (out.yaw == 0.0f && imu.valid) out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
        set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        break;
      case Cmd::TRACK:
        // Never chase a frozen sighting: no motion unless the sighting is live.
        if (live) {
          if (yaw_valid) out.yaw = yaw_cmd_damped(yaw_deg, 1.0f, g, now, imu);
          if (elev_valid) out.up = up_cmd(elev_cm, 1.0f);
          if (yaw_valid) out.forward = kTrackForward * yaw_gate(yaw_deg) * approach_scale(g);
        } else if (imu.valid) {
          out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
        }
        set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        break;
      case Cmd::LOST:
        if (imu.valid) out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
        if (fan_requested && (g.phase_enum() == Phase::CAPTURE || g.phase_enum() == Phase::GOAL)) {
          set_fan(out, kFanThrottle);
        }
        break;
      case Cmd::FAN_ON:
        if (live) {
          if (yaw_valid) out.yaw = yaw_cmd_damped(yaw_deg, kFanCenterGainScale, g, now, imu);
          if (elev_valid) out.up = up_cmd(elev_cm, kFanCenterGainScale);
          if (yaw_valid) out.forward = kFanForward * yaw_gate(yaw_deg);
        } else {
          // A fresh capture command can deliberately omit the bearing once
          // the balloon is pulled above the camera's view.
          if (g.phase_enum() == Phase::CAPTURE && fan_requested && g.label == kLabelNone) {
            out.forward = kFanForward;
          }
          if (imu.valid) out.yaw = imu_yaw_damp(kFanCenterGainScale, kImuHoldKdPerDegS);
        }
        set_fan(out, kFanThrottle);
        break;
      case Cmd::ENTER:
        if (g.phase_enum() == Phase::GOAL && fan_requested &&
            (coast_active_ || (live && yaw_valid))) {
          // Start the scoring clock at the first usable ENTER. The hoop can
          // stay visible during the pass without postponing the blow pulse.
          if (!coast_active_) {
            coast_active_ = true;
            coast_start_ = now;
          }
          if (!elapsed_ms(now, coast_start_, kEnterCoastMs)) {
            if (live && yaw_valid) {
              enter_approach(out, g, now, imu, yaw_deg, elev_cm, elev_valid);
            } else {
              out.forward = kEnterCoastForward;
              if (imu.valid) out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
            }
            set_fan(out, kFanThrottle);
          } else if (!elapsed_ms(now, coast_start_, kEnterCoastMs + kEnterBlowMs)) {
            if (imu.valid) out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
            set_fan(out, kFanBlowThrottle);
          }
          break;
        }
        if (live && yaw_valid) {
          coast_active_ = false;
          enter_bearing_ready_ = true;
          enter_live_ms_ = now;
          enter_approach(out, g, now, imu, yaw_deg, elev_cm, elev_valid);
          set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        } else if (g.lost_100ms == kNotLost ||
                   (!coast_active_ && (!enter_bearing_ready_ ||
                                       elapsed_ms(now, enter_live_ms_, kTrackFreshAgeMs)))) {
          // An unusable sighting can hold possession. Coast requires explicit loss
          // after a recent usable ENTER bearing.
          coast_active_ = false;
          if (imu.valid) out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
          set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        } else {
          // Legacy pass-through without suction: coast once per usable observation.
          if (!coast_active_) {
            coast_active_ = true;
            enter_bearing_ready_ = false;
            coast_start_ = now;
          }
          if (!elapsed_ms(now, coast_start_, kEnterCoastMs)) {
            out.forward = kEnterCoastForward;
            if (imu.valid) out.yaw = imu_yaw_damp(1.0f, kImuHoldKdPerDegS);
            set_fan(out, fan_requested ? kFanThrottle : 0.0f);
          }
        }
        break;
      case Cmd::AVOID:
        // Turn away from the wrong-color goal; left when the bearing is unknown.
        out.yaw = (yaw_valid && yaw_deg < 0.0f) ? kAvoidYaw : -kAvoidYaw;
        set_fan(out, fan_requested ? kFanThrottle : 0.0f);
        break;
    }
    return bound_axes(out);
  }

  bool searching() const { return search_active_; }
  uint32_t search_step() const { return search_step_; }
  bool coasting() const { return coast_active_; }
  float yaw_rate_deg_s() const { return yaw_rate_filt_; }
  bool imu_damping_active() const { return imu_active_; }
  float imu_yaw_rate_deg_s() const { return imu_yaw_rate_filt_; }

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
  static BodyCmd bound_axes(BodyCmd out) {
    out.forward = clampf(out.forward, -kAutoAuthority, kAutoAuthority);
    out.right = clampf(out.right, -kAutoAuthority, kAutoAuthority);
    out.up = clampf(out.up, -kAutoAuthority, kAutoAuthority);
    out.yaw = clampf(out.yaw, -kAutoAuthority, kAutoAuthority);
    return out;
  }

  void enter_approach(BodyCmd& out, const E2Frame& g, uint32_t now, const ImuSample& imu,
                      float yaw_deg, float elev_cm, bool elev_valid) {
    out.yaw = yaw_cmd_damped(yaw_deg, 1.0f, g, now, imu);
    if (elev_valid) out.up = up_cmd(elev_cm, 1.0f);
    out.forward = kEnterForward * yaw_gate(yaw_deg);
  }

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
    prev_e2_seq_ = 0;
    prev_age_ms_ = kUnknownAge;
  }

  // Active gyro braking opposing vehicle yaw rotation (+yaw_rate = turning right).
  float imu_yaw_damp(float scale, float kd) const {
    if (fabsf(imu_yaw_rate_filt_) <= kImuYawRateDeadbandDegS) return 0.0f;
    return clampf(-kd * scale * imu_yaw_rate_filt_, -kImuYawDampMaxCmd, kImuYawDampMaxCmd);
  }

  // Proportional yaw plus 50 Hz BNO055 gyro rate damping (or fallback vision-rate
  // derivative damping when no IMU sample is available).
  float yaw_cmd_damped(float yaw_deg, float scale, const E2Frame& g, uint32_t now, const ImuSample& imu) {
    if (imu.valid) {
      reset_yaw_rate();
      const float p_term = yaw_cmd(yaw_deg, scale);
      const float d_term = imu_yaw_damp(scale, kImuYawKdPerDegS);
      return clampf(p_term + d_term, -kYawMaxCmd, kYawMaxCmd);
    }
    const uint32_t dt_ms = static_cast<uint32_t>(now - prev_yaw_ms_);
    if (!has_prev_yaw_ || g.label != prev_label_) {
      has_prev_yaw_ = true;
      yaw_rate_filt_ = 0.0f;
      prev_yaw_deg_ = yaw_deg;
      prev_yaw_ms_ = now;
      prev_label_ = g.label;
      prev_e2_seq_ = g.seq;
      prev_age_ms_ = g.age_ms;
    } else if (g.seq != prev_e2_seq_) {
      // The bridge can repeat a vision observation with a new transport
      // sequence. A changed bearing or a renewed confirmation is new evidence.
      const bool new_observation = yaw_deg != prev_yaw_deg_ || g.age_ms < prev_age_ms_;
      if (new_observation && dt_ms >= kYawRateMinDtMs) {
        if (dt_ms <= kYawRateMaxDtMs) {
          const float rate = (yaw_deg - prev_yaw_deg_) * 1000.0f / static_cast<float>(dt_ms);
          yaw_rate_filt_ += kYawRateFilterAlpha * (rate - yaw_rate_filt_);
        }
        prev_yaw_deg_ = yaw_deg;
        prev_yaw_ms_ = now;
      }
      prev_e2_seq_ = g.seq;
      prev_age_ms_ = g.age_ms;
    }
    if (dt_ms > kYawRateMaxDtMs) yaw_rate_filt_ = 0.0f;
    const float d_term = clampf(kYawKdPerDegS * scale * yaw_rate_filt_, -kYawDampMaxCmd, kYawDampMaxCmd);
    if (fabsf(yaw_deg) <= kYawDeadbandDeg) return 0.0f;
    const float p_term = yaw_cmd(yaw_deg, scale);
    return clampf(p_term + d_term, -kYawMaxCmd, kYawMaxCmd);
  }

  // Turn and observe, change vantage point, then scan again.
  void search_patrol(BodyCmd& out, const E2Frame& g, uint32_t now) {
    if (!search_active_) {
      search_active_ = true;
      search_start_ = now;
      search_step_ = kNoStep;
    }
    constexpr uint32_t period = kSearchTurnMs + kSearchObserveMs;
    constexpr uint32_t scan = kSearchMaxSteps * period;
    constexpr uint32_t cycle = scan + kSearchRelocateMoveMs + kSearchObserveMs;
    const uint32_t elapsed = static_cast<uint32_t>(now - search_start_);
    const uint32_t t = elapsed % cycle;
    const uint32_t cycle_index = elapsed / cycle;
    if (t >= scan) {
      search_step_ = kNoStep;
      if (t - scan < kSearchRelocateMoveMs) {
        out.forward = kSearchRelocateForward;
        // Balanced 4-cycle vertical sweep: mid -> high -> mid -> low -> mid.
        static constexpr float kAltDir[4] = {1.0f, -1.0f, -1.0f, 1.0f};
        out.up = kAltDir[cycle_index % 4u] * kSearchRelocateUp;
      }
      return;
    }
    const uint32_t step = t / period;
    if (step != search_step_ || cycle_index != search_cycle_) {
      search_step_ = step;  // direction is latched per step
      search_cycle_ = cycle_index;
      // Default blind 360-deg search spins RIGHT (+1, forward cambered blade efficiency);
      // explicit E2_SEARCH_LEFT reverses directly left toward a target lost on the left.
      search_dir_ = g.has(E2_SEARCH_LEFT) ? -1.0f : 1.0f;
    }
    if (t % period < kSearchTurnMs) out.yaw = search_dir_ * kSearchYaw;
  }

  bool launch_active_ = false;
  uint32_t launch_start_ = 0;
  bool search_active_ = false;
  uint32_t search_start_ = 0;
  uint32_t search_step_ = kNoStep;
  uint32_t search_cycle_ = 0;
  float search_dir_ = 1.0f;
  bool coast_active_ = false;
  bool enter_bearing_ready_ = false;
  uint32_t enter_live_ms_ = 0;
  uint32_t coast_start_ = 0;
  bool has_prev_yaw_ = false;
  float prev_yaw_deg_ = 0.0f;
  uint32_t prev_yaw_ms_ = 0;
  float yaw_rate_filt_ = 0.0f;
  uint8_t prev_label_ = kLabelNone;
  uint16_t prev_e2_seq_ = 0;
  uint16_t prev_age_ms_ = kUnknownAge;
  bool has_imu_rate_ = false;
  float imu_yaw_rate_filt_ = 0.0f;
  bool imu_active_ = false;
};

}  // namespace dtr

#endif  // DTR_AUTO_GUIDANCE_H
