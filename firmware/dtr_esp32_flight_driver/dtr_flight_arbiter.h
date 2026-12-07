// Flight-mode arbiter: ESTOP > FAILSAFE > PAUSE > MANUAL > AUTO.
// Pure logic, no Arduino dependency; the sketch feeds it frames, time and the
// physical D9 enable, and reads motor outputs plus the prebuilt E3 status.
//
// Rules (see FLIGHT_INTEGRATION.txt for the operator view):
// - Boots in PAUSE, disarmed, with no session.
// - A frame from an unknown session is rejected (SESSION) unless it carries
//   SESSION_SYNC on PAUSE/ESTOP; adopting a new session after an earlier one
//   disarms and requires a D9 open->closed cycle: D9 open for >= 40 ms, then
//   closed for >= 40 ms, so a one-sample glitch cannot satisfy it. An E-stop
//   latch survives. A raw D9 open cuts the outputs at once (no debounce).
// - Accepted E1 frames refresh liveness. E1 silence > kE1TimeoutMs = FAILSAFE:
//   disarm, soft stop, and latch PAUSE at the current epoch.
// - PAUSE clears only on a MANUAL/AUTO request with a control_epoch newer than
//   the epoch the pause was latched at. Same-epoch requests: CONTROLLER_GATE.
// - E-stop latches on any CRC-valid E1 requesting ESTOP (even before session
//   checks). It clears only on PAUSE+RESET_ESTOP with an epoch newer than the
//   latch, and leaves PAUSE latched.
// - Arming: D9 closed, outputs ready, no switch cycle owed, no E-stop/pause/
//   failsafe, and ARM_HOLD (DEADMAN, zero axes) held for kArmHoldMs. After any
//   disarm or cutoff, ARM_HOLD is ignored until an accepted E1 without it is
//   seen, so a hold carried across the cutoff never starts the timer. Armed
//   persists across MANUAL <-> AUTO until DISARM_REQ, PAUSE, ESTOP, FAILSAFE,
//   D9 open, output fault or session change.
// - AUTO -> MANUAL: any accepted E1 requesting MANUAL or carrying manual axes
//   switches immediately. AUTO re-entry then needs a newer epoch.
// - MANUAL -> AUTO: requested AUTO, armed, no axes, fresh 'V' E2 bound to the
//   current epoch. A gated request stays pending until the next E1, so the
//   live E2 that follows it in the same Pi cycle completes the entry. The
//   request expires kAutoEntryWindowMs after its first E1 at that epoch; later
//   vision never completes it, and only a newer-epoch request starts a new one.
//   Stale E2 inside AUTO ramps to neutral (stays in AUTO).
#ifndef DTR_FLIGHT_ARBITER_H
#define DTR_FLIGHT_ARBITER_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "dtr_actuator_hal.h"
#include "dtr_auto_guidance.h"
#include "dtr_bno055.h"
#include "dtr_config.h"
#include "dtr_flight_protocol.h"

namespace dtr {

// Rate-limited move from cur toward tgt. Magnitude increases use up_rate,
// decreases (including the part of a sign change down to zero) use down_rate.
inline float slew_axis(float cur, float tgt, float up_rate, float down_rate, float dt) {
  if (dt <= 0.0f || cur == tgt) return dt <= 0.0f ? cur : tgt;
  const bool toward_zero = (cur > 0.0f && tgt < cur) || (cur < 0.0f && tgt > cur);
  if (toward_zero) {
    const float floor_v = cur > 0.0f ? (tgt > 0.0f ? tgt : 0.0f) : (tgt < 0.0f ? tgt : 0.0f);
    const float gap = fabsf(cur - floor_v);
    const float step = down_rate * dt;
    if (gap > step) return cur + signf(floor_v - cur) * step;
    dt -= gap / down_rate;
    cur = floor_v;
    if (cur == tgt || dt <= 0.0f) return cur;
  }
  const float step = up_rate * dt;
  if (fabsf(tgt - cur) <= step) return tgt;
  return cur + signf(tgt - cur) * step;
}

class FlightArbiter {
 public:
  // ---------------------------------------------------------------- inputs --
  void on_frame(const uint8_t* p, size_t n, uint32_t now) {
    if (n != kFrameSize || p == nullptr) {
      on_receive_fault();
      return;
    }
    if (p[0] == kMagicE1) {
      on_e1(p, now);
    } else if (p[0] == kMagicE2) {
      on_e2(p, now);
    } else {
      on_receive_fault();
    }
  }

  // Wrong length, unknown magic or RX ring overflow. Cannot be attributed to a
  // stream, so the E3 ack is left unchanged; the Pi sees no matching ack.
  void on_receive_fault() { ++rx_faults_; }

  // The receive ISR saw a CRC-valid E1 requesting ESTOP (sticky bit).
  void on_isr_estop() { latch_estop(last_epoch_); }
  void local_estop() { latch_estop(last_epoch_); }
  void local_disarm() { disarm_hard(); }

  // Latest BNO055 IMU sample (optional; only used for AUTO gyro damping when fresh).
  void set_imu(const ImuSample& sample) { imu_ = sample; }

  // Safety state. Cheap; call every loop iteration. Applies hard cuts at once.
  void update(uint32_t now, bool physical_enable, bool outputs_ready) {
    if (!has_phys_sample_ || physical_enable != physical_) {
      phys_since_ms_ = now;
      has_phys_sample_ = true;
    }
    physical_ = physical_enable;  // raw: hard_cut() sees an open at once
    ready_ = outputs_ready;
    if (needs_cycle_) {
      const bool stable = elapsed_ms(now, phys_since_ms_, kSwitchDebounceMs);
      if (!physical_) {
        if (stable) cycle_open_seen_ = true;
      } else if (cycle_open_seen_ && stable) {
        needs_cycle_ = false;
        cycle_open_seen_ = false;
      }
    }
    if (auto_pending_ && auto_window_expired(now)) auto_pending_ = false;
    if (has_e1_ && !failsafe_ && e1_timed_out(now)) {
      failsafe_ = true;
      clear_manual();
      enter_pause(last_epoch_);
    }
    if (hard_cut()) disarm_hard();
    if (arm_holding_) {
      if (armed_ || !arm_gates_ok() || elapsed_ms(now, arm_hold_last_, kManualLeaseMaxMs + 1)) {
        arm_holding_ = false;
      } else if (elapsed_ms(now, arm_hold_since_, kArmHoldMs)) {
        armed_ = true;
        stopping_ = false;
        arm_holding_ = false;
      }
    }
    if (!armed_) leave_auto();
    if (!vision_fresh(now)) guidance_.cancel_launch();
  }

  // 50 Hz guidance + slew. Call every kControlPeriodMs after update().
  void control_tick(uint32_t now) {
    uint32_t dt_ms = kControlPeriodMs;
    if (has_tick_) {
      dt_ms = static_cast<uint32_t>(now - last_tick_ms_);
      if (dt_ms > kMaxSlewDtMs) dt_ms = kMaxSlewDtMs;
    }
    has_tick_ = true;
    last_tick_ms_ = now;
    const float dt = static_cast<float>(dt_ms) / 1000.0f;

    if (hard_cut() || (!armed_ && !stopping_)) {
      body_ = BodyCmd();
      conditioner_.reset();
      motor_outputs_ = MotorOutputs();
      stopping_ = false;
      if (active_mode_ != Mode::AUTO) guidance_.reset();
      return;
    }
    BodyCmd target;
    float fwd_rate = kManualFwdSlewPerS;
    float right_rate = kManualYawSlewPerS;
    float lift_rate = kManualLiftSlewPerS;
    float yaw_rate = kManualYawSlewPerS;
    if (armed_ && active_mode_ == Mode::AUTO) {
      target = guidance_.update(e2v_, vision_fresh(now), now, imu_for(now));
      fwd_rate = kAutoFwdSlewPerS;
      right_rate = kAutoYawSlewPerS;
      lift_rate = kAutoLiftSlewPerS;
      yaw_rate = kAutoYawSlewPerS;
    } else {
      guidance_.reset();
      if (armed_ && manual_fresh(now)) target = manual_cmd_;
    }
    body_.forward = slew_axis(body_.forward, target.forward, fwd_rate, kStopSlewPerS, dt);
    body_.right = slew_axis(body_.right, target.right, right_rate, kStopSlewPerS, dt);
    body_.up = slew_axis(body_.up, target.up, lift_rate, kStopSlewPerS, dt);
    body_.yaw = slew_axis(body_.yaw, target.yaw, yaw_rate, kStopSlewPerS, dt);
    const float target_fan = armed_ ? ((target.fan != 0.0f) ? target.fan : (target.fan_on ? kFanThrottle : 0.0f)) : 0.0f;
    body_.fan = slew_axis(body_.fan, target_fan, kFanRampUpPerS, kFanRampDownPerS, dt);
    body_.fan_on = fabsf(body_.fan) > 1e-4f;
    motor_outputs_ = conditioner_.step(body_, armed_ && !stopping_ && !body_.neutral(), now);
    if (stopping_ && body_.neutral() && !body_.fan_on && motor_outputs_.zero()) stopping_ = false;
  }

  void step(uint32_t now, bool physical_enable, bool outputs_ready) {
    update(now, physical_enable, outputs_ready);
    control_tick(now);
  }

  // --------------------------------------------------------------- outputs --
  MotorOutputs outputs() const {
    if (hard_cut() || (!armed_ && !stopping_)) return MotorOutputs();
    return motor_outputs_;
  }

  void encode_status(uint8_t out[kFrameSize], uint32_t now) const {
    E3Frame s;
    s.session = ack_session_;
    s.ack_seq = ack_seq_;
    s.ack_magic = ack_magic_;
    s.ack_result = static_cast<uint8_t>(ack_result_);
    s.reject_reason = static_cast<uint8_t>(ack_reason_);
    s.actual_mode = static_cast<uint8_t>(actual_mode(now));
    s.owner = static_cast<uint8_t>(owner(now));
    uint8_t f = 0;
    if (armed_) f |= E3_ARMED;
    if (failsafe_active(now)) f |= E3_FAILSAFE;
    if (estop_latched_) f |= E3_ESTOP_LATCHED;
    if (manual_fresh(now)) f |= E3_MANUAL_FRESH;
    if (vision_fresh(now)) f |= E3_VISION_FRESH;
    if (outputs().m[MOTOR_AUX] != 0) f |= E3_FAN_ACTIVE;
    if (physical_) f |= E3_PHYSICAL_ENABLE;
    if (needs_cycle_) f |= E3_NEEDS_SWITCH_CYCLE;
    s.flags = f;
    s.e1_age_ms = has_e1_ ? saturate_age(static_cast<uint32_t>(now - last_e1_ms_)) : kUnknownAge;
    s.e2_age_ms = has_e2_ ? saturate_age(static_cast<uint32_t>(now - last_e2_ms_)) : kUnknownAge;
    s.last_e1_seq = last_e1_seq_;
    s.last_e2_seq = last_e2_seq_;
    s.battery_dV = kBatteryUnavailable;
    encode_e3(s, out);
  }

  // ----------------------------------------------------------- inspection --
  Mode actual_mode(uint32_t now) const {
    if (estop_latched_) return Mode::ESTOP;
    if (failsafe_active(now)) return Mode::FAILSAFE;
    if (pause_latched_) return Mode::PAUSE;
    return active_mode_;
  }
  Owner owner(uint32_t now) const {
    const Mode m = actual_mode(now);
    if (m == Mode::MANUAL) return Owner::REMOTE_MANUAL;
    if (m == Mode::AUTO) return Owner::VISION;
    return Owner::NONE;
  }
  bool armed() const { return armed_; }
  bool stopping() const { return stopping_; }
  bool pause_latched() const { return pause_latched_; }
  bool estop_latched() const { return estop_latched_; }
  bool needs_switch_cycle() const { return needs_cycle_; }
  bool physical_enable() const { return physical_; }
  bool outputs_ready() const { return ready_; }
  bool has_session() const { return has_session_; }
  uint32_t session() const { return session_; }
  uint32_t control_epoch() const { return last_epoch_; }
  uint32_t rx_faults() const { return rx_faults_; }
  bool arm_holding() const { return arm_holding_; }
  bool need_arm_release() const { return need_arm_release_; }
  bool auto_pending() const { return auto_pending_; }
  uint32_t arm_hold_ms(uint32_t now) const {
    return arm_holding_ ? static_cast<uint32_t>(now - arm_hold_since_) : 0;
  }
  const BodyCmd& body() const { return body_; }
  const AutoGuidance& guidance() const { return guidance_; }
  const ImuSample& imu() const { return imu_; }
  bool imu_fresh(uint32_t now) const {
    return imu_.valid && !elapsed_ms(now, imu_.sample_ms, kImuSampleStaleMs);
  }
  bool manual_fresh(uint32_t now) const {
    return manual_valid_ && !elapsed_ms(now, manual_rx_ms_, manual_lease_ms_);
  }
  bool vision_fresh(uint32_t now) const { return has_v_ && !elapsed_ms(now, last_v_ms_, kE2TimeoutMs); }
  bool failsafe_active(uint32_t now) const { return failsafe_ || (has_e1_ && e1_timed_out(now)); }

 private:
  ImuSample imu_for(uint32_t now) const { return imu_fresh(now) ? imu_ : ImuSample(); }
  bool e1_timed_out(uint32_t now) const { return elapsed_ms(now, last_e1_ms_, kE1TimeoutMs + 1); }
  bool auto_window_expired(uint32_t now) const {
    return has_auto_req_ && elapsed_ms(now, auto_req_since_ms_, kAutoEntryWindowMs + 1);
  }
  bool hard_cut() const { return estop_latched_ || !physical_ || !ready_ || needs_cycle_; }
  bool arm_gates_ok() const {
    return physical_ && ready_ && !needs_cycle_ && !estop_latched_ && !pause_latched_ && has_session_ &&
           !failsafe_;
  }

  void set_ack(uint32_t session, uint16_t seq, uint8_t magic, AckResult result, Reject reason) {
    ack_session_ = session;
    ack_seq_ = seq;
    ack_magic_ = magic;
    ack_result_ = result;
    ack_reason_ = result == AckResult::REJECTED ? reason : Reject::NONE;
  }

  void clear_manual() { manual_valid_ = false; }
  void set_manual(const E1Frame& e, uint32_t now) {
    manual_cmd_ = BodyCmd();
    manual_cmd_.forward = static_cast<float>(e.forward_milli) / 1000.0f;
    manual_cmd_.right = static_cast<float>(e.right_milli) / 1000.0f;
    manual_cmd_.up = static_cast<float>(e.up_milli) / 1000.0f;
    manual_cmd_.yaw = static_cast<float>(e.yaw_milli) / 1000.0f;
    if (e.has(E1_FAN_SUCTION)) {
      manual_cmd_.fan = kFanThrottle;
      manual_cmd_.fan_on = true;
    } else if (e.has(E1_FAN_BLOW)) {
      manual_cmd_.fan = kFanBlowThrottle;
      manual_cmd_.fan_on = true;
    }
    manual_valid_ = true;
    manual_rx_ms_ = now;
    const uint32_t lease = e.ttl_10ms > 0 ? static_cast<uint32_t>(e.ttl_10ms) * 10u : kManualLeaseMaxMs;
    manual_lease_ms_ = lease > kManualLeaseMaxMs ? kManualLeaseMaxMs : lease;
  }

  // MANUAL -> AUTO for a pending same-epoch AUTO request once every gate holds.
  bool try_enter_auto(uint32_t now) {
    if (!auto_pending_ || active_mode_ == Mode::AUTO) return active_mode_ == Mode::AUTO;
    if (auto_window_expired(now)) {
      auto_pending_ = false;  // unconfirmed in time: needs a fresh operator request
      return false;
    }
    if (!armed_ || pause_latched_ || estop_latched_ || failsafe_ || hard_cut() || !vision_fresh(now) ||
        !epoch_newer(last_epoch_, auto_block_epoch_)) {
      return false;
    }
    active_mode_ = Mode::AUTO;
    auto_pending_ = false;
    guidance_.reset();
    if (!launch_done_ && e2v_.phase_enum() == Phase::BALLOON && !e2v_.has(E2_FAN_REQUESTED)) {
      guidance_.start_launch(now);
    }
    launch_done_ = true;
    return true;
  }
  void leave_auto() {
    auto_pending_ = false;
    if (active_mode_ != Mode::AUTO) return;
    active_mode_ = Mode::MANUAL;
    auto_block_epoch_ = last_epoch_;
    guidance_.reset();
  }
  // Instant zero: ESTOP, explicit disarm, D9 open, output fault, session change.
  void disarm_hard() {
    need_arm_release_ = true;
    ++cut_count_;
    armed_ = false;
    launch_done_ = false;
    stopping_ = false;
    arm_holding_ = false;
    body_ = BodyCmd();
    conditioner_.reset();
    motor_outputs_ = MotorOutputs();
    leave_auto();
  }
  // Fast slewed stop: PAUSE, FAILSAFE.
  void disarm_soft() {
    need_arm_release_ = true;
    ++cut_count_;
    if (armed_) stopping_ = true;
    armed_ = false;
    launch_done_ = false;
    arm_holding_ = false;
    body_.fan = 0.0f;
    body_.fan_on = false;
    leave_auto();
  }
  void enter_pause(uint32_t epoch) {
    if (!pause_latched_ || !epoch_newer(pause_epoch_, epoch)) pause_epoch_ = epoch;
    pause_latched_ = true;
    disarm_soft();
  }
  void latch_estop(uint32_t epoch) {
    estop_latched_ = true;
    estop_epoch_ = epoch;
    pause_latched_ = true;
    if (epoch_newer(epoch, pause_epoch_)) pause_epoch_ = epoch;
    clear_manual();
    disarm_hard();
  }

  void adopt_session(const E1Frame& e) {
    if (has_session_ && kRequireSwitchCycleOnSessionChange) {
      needs_cycle_ = true;
      cycle_open_seen_ = false;  // update() credits an open only once it is stable
    }
    disarm_hard();
    session_ = e.session;
    has_session_ = true;
    has_e1_seq_ = has_e2_seq_ = has_e2_ = has_v_ = false;
    last_e1_seq_ = last_e2_seq_ = 0;
    last_epoch_ = e.control_epoch;
    pause_latched_ = true;
    pause_epoch_ = e.control_epoch;
    auto_block_epoch_ = e.control_epoch;
    if (estop_latched_) estop_epoch_ = e.control_epoch;
    clear_manual();
    active_mode_ = Mode::MANUAL;
  }

  void on_e1(const uint8_t* p, uint32_t now) {
    if (!header_ok(p, kMagicE1)) {
      ++rx_faults_;
      set_ack(rd32(p + 2), rd16(p + 6), kMagicE1, AckResult::REJECTED, Reject::BAD_FRAME);
      return;
    }
    E1Frame e;
    const Reject r = decode_e1(p, e, false);
    // E-stop is honored from any CRC-valid frame, before session/seq checks.
    if (e.requested_mode == static_cast<uint8_t>(Mode::ESTOP)) latch_estop(last_epoch_);
    if (r != Reject::NONE) {
      set_ack(e.session, e.seq, kMagicE1, AckResult::REJECTED, r);
      return;
    }
    bool adopted = false;
    if (!has_session_ || e.session != session_) {
      if (!e.has(E1_SESSION_SYNC)) {
        set_ack(e.session, e.seq, kMagicE1, AckResult::REJECTED, Reject::SESSION);
        return;
      }
      adopt_session(e);
      adopted = true;
    }
    if (!adopted) {
      if (has_e1_seq_ && !seq_newer(e.seq, last_e1_seq_)) {
        set_ack(e.session, e.seq, kMagicE1, AckResult::REJECTED, Reject::STALE);
        return;
      }
      if (epoch_newer(last_epoch_, e.control_epoch)) {
        set_ack(e.session, e.seq, kMagicE1, AckResult::REJECTED, Reject::EPOCH);
        return;
      }
    }
    // ---- accepted: liveness, sequence and epoch advance ----
    if (e.control_epoch != last_epoch_) has_v_ = false;  // guidance is epoch-bound
    last_epoch_ = e.control_epoch;
    last_e1_seq_ = e.seq;
    has_e1_seq_ = true;
    last_e1_ms_ = now;
    has_e1_ = true;
    failsafe_ = false;

    auto_pending_ = false;
    const uint32_t cuts_before = cut_count_;
    AckResult res = AckResult::APPLIED;
    Reject why = Reject::NONE;
    const auto reject = [&res, &why](Reject x) {
      if (res == AckResult::REJECTED) return;
      res = AckResult::REJECTED;
      why = x;
    };
    if (e.has(E1_DISARM_REQ)) disarm_hard();
    const Mode m = e.mode();
    const bool axes = e.has(E1_MANUAL_AXES_VALID);
    const bool fan_req = (e.flags & E1_FAN_MASK) != 0;
    const bool manual_cmd_present = axes || fan_req;
    switch (m) {
      case Mode::ESTOP:
        latch_estop(e.control_epoch);
        break;
      case Mode::PAUSE:
        if (e.has(E1_RESET_ESTOP) && estop_latched_) {
          if (epoch_newer(e.control_epoch, estop_epoch_)) {
            estop_latched_ = false;
          } else {
            reject(Reject::EPOCH);
          }
        }
        clear_manual();
        enter_pause(e.control_epoch);
        break;
      case Mode::MANUAL:
      case Mode::AUTO:
        if (estop_latched_) {
          clear_manual();
          reject(Reject::CONTROLLER_GATE);
          break;
        }
        if (pause_latched_) {
          if (!epoch_newer(e.control_epoch, pause_epoch_)) {
            clear_manual();
            reject(Reject::CONTROLLER_GATE);
            break;
          }
          pause_latched_ = false;
          active_mode_ = Mode::MANUAL;
        }
        if (manual_cmd_present && e.has(E1_DEADMAN)) {
          set_manual(e, now);
        } else {
          clear_manual();
          if (axes) reject(Reject::DEADMAN);
        }
        if (m == Mode::MANUAL || manual_cmd_present) {
          leave_auto();  // instant takeover, same tick
          if (res != AckResult::REJECTED && manual_cmd_present && !armed_) res = AckResult::RECEIVED;
        } else if (active_mode_ != Mode::AUTO) {
          if (!epoch_newer(e.control_epoch, auto_block_epoch_)) {
            reject(Reject::PILOT_OVERRIDE);
          } else {
            if (!has_auto_req_ || auto_req_epoch_ != e.control_epoch) {
              has_auto_req_ = true;  // a new operator request: open its entry window
              auto_req_epoch_ = e.control_epoch;
              auto_req_since_ms_ = now;
            }
            if (auto_window_expired(now)) {
              reject(Reject::CONTROLLER_GATE);  // expired; repeats never re-open it
            } else {
              auto_pending_ = true;  // a matching live E2 may complete the entry
              if (!try_enter_auto(now)) reject(Reject::CONTROLLER_GATE);
            }
          }
        }
        break;
      case Mode::FAILSAFE:
        break;  // unreachable: decode_e1 rejects modes above AUTO
    }
    // A frame without ARM_HOLD proves the operator let go since the last
    // cutoff, unless this frame is itself the cutoff (DISARM_REQ, PAUSE, ESTOP).
    if (!e.has(E1_ARM_HOLD) && cut_count_ == cuts_before) need_arm_release_ = false;
    const bool hold = e.has(E1_ARM_HOLD) && !need_arm_release_ && (m == Mode::MANUAL || m == Mode::AUTO) &&
                      !armed_ && arm_gates_ok();
    if (hold) {
      if (!arm_holding_) {
        arm_holding_ = true;
        arm_hold_since_ = now;
      }
      arm_hold_last_ = now;
    } else {
      arm_holding_ = false;
    }
    set_ack(e.session, e.seq, kMagicE1, res, why);
  }

  void on_e2(const uint8_t* p, uint32_t now) {
    if (!header_ok(p, kMagicE2)) {
      ++rx_faults_;
      set_ack(rd32(p + 2), rd16(p + 6), kMagicE2, AckResult::REJECTED, Reject::BAD_FRAME);
      return;
    }
    E2Frame g;
    const Reject r = decode_e2(p, g, false);
    if (r != Reject::NONE) {
      set_ack(g.session, g.seq, kMagicE2, AckResult::REJECTED, r);
      return;
    }
    if (!has_session_ || g.session != session_) {
      set_ack(g.session, g.seq, kMagicE2, AckResult::REJECTED, Reject::SESSION);
      return;
    }
    if (has_e2_seq_ && !seq_newer(g.seq, last_e2_seq_)) {
      set_ack(g.session, g.seq, kMagicE2, AckResult::REJECTED, Reject::STALE);
      return;
    }
    if (g.control_epoch_low != static_cast<uint8_t>(last_epoch_ & 0xFFu)) {
      set_ack(g.session, g.seq, kMagicE2, AckResult::REJECTED, Reject::EPOCH);
      return;
    }
    last_e2_seq_ = g.seq;
    has_e2_seq_ = true;
    last_e2_ms_ = now;
    has_e2_ = true;
    AckResult res = AckResult::SHADOW_LOGGED;
    if (g.source == kSourceVision) {
      e2v_ = g;
      last_v_ms_ = now;
      has_v_ = true;
      if (auto_pending_) try_enter_auto(now);
      if (armed_ && actual_mode(now) == Mode::AUTO) res = AckResult::APPLIED;
    }
    set_ack(g.session, g.seq, kMagicE2, res, Reject::NONE);
  }

  // Session / streams
  uint32_t session_ = 0;
  bool has_session_ = false;
  uint16_t last_e1_seq_ = 0, last_e2_seq_ = 0;
  bool has_e1_seq_ = false, has_e2_seq_ = false;
  uint32_t last_e1_ms_ = 0, last_e2_ms_ = 0, last_v_ms_ = 0;
  bool has_e1_ = false, has_e2_ = false, has_v_ = false;
  uint32_t last_epoch_ = 0;
  E2Frame e2v_;

  // Safety state
  bool physical_ = false, ready_ = false;
  bool needs_cycle_ = false, cycle_open_seen_ = false;
  bool has_phys_sample_ = false;
  uint32_t phys_since_ms_ = 0;     // last raw D9 change
  bool need_arm_release_ = true;   // ARM_HOLD ignored until seen released
  uint32_t cut_count_ = 0;         // disarm/cutoff events (wraps harmlessly)
  bool pause_latched_ = true;
  uint32_t pause_epoch_ = 0;
  bool estop_latched_ = false;
  uint32_t estop_epoch_ = 0;
  bool failsafe_ = false;
  bool armed_ = false, stopping_ = false;
  bool launch_done_ = false;
  bool arm_holding_ = false;
  uint32_t arm_hold_since_ = 0, arm_hold_last_ = 0;
  Mode active_mode_ = Mode::MANUAL;  // control mode beneath any latch
  uint32_t auto_block_epoch_ = 0;
  bool auto_pending_ = false;  // last accepted E1 asked for AUTO (no axes)
  bool has_auto_req_ = false;
  uint32_t auto_req_epoch_ = 0, auto_req_since_ms_ = 0;  // entry window of the latest request

  // Commands
  bool manual_valid_ = false;
  BodyCmd manual_cmd_;
  uint32_t manual_rx_ms_ = 0, manual_lease_ms_ = 0;
  AutoGuidance guidance_;
  ImuSample imu_;
  BodyCmd body_;
  MotorConditioner conditioner_;
  MotorOutputs motor_outputs_;
  bool has_tick_ = false;
  uint32_t last_tick_ms_ = 0;

  // E3 acknowledgement
  uint32_t ack_session_ = 0;
  uint16_t ack_seq_ = 0;
  uint8_t ack_magic_ = 0;
  AckResult ack_result_ = AckResult::NONE;
  Reject ack_reason_ = Reject::NONE;
  uint32_t rx_faults_ = 0;
};

}  // namespace dtr

#endif  // DTR_FLIGHT_ARBITER_H
