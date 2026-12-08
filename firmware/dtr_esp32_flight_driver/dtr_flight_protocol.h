// DTR I2C v2 wire contract: 24-byte E1/E2/E4 (Pi -> ESP32) and E3/E5 (ESP32 -> Pi).
// Little endian, no register prefix, CRC-8 poly 0x07 init 0x00 over bytes 0..22
// stored at byte 23. Header only; no Arduino dependency.
#ifndef DTR_FLIGHT_PROTOCOL_H
#define DTR_FLIGHT_PROTOCOL_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace dtr {

constexpr size_t kFrameSize = 24;
constexpr size_t kCrcOffset = 23;
constexpr uint8_t kVersion = 2;
constexpr uint8_t kMagicE1 = 0xE1;
constexpr uint8_t kMagicE2 = 0xE2;
constexpr uint8_t kMagicE3 = 0xE3;
constexpr uint8_t kMagicE4 = 0xE4;
constexpr uint8_t kMagicE5 = 0xE5;
constexpr uint8_t kDiagRevision = 1;
constexpr uint8_t kSourceVision = 0x56;  // 'V' live camera
constexpr uint8_t kSourceSim = 0x53;     // 'S' sim / replay, never drives motors
constexpr int16_t kMissingSigned = INT16_MIN;
constexpr uint16_t kMissingTravel = 0xFFFF;
constexpr uint16_t kUnknownAge = 0xFFFF;
constexpr uint16_t kMaxKnownAge = 0xFFFE;
constexpr uint8_t kNotLost = 0xFF;
constexpr uint8_t kLabelNone = 0xFF;
constexpr uint8_t kMaxTtl10ms = 30;
constexpr uint8_t kBatteryUnavailable = 0xFF;

enum class Mode : uint8_t { ESTOP = 0, PAUSE = 1, MANUAL = 2, AUTO = 3, FAILSAFE = 4 };
enum class Owner : uint8_t { NONE = 0, LOCAL_PILOT = 1, REMOTE_MANUAL = 2, VISION = 3 };
enum class AckResult : uint8_t { NONE = 0, RECEIVED = 1, APPLIED = 2, SHADOW_LOGGED = 3, REJECTED = 4 };
enum class Reject : uint8_t {
  NONE = 0, BAD_FRAME = 1, BAD_OP = 2, DEADMAN = 3, PILOT_OVERRIDE = 4,
  STALE = 5, SESSION = 6, CONTROLLER_GATE = 7, EPOCH = 8, SOURCE = 9
};
enum class Cmd : uint8_t { SEARCH = 0, TRACK = 1, LOST = 2, FAN_ON = 3, ENTER = 4, AVOID = 5 };
enum class Phase : uint8_t { BALLOON = 0, CAPTURE = 1, GOAL = 2 };

// E1 flags
constexpr uint8_t E1_DEADMAN = 0x01;
constexpr uint8_t E1_MANUAL_AXES_VALID = 0x02;
constexpr uint8_t E1_RESET_ESTOP = 0x04;
constexpr uint8_t E1_SESSION_SYNC = 0x08;
constexpr uint8_t E1_ARM_HOLD = 0x10;
constexpr uint8_t E1_DISARM_REQ = 0x20;
constexpr uint8_t E1_FAN_SUCTION = 0x40;
constexpr uint8_t E1_FAN_BLOW = 0x80;
constexpr uint8_t E1_FAN_MASK = E1_FAN_SUCTION | E1_FAN_BLOW;
constexpr uint8_t E1_RESERVED = 0x00;
// E2 flags
constexpr uint8_t E2_YAW_VALID = 0x01;
constexpr uint8_t E2_ELEV_VALID = 0x02;
constexpr uint8_t E2_TRAVEL_VALID = 0x04;
constexpr uint8_t E2_FAN_REQUESTED = 0x08;
constexpr uint8_t E2_FOLLOW_FRESH = 0x10;
constexpr uint8_t E2_END_OF_SCRIPT = 0x20;
constexpr uint8_t E2_SEARCH_RIGHT = 0x40;
constexpr uint8_t E2_SEARCH_LEFT = 0x80;
// E3 flags
constexpr uint8_t E3_ARMED = 0x01;
constexpr uint8_t E3_FAILSAFE = 0x02;
constexpr uint8_t E3_ESTOP_LATCHED = 0x04;
constexpr uint8_t E3_MANUAL_FRESH = 0x08;
constexpr uint8_t E3_VISION_FRESH = 0x10;
constexpr uint8_t E3_FAN_ACTIVE = 0x20;
constexpr uint8_t E3_PHYSICAL_ENABLE = 0x40;
constexpr uint8_t E3_NEEDS_SWITCH_CYCLE = 0x80;
// E5 build flags
constexpr uint8_t E5_DRY_RUN = 0x01;
constexpr uint8_t E5_AIRFRAME_4FAN = 0x02;
constexpr uint8_t E5_ESC_3D = 0x04;
constexpr uint8_t E5_OUTPUTS_READY = 0x08;
constexpr uint8_t E5_HW_FAULT = 0x10;
constexpr uint8_t E5_IMU_ENABLED = 0x20;
constexpr uint8_t E5_IMU_UART = 0x40;
// E5 state flags
constexpr uint8_t E5_ARM_HOLDING = 0x01;
constexpr uint8_t E5_NEED_ARM_RELEASE = 0x02;
constexpr uint8_t E5_STOPPING = 0x04;
constexpr uint8_t E5_IMU_FRESH = 0x08;
constexpr uint8_t E5_HAS_SESSION = 0x10;
constexpr uint8_t E5_PAUSE_LATCHED = 0x20;

// ---- Wrap-safe helpers --------------------------------------------------------
// True when sequence a is strictly newer than b (RFC 1982 style, 16-bit).
inline bool seq_newer(uint16_t a, uint16_t b) {
  const uint16_t d = static_cast<uint16_t>(a - b);
  return d != 0 && d < 0x8000u;
}
// True when epoch a is strictly newer than b (32-bit serial arithmetic).
inline bool epoch_newer(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) > 0; }
// True when at least dur ms have passed from then to now, across millis() wrap.
inline bool elapsed_ms(uint32_t now, uint32_t then, uint32_t dur) {
  return static_cast<uint32_t>(now - then) >= dur;
}
inline uint16_t saturate_age(uint32_t age) {
  return age >= kMaxKnownAge ? kMaxKnownAge : static_cast<uint16_t>(age);
}

// ---- Byte helpers -------------------------------------------------------------
inline uint16_t rd16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
inline int16_t rdi16(const uint8_t* p) { return static_cast<int16_t>(rd16(p)); }
inline uint32_t rd32(const uint8_t* p) {
  return static_cast<uint32_t>(rd16(p)) | (static_cast<uint32_t>(rd16(p + 2)) << 16);
}
inline void wr16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>(v >> 8);
}
inline void wri16(uint8_t* p, int16_t v) { wr16(p, static_cast<uint16_t>(v)); }
inline void wr32(uint8_t* p, uint32_t v) {
  wr16(p, static_cast<uint16_t>(v & 0xFFFFu));
  wr16(p + 2, static_cast<uint16_t>(v >> 16));
}

struct Crc8Table {
  uint8_t entry[256] = {};
  constexpr Crc8Table() {
    for (unsigned i = 0; i < 256; ++i) {
      uint8_t c = static_cast<uint8_t>(i);
      for (int bit = 0; bit < 8; ++bit) {
        const unsigned shifted = static_cast<unsigned>(c) << 1;
        c = static_cast<uint8_t>((c & 0x80u) ? (shifted ^ 0x07u) : shifted);
      }
      entry[i] = c;
    }
  }
};
inline constexpr Crc8Table kCrc8Table{};

inline uint8_t crc8(const uint8_t* data, size_t length = kCrcOffset) {
  uint8_t crc = 0;
  for (size_t i = 0; i < length; ++i) {
    crc = kCrc8Table.entry[crc ^ data[i]];
  }
  return crc;
}

// Magic, version and CRC all valid. Content may still be invalid.
inline bool header_ok(const uint8_t* p, uint8_t magic) {
  return p[0] == magic && p[1] == kVersion && p[kCrcOffset] == crc8(p);
}

// ---- Frames ---------------------------------------------------------------
struct E1Frame {
  uint32_t session = 0;
  uint16_t seq = 0;
  uint32_t control_epoch = 0;
  uint8_t requested_mode = 0;  // Mode::ESTOP..Mode::AUTO
  uint8_t flags = 0;
  uint8_t ttl_10ms = 0;
  int16_t forward_milli = 0, right_milli = 0, up_milli = 0, yaw_milli = 0;
  Mode mode() const { return static_cast<Mode>(requested_mode); }
  bool has(uint8_t f) const { return (flags & f) != 0; }
  bool axes_zero() const { return !forward_milli && !right_milli && !up_milli && !yaw_milli; }
};

struct E2Frame {
  uint32_t session = 0;
  uint16_t seq = 0;
  uint8_t source = kSourceVision;
  uint8_t cmd = 0;
  uint8_t phase = 0;
  uint8_t label = kLabelNone;
  uint8_t flags = 0;
  uint8_t control_epoch_low = 0;
  int16_t yaw_cd = kMissingSigned;
  int16_t elev_cm = kMissingSigned;
  uint16_t travel_cm = kMissingTravel;
  uint16_t age_ms = kUnknownAge;
  uint8_t lost_100ms = kNotLost;
  Cmd command() const { return static_cast<Cmd>(cmd); }
  Phase phase_enum() const { return static_cast<Phase>(phase); }
  bool has(uint8_t f) const { return (flags & f) != 0; }
};

struct E3Frame {
  uint32_t session = 0;
  uint16_t ack_seq = 0;
  uint8_t ack_magic = 0;
  uint8_t ack_result = 0;
  uint8_t reject_reason = 0;
  uint8_t actual_mode = static_cast<uint8_t>(Mode::PAUSE);
  uint8_t owner = 0;
  uint8_t flags = 0;
  uint16_t e1_age_ms = kUnknownAge;
  uint16_t e2_age_ms = kUnknownAge;
  uint16_t last_e1_seq = 0;
  uint16_t last_e2_seq = 0;
  uint8_t battery_dV = kBatteryUnavailable;
};

struct E5Frame {
  uint8_t revision = kDiagRevision;
  uint8_t build_flags = 0, state_flags = 0, imu_state = 0;
  int16_t gz = kMissingSigned, pitch = kMissingSigned, roll = kMissingSigned;
  int16_t motors[4] = {};
  uint8_t arm_hold_10ms = 0;
  uint16_t uptime_s = 0;
};

inline int16_t diag_tenths(float value, bool valid) {
  if (!valid || !isfinite(value)) return kMissingSigned;
  const float tenths = value * 10.0f;
  if (tenths <= INT16_MIN) return INT16_MIN;
  if (tenths >= INT16_MAX) return INT16_MAX;
  return static_cast<int16_t>(lroundf(tenths));
}

// ---- Encoders (no validation: tests and the status path use them) -------------
inline void encode_e1(const E1Frame& e, uint8_t out[kFrameSize]) {
  memset(out, 0, kFrameSize);
  out[0] = kMagicE1;
  out[1] = kVersion;
  wr32(out + 2, e.session);
  wr16(out + 6, e.seq);
  wr32(out + 8, e.control_epoch);
  out[12] = e.requested_mode;
  out[13] = e.flags;
  out[14] = e.ttl_10ms;
  wri16(out + 15, e.forward_milli);
  wri16(out + 17, e.right_milli);
  wri16(out + 19, e.up_milli);
  wri16(out + 21, e.yaw_milli);
  out[kCrcOffset] = crc8(out);
}

inline void encode_e2(const E2Frame& e, uint8_t out[kFrameSize]) {
  memset(out, 0, kFrameSize);
  out[0] = kMagicE2;
  out[1] = kVersion;
  wr32(out + 2, e.session);
  wr16(out + 6, e.seq);
  out[8] = e.source;
  out[9] = e.cmd;
  out[10] = e.phase;
  out[11] = e.label;
  out[12] = e.flags;
  out[13] = e.control_epoch_low;
  wri16(out + 14, e.yaw_cd);
  wri16(out + 16, e.elev_cm);
  wr16(out + 18, e.travel_cm);
  wr16(out + 20, e.age_ms);
  out[22] = e.lost_100ms;
  out[kCrcOffset] = crc8(out);
}

inline void encode_e3(const E3Frame& e, uint8_t out[kFrameSize]) {
  memset(out, 0, kFrameSize);
  out[0] = kMagicE3;
  out[1] = kVersion;
  wr32(out + 2, e.session);
  wr16(out + 6, e.ack_seq);
  out[8] = e.ack_magic;
  out[9] = e.ack_result;
  out[10] = e.reject_reason;
  out[11] = e.actual_mode;
  out[12] = e.owner;
  out[13] = e.flags;
  wr16(out + 14, e.e1_age_ms);
  wr16(out + 16, e.e2_age_ms);
  wr16(out + 18, e.last_e1_seq);
  wr16(out + 20, e.last_e2_seq);
  out[22] = e.battery_dV;
  out[kCrcOffset] = crc8(out);
}

inline void encode_e5(const E5Frame& e, uint8_t out[kFrameSize]) {
  out[0] = kMagicE5;
  out[1] = kVersion;
  out[2] = e.revision;
  out[3] = e.build_flags;
  out[4] = e.state_flags;
  out[5] = e.imu_state;
  wri16(out + 6, e.gz);
  wri16(out + 8, e.pitch);
  wri16(out + 10, e.roll);
  for (int i = 0; i < 4; ++i) wri16(out + 12 + 2 * i, e.motors[i]);
  out[20] = e.arm_hold_10ms;
  wr16(out + 21, e.uptime_s);
  out[kCrcOffset] = crc8(out);
}

// ---- Strict decoders -----------------------------------------------------------
// Each returns Reject::NONE and fills `out` only for a fully valid frame. Fields
// that pass the header check are still copied into `out` on rejection so the
// caller can echo session/seq in E3.
inline bool axis_ok(int16_t v) { return v >= -1000 && v <= 1000; }

inline Reject decode_e1(const uint8_t* p, E1Frame& out, bool check_header = true) {
  if (check_header && !header_ok(p, kMagicE1)) return Reject::BAD_FRAME;
  E1Frame e;
  e.session = rd32(p + 2);
  e.seq = rd16(p + 6);
  e.control_epoch = rd32(p + 8);
  e.requested_mode = p[12];
  e.flags = p[13];
  e.ttl_10ms = p[14];
  e.forward_milli = rdi16(p + 15);
  e.right_milli = rdi16(p + 17);
  e.up_milli = rdi16(p + 19);
  e.yaw_milli = rdi16(p + 21);
  out = e;
  if (e.session == 0) return Reject::SESSION;
  if (e.requested_mode > static_cast<uint8_t>(Mode::AUTO)) return Reject::BAD_OP;
  if (e.flags & E1_RESERVED) return Reject::BAD_FRAME;
  if ((e.flags & E1_FAN_MASK) == E1_FAN_MASK) return Reject::BAD_FRAME;
  if ((e.flags & E1_FAN_MASK) != 0 &&
      (!e.has(E1_DEADMAN) || e.mode() != Mode::MANUAL || e.has(E1_ARM_HOLD) || e.has(E1_DISARM_REQ))) {
    return Reject::BAD_FRAME;
  }
  if (!axis_ok(e.forward_milli) || !axis_ok(e.right_milli) || !axis_ok(e.up_milli) ||
      !axis_ok(e.yaw_milli)) {
    return Reject::BAD_FRAME;
  }
  if (e.has(E1_MANUAL_AXES_VALID)) {
    if (e.ttl_10ms < 1 || e.ttl_10ms > kMaxTtl10ms) return Reject::BAD_FRAME;
  } else if (e.ttl_10ms != 0 || !e.axes_zero()) {
    return Reject::BAD_FRAME;
  }
  const Mode m = e.mode();
  if (e.has(E1_RESET_ESTOP) && m != Mode::PAUSE) return Reject::BAD_OP;
  if (e.has(E1_SESSION_SYNC) && m != Mode::PAUSE && m != Mode::ESTOP) return Reject::BAD_OP;
  if (e.has(E1_ARM_HOLD) && (!e.has(E1_DEADMAN) || !e.axes_zero() || e.has(E1_DISARM_REQ))) {
    return Reject::BAD_OP;
  }
  return Reject::NONE;
}

inline bool label_ok(uint8_t label) { return label <= 7 || label == kLabelNone; }

inline Reject decode_e2(const uint8_t* p, E2Frame& out, bool check_header = true) {
  if (check_header && !header_ok(p, kMagicE2)) return Reject::BAD_FRAME;
  E2Frame e;
  e.session = rd32(p + 2);
  e.seq = rd16(p + 6);
  e.source = p[8];
  e.cmd = p[9];
  e.phase = p[10];
  e.label = p[11];
  e.flags = p[12];
  e.control_epoch_low = p[13];
  e.yaw_cd = rdi16(p + 14);
  e.elev_cm = rdi16(p + 16);
  e.travel_cm = rd16(p + 18);
  e.age_ms = rd16(p + 20);
  e.lost_100ms = p[22];
  out = e;
  if (e.session == 0) return Reject::SESSION;
  if (e.source != kSourceVision && e.source != kSourceSim) return Reject::SOURCE;
  if (e.has(E2_END_OF_SCRIPT) && e.source != kSourceSim) return Reject::SOURCE;
  if (e.cmd > static_cast<uint8_t>(Cmd::AVOID) || e.phase > static_cast<uint8_t>(Phase::GOAL) ||
      !label_ok(e.label)) {
    return Reject::BAD_OP;
  }
  if (e.has(E2_SEARCH_LEFT) && e.has(E2_SEARCH_RIGHT)) return Reject::BAD_FRAME;
  if (e.has(E2_YAW_VALID) == (e.yaw_cd == kMissingSigned)) return Reject::BAD_FRAME;
  if (e.has(E2_ELEV_VALID) == (e.elev_cm == kMissingSigned)) return Reject::BAD_FRAME;
  if (e.has(E2_TRAVEL_VALID) == (e.travel_cm == kMissingTravel)) return Reject::BAD_FRAME;
  return Reject::NONE;
}

// E3 decoder (used by tests and by anyone mirroring the Pi side).
inline bool decode_e3(const uint8_t* p, E3Frame& out) {
  if (!header_ok(p, kMagicE3)) return false;
  E3Frame e;
  e.session = rd32(p + 2);
  e.ack_seq = rd16(p + 6);
  e.ack_magic = p[8];
  e.ack_result = p[9];
  e.reject_reason = p[10];
  e.actual_mode = p[11];
  e.owner = p[12];
  e.flags = p[13];
  e.e1_age_ms = rd16(p + 14);
  e.e2_age_ms = rd16(p + 16);
  e.last_e1_seq = rd16(p + 18);
  e.last_e2_seq = rd16(p + 20);
  e.battery_dV = p[22];
  const bool rejected = e.ack_result == static_cast<uint8_t>(AckResult::REJECTED);
  if (e.ack_result > static_cast<uint8_t>(AckResult::REJECTED) ||
      e.reject_reason > static_cast<uint8_t>(Reject::SOURCE) || rejected != (e.reject_reason != 0) ||
      (e.ack_result == 0 && e.ack_magic != 0) ||
      (e.ack_result != 0 && e.ack_magic != kMagicE1 && e.ack_magic != kMagicE2) ||
      e.actual_mode > static_cast<uint8_t>(Mode::FAILSAFE) ||
      e.owner > static_cast<uint8_t>(Owner::VISION)) {
    return false;
  }
  out = e;
  return true;
}

inline bool decode_e5(const uint8_t* p, E5Frame& out) {
  if (!header_ok(p, kMagicE5) || p[2] != kDiagRevision) return false;
  out.revision = p[2];
  out.build_flags = p[3];
  out.state_flags = p[4];
  out.imu_state = p[5];
  out.gz = rdi16(p + 6);
  out.pitch = rdi16(p + 8);
  out.roll = rdi16(p + 10);
  for (int i = 0; i < 4; ++i) out.motors[i] = rdi16(p + 12 + 2 * i);
  out.arm_hold_10ms = p[20];
  out.uptime_s = rd16(p + 21);
  return true;
}

}  // namespace dtr

#endif  // DTR_FLIGHT_PROTOCOL_H
