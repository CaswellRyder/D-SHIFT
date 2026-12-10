// Host unit tests for the DTR ESP32-S3 flight driver (C++17).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>

#include "../dtr_actuator_hal.h"
#include "../dtr_auto_guidance.h"
#include "../dtr_config.h"
#include "../dtr_flight_arbiter.h"
#include "../dtr_flight_protocol.h"

using namespace dtr;
using Frame = std::array<uint8_t, kFrameSize>;

static int g_checks = 0;
static int g_failures = 0;
#define CHECK(cond)                                                     \
  do {                                                                  \
    ++g_checks;                                                         \
    if (!(cond)) {                                                      \
      ++g_failures;                                                     \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
    }                                                                   \
  } while (0)
#define CHECK_NEAR(a, b, eps) CHECK(std::fabs(static_cast<double>(a) - static_cast<double>(b)) <= (eps))

static std::string hex(const uint8_t* p, size_t n = kFrameSize) {
  static const char* digits = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < n; ++i) {
    s += digits[p[i] >> 4];
    s += digits[p[i] & 0x0F];
  }
  return s;
}
static void seal(Frame& f) { f[kCrcOffset] = crc8(f.data()); }
static uint8_t u8(int v) { return static_cast<uint8_t>(v); }
static uint8_t m8(Mode m) { return static_cast<uint8_t>(m); }
static uint8_t r8(Reject r) { return static_cast<uint8_t>(r); }
static uint8_t a8(AckResult a) { return static_cast<uint8_t>(a); }

// ------------------------------------------------------------- Pi model --
struct Pi {
  uint32_t session = 0x12345678u;
  uint16_t seq = 0;
  uint16_t e2seq = 0;
  uint32_t epoch = 1;

  Frame e1(Mode m, uint8_t flags = 0, int f = 0, int r = 0, int u = 0, int y = 0, uint8_t ttl = 0) {
    E1Frame e;
    e.session = session;
    e.seq = ++seq;
    e.control_epoch = epoch;
    e.requested_mode = m8(m);
    e.flags = flags;
    e.ttl_10ms = (flags & E1_MANUAL_AXES_VALID) ? (ttl ? ttl : u8(20)) : ttl;
    e.forward_milli = static_cast<int16_t>(f);
    e.right_milli = static_cast<int16_t>(r);
    e.up_milli = static_cast<int16_t>(u);
    e.yaw_milli = static_cast<int16_t>(y);
    Frame out{};
    encode_e1(e, out.data());
    return out;
  }
  Frame sync() { return e1(Mode::PAUSE, E1_SESSION_SYNC); }
  Frame pause(uint8_t extra = 0) { return e1(Mode::PAUSE, extra); }
  Frame manual(int f = 0, int r = 0, int u = 0, int y = 0, uint8_t ttl = 20) {
    return e1(Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID, f, r, u, y, ttl);
  }
  Frame manual_idle() { return e1(Mode::MANUAL); }
  Frame arm_hold() { return e1(Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID | E1_ARM_HOLD); }
  Frame autonomy() { return e1(Mode::AUTO); }
  Frame e2(Cmd c, uint8_t flags = 0, int16_t yaw_cd = kMissingSigned, int16_t elev = kMissingSigned,
           uint16_t travel = kMissingTravel, uint16_t age = kUnknownAge, uint8_t source = kSourceVision,
           Phase ph = Phase::BALLOON, uint8_t lost = kNotLost) {
    E2Frame g;
    g.session = session;
    g.seq = ++e2seq;
    g.source = source;
    g.cmd = static_cast<uint8_t>(c);
    g.phase = static_cast<uint8_t>(ph);
    g.label = c == Cmd::SEARCH ? kLabelNone : u8(1);
    g.flags = flags;
    if (yaw_cd != kMissingSigned) g.flags |= E2_YAW_VALID;
    if (elev != kMissingSigned) g.flags |= E2_ELEV_VALID;
    if (travel != kMissingTravel) g.flags |= E2_TRAVEL_VALID;
    g.control_epoch_low = static_cast<uint8_t>(epoch & 0xFFu);
    g.yaw_cd = yaw_cd;
    g.elev_cm = elev;
    g.travel_cm = travel;
    g.age_ms = age;
    g.lost_100ms = lost;
    Frame out{};
    encode_e2(g, out.data());
    return out;
  }
  Frame track(int16_t yaw_cd = 450, int16_t elev = -30) {
    return e2(Cmd::TRACK, E2_FOLLOW_FRESH, yaw_cd, elev, 250, 40);
  }
};

// --------------------------------------------------------- arbiter rig --
struct Rig {
  FlightArbiter a;
  uint32_t now = 0;
  bool phys = true;
  bool ready = true;
  uint32_t ticks = 0;
  BodyCmd prev;
  float max_jump = 0.0f;  // largest per-tick axis change while not hard-cut

  explicit Rig(uint32_t start = 0) : now(start) { a.update(now, phys, ready); }
  E3Frame st() {
    uint8_t b[kFrameSize];
    a.encode_status(b, now);
    E3Frame s;
    const bool ok = decode_e3(b, s);
    CHECK(ok);
    return s;
  }
  E3Frame send(const Frame& f) {
    a.on_frame(f.data(), f.size(), now);
    a.update(now, phys, ready);
    return st();
  }
  void tick() {
    a.control_tick(now);
    const BodyCmd& b = a.body();
    const bool cut = b.neutral() && !a.armed() && !a.stopping();
    if (!cut) {
      max_jump = std::max(max_jump, std::fabs(b.forward - prev.forward));
      max_jump = std::max(max_jump, std::fabs(b.right - prev.right));
      max_jump = std::max(max_jump, std::fabs(b.up - prev.up));
      max_jump = std::max(max_jump, std::fabs(b.yaw - prev.yaw));
    }
    prev = b;
    ++ticks;
  }
  // Advance in 10 ms steps; control tick every 20 ms; `every50` models the Pi cycle.
  void run(uint32_t ms, const std::function<void()>& every50 = nullptr) {
    for (uint32_t t = 10; t <= ms; t += 10) {
      now += 10;
      if (every50 && t % 50 == 0) every50();
      a.update(now, phys, ready);
      if (t % 20 == 0) tick();
      st();  // every status frame must satisfy the Go-side decoder rules
    }
  }
};

// Sync, resume to MANUAL at a newer epoch, hold neutral ARM for 2.1 s.
static void bring_up_armed(Rig& rig, Pi& pi) {
  rig.send(pi.sync());
  pi.epoch++;
  rig.send(pi.manual_idle());
  rig.run(2100, [&] { rig.send(pi.arm_hold()); });
  CHECK(rig.a.armed());
}

// ============================================================== protocol ==
static void test_golden_vectors() {
  std::printf("golden vectors (cross-check byte-for-byte with Go):\n");
  const uint32_t session = 0x12345678u;
  struct Golden {
    const char* name;
    Frame bytes;
    const char* expect;
  };
  Golden g[6];

  E1Frame sync;
  sync.session = session;
  sync.seq = 1;
  sync.control_epoch = 1;
  sync.requested_mode = m8(Mode::PAUSE);
  sync.flags = E1_SESSION_SYNC;
  encode_e1(sync, g[0].bytes.data());
  g[0].name = "E1 pause+session_sync";
  g[0].expect = "e1027856341201000100000001080000000000000000005c";

  E1Frame held;
  held.session = session;
  held.seq = 2;
  held.control_epoch = 2;
  held.requested_mode = m8(Mode::MANUAL);
  held.flags = E1_DEADMAN | E1_MANUAL_AXES_VALID;
  held.ttl_10ms = 20;
  held.forward_milli = 500;
  held.right_milli = -250;
  held.up_milli = 1000;
  held.yaw_milli = -1000;
  encode_e1(held, g[1].bytes.data());
  g[1].name = "E1 manual held";
  g[1].expect = "e10278563412020002000000020314f40106ffe80318fc2a";

  E1Frame autonomy;
  autonomy.session = session;
  autonomy.seq = 3;
  autonomy.control_epoch = 3;
  autonomy.requested_mode = m8(Mode::AUTO);
  encode_e1(autonomy, g[2].bytes.data());
  g[2].name = "E1 auto";
  g[2].expect = "e1027856341203000300000003000000000000000000005a";

  E2Frame search;
  search.session = session;
  search.seq = 1;
  search.source = kSourceVision;
  search.cmd = static_cast<uint8_t>(Cmd::SEARCH);
  search.phase = static_cast<uint8_t>(Phase::BALLOON);
  search.label = kLabelNone;
  search.flags = E2_SEARCH_LEFT;
  search.control_epoch_low = 3;
  search.lost_100ms = 12;
  encode_e2(search, g[3].bytes.data());
  g[3].name = "E2 live search";
  g[3].expect = "e202785634120100560000ff800300800080ffffffff0c17";

  E2Frame track;
  track.session = session;
  track.seq = 2;
  track.source = kSourceVision;
  track.cmd = static_cast<uint8_t>(Cmd::TRACK);
  track.phase = static_cast<uint8_t>(Phase::BALLOON);
  track.label = 1;
  track.flags = E2_YAW_VALID | E2_ELEV_VALID | E2_TRAVEL_VALID | E2_FOLLOW_FRESH;
  track.control_epoch_low = 3;
  track.yaw_cd = 450;
  track.elev_cm = -30;
  track.travel_cm = 250;
  track.age_ms = 40;
  track.lost_100ms = kNotLost;
  encode_e2(track, g[4].bytes.data());
  g[4].name = "E2 live track";
  g[4].expect = "e202785634120200560100011703c201e2fffa002800ff1c";

  E3Frame applied;
  applied.session = session;
  applied.ack_seq = 3;
  applied.ack_magic = kMagicE1;
  applied.ack_result = a8(AckResult::APPLIED);
  applied.reject_reason = 0;
  applied.actual_mode = m8(Mode::AUTO);
  applied.owner = static_cast<uint8_t>(Owner::VISION);
  applied.flags = E3_ARMED | E3_VISION_FRESH | E3_PHYSICAL_ENABLE;
  applied.e1_age_ms = 12;
  applied.e2_age_ms = 30;
  applied.last_e1_seq = 3;
  applied.last_e2_seq = 2;
  applied.battery_dV = kBatteryUnavailable;
  encode_e3(applied, g[5].bytes.data());
  g[5].name = "E3 applied auto";
  g[5].expect = "e302785634120300e102000303510c001e0003000200ffc0";

  for (const Golden& v : g) {
    const std::string h = hex(v.bytes.data());
    std::printf("  %-22s %s\n", v.name, h.c_str());
    std::string want = v.expect;
    want.erase(std::remove(want.begin(), want.end(), ' '), want.end());
    if (h != want) std::printf("  (expected %s)\n", want.c_str());
    CHECK(h == want);
    CHECK(v.bytes[kCrcOffset] == crc8(v.bytes.data()));
  }

  // Decoders accept every golden frame and round-trip every field.
  E1Frame d1;
  CHECK(decode_e1(g[1].bytes.data(), d1) == Reject::NONE);
  CHECK(d1.session == session && d1.seq == 2 && d1.control_epoch == 2 && d1.ttl_10ms == 20);
  CHECK(d1.forward_milli == 500 && d1.right_milli == -250 && d1.up_milli == 1000 && d1.yaw_milli == -1000);
  CHECK(decode_e1(g[0].bytes.data(), d1) == Reject::NONE && d1.has(E1_SESSION_SYNC));
  CHECK(decode_e1(g[2].bytes.data(), d1) == Reject::NONE && d1.mode() == Mode::AUTO);
  E2Frame d2;
  CHECK(decode_e2(g[3].bytes.data(), d2) == Reject::NONE && d2.lost_100ms == 12 && d2.has(E2_SEARCH_LEFT));
  CHECK(decode_e2(g[4].bytes.data(), d2) == Reject::NONE);
  CHECK(d2.yaw_cd == 450 && d2.elev_cm == -30 && d2.travel_cm == 250 && d2.age_ms == 40 && d2.label == 1);
  E3Frame d3;
  CHECK(decode_e3(g[5].bytes.data(), d3));
  CHECK(d3.ack_seq == 3 && d3.actual_mode == m8(Mode::AUTO) && d3.e2_age_ms == 30 && d3.battery_dV == 0xFF);

  // Every single-bit corruption of every golden frame is rejected.
  int flips = 0, caught = 0;
  for (const Golden& v : g) {
    for (size_t bit = 0; bit < kFrameSize * 8; ++bit) {
      Frame f = v.bytes;
      f[bit / 8] = static_cast<uint8_t>(f[bit / 8] ^ (1u << (bit % 8)));
      ++flips;
      bool rejected = true;
      if (v.bytes[0] == kMagicE1) {
        E1Frame x;
        rejected = decode_e1(f.data(), x) != Reject::NONE;
      } else if (v.bytes[0] == kMagicE2) {
        E2Frame x;
        rejected = decode_e2(f.data(), x) != Reject::NONE;
      } else {
        E3Frame x;
        rejected = !decode_e3(f.data(), x);
      }
      if (rejected) ++caught;
    }
  }
  CHECK(flips == 6 * 192 && caught == flips);
}

static Frame e1_bytes(const E1Frame& e) {
  Frame f{};
  encode_e1(e, f.data());
  return f;
}
static Reject e1_verdict(const E1Frame& e) {
  const Frame f = e1_bytes(e);
  E1Frame out;
  return decode_e1(f.data(), out);
}
static Reject e2_verdict(const E2Frame& e) {
  Frame f{};
  encode_e2(e, f.data());
  E2Frame out;
  return decode_e2(f.data(), out);
}

static void test_e1_validation() {
  E1Frame base;
  base.session = 7;
  base.seq = 1;
  base.control_epoch = 1;
  base.requested_mode = m8(Mode::MANUAL);
  CHECK(e1_verdict(base) == Reject::NONE);

  E1Frame e = base;
  e.session = 0;
  CHECK(e1_verdict(e) == Reject::SESSION);
  e = base;
  e.requested_mode = 4;
  CHECK(e1_verdict(e) == Reject::BAD_OP);
  for (uint8_t bit : {u8(0x40), u8(0x80), u8(0xC0)}) {
    e = base;
    e.flags = bit;  // manual fan flags without DEADMAN (or both together) rejected
    CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  }
  // Valid manual fan flags require DEADMAN + MANUAL + no ARM_HOLD/DISARM_REQ.
  e = base;
  e.flags = E1_DEADMAN | E1_FAN_SUCTION;
  CHECK(e1_verdict(e) == Reject::NONE);
  e.flags = E1_DEADMAN | E1_FAN_BLOW;
  CHECK(e1_verdict(e) == Reject::NONE);
  e.flags = E1_DEADMAN | E1_FAN_SUCTION | E1_FAN_BLOW;
  CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  e.flags = E1_DEADMAN | E1_ARM_HOLD | E1_FAN_SUCTION;
  CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  e = base;
  e.requested_mode = m8(Mode::AUTO);
  e.flags = E1_DEADMAN | E1_FAN_SUCTION;
  CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  e = base;
  e.forward_milli = 10;  // axes without MANUAL_AXES_VALID
  CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  e = base;
  e.ttl_10ms = 5;  // ttl without MANUAL_AXES_VALID
  CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  e = base;
  e.flags = E1_DEADMAN | E1_MANUAL_AXES_VALID;
  e.ttl_10ms = 0;
  CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  e.ttl_10ms = 31;
  CHECK(e1_verdict(e) == Reject::BAD_FRAME);
  e.ttl_10ms = 30;
  CHECK(e1_verdict(e) == Reject::NONE);
  e.ttl_10ms = 1;
  CHECK(e1_verdict(e) == Reject::NONE);
  for (int axis = 0; axis < 4; ++axis) {
    for (int v : {-1001, 1001, -32768, 32767}) {
      E1Frame x = e;
      const int16_t value = static_cast<int16_t>(v);
      if (axis == 0) x.forward_milli = value;
      if (axis == 1) x.right_milli = value;
      if (axis == 2) x.up_milli = value;
      if (axis == 3) x.yaw_milli = value;
      CHECK(e1_verdict(x) == Reject::BAD_FRAME);
    }
    E1Frame x = e;
    if (axis == 0) x.forward_milli = -1000;
    if (axis == 1) x.right_milli = 1000;
    if (axis == 2) x.up_milli = -1000;
    if (axis == 3) x.yaw_milli = 1000;
    CHECK(e1_verdict(x) == Reject::NONE);
  }
  e = base;
  e.flags = E1_RESET_ESTOP;  // only on PAUSE
  CHECK(e1_verdict(e) == Reject::BAD_OP);
  e.requested_mode = m8(Mode::PAUSE);
  CHECK(e1_verdict(e) == Reject::NONE);
  e.requested_mode = m8(Mode::ESTOP);
  CHECK(e1_verdict(e) == Reject::BAD_OP);
  e = base;
  e.flags = E1_SESSION_SYNC;  // only on PAUSE / ESTOP
  CHECK(e1_verdict(e) == Reject::BAD_OP);
  e.requested_mode = m8(Mode::AUTO);
  CHECK(e1_verdict(e) == Reject::BAD_OP);
  e.requested_mode = m8(Mode::PAUSE);
  CHECK(e1_verdict(e) == Reject::NONE);
  e.requested_mode = m8(Mode::ESTOP);
  CHECK(e1_verdict(e) == Reject::NONE);
  e = base;
  e.flags = E1_ARM_HOLD;  // needs DEADMAN
  CHECK(e1_verdict(e) == Reject::BAD_OP);
  e.flags = E1_ARM_HOLD | E1_DEADMAN;
  CHECK(e1_verdict(e) == Reject::NONE);
  e.flags = E1_ARM_HOLD | E1_DEADMAN | E1_MANUAL_AXES_VALID;
  e.ttl_10ms = 20;
  CHECK(e1_verdict(e) == Reject::NONE);
  e.up_milli = 1;  // must be neutral
  CHECK(e1_verdict(e) == Reject::BAD_OP);
  e.up_milli = 0;
  e.flags |= E1_DISARM_REQ;  // contradictory
  CHECK(e1_verdict(e) == Reject::BAD_OP);

  // Bad magic / version / CRC.
  Frame f = e1_bytes(base);
  E1Frame out;
  f[1] = 1;
  seal(f);
  CHECK(decode_e1(f.data(), out) == Reject::BAD_FRAME);
  f = e1_bytes(base);
  f[0] = kMagicE2;
  seal(f);
  CHECK(decode_e1(f.data(), out) == Reject::BAD_FRAME);
  f = e1_bytes(base);
  f[kCrcOffset] = static_cast<uint8_t>(f[kCrcOffset] ^ 0x01);
  CHECK(decode_e1(f.data(), out) == Reject::BAD_FRAME);
}

static void test_e2_validation() {
  E2Frame base;
  base.session = 7;
  base.seq = 1;
  base.cmd = static_cast<uint8_t>(Cmd::TRACK);
  CHECK(e2_verdict(base) == Reject::NONE);
  E2Frame g = base;
  g.session = 0;
  CHECK(e2_verdict(g) == Reject::SESSION);
  g = base;
  g.source = 'X';
  CHECK(e2_verdict(g) == Reject::SOURCE);
  g = base;
  g.flags = E2_END_OF_SCRIPT;
  CHECK(e2_verdict(g) == Reject::SOURCE);
  g.source = kSourceSim;
  CHECK(e2_verdict(g) == Reject::NONE);
  g = base;
  g.cmd = 6;
  CHECK(e2_verdict(g) == Reject::BAD_OP);
  g = base;
  g.phase = 3;
  CHECK(e2_verdict(g) == Reject::BAD_OP);
  g = base;
  g.label = 8;
  CHECK(e2_verdict(g) == Reject::BAD_OP);
  g.label = 7;
  CHECK(e2_verdict(g) == Reject::NONE);
  g = base;
  g.flags = E2_SEARCH_LEFT | E2_SEARCH_RIGHT;
  CHECK(e2_verdict(g) == Reject::BAD_FRAME);
  g = base;
  g.flags = E2_YAW_VALID;  // valid flag with sentinel
  CHECK(e2_verdict(g) == Reject::BAD_FRAME);
  g.yaw_cd = 0;
  CHECK(e2_verdict(g) == Reject::NONE);
  g.flags = 0;  // value without the flag
  CHECK(e2_verdict(g) == Reject::BAD_FRAME);
  g = base;
  g.flags = E2_ELEV_VALID;
  CHECK(e2_verdict(g) == Reject::BAD_FRAME);
  g.elev_cm = -5;
  CHECK(e2_verdict(g) == Reject::NONE);
  g.flags = 0;
  CHECK(e2_verdict(g) == Reject::BAD_FRAME);
  g = base;
  g.flags = E2_TRAVEL_VALID;
  CHECK(e2_verdict(g) == Reject::BAD_FRAME);
  g.travel_cm = 0;
  CHECK(e2_verdict(g) == Reject::NONE);
  g.flags = 0;
  CHECK(e2_verdict(g) == Reject::BAD_FRAME);
}

static void test_wrap_helpers() {
  CHECK(seq_newer(1, 0));
  CHECK(seq_newer(0, 0xFFFF));
  CHECK(seq_newer(5, 0xFFFE));
  CHECK(!seq_newer(0xFFFF, 0));
  CHECK(!seq_newer(9, 9));
  CHECK(seq_newer(0x7FFF, 0));
  CHECK(!seq_newer(0x8000, 0));
  CHECK(epoch_newer(0, 0xFFFFFFFFu));
  CHECK(!epoch_newer(3, 3));
  CHECK(!epoch_newer(2, 3));
  CHECK(elapsed_ms(5, 0xFFFFFFF0u, 21));
  CHECK(!elapsed_ms(5, 0xFFFFFFF0u, 22));
  CHECK(elapsed_ms(100, 100, 0));
  CHECK(!elapsed_ms(100, 100, 1));
  CHECK(saturate_age(70000) == kMaxKnownAge);
  CHECK(saturate_age(0xFFFE) == kMaxKnownAge);
  CHECK(saturate_age(12) == 12);
}

// ============================================================ guidance ==
static E2Frame decoded(const Frame& f) {
  E2Frame g;
  CHECK(decode_e2(f.data(), g) == Reject::NONE);
  return g;
}

static void test_guidance() {
  Pi pi;
  AutoGuidance ag;
  // SEARCH repeats its sweep with a balanced 4-cycle vertical altitude pattern
  // (mid -> high -> mid -> low -> mid) and defaults to forward-blade RIGHT yaw.
  constexpr uint32_t period = kSearchTurnMs + kSearchObserveMs;
  constexpr uint32_t scan = period * kSearchMaxSteps;
  constexpr uint32_t cycle = scan + kSearchRelocateMoveMs + kSearchObserveMs;
  static constexpr float kAltDir[4] = {1.0f, -1.0f, -1.0f, 1.0f};
  for (uint32_t t = 0; t <= 4 * cycle; t += 20) {
    const bool holding = t >= cycle;
    const E2Frame g = decoded(pi.e2(Cmd::SEARCH, holding ? E2_FAN_REQUESTED : 0));
    const BodyCmd c = ag.update(g, true, 1000 + t);
    const uint32_t within_cycle = t % cycle;
    const uint32_t cidx = t / cycle;
    const bool turning = within_cycle < scan && within_cycle % period < kSearchTurnMs;
    const bool moving = within_cycle >= scan && within_cycle < scan + kSearchRelocateMoveMs;
    CHECK_NEAR(c.yaw, turning ? kSearchYaw : 0.0f, 1e-6);
    CHECK_NEAR(c.forward, moving ? kSearchRelocateForward : 0.0f, 1e-6);
    const float relocate_up = kAltDir[cidx % 4u] * kSearchRelocateUp;
    CHECK_NEAR(c.up, moving ? relocate_up : 0.0f, 1e-6);
    CHECK(c.right == 0.0f && c.fan_on == holding);
  }
  CHECK(ag.search_step() == 0);
  ImuSample spinning;
  spinning.valid = true;
  spinning.yaw_rate_deg_s = 20.0f;
  const auto search = decoded(pi.e2(Cmd::SEARCH));
  const uint32_t start = 1000 + 4 * cycle;
  const BodyCmd observe = ag.update(search, true, start + kSearchTurnMs, spinning);
  CHECK(observe.yaw < 0.0f && observe.forward == 0.0f && observe.up == 0.0f);
  const BodyCmd relocate = ag.update(search, true, start + scan, spinning);
  CHECK(relocate.yaw < 0.0f && relocate.forward > 0.0f && relocate.up > 0.0f);
  // Non-SEARCH command resets the sweep; default and SEARCH_RIGHT turn right, SEARCH_LEFT reverses left.
  ag.update(decoded(pi.e2(Cmd::LOST)), true, 100000);
  CHECK(!ag.searching());
  CHECK_NEAR(ag.update(decoded(pi.e2(Cmd::SEARCH, E2_SEARCH_RIGHT)), true, 100020).yaw, kSearchYaw, 1e-6);
  // Direction latches per step: a mid-turn flip waits for the next step.
  CHECK_NEAR(ag.update(decoded(pi.e2(Cmd::SEARCH, E2_SEARCH_LEFT)), true, 100400).yaw, kSearchYaw, 1e-6);
  CHECK_NEAR(ag.update(decoded(pi.e2(Cmd::SEARCH, E2_SEARCH_LEFT)), true, 100020 + period).yaw, -kSearchYaw,
             1e-6);
  // Stale resets the sweep too.
  CHECK(ag.update(decoded(pi.e2(Cmd::SEARCH)), false, 110000).neutral());
  CHECK(!ag.searching());
  ag.update(decoded(pi.e2(Cmd::SEARCH)), true, 110020);
  CHECK(ag.searching() && ag.search_step() == 0);

  // TRACK: yaw-first, yaw-gated forward.
  BodyCmd c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 1000, 50)), true, 120000);
  CHECK_NEAR(c.yaw, (10.0f - kYawDeadbandDeg) * kYawKpPerDeg, 1e-5);
  CHECK_NEAR(c.up, (50.0f - kElevDeadbandCm) * kElevKpPerCm, 1e-5);
  CHECK_NEAR(c.forward, kTrackForward * (1.0f - 10.0f / kYawGateDeg), 1e-5);
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 150, 3)), true, 120020);
  CHECK(c.yaw == 0.0f && c.up == 0.0f);  // inside deadbands
  CHECK_NEAR(c.forward, kTrackForward * (1.0f - 1.5f / kYawGateDeg), 1e-5);
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, -1500)), true, 120040);
  CHECK(c.forward == 0.0f && c.yaw < 0.0f);  // outside the yaw gate: turn only
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 0, kMissingSigned, 30)), true, 120060);
  CHECK_NEAR(c.forward, kTrackForward * kApproachMinScale, 1e-5);  // close: slow approach
  c = ag.update(decoded(pi.e2(Cmd::TRACK, 0, 500, 50, kMissingTravel, 900)), true, 120080);
  CHECK(c.neutral());  // frozen sighting (not fresh, age > 800): never chase
  c = ag.update(decoded(pi.e2(Cmd::TRACK, 0, 500, kMissingSigned, kMissingTravel, 800)), true, 120100);
  CHECK(c.forward > 0.0f && c.yaw > 0.0f);  // recent sighting by age
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, kMissingSigned, 40)), true, 70120);
  CHECK(c.forward == 0.0f && c.yaw == 0.0f && c.up > 0.0f);  // no bearing: no forward

  // LOST: immediate motion neutral while retaining requested suction in CAPTURE or GOAL.
  c = ag.update(decoded(pi.e2(Cmd::LOST, E2_FAN_REQUESTED, 400)), true, 71000);
  CHECK(c.neutral() && !c.fan_on);
  c = ag.update(decoded(pi.e2(Cmd::LOST, E2_FAN_REQUESTED, 400, kMissingSigned, kMissingTravel, kUnknownAge,
                              kSourceVision, Phase::CAPTURE)),
                true, 71020);
  CHECK(c.neutral() && c.fan_on);
  const auto goal_loss = decoded(pi.e2(Cmd::LOST, E2_FAN_REQUESTED, 400, kMissingSigned, kMissingTravel,
                                      220, kSourceVision, Phase::GOAL, 2));
  c = ag.update(goal_loss, true, 71040);
  CHECK(c.neutral() && c.fan_on && c.fan > 0.0f);
  c = ag.update(goal_loss, false, 71060);
  CHECK(c.neutral() && !c.fan_on);

  // FAN_ON: gentler centering, slow forward, fan on.
  c = ag.update(decoded(pi.e2(Cmd::FAN_ON, E2_FOLLOW_FRESH, 1000, 50)), true, 72000);
  CHECK(c.fan_on);
  CHECK_NEAR(c.yaw, (10.0f - kYawDeadbandDeg) * kYawKpPerDeg * kFanCenterGainScale, 1e-5);
  CHECK_NEAR(c.forward, kFanForward * (1.0f - 10.0f / kYawGateDeg), 1e-5);
  CHECK(c.forward < kTrackForward);
  auto occluded = decoded(pi.e2(Cmd::FAN_ON, E2_FAN_REQUESTED, kMissingSigned, kMissingSigned,
                                kMissingTravel, kUnknownAge, kSourceVision, Phase::CAPTURE));
  occluded.label = kLabelNone;
  c = ag.update(occluded, true, 72020);
  CHECK_NEAR(c.forward, kFanForward, 1e-5);
  CHECK(c.yaw == 0.0f && c.up == 0.0f && c.fan > 0.0f);
  c = ag.update(occluded, false, 72040);
  CHECK(c.neutral() && !c.fan_on);

  // ENTER: aligned pass-through, then bounded coast when frozen.
  c = ag.update(decoded(pi.e2(Cmd::ENTER, E2_FOLLOW_FRESH, 0)), true, 73000);
  CHECK_NEAR(c.forward, kEnterForward, 1e-5);
  const auto frozen = decoded(pi.e2(Cmd::ENTER, 0, 300, kMissingSigned, kMissingTravel,
                                    kUnknownAge, kSourceVision, Phase::BALLOON, 0));
  c = ag.update(frozen, true, 73020);
  CHECK(ag.coasting());
  CHECK_NEAR(c.forward, kEnterCoastForward, 1e-5);
  CHECK(c.yaw == 0.0f && c.up == 0.0f);  // never steers toward a frozen target
  c = ag.update(frozen, true, 73020 + kEnterCoastMs - 20);
  CHECK(c.forward > 0.0f);
  c = ag.update(frozen, true, 73020 + kEnterCoastMs);
  CHECK(c.neutral());
  c = ag.update(decoded(pi.e2(Cmd::ENTER, E2_FOLLOW_FRESH, 0)), true, 76000);
  CHECK(!ag.coasting() && c.forward > 0.0f);  // fresh target ends the coast

  // AVOID: turn away from the wrong goal; default left.
  c = ag.update(decoded(pi.e2(Cmd::AVOID, E2_FOLLOW_FRESH, 500, 20)), true, 77000);
  CHECK_NEAR(c.yaw, -kAvoidYaw, 1e-6);
  CHECK(c.forward == 0.0f && c.up == 0.0f);
  c = ag.update(decoded(pi.e2(Cmd::AVOID, E2_FOLLOW_FRESH, -500)), true, 77020);
  CHECK_NEAR(c.yaw, kAvoidYaw, 1e-6);
  c = ag.update(decoded(pi.e2(Cmd::AVOID)), true, 77040);
  CHECK_NEAR(c.yaw, -kAvoidYaw, 1e-6);

  // Stale or non-'V' guidance: neutral and fan off.
  CHECK(ag.update(decoded(pi.e2(Cmd::FAN_ON, E2_FOLLOW_FRESH, 0)), false, 78000).neutral());
  CHECK(!ag.update(decoded(pi.e2(Cmd::FAN_ON, E2_FOLLOW_FRESH, 0)), false, 78000).fan_on);
  const BodyCmd sim = ag.update(
      decoded(pi.e2(Cmd::FAN_ON, E2_FOLLOW_FRESH, 0, kMissingSigned, kMissingTravel, 10, kSourceSim)), true, 78020);
  CHECK(sim.neutral() && !sim.fan_on);

  // Vision-rate yaw damping: closing bearing reduces turning command vs static error.
  {
    AutoGuidance damp;
    const BodyCmd s1 = damp.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 1000, 0)), true, 90000);
    // Bearing shrinks from 10.0 deg to 7.0 deg over 100 ms (-30 deg/s closing rate).
    const auto sample = decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 700, 0, kMissingTravel, 100));
    const BodyCmd s2 = damp.update(sample, true, 90100);
    const float pure_p = AutoGuidance::yaw_cmd(7.0f, 1.0f);
    CHECK(s1.yaw > pure_p);
    CHECK(s2.yaw < pure_p && s2.yaw > 0.0f);
    CHECK(damp.yaw_rate_deg_s() < 0.0f);
    CHECK_NEAR(damp.update(sample, true, 90140).yaw, s2.yaw, 1e-6);
    const auto forwarded = decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 700, 0, kMissingTravel, 180));
    CHECK_NEAR(damp.update(forwarded, true, 90180).yaw, s2.yaw, 1e-6);
    CHECK_NEAR(damp.update(forwarded, true, 90460).yaw, pure_p, 1e-6);
  }

  // GOAL phase ENTER begins one scoring window even if the hoop stays visible or reappears.
  {
    const auto confirmed = decoded(pi.e2(Cmd::ENTER, E2_FAN_REQUESTED, 600, 20, 80, 20,
                                         kSourceVision, Phase::GOAL));
    const auto lost = decoded(pi.e2(Cmd::ENTER, E2_FAN_REQUESTED, 600, 20, 40, 80,
                                    kSourceVision, Phase::GOAL, 0));
    const auto invalid = decoded(pi.e2(Cmd::ENTER, E2_FOLLOW_FRESH | E2_FAN_REQUESTED, kMissingSigned,
                                       20, 40, 800, kSourceVision, Phase::GOAL));
    for (bool loses_hoop : {false, true}) {
      AutoGuidance goal_ag;
      const BodyCmd wait = goal_ag.update(invalid, true, 94800);
      CHECK(!goal_ag.coasting() && wait.neutral() && wait.fan > 0.0f);
      const BodyCmd frozen_first = goal_ag.update(lost, true, 94900);
      CHECK(!goal_ag.coasting() && frozen_first.neutral() && frozen_first.fan > 0.0f);
      for (uint32_t t = 0; t < kEnterCoastMs; t += kControlPeriodMs) {
        const bool lost_now = loses_hoop && t > 0;
        const BodyCmd approach = goal_ag.update(lost_now ? lost : confirmed, true, 95000 + t);
        CHECK(goal_ag.coasting() && approach.forward > 0.0f && approach.fan > 0.0f);
        CHECK(lost_now ? (approach.yaw == 0.0f && approach.up == 0.0f)
                       : (approach.yaw > 0.0f && approach.up > 0.0f));
      }
      for (uint32_t t = kEnterCoastMs; t < kEnterCoastMs + kEnterBlowMs; t += kControlPeriodMs) {
        const BodyCmd blow = goal_ag.update(confirmed, true, 95000 + t);
        CHECK(blow.neutral() && blow.fan == kFanBlowThrottle && blow.fan_on);
      }
      const uint32_t end = 95000 + kEnterCoastMs + kEnterBlowMs;
      const BodyCmd done = goal_ag.update(confirmed, true, end);
      CHECK(done.neutral() && !done.fan_on);
      CHECK(goal_ag.update(search, true, end + kControlPeriodMs).yaw > 0.0f && !goal_ag.coasting());
    }
  }

  // Authority: no command, however extreme, exceeds kAutoAuthority.
  float peak = 0.0f;
  for (int yaw = -18000; yaw <= 18000; yaw += 750) {
    for (int elev = -3000; elev <= 3000; elev += 500) {
      for (uint8_t cmd = 0; cmd <= 5; ++cmd) {
        const BodyCmd x = ag.update(decoded(pi.e2(static_cast<Cmd>(cmd), E2_FOLLOW_FRESH, static_cast<int16_t>(yaw),
                                                  static_cast<int16_t>(elev), 1000, 10)),
                                    true, 80000);
        peak = std::max({peak, std::fabs(x.forward), std::fabs(x.right), std::fabs(x.up), std::fabs(x.yaw)});
      }
    }
  }
  CHECK(peak <= kAutoAuthority + 1e-6f);
}

// ======================================================= mixer + slew ==
static void test_mixer_and_slew() {
#if DTR_AIRFRAME_4FAN
  // Physical 4-fan centerline layout:
  // m[0] = Black deck Lift Z, m[1] = Yellow tail Yaw, m[2] = Yellow mid-aft Fwd, m[3] = White front Capture.
  BodyCmd c;
  c.up = 0.5f;
  MotorOutputs o = mix(c);
  CHECK(o.m[MOTOR_LIFT] > 400 && o.m[MOTOR_YAW] == 0 && o.m[MOTOR_FORWARD] == 0 && o.m[MOTOR_CAPTURE] == 0);

  // Neutral deadband stays exact 0; small non-zero command jumps above sensorless cogging floor.
  c = BodyCmd();
  c.yaw = 0.01f;
  CHECK(mix(c).zero());
  c.yaw = 0.05f;
  o = mix(c);
  CHECK(o.m[MOTOR_YAW] >= static_cast<int16_t>(kMotorMinSpin[MOTOR_YAW] * 1000.0f));

  // Asymmetric curved 3-blade prop gain in 3D mode: reverse yaw scales higher than forward yaw.
  c = BodyCmd();
  c.yaw = 0.30f;
  const int16_t fwd_yaw = mix(c).m[MOTOR_YAW];
  c.yaw = -0.30f;
  const int16_t rev_yaw = mix(c).m[MOTOR_YAW];
#if DTR_ESC_3D_MODE
  CHECK(fwd_yaw > 0 && rev_yaw < 0 && -rev_yaw > fwd_yaw);
  // Active descent and forward braking work in 3D mode.
  c = BodyCmd();
  c.up = -0.4f;
  c.forward = -0.4f;
  o = mix(c);
  CHECK(o.m[MOTOR_LIFT] < 0 && o.m[MOTOR_FORWARD] < 0);
  CHECK(pulse_us_for_channel(MOTOR_YAW, 0) == PWM_3D_NEUTRAL_US);
  CHECK(pulse_us_for_channel(MOTOR_YAW, 1000) == PWM_3D_NEUTRAL_US + PWM_3D_HALF_SPAN_US);
  CHECK(pulse_us_for_channel(MOTOR_YAW, -1000) == PWM_3D_NEUTRAL_US - PWM_3D_HALF_SPAN_US);
#else
  CHECK(fwd_yaw > 0 && rev_yaw == 0);
  c = BodyCmd();
  c.up = -0.7f;
  c.forward = -0.5f;
  CHECK(mix(c).zero());
  CHECK(pulse_us_for_channel(MOTOR_LIFT, 0) == PWM_MIN_US);
  CHECK(pulse_us_for_channel(MOTOR_LIFT, 1000) == PWM_MAX_US);
#endif

  // Front capture fan aerodynamic coupling feedforward onto mid-aft forward fan.
  c = BodyCmd();
  c.fan = kFanThrottle;
  c.fan_on = true;
  o = mix(c);
  CHECK(o.m[MOTOR_CAPTURE] > 400 && o.m[MOTOR_FORWARD] > 0);
#if DTR_ESC_3D_MODE
  c.fan = kFanBlowThrottle;
  o = mix(c);
  CHECK(o.m[MOTOR_CAPTURE] < -400 && o.m[MOTOR_FORWARD] < 0);
#endif

  // Stateful MotorConditioner: zero-crossing dwell + cross-motor reversal stagger.
#if DTR_ESC_3D_MODE
  {
    MotorConditioner cond;
    BodyCmd pos;
    pos.yaw = 0.4f;
    pos.forward = 0.4f;
    MotorOutputs out = cond.step(pos, false, 1000);
    CHECK(out.m[MOTOR_YAW] > 0 && out.m[MOTOR_FORWARD] > 0);
    // Both axes command opposite sign simultaneously.
    BodyCmd neg;
    neg.yaw = -0.4f;
    neg.forward = -0.4f;
    out = cond.step(neg, false, 1020);
    CHECK(out.m[MOTOR_YAW] == 0 && out.m[MOTOR_FORWARD] == 0);
    CHECK(cond.dwelling(MOTOR_YAW) && cond.dwelling(MOTOR_FORWARD));
    // Still inside 80 ms dwell at t=1080: both remain neutral.
    out = cond.step(neg, false, 1080);
    CHECK(out.m[MOTOR_YAW] == 0 && out.m[MOTOR_FORWARD] == 0);
    // At t=1100 (80 ms dwell elapsed): stagger allows ONLY the first motor to reverse!
    out = cond.step(neg, false, 1100);
    CHECK(out.m[MOTOR_YAW] < 0 && out.m[MOTOR_FORWARD] == 0);
    // 20 ms later (inside 40 ms stagger): second motor still waits at neutral.
    out = cond.step(neg, false, 1120);
    CHECK(out.m[MOTOR_YAW] < 0 && out.m[MOTOR_FORWARD] == 0);
    // 40 ms after first reversal (t=1140): second motor now reverses cleanly!
    out = cond.step(neg, false, 1140);
    CHECK(out.m[MOTOR_YAW] < 0 && out.m[MOTOR_FORWARD] < 0);
  }
#endif
#else
  BodyCmd c;
  c.up = 0.3f;
  c.yaw = 0.2f;
  MotorOutputs o = mix(c);
  CHECK(o.m[MOTOR_LEFT] == 500 && o.m[MOTOR_RIGHT] == 100 && o.m[MOTOR_FORWARD] == 0 && o.m[MOTOR_AUX] == 0);
  // Yaw-preserving saturation: up gives way so the differential survives.
  c = BodyCmd();
  c.up = 0.8f;
  c.yaw = 0.5f;
  o = mix(c);
  CHECK(o.m[MOTOR_LEFT] == 1000 && o.m[MOTOR_RIGHT] == 0);
  c.yaw = -0.5f;
  o = mix(c);
  CHECK(o.m[MOTOR_LEFT] == 0 && o.m[MOTOR_RIGHT] == 1000);
  c = BodyCmd();
  c.up = 1.0f;
  c.right = 0.4f;
  c.yaw = 0.4f;  // diff = 0.8 -> up limited to 0.2
  o = mix(c);
  CHECK(o.m[MOTOR_LEFT] == 1000 && o.m[MOTOR_RIGHT] == 0);
  c = BodyCmd();
  c.right = 0.9f;
  c.yaw = 0.9f;  // diff clamps at 1
  o = mix(c);
  CHECK(o.m[MOTOR_LEFT] == 1000 && o.m[MOTOR_RIGHT] == 0);
  c = BodyCmd();
  c.up = -0.7f;  // no reverse lift
  c.forward = -0.5f;  // no reverse thrust
  o = mix(c);
  CHECK(o.zero());
  c = BodyCmd();
  c.forward = 0.42f;
  c.fan_on = true;
  o = mix(c);
  CHECK(o.m[MOTOR_FORWARD] == 420 && o.m[MOTOR_AUX] == static_cast<int16_t>(kFanThrottle * 1000.0f));
  c = BodyCmd();
  c.up = 0.6f;
  o = mix(c);
  CHECK(o.m[MOTOR_LEFT] == 600 && o.m[MOTOR_RIGHT] == 600);

  CHECK(pulse_us_for(0) == PWM_MIN_US && pulse_us_for(1000) == PWM_MAX_US && pulse_us_for(5000) == PWM_MAX_US);
  CHECK(pulse_us_for(500) == PWM_MIN_US + (PWM_MAX_US - PWM_MIN_US) / 2);
  CHECK(duty_for_pulse_us(1000) == 819 && duty_for_pulse_us(1250) == 1024);
#endif

  // Slew: increases at up_rate, decreases at down_rate, sign change splits.
  CHECK_NEAR(slew_axis(0.0f, 1.0f, 4.0f, 5.0f, 0.02f), 0.08f, 1e-6);
  CHECK_NEAR(slew_axis(1.0f, 0.0f, 4.0f, 5.0f, 0.02f), 0.9f, 1e-6);
  CHECK_NEAR(slew_axis(0.05f, -1.0f, 4.0f, 5.0f, 0.02f), -0.04f, 1e-6);  // 10 ms down, 10 ms up
  CHECK_NEAR(slew_axis(0.5f, 0.45f, 4.0f, 5.0f, 0.02f), 0.45f, 1e-6);
  CHECK_NEAR(slew_axis(-0.3f, -0.6f, 2.0f, 5.0f, 0.02f), -0.34f, 1e-6);
  CHECK(slew_axis(0.3f, 0.9f, 2.0f, 5.0f, 0.0f) == 0.3f);
}

// ============================================================= arbiter ==
static void test_boot_and_session() {
  Rig rig;
  Pi pi;
  E3Frame s = rig.st();
  CHECK(s.actual_mode == m8(Mode::PAUSE) && s.owner == 0 && s.ack_result == a8(AckResult::NONE));
  CHECK(s.ack_magic == 0 && s.session == 0 && s.e1_age_ms == kUnknownAge && s.e2_age_ms == kUnknownAge);
  CHECK(s.flags == E3_PHYSICAL_ENABLE && s.battery_dV == 0xFF);
  CHECK(rig.a.pause_latched() && !rig.a.armed());

  // Unknown session without SESSION_SYNC: rejected, session echoed for the Pi.
  s = rig.send(pi.manual_idle());
  CHECK(s.ack_result == a8(AckResult::REJECTED) && s.reject_reason == r8(Reject::SESSION));
  CHECK(s.session == pi.session && s.ack_magic == kMagicE1 && s.ack_seq == pi.seq);
  CHECK(s.e1_age_ms == kUnknownAge);  // rejected frames do not count as liveness
  // E2 before any session: rejected.
  s = rig.send(pi.track());
  CHECK(s.reject_reason == r8(Reject::SESSION) && s.ack_magic == kMagicE2);

  s = rig.send(pi.sync());
  CHECK(s.ack_result == a8(AckResult::APPLIED) && s.actual_mode == m8(Mode::PAUSE));
  CHECK(rig.a.session() == pi.session && !rig.a.needs_switch_cycle());  // first session: no cycle
  CHECK(s.e1_age_ms == 0 && s.last_e1_seq == pi.seq);

  // Same epoch cannot resume.
  s = rig.send(pi.manual_idle());
  CHECK(s.reject_reason == r8(Reject::CONTROLLER_GATE) && s.actual_mode == m8(Mode::PAUSE));
  CHECK(s.e1_age_ms == 0 && s.last_e1_seq == pi.seq);  // but it is accepted as liveness
  pi.epoch++;
  s = rig.send(pi.manual_idle());
  CHECK(s.ack_result == a8(AckResult::APPLIED) && s.actual_mode == m8(Mode::MANUAL));
  CHECK(s.owner == static_cast<uint8_t>(Owner::REMOTE_MANUAL) && !(s.flags & E3_ARMED));

  // Re-sync on the same session is idempotent: no switch cycle, just PAUSE.
  s = rig.send(pi.sync());
  CHECK(s.ack_result == a8(AckResult::APPLIED) && s.actual_mode == m8(Mode::PAUSE));
  CHECK(!rig.a.needs_switch_cycle());

  // Duplicate / older sequence: STALE. Epoch regression: EPOCH.
  Frame dup = pi.manual_idle();
  rig.send(dup);
  s = rig.send(dup);
  CHECK(s.reject_reason == r8(Reject::STALE));
  pi.epoch--;
  s = rig.send(pi.pause());
  CHECK(s.reject_reason == r8(Reject::EPOCH));
}

static void test_arming() {
  {
    Rig rig;
    Pi pi;
    rig.send(pi.sync());
    pi.epoch++;
    rig.send(pi.manual_idle());
    rig.run(1950, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed() && rig.a.arm_holding());
    E3Frame s = rig.st();
    CHECK(s.ack_result == a8(AckResult::RECEIVED));  // axes accepted, not yet armed
    rig.run(100, [&] { rig.send(pi.arm_hold()); });
    CHECK(rig.a.armed());
    s = rig.st();
    CHECK((s.flags & E3_ARMED) && s.actual_mode == m8(Mode::MANUAL));
    CHECK(rig.a.outputs().zero());  // armed at neutral: still nothing spinning
  }
  {
    // Interrupting the hold restarts the 2 s timer.
    Rig rig;
    Pi pi;
    rig.send(pi.sync());
    pi.epoch++;
    rig.send(pi.manual_idle());
    rig.run(1500, [&] { rig.send(pi.arm_hold()); });
    rig.send(pi.manual());  // DEADMAN but no ARM_HOLD
    rig.run(1500, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed());
    rig.run(600, [&] { rig.send(pi.arm_hold()); });
    CHECK(rig.a.armed());
  }
  {
    // D9 open during the hold resets it. A hold carried across the cutoff is
    // ignored; after a release, closing again needs a full 2 s.
    Rig rig;
    Pi pi;
    rig.send(pi.sync());
    pi.epoch++;
    rig.send(pi.manual_idle());
    rig.run(1500, [&] { rig.send(pi.arm_hold()); });
    rig.phys = false;
    rig.run(100, [&] { rig.send(pi.arm_hold()); });
    CHECK(!(rig.st().flags & E3_PHYSICAL_ENABLE) && rig.a.need_arm_release());
    rig.phys = true;
    rig.run(3000, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed() && !rig.a.arm_holding() && rig.a.need_arm_release());
    rig.send(pi.manual());  // operator lets go of ARM
    CHECK(!rig.a.need_arm_release());
    rig.run(1900, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed());
    rig.run(200, [&] { rig.send(pi.arm_hold()); });
    CHECK(rig.a.armed());
  }
  {
    // Every disarm/cutoff latches the release requirement: serial disarm,
    // DISARM_REQ, PAUSE, ESTOP and FAILSAFE. A held ARM never re-arms.
    const std::function<void(Rig&, Pi&)> cuts[] = {
        [](Rig& r, Pi&) { r.a.local_disarm(); },
        [](Rig& r, Pi& p) { r.send(p.e1(Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID | E1_DISARM_REQ)); },
        [](Rig& r, Pi& p) { r.send(p.e1(Mode::MANUAL, E1_DISARM_REQ)); },  // the DISARM frame itself is no release
        [](Rig& r, Pi& p) {
          r.send(p.pause());
          p.epoch++;
        },
        [](Rig& r, Pi& p) {
          r.send(p.e1(Mode::ESTOP));
          p.epoch++;
          r.send(p.pause(E1_RESET_ESTOP));
          p.epoch++;
        },
        [](Rig& r, Pi& p) {
          r.run(300);  // E1 silence: FAILSAFE + PAUSE
          p.epoch++;
        },
    };
    for (const auto& cut : cuts) {
      Rig rig;
      Pi pi;
      bring_up_armed(rig, pi);
      cut(rig, pi);
      CHECK(!rig.a.armed() && rig.a.need_arm_release());
      rig.run(2500, [&] { rig.send(pi.arm_hold()); });
      CHECK(!rig.a.armed() && rig.a.need_arm_release());
      rig.send(pi.manual());  // released (MANUAL also resumes after a pause)
      CHECK(!rig.a.need_arm_release());
      rig.run(2100, [&] { rig.send(pi.arm_hold()); });
      CHECK(rig.a.armed());
    }
  }
  {
    // A release observed while D9 is still open does not count: the cutoff is
    // still in force, so ARM must be seen released after D9 closes.
    Rig rig;
    Pi pi;
    bring_up_armed(rig, pi);
    rig.phys = false;
    rig.run(200, [&] { rig.send(pi.manual()); });
    CHECK(rig.a.need_arm_release());
    rig.phys = true;
    rig.run(2500, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed());
    rig.send(pi.manual());
    rig.run(2100, [&] { rig.send(pi.arm_hold()); });
    CHECK(rig.a.armed());
  }
  {
    // Missing ARM_HOLD frames (Pi silence > lease) break the hold.
    Rig rig;
    Pi pi;
    rig.send(pi.sync());
    pi.epoch++;
    rig.send(pi.manual_idle());
    rig.run(1000, [&] { rig.send(pi.arm_hold()); });
    rig.run(200, [&] { rig.send(pi.manual_idle()); });
    rig.run(1500, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed());
  }
  {
    // Gates: paused, outputs not ready, D9 open -> never arms.
    Rig rig;
    Pi pi;
    rig.send(pi.sync());
    rig.run(2500, [&] { rig.send(pi.arm_hold()); });  // same epoch: still paused
    CHECK(!rig.a.armed() && rig.a.pause_latched());
    pi.epoch++;
    rig.ready = false;
    rig.run(2500, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed());
    rig.ready = true;
    rig.phys = false;
    rig.run(2500, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed());
  }
}

static void test_manual_flight() {
  Rig rig;
  Pi pi;
  bring_up_armed(rig, pi);
  int up = 500;
  rig.run(400, [&] { rig.send(pi.manual(0, 0, up, 0)); });
  E3Frame s = rig.st();
  CHECK(s.ack_result == a8(AckResult::APPLIED) && (s.flags & E3_MANUAL_FRESH));
  MotorOutputs o = rig.a.outputs();
#if DTR_AIRFRAME_4FAN
  CHECK(o.m[MOTOR_LIFT] > 450 && o.m[MOTOR_YAW] == 0 && o.m[MOTOR_FORWARD] == 0);
#else
  CHECK(o.m[MOTOR_LEFT] == 500 && o.m[MOTOR_RIGHT] == 500 && o.m[MOTOR_FORWARD] == 0);
#endif
  CHECK(rig.max_jump <= kManualSlewPerS * 0.02f + 1e-4f);

  // Forward + yaw.
  rig.run(400, [&] { rig.send(pi.manual(600, 0, 0, 300)); });
  o = rig.a.outputs();
#if DTR_AIRFRAME_4FAN
  CHECK(o.m[MOTOR_FORWARD] > 550 && o.m[MOTOR_YAW] > 250 && o.m[MOTOR_LIFT] == 0);
  // Manual fan suction and blow with DEADMAN.
  rig.run(400, [&] { rig.send(pi.e1(Mode::MANUAL, E1_DEADMAN | E1_FAN_SUCTION)); });
  CHECK((rig.st().flags & E3_FAN_ACTIVE) && rig.a.outputs().m[MOTOR_CAPTURE] > 400);
#if DTR_ESC_3D_MODE
  rig.run(500, [&] { rig.send(pi.e1(Mode::MANUAL, E1_DEADMAN | E1_FAN_BLOW)); });
  CHECK((rig.st().flags & E3_FAN_ACTIVE) && rig.a.outputs().m[MOTOR_CAPTURE] < -400);
#endif
#else
  CHECK(o.m[MOTOR_FORWARD] == 600 && o.m[MOTOR_LEFT] == 300 && o.m[MOTOR_RIGHT] == 0);
#endif

  // Release (no axes): ramps to neutral, stays armed.
  rig.run(400, [&] { rig.send(pi.manual_idle()); });
  CHECK(rig.a.armed() && rig.a.outputs().zero() && !(rig.st().flags & E3_MANUAL_FRESH));

  // Lease expiry with the Pi still alive but no new axes frames inside the lease.
  rig.send(pi.manual(0, 0, 800, 0, 5));  // 50 ms lease
  rig.run(40);
  CHECK(rig.a.manual_fresh(rig.now));
  rig.run(20);
  CHECK(!rig.a.manual_fresh(rig.now));
  // ttl is capped at kManualLeaseMaxMs.
  rig.send(pi.manual(0, 0, 800, 0, 30));  // 300 ms requested -> 250 ms
  rig.run(240);
  CHECK(rig.a.manual_fresh(rig.now));
  rig.run(10);
  CHECK(!rig.a.manual_fresh(rig.now) && rig.st().actual_mode == m8(Mode::MANUAL));
  rig.send(pi.manual_idle());
  rig.run(200, [&] { rig.send(pi.manual_idle()); });
  CHECK(rig.a.armed());

  // MANUAL_AXES_VALID without DEADMAN: rejected, neutral.
  s = rig.send(pi.e1(Mode::MANUAL, E1_MANUAL_AXES_VALID, 0, 0, 700, 0, 20));
  CHECK(s.reject_reason == r8(Reject::DEADMAN) && !(s.flags & E3_MANUAL_FRESH));
  CHECK(rig.a.armed());
}

static void test_auto_and_takeover() {
  Rig rig;
  Pi pi;
  bring_up_armed(rig, pi);

  // AUTO without fresh vision: gated.
  pi.epoch++;
  E3Frame s = rig.send(pi.autonomy());
  CHECK(s.reject_reason == r8(Reject::CONTROLLER_GATE) && s.actual_mode == m8(Mode::MANUAL));
  // Sim guidance never counts as vision.
  s = rig.send(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 0, kMissingSigned, kMissingTravel, 10, kSourceSim));
  CHECK(s.ack_result == a8(AckResult::SHADOW_LOGGED) && !(s.flags & E3_VISION_FRESH));
  s = rig.send(pi.autonomy());
  CHECK(s.reject_reason == r8(Reject::CONTROLLER_GATE));
  // Live vision in MANUAL (no pending AUTO request) is shadow-logged.
  rig.send(pi.manual_idle());
  s = rig.send(pi.track());
  CHECK(s.ack_result == a8(AckResult::SHADOW_LOGGED) && (s.flags & E3_VISION_FRESH));
  CHECK(s.ack_magic == kMagicE2 && s.last_e2_seq == pi.e2seq && s.e2_age_ms == 0);
  // Wrong epoch / stale / foreign E2.
  Frame wrong = pi.track();
  wrong[13] = static_cast<uint8_t>(wrong[13] + 1);
  seal(wrong);
  s = rig.send(wrong);
  CHECK(s.reject_reason == r8(Reject::EPOCH));
  Frame old = pi.track();
  rig.send(old);
  s = rig.send(old);
  CHECK(s.reject_reason == r8(Reject::STALE));
  Pi stranger;
  stranger.session = 0x0BADF00Du;
  stranger.epoch = pi.epoch;
  s = rig.send(stranger.track());
  CHECK(s.reject_reason == r8(Reject::SESSION) && s.session == stranger.session);

  s = rig.send(pi.autonomy());
  CHECK(s.ack_result == a8(AckResult::APPLIED) && s.actual_mode == m8(Mode::AUTO));
  CHECK(s.owner == static_cast<uint8_t>(Owner::VISION) && (s.flags & E3_ARMED));
  s = rig.send(pi.track());
  CHECK(s.ack_result == a8(AckResult::APPLIED));

  // Golden E3 from a real AUTO state.
  uint8_t live[kFrameSize];
  rig.a.encode_status(live, rig.now);
  std::printf("  %-22s %s\n", "E3 live auto (rig)", hex(live).c_str());

  // TRACK 4.5 deg right, 30 cm low: yaw right, forward, no lift (down is buoyancy).
  rig.run(kAutoLaunchClimbMs + 1000, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.track());
  });
  BodyCmd b = rig.a.body();
  CHECK(b.yaw > 0.0f && b.forward > 0.0f && b.up < 0.0f);
  CHECK(rig.max_jump <= kStopSlewPerS * 0.02f + 1e-4f);
  MotorOutputs o = rig.a.outputs();
#if DTR_AIRFRAME_4FAN
  CHECK(o.m[MOTOR_FORWARD] > 0 && o.m[MOTOR_YAW] > 0);
#if DTR_ESC_3D_MODE
  CHECK(o.m[MOTOR_LIFT] < 0);
#else
  CHECK(o.m[MOTOR_LIFT] == 0);
#endif
#else
  CHECK(o.m[MOTOR_FORWARD] > 0 && o.m[MOTOR_LEFT] > o.m[MOTOR_RIGHT]);
#endif

  // E2 goes stale inside AUTO: ramps to neutral, stays AUTO, VISION_FRESH=0.
  rig.run(600, [&] { rig.send(pi.autonomy()); });
  s = rig.st();
  CHECK(s.actual_mode == m8(Mode::AUTO) && !(s.flags & E3_VISION_FRESH) && rig.a.body().neutral());
  CHECK(rig.a.armed());

  // FAN_ON in AUTO drives the aux motor and reports FAN_ACTIVE.
  rig.run(200, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.e2(Cmd::FAN_ON, E2_FOLLOW_FRESH | E2_FAN_REQUESTED, 0, 0, 40, 10, kSourceVision, Phase::CAPTURE));
  });
  s = rig.st();
  CHECK((s.flags & E3_FAN_ACTIVE) && rig.a.outputs().m[MOTOR_AUX] > 0);

  // Instant takeover: one held manual E1 while in AUTO, even tagged AUTO.
  const float before = rig.a.body().forward;
  s = rig.send(pi.e1(Mode::AUTO, E1_DEADMAN | E1_MANUAL_AXES_VALID, 0, 0, 0, -400, 20));
  CHECK(s.actual_mode == m8(Mode::MANUAL) && s.owner == static_cast<uint8_t>(Owner::REMOTE_MANUAL));
  CHECK(s.ack_result == a8(AckResult::APPLIED) && (s.flags & E3_ARMED) && (s.flags & E3_MANUAL_FRESH));
  CHECK(rig.a.body().forward == before);  // smooth: no jump at the handoff itself
  // Same epoch cannot go back to AUTO.
  rig.send(pi.track());
  s = rig.send(pi.autonomy());
  CHECK(s.reject_reason == r8(Reject::PILOT_OVERRIDE) && s.actual_mode == m8(Mode::MANUAL));
  // Newer epoch can.
  pi.epoch++;
  rig.send(pi.manual_idle());
  rig.send(pi.track());
  s = rig.send(pi.autonomy());
  CHECK(s.actual_mode == m8(Mode::AUTO));
  // Takeover with a plain MANUAL request.
  rig.run(200, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.track());
  });
  rig.max_jump = 0.0f;
  s = rig.send(pi.manual_idle());
  CHECK(s.actual_mode == m8(Mode::MANUAL) && rig.a.armed());
  rig.run(300, [&] { rig.send(pi.manual_idle()); });
  CHECK(rig.a.body().neutral() && rig.max_jump <= kStopSlewPerS * 0.02f + 1e-4f);

  // DISARM_REQ from AUTO: instant zero, back to MANUAL, re-entry needs re-arm + newer epoch.
  pi.epoch++;
  rig.send(pi.manual_idle());
  rig.send(pi.track());
  rig.send(pi.autonomy());
  rig.run(300, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.track());
  });
  CHECK(!rig.a.outputs().zero());
  s = rig.send(pi.e1(Mode::AUTO, E1_DISARM_REQ));
  CHECK(!(s.flags & E3_ARMED) && rig.a.outputs().zero() && s.actual_mode == m8(Mode::MANUAL));
  rig.send(pi.track());
  s = rig.send(pi.autonomy());
  CHECK(s.reject_reason == r8(Reject::PILOT_OVERRIDE));
}

static void test_launch_climb_and_cutoffs() {
  auto start_launch = [](Rig& rig, Pi& pi) {
    bring_up_armed(rig, pi);
    rig.send(pi.e2(Cmd::SEARCH));
    CHECK(rig.send(pi.autonomy()).actual_mode == m8(Mode::AUTO));
    CHECK(rig.a.guidance().launching());
  };
  auto keep_vision = [](Rig& rig, Pi& pi) {
    rig.send(pi.autonomy());
    rig.send(pi.e2(Cmd::SEARCH));
  };

  Rig normal;
  Pi pilot;
  start_launch(normal, pilot);
  normal.run(kAutoLaunchClimbMs - kControlPeriodMs, [&] { keep_vision(normal, pilot); });
  CHECK_NEAR(normal.a.body().forward, kAutoLaunchForward, 1e-6);
  CHECK_NEAR(normal.a.body().up, kAutoLaunchUp, 1e-6);
  CHECK(!normal.a.body().fan_on && normal.a.body().yaw == 0.0f);
  normal.run(kControlPeriodMs);
  CHECK(!normal.a.guidance().launching() && normal.a.guidance().searching());
  CHECK(normal.a.body().yaw > 0.0f);

  AutoGuidance gyro_launch;
  ImuSample rotating;
  rotating.valid = true;
  rotating.yaw_rate_deg_s = 20.0f;
  gyro_launch.start_launch(UINT32_MAX - 50);
  const auto motion = gyro_launch.update(decoded(pilot.track()), true, 20, rotating);
  CHECK(motion.up == kAutoLaunchUp && motion.forward == kAutoLaunchForward && motion.yaw < 0.0f);

  enum class Cut { TAKEOVER, PAUSE, SWITCH_OPEN, ESTOP, STALE_E1, STALE_E2 };
  for (const auto cut : {Cut::TAKEOVER, Cut::PAUSE, Cut::SWITCH_OPEN, Cut::ESTOP,
                         Cut::STALE_E1, Cut::STALE_E2}) {
    Rig rig;
    Pi pi;
    start_launch(rig, pi);
    rig.run(200, [&] { keep_vision(rig, pi); });
    switch (cut) {
      case Cut::TAKEOVER:
        CHECK(rig.send(pi.manual()).actual_mode == m8(Mode::MANUAL));
        break;
      case Cut::PAUSE:
        CHECK(rig.send(pi.pause()).actual_mode == m8(Mode::PAUSE));
        break;
      case Cut::SWITCH_OPEN:
        rig.phys = false;
        rig.a.update(rig.now, rig.phys, rig.ready);
        CHECK(rig.a.outputs().zero());
        break;
      case Cut::ESTOP:
        CHECK(rig.send(pi.e1(Mode::ESTOP)).actual_mode == m8(Mode::ESTOP));
        CHECK(rig.a.outputs().zero());
        break;
      case Cut::STALE_E1:
        rig.run(270, [&] { rig.send(pi.e2(Cmd::SEARCH)); });
        CHECK(rig.st().actual_mode == m8(Mode::FAILSAFE));
        break;
      case Cut::STALE_E2:
        rig.run(kE2TimeoutMs, [&] { rig.send(pi.autonomy()); });
        CHECK(!(rig.st().flags & E3_VISION_FRESH));
        break;
    }
    CHECK(!rig.a.guidance().launching());
    if (cut == Cut::TAKEOVER) {
      CHECK(rig.a.armed());
      pi.epoch++;
      rig.send(pi.manual_idle());
      rig.send(pi.e2(Cmd::LOST));
      CHECK(rig.send(pi.autonomy()).actual_mode == m8(Mode::AUTO));
      CHECK(!rig.a.guidance().launching());
    }
    if (cut == Cut::STALE_E2) {
      CHECK(rig.send(pi.e2(Cmd::LOST)).actual_mode == m8(Mode::AUTO));
      CHECK(!rig.a.guidance().launching());
    }
  }

  Rig airborne;
  Pi already_flying;
  bring_up_armed(airborne, already_flying);
  airborne.send(already_flying.e2(Cmd::SEARCH, E2_FAN_REQUESTED, kMissingSigned, kMissingSigned,
                                 kMissingTravel, kUnknownAge, kSourceVision, Phase::GOAL));
  CHECK(airborne.send(already_flying.autonomy()).actual_mode == m8(Mode::AUTO));
  CHECK(!airborne.a.guidance().launching());
}

static void test_auto_entry_pi_cycle() {
  // The Pi's motor loop: E1 (newly bumped epoch, AUTO) then E2 in the same cycle.
  Rig rig;
  Pi pi;
  bring_up_armed(rig, pi);
  rig.send(pi.track());
  pi.epoch++;
  E3Frame s = rig.send(pi.autonomy());
  CHECK(s.reject_reason == r8(Reject::CONTROLLER_GATE));  // E2 from the old epoch no longer counts
  s = rig.send(pi.track());
  CHECK(s.ack_magic == kMagicE2 && s.ack_result == a8(AckResult::APPLIED) && s.actual_mode == m8(Mode::AUTO));
  // A pending request is cancelled by any other E1: E2 alone never starts AUTO.
  Rig r2;
  Pi p2;
  bring_up_armed(r2, p2);
  p2.epoch++;
  r2.send(p2.autonomy());
  r2.send(p2.manual_idle());
  s = r2.send(p2.track());
  CHECK(s.actual_mode == m8(Mode::MANUAL) && s.ack_result == a8(AckResult::SHADOW_LOGGED));
  // Not armed: the E2 cannot complete the entry either.
  Rig r3;
  Pi p3;
  r3.send(p3.sync());
  p3.epoch++;
  r3.send(p3.autonomy());
  s = r3.send(p3.track());
  CHECK(s.actual_mode == m8(Mode::MANUAL) && !r3.a.armed());

  // Entry window: vision inside kAutoEntryWindowMs of the request completes it.
  Rig r4;
  Pi p4;
  bring_up_armed(r4, p4);
  p4.epoch++;
  r4.run(350, [&] { r4.send(p4.autonomy()); });
  CHECK(r4.st().actual_mode == m8(Mode::MANUAL) && r4.a.auto_pending());
  r4.run(50, [&] {
    r4.send(p4.autonomy());
    r4.send(p4.track());
  });
  CHECK(r4.st().actual_mode == m8(Mode::AUTO));

  // Pi keeps repeating the AUTO request; vision appears seconds later. The
  // stale request never engages AUTO: REJECTED / CONTROLLER_GATE, MANUAL.
  Rig r5;
  Pi p5;
  bring_up_armed(r5, p5);
  p5.epoch++;
  r5.run(3000, [&] { r5.send(p5.autonomy()); });
  CHECK(!r5.a.auto_pending());
  s = r5.send(p5.autonomy());
  CHECK(s.ack_result == a8(AckResult::REJECTED) && s.reject_reason == r8(Reject::CONTROLLER_GATE));
  CHECK(!r5.a.auto_pending() && s.actual_mode == m8(Mode::MANUAL));
  s = r5.send(p5.track());
  CHECK(s.actual_mode == m8(Mode::MANUAL) && s.ack_result == a8(AckResult::SHADOW_LOGGED));
  r5.run(1000, [&] {
    r5.send(p5.autonomy());
    r5.send(p5.track());
  });
  CHECK(r5.st().actual_mode == m8(Mode::MANUAL) && r5.a.armed());
  // A fresh operator request (newer epoch) with live vision engages.
  p5.epoch++;
  r5.send(p5.autonomy());
  s = r5.send(p5.track());
  CHECK(s.actual_mode == m8(Mode::AUTO) && s.ack_result == a8(AckResult::APPLIED));

  // The window also expires between E1s: an E2 arriving after it never enters.
  Rig r6;
  Pi p6;
  bring_up_armed(r6, p6);
  p6.epoch++;
  r6.send(p6.autonomy());
  CHECK(r6.a.auto_pending());
  r6.now += kAutoEntryWindowMs + 1;
  r6.a.update(r6.now, true, true);
  CHECK(!r6.a.auto_pending());
  s = r6.send(p6.track());
  CHECK(s.actual_mode != m8(Mode::AUTO));
}

static void test_pause_estop_failsafe() {
  {
    // PAUSE: disarm with a fast slewed stop.
    Rig rig;
    Pi pi;
    bring_up_armed(rig, pi);
    rig.run(400, [&] { rig.send(pi.manual(0, 0, 1000, 0)); });
    CHECK(rig.a.outputs().m[MOTOR_LEFT] == 1000);
    E3Frame s = rig.send(pi.pause());
    CHECK(s.actual_mode == m8(Mode::PAUSE) && !(s.flags & E3_ARMED) && s.owner == 0);
    CHECK(rig.a.stopping() && rig.a.outputs().m[MOTOR_LEFT] == 1000);
    rig.max_jump = 0.0f;
    rig.run(100, [&] { rig.send(pi.pause()); });
    const int16_t mid = rig.a.outputs().m[MOTOR_LEFT];
    CHECK(mid > 0 && mid < 1000);
    rig.run(200, [&] { rig.send(pi.pause()); });
    CHECK(rig.a.outputs().zero() && !rig.a.stopping());
    CHECK(rig.max_jump <= kStopSlewPerS * 0.02f + 1e-4f);
    // Resume needs a newer epoch and a fresh arm.
    pi.epoch++;
    s = rig.send(pi.manual(0, 0, 500, 0));
    CHECK(s.actual_mode == m8(Mode::MANUAL) && s.ack_result == a8(AckResult::RECEIVED));
    rig.run(300, [&] { rig.send(pi.manual(0, 0, 500, 0)); });
    CHECK(rig.a.outputs().zero());  // never restores motion without re-arming
  }
  {
    // ESTOP: instant zero, latch, epoch-checked reset that leaves PAUSE.
    Rig rig;
    Pi pi;
    bring_up_armed(rig, pi);
    rig.run(300, [&] { rig.send(pi.manual(500, 0, 800, 0)); });
    CHECK(!rig.a.outputs().zero());
    E3Frame s = rig.send(pi.e1(Mode::ESTOP));
    CHECK(s.actual_mode == m8(Mode::ESTOP) && (s.flags & E3_ESTOP_LATCHED) && rig.a.outputs().zero());
    CHECK(!(s.flags & E3_ARMED) && s.ack_result == a8(AckResult::APPLIED));
    pi.epoch++;
    s = rig.send(pi.manual(0, 0, 500, 0));
    CHECK(s.reject_reason == r8(Reject::CONTROLLER_GATE) && s.actual_mode == m8(Mode::ESTOP));
    rig.run(2500, [&] { rig.send(pi.arm_hold()); });
    CHECK(!rig.a.armed());
    // Reset at an epoch not newer than the latch is refused.
    pi.epoch--;
    s = rig.send(pi.pause(E1_RESET_ESTOP));
    CHECK(s.reject_reason == r8(Reject::EPOCH) && (s.flags & E3_ESTOP_LATCHED));
    pi.epoch++;
    s = rig.send(pi.pause(E1_RESET_ESTOP));
    CHECK(s.ack_result == a8(AckResult::APPLIED) && !(s.flags & E3_ESTOP_LATCHED));
    CHECK(s.actual_mode == m8(Mode::PAUSE) && rig.a.pause_latched());
    pi.epoch++;
    s = rig.send(pi.manual_idle());
    CHECK(s.actual_mode == m8(Mode::MANUAL));
  }
  {
    // E-stop is honored even from a frame whose session the ESP rejects.
    Rig rig;
    Pi pi;
    bring_up_armed(rig, pi);
    Pi stranger;
    stranger.session = 0xCAFEF00Du;
    const E3Frame s = rig.send(stranger.e1(Mode::ESTOP));
    CHECK(s.reject_reason == r8(Reject::SESSION) && (s.flags & E3_ESTOP_LATCHED) && !rig.a.armed());
    // ISR sticky bit and the serial monitor also latch.
    Rig r2;
    r2.a.on_isr_estop();
    r2.a.update(r2.now, true, true);
    CHECK(r2.a.estop_latched() && r2.st().actual_mode == m8(Mode::ESTOP));
    Rig r3;
    Pi p3;
    bring_up_armed(r3, p3);
    r3.a.local_estop();
    CHECK(r3.a.estop_latched() && !r3.a.armed());
    Rig r4;
    Pi p4;
    bring_up_armed(r4, p4);
    r4.a.local_disarm();
    CHECK(!r4.a.armed() && r4.a.outputs().zero());
  }
  {
    // FAILSAFE: E1 silence > 250 ms disarms with a slewed stop and latches PAUSE.
    Rig rig;
    Pi pi;
    bring_up_armed(rig, pi);
    rig.run(300, [&] { rig.send(pi.manual(0, 0, 600, 0)); });
    rig.run(250);
    CHECK(rig.a.armed() && rig.st().actual_mode == m8(Mode::MANUAL));
    rig.run(10);
    E3Frame s = rig.st();
    CHECK(s.actual_mode == m8(Mode::FAILSAFE) && (s.flags & E3_FAILSAFE) && !(s.flags & E3_ARMED));
    CHECK(s.e1_age_ms == 260);
    rig.run(200);
    CHECK(rig.a.outputs().zero());
    // Link returns at the same epoch: PAUSE, and same-epoch MANUAL is gated.
    s = rig.send(pi.pause());
    CHECK(s.actual_mode == m8(Mode::PAUSE) && !(s.flags & E3_FAILSAFE));
    s = rig.send(pi.manual_idle());
    CHECK(s.reject_reason == r8(Reject::CONTROLLER_GATE));
    pi.epoch++;
    s = rig.send(pi.manual_idle());
    CHECK(s.actual_mode == m8(Mode::MANUAL) && !rig.a.armed());
  }
}

static void test_session_change_and_switch_cycle() {
  Rig rig;
  Pi pi;
  bring_up_armed(rig, pi);
  rig.run(200, [&] { rig.send(pi.manual(0, 0, 400, 0)); });
  // New Pi process: new session with SESSION_SYNC.
  Pi pi2;
  pi2.session = 0x9ABCDEF0u;
  pi2.epoch = 50;
  E3Frame s = rig.send(pi2.sync());
  CHECK(s.ack_result == a8(AckResult::APPLIED) && s.session == pi2.session);
  CHECK((s.flags & E3_NEEDS_SWITCH_CYCLE) && !(s.flags & E3_ARMED) && rig.a.outputs().zero());
  CHECK(s.last_e2_seq == 0 && s.last_e1_seq == pi2.seq);
  // Old session is now foreign.
  s = rig.send(pi.manual_idle());
  CHECK(s.reject_reason == r8(Reject::SESSION));
  // Cannot arm until D9 is opened and closed.
  pi2.epoch++;
  rig.send(pi2.manual_idle());
  rig.run(2500, [&] { rig.send(pi2.arm_hold()); });
  CHECK(!rig.a.armed() && rig.a.needs_switch_cycle());
  rig.phys = false;
  rig.run(50, [&] { rig.send(pi2.manual_idle()); });
  rig.phys = true;
  rig.run(50, [&] { rig.send(pi2.manual_idle()); });
  CHECK(!rig.a.needs_switch_cycle());
  rig.run(2100, [&] { rig.send(pi2.arm_hold()); });
  CHECK(rig.a.armed());

  {
    // D9 switch cycle is debounced: >= 40 ms stable open, then >= 40 ms stable
    // closed. Glitches never satisfy it; the cut itself is never delayed.
    Rig r;
    Pi p;
    bring_up_armed(r, p);
    Pi q;
    q.session = 0x31415926u;
    q.epoch = 70;
    r.send(q.sync());
    q.epoch++;
    r.send(q.manual_idle());
    CHECK(r.a.needs_switch_cycle());
    const auto sample = [&](bool phys, uint32_t ms) {
      for (uint32_t t = 0; t < ms; ++t) {
        ++r.now;
        r.phys = phys;
        r.a.update(r.now, phys, true);
      }
    };
    sample(false, 1);  // 1-sample open glitch
    sample(true, 200);
    CHECK(r.a.needs_switch_cycle());
    sample(false, 40);  // open for 39 ms: not yet stable
    sample(true, 200);
    CHECK(r.a.needs_switch_cycle());
    sample(false, 41);  // open for 40 ms: stable...
    sample(true, 1);    // ...then a 1-sample close glitch
    sample(false, 5);
    CHECK(r.a.needs_switch_cycle());
    sample(true, 40);  // closed for 39 ms: not yet stable
    CHECK(r.a.needs_switch_cycle());
    sample(true, 1);  // 40 ms stable closed
    CHECK(!r.a.needs_switch_cycle());
    // Raw open cuts at once, even for a single sample. (The sampling above had
    // no E1, so the link failsafed: resume at a newer epoch first.)
    q.epoch++;
    r.send(q.manual());
    r.run(2100, [&] { r.send(q.arm_hold()); });
    CHECK(r.a.armed());
    r.run(200, [&] { r.send(q.manual(0, 0, 600, 0)); });
    CHECK(!r.a.outputs().zero());
    ++r.now;
    r.a.update(r.now, false, true);
    CHECK(r.a.outputs().zero() && !r.a.armed() && !(r.st().flags & E3_PHYSICAL_ENABLE));
    // Adopting a session while D9 is already open still needs the full cycle.
    r.phys = false;
    r.run(200);
    Pi z;
    z.session = 0x27182818u;
    z.epoch = 90;
    r.send(z.sync());
    CHECK(r.a.needs_switch_cycle());
    sample(false, 41);
    sample(true, 41);
    CHECK(!r.a.needs_switch_cycle());
  }

  // An E-stop latch survives a session change; reset needs an epoch newer than the sync.
  rig.send(pi2.e1(Mode::ESTOP));
  Pi pi3;
  pi3.session = 0x0F0F0F0Fu;
  pi3.epoch = 9;
  s = rig.send(pi3.sync());
  CHECK(s.actual_mode == m8(Mode::ESTOP) && (s.flags & E3_ESTOP_LATCHED));
  s = rig.send(pi3.pause(E1_RESET_ESTOP));
  CHECK(s.reject_reason == r8(Reject::EPOCH));
  pi3.epoch++;
  s = rig.send(pi3.pause(E1_RESET_ESTOP));
  CHECK(!(s.flags & E3_ESTOP_LATCHED) && s.actual_mode == m8(Mode::PAUSE));
  // ESTOP + SESSION_SYNC adopts and latches at once.
  Pi pi4;
  pi4.session = 0x44444444u;
  s = rig.send(pi4.e1(Mode::ESTOP, E1_SESSION_SYNC));
  CHECK(s.session == pi4.session && (s.flags & E3_ESTOP_LATCHED) && s.ack_result == a8(AckResult::APPLIED));
}

static void test_hard_cuts() {
  Rig rig;
  Pi pi;
  bring_up_armed(rig, pi);
  rig.run(300, [&] { rig.send(pi.manual(700, 0, 700, 0)); });
  CHECK(!rig.a.outputs().zero());
  rig.phys = false;  // D9 opened mid-flight
  rig.a.update(rig.now, rig.phys, rig.ready);
  CHECK(rig.a.outputs().zero() && !rig.a.armed());
  rig.phys = true;
  rig.run(300, [&] { rig.send(pi.manual(700, 0, 700, 0)); });
  CHECK(rig.a.outputs().zero() && !rig.a.armed());  // closing D9 never re-arms

  Rig r2;
  Pi p2;
  bring_up_armed(r2, p2);
  r2.run(300, [&] { r2.send(p2.manual(0, 0, 700, 0)); });
  r2.ready = false;  // output fault
  r2.a.update(r2.now, r2.phys, r2.ready);
  CHECK(r2.a.outputs().zero() && !r2.a.armed());
}

static void test_bad_frames_and_faults() {
  Rig rig;
  Pi pi;
  rig.send(pi.sync());
  const E3Frame before = rig.st();
  Frame f = pi.manual_idle();
  rig.a.on_frame(f.data(), 23, rig.now);  // wrong length: cannot be attributed
  CHECK(rig.a.rx_faults() == 1);
  E3Frame s = rig.st();
  CHECK(s.ack_seq == before.ack_seq && s.ack_result == before.ack_result);
  Frame junk{};
  junk[0] = 0x55;
  s = rig.send(junk);
  CHECK(rig.a.rx_faults() == 2 && s.ack_seq == before.ack_seq);
  f[5] = static_cast<uint8_t>(f[5] ^ 0x10);  // CRC failure on an E1
  s = rig.send(f);
  CHECK(s.ack_result == a8(AckResult::REJECTED) && s.reject_reason == r8(Reject::BAD_FRAME));
  CHECK(s.ack_magic == kMagicE1 && rig.a.rx_faults() == 3);
  Frame g = pi.track();
  g[20] = static_cast<uint8_t>(g[20] ^ 0x01);
  s = rig.send(g);
  CHECK(s.reject_reason == r8(Reject::BAD_FRAME) && s.ack_magic == kMagicE2);
  // Structurally invalid (but CRC-valid) frame: echoes session + seq.
  Frame bad = pi.manual_idle();
  bad[13] = 0x40;
  seal(bad);
  s = rig.send(bad);
  CHECK(s.reject_reason == r8(Reject::BAD_FRAME) && s.session == pi.session && s.ack_seq == pi.seq);
  // E1 age saturates.
  rig.run(70000);
  CHECK(rig.st().e1_age_ms == kMaxKnownAge && rig.st().actual_mode == m8(Mode::FAILSAFE));
}

static void test_wraps() {
  // millis() wrap during arming and flight.
  Rig rig(0xFFFFFC00u);
  Pi pi;
  bring_up_armed(rig, pi);
  CHECK(rig.now < 0x1000u);  // wrapped
  rig.run(300, [&] { rig.send(pi.manual(0, 0, 500, 0)); });
#if DTR_AIRFRAME_4FAN
  CHECK(rig.a.outputs().m[MOTOR_LIFT] > 450);
#else
  CHECK(rig.a.outputs().m[MOTOR_LEFT] == 500);
#endif
  rig.run(300);
  CHECK(rig.st().actual_mode == m8(Mode::FAILSAFE));

  // Sequence wrap on both streams.
  Rig r2(0xFFFFFF00u);
  Pi p2;
  p2.seq = 0xFFFD;
  p2.e2seq = 0xFFFE;
  r2.send(p2.sync());
  p2.epoch++;
  for (int i = 0; i < 6; ++i) {
    const E3Frame s = r2.send(p2.manual_idle());
    CHECK(s.ack_result == a8(AckResult::APPLIED));
    const E3Frame t = r2.send(p2.track());
    CHECK(t.ack_result == a8(AckResult::SHADOW_LOGGED));
    r2.run(20);
  }
  CHECK(p2.seq < 10 && p2.e2seq < 10 && r2.st().last_e1_seq == p2.seq);
}

static void test_full_lifecycle() {
  // PAUSED -> MANUAL -> AUTO -> TAKEOVER -> AUTO -> PAUSE -> ESTOP -> RESET -> MANUAL.
  Rig rig;
  Pi pi;
  bring_up_armed(rig, pi);
  rig.run(200, [&] { rig.send(pi.manual(300, 0, 300, 0)); });
  pi.epoch++;
  rig.send(pi.manual_idle());
  rig.send(pi.e2(Cmd::SEARCH));
  CHECK(rig.send(pi.autonomy()).actual_mode == m8(Mode::AUTO));
  rig.run(kAutoLaunchClimbMs + 500, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.e2(Cmd::SEARCH));
  });
  CHECK(rig.a.body().yaw > 0.0f);  // default-right forward-blade sweep
  rig.run(500, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.track(-600, 10));
  });
  CHECK(rig.a.body().yaw < 0.0f && rig.a.body().forward > 0.0f);
  pi.epoch++;
  CHECK(rig.send(pi.manual(0, 0, 0, 500)).actual_mode == m8(Mode::MANUAL));
  rig.run(300, [&] { rig.send(pi.manual(0, 0, 0, 500)); });
  CHECK(rig.a.body().yaw > 0.0f);
  pi.epoch++;
  rig.send(pi.manual_idle());
  rig.send(pi.track());
  CHECK(rig.send(pi.autonomy()).actual_mode == m8(Mode::AUTO));
  rig.run(300, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.e2(Cmd::AVOID, E2_FOLLOW_FRESH, 800));
  });
  CHECK(rig.a.body().yaw < 0.0f);
  pi.epoch++;
  CHECK(rig.send(pi.pause()).actual_mode == m8(Mode::PAUSE));
  rig.run(300, [&] { rig.send(pi.pause()); });
  CHECK(rig.a.outputs().zero());
  pi.epoch++;
  CHECK(rig.send(pi.e1(Mode::ESTOP)).actual_mode == m8(Mode::ESTOP));
  pi.epoch++;
  CHECK(rig.send(pi.pause(E1_RESET_ESTOP)).actual_mode == m8(Mode::PAUSE));
  pi.epoch++;
  CHECK(rig.send(pi.manual_idle()).actual_mode == m8(Mode::MANUAL));
  rig.run(2100, [&] { rig.send(pi.arm_hold()); });
  CHECK(rig.a.armed());
  CHECK(rig.max_jump <= kStopSlewPerS * 0.02f + 1e-4f);
}

static void test_bno055_and_gyro_damping() {
  // 1) Pure 12-byte BNO055 burst decoding (0x14..0x1F) + spike rejection.
  uint8_t buf[kBnoBurstBytes] = {};
  wri16(buf + 4, static_cast<int16_t>(25 * 16));   // GYR_Z = +25.0 deg/s (right turn)
  wri16(buf + 6, static_cast<int16_t>(90 * 16));   // EUL_H = 90.0 deg
  wri16(buf + 8, static_cast<int16_t>(-4 * 16));   // EUL_R = -4.0 deg
  wri16(buf + 10, static_cast<int16_t>(2 * 16));   // EUL_P = +2.0 deg
  ImuSample sample;
  CHECK(decode_bno055_burst(buf, 1000, sample));
  CHECK(sample.valid && fabsf(sample.yaw_rate_deg_s - 25.0f) < 1e-4f);
  CHECK(fabsf(sample.heading_deg - 90.0f) < 1e-4f && fabsf(sample.roll_deg + 4.0f) < 1e-4f &&
        fabsf(sample.pitch_deg - 2.0f) < 1e-4f);
  // Implausible spike (>500 deg/s) rejected cleanly.
  wri16(buf + 4, static_cast<int16_t>(600 * 16));
  ImuSample bad;
  CHECK(!decode_bno055_burst(buf, 1020, bad) && !bad.valid);

  // 2) AutoGuidance: positive gyro yaw rate brakes positive yaw error and stops
  // residual spin inside the +/-2 deg deadband.
  AutoGuidance g;
  E2Frame f;
  f.cmd = static_cast<uint8_t>(Cmd::TRACK);
  f.label = 1;
  f.flags = E2_YAW_VALID | E2_FOLLOW_FRESH;
  f.yaw_cd = 1000;  // +10 deg right
  f.age_ms = 10;

  const BodyCmd no_imu = g.update(f, true, 1000, ImuSample());
  CHECK(!g.imu_damping_active() && no_imu.yaw > 0.15f);

  ImuSample turning_right;
  turning_right.valid = true;
  turning_right.yaw_rate_deg_s = 20.0f;  // already spinning right at 20 deg/s
  turning_right.sample_ms = 1020;
  const BodyCmd with_imu = g.update(f, true, 1020, turning_right);
  CHECK(g.imu_damping_active() && with_imu.yaw < no_imu.yaw);  // gyro brakes rightward command!

  // Inside bearing deadband (yaw_cd = 50 -> +0.5 deg), active gyro still stops residual spin!
  f.yaw_cd = 50;
  turning_right.sample_ms = 1040;
  const BodyCmd damp_in_deadband = g.update(f, true, 1040, turning_right);
  CHECK(damp_in_deadband.yaw < -0.1f);
  // Below rate deadband (0.3 deg/s) inside bearing deadband -> exact zero!
  ImuSample quiet;
  quiet.valid = true;
  quiet.yaw_rate_deg_s = 0.3f;
  quiet.sample_ms = 1060;
  g.reset();
  const BodyCmd settled = g.update(f, true, 1060, quiet);
  CHECK(settled.yaw == 0.0f);

  // 3) Arbiter: stale IMU sample falls back cleanly; MANUAL mode ignores IMU completely!
  Rig rig;
  Pi pi;
  bring_up_armed(rig, pi);
  turning_right.sample_ms = rig.now;
  rig.a.set_imu(turning_right);
  // In MANUAL with zero axes, IMU must NEVER produce motor output.
  rig.run(100, [&] {
    turning_right.sample_ms = rig.now;
    rig.a.set_imu(turning_right);
    rig.send(pi.manual(0, 0, 0, 0));
  });
  CHECK(rig.a.body().neutral() && rig.a.outputs().zero());

#if DTR_AIRFRAME_4FAN && DTR_ESC_3D_MODE
  // 4) MotorConditioner: crossing through the +/-deadband (want_dir == 0 for 1 tick)
  // must STILL enforce kZeroCrossDwellMs (80 ms) and kReversalStaggerMs (40 ms).
  MotorConditioner mc;
  BodyCmd pos_cmd;
  pos_cmd.up = 0.5f;
  pos_cmd.yaw = 0.5f;
  MotorOutputs mo = mc.step(pos_cmd, false, 1000);
  CHECK(mo.m[MOTOR_LIFT] > 0 && mo.m[MOTOR_YAW] > 0);
  // Both motors pass through neutral deadband at t=1020.
  BodyCmd zero_cmd;
  mo = mc.step(zero_cmd, false, 1020);
  CHECK(mo.m[MOTOR_LIFT] == 0 && mo.m[MOTOR_YAW] == 0);
  // 20 ms later (t=1040), both command opposite direction -> must dwell (0 output)!
  BodyCmd neg_cmd;
  neg_cmd.up = -0.5f;
  neg_cmd.yaw = -0.5f;
  mo = mc.step(neg_cmd, false, 1040);
  CHECK(mo.m[MOTOR_LIFT] == 0 && mo.m[MOTOR_YAW] == 0 && mc.dwelling(MOTOR_LIFT) && mc.dwelling(MOTOR_YAW));
  // At t=1099 (79 ms since zero at t=1020), still dwelling.
  mo = mc.step(neg_cmd, false, 1099);
  CHECK(mo.m[MOTOR_LIFT] == 0 && mo.m[MOTOR_YAW] == 0);
  // At t=1100 (80 ms since zero), first motor fires while second staggers for 40 ms!
  mo = mc.step(neg_cmd, false, 1100);
  CHECK(mo.m[MOTOR_LIFT] < 0 && mo.m[MOTOR_YAW] == 0 && mc.dwelling(MOTOR_YAW));
  mo = mc.step(neg_cmd, false, 1139);
  CHECK(mo.m[MOTOR_LIFT] < 0 && mo.m[MOTOR_YAW] == 0);
  mo = mc.step(neg_cmd, false, 1140);
  CHECK(mo.m[MOTOR_LIFT] < 0 && mo.m[MOTOR_YAW] < 0 && !mc.dwelling(MOTOR_YAW));
#endif
}

struct FakeBnoUart {
  uint8_t regs[0x50] = {};
  std::vector<uint8_t> rx;
  size_t rx_pos = 0;
  int active_rx = -1;
  int active_tx = -1;
  int required_rx = IMU_UART_RX_PIN;
  int required_tx = IMU_UART_TX_PIN;
  bool inject_overrun_once = false;

  FakeBnoUart() {
    regs[kBnoRegChipId] = kBnoChipIdExpected;
    regs[kBnoRegCalibStat] = (3u << 4) | (2u << 2);
  }
  void end() { rx.clear(); rx_pos = 0; }
  void begin(uint32_t, uint32_t, int rx_pin, int tx_pin) { active_rx = rx_pin; active_tx = tx_pin; }
  void setTimeout(uint32_t) {}
  int available() const { return static_cast<int>(rx.size() - rx_pos); }
  int read() { return rx_pos < rx.size() ? static_cast<int>(rx[rx_pos++]) : -1; }
  size_t write(const uint8_t* data, size_t n) {
    rx.clear();
    rx_pos = 0;
    if (active_rx != required_rx || active_tx != required_tx) return n;  // wrong polarity: silent
    if (n < 4 || data[0] != kBnoUartStart) return n;
    if (inject_overrun_once) {
      inject_overrun_once = false;
      rx = {kBnoUartRespAck, kBnoUartStatusBusOverrun};
      return n;
    }
    const uint8_t cmd = data[1];
    const uint8_t reg = data[2];
    const uint8_t len = data[3];
    if (cmd == kBnoUartCmdWrite && n == static_cast<size_t>(4 + len) && reg + len <= sizeof(regs)) {
      for (uint8_t i = 0; i < len; ++i) regs[reg + i] = data[4 + i];
      rx = {kBnoUartRespAck, kBnoUartStatusWriteOk};
    } else if (cmd == kBnoUartCmdRead && n == 4 && reg + len <= sizeof(regs)) {
      rx.push_back(kBnoUartRespRead);
      rx.push_back(len);
      for (uint8_t i = 0; i < len; ++i) rx.push_back(regs[reg + i]);
    }
    return n;
  }
};

static void test_bno055_uart_driver() {
  // 1. Standard D6/D7 wiring + overrun retry + valid burst decode.
  FakeBnoUart uart;
  // Set GYR_Z = +20.0 deg/s (320 LSB) at 0x18..0x19, EUL_P = -5.0 deg (-80 LSB) at 0x1E..0x1F.
  wri16(uart.regs + 0x18, 320);
  wri16(uart.regs + 0x1E, -80);
  Bno055UartDriver<FakeBnoUart> drv;
  CHECK(drv.begin(uart, IMU_UART_RX_PIN, IMU_UART_TX_PIN, IMU_UART_BAUD, 100));
  CHECK(drv.state() == ImuState::WAIT_CONFIG && !drv.pins_swapped());
  uart.inject_overrun_once = true;  // must auto-retry on 0xEE 0x07 during configure
  drv.poll(100 + kBnoConfigWaitMs);
  CHECK(drv.state() == ImuState::WAIT_MODE);
  const ImuSample s = drv.poll(100 + kBnoConfigWaitMs + kBnoModeWaitMs);
  CHECK(drv.ready() && s.valid);
  CHECK_NEAR(s.yaw_rate_deg_s, 20.0f, 1e-3);
  CHECK_NEAR(s.pitch_deg, -5.0f, 1e-3);
  CHECK(s.calib_gyro == 3 && s.calib_accel == 2);

  // 2. Reversed D6/D7 wiring: first probe enters BACKOFF, next retry auto-swaps and locks on!
  FakeBnoUart swapped_uart;
  swapped_uart.required_rx = IMU_UART_TX_PIN;
  swapped_uart.required_tx = IMU_UART_RX_PIN;
  wri16(swapped_uart.regs + 0x18, -160);  // -10.0 deg/s
  Bno055UartDriver<FakeBnoUart> drv2;
  drv2.begin(swapped_uart, IMU_UART_RX_PIN, IMU_UART_TX_PIN, IMU_UART_BAUD, 1000);
  CHECK(drv2.state() == ImuState::BACKOFF && !drv2.pins_swapped());
  drv2.poll(1000 + kImuRetryMs);
  CHECK(drv2.state() == ImuState::WAIT_CONFIG && drv2.pins_swapped());
  drv2.poll(1000 + kImuRetryMs + kBnoConfigWaitMs);
  CHECK(drv2.state() == ImuState::WAIT_MODE);
  const ImuSample s2 = drv2.poll(1000 + kImuRetryMs + kBnoConfigWaitMs + kBnoModeWaitMs);
  CHECK(drv2.ready() && s2.valid && drv2.pins_swapped());
  CHECK_NEAR(s2.yaw_rate_deg_s, -10.0f, 1e-3);
}

static void test_diagnostics_wire() {
  E5Frame diag;
  diag.build_flags = E5_AIRFRAME_4FAN | E5_ESC_3D | E5_OUTPUTS_READY;
  diag.state_flags = E5_ARM_HOLDING | E5_HAS_SESSION;
  diag.imu_state = static_cast<uint8_t>(ImuState::READY);
  diag.gz = diag_tenths(-12.34f, true);
  diag.pitch = diag_tenths(4000.0f, true);
  diag.roll = diag_tenths(-4000.0f, true);
  diag.motors[0] = 700;
  diag.motors[1] = -500;
  diag.motors[2] = 1000;
  diag.motors[3] = -1000;
  diag.arm_hold_10ms = 199;
  diag.uptime_s = 0xabcd;
  Frame wire{};
  encode_e5(diag, wire.data());
  CHECK(hex(wire.data()) == "e502010e110485ffff7f0080bc020cfee80318fcc7cdab41");
  E5Frame decoded;
  CHECK(decode_e5(wire.data(), decoded));
  Frame roundtrip{};
  encode_e5(decoded, roundtrip.data());
  CHECK(wire == roundtrip);
  wire[kCrcOffset] ^= 1;
  CHECK(!decode_e5(wire.data(), decoded));
  CHECK(diag_tenths(1.0f, false) == kMissingSigned);
  CHECK(diag_tenths(NAN, true) == kMissingSigned);
  CHECK(diag_tenths(INFINITY, true) == kMissingSigned);
  CHECK(diag_tenths(-INFINITY, true) == kMissingSigned);
  CHECK(diag_tenths(1.26f, true) == 13);
}

int main() {
  test_golden_vectors();
  test_diagnostics_wire();
  test_e1_validation();
  test_e2_validation();
  test_wrap_helpers();
  test_guidance();
  test_mixer_and_slew();
  test_boot_and_session();
  test_arming();
  test_manual_flight();
  test_auto_and_takeover();
  test_launch_climb_and_cutoffs();
  test_auto_entry_pi_cycle();
  test_pause_estop_failsafe();
  test_session_change_and_switch_cycle();
  test_hard_cuts();
  test_bad_frames_and_faults();
  test_wraps();
  test_full_lifecycle();
  test_bno055_and_gyro_damping();
  test_bno055_uart_driver();
  std::printf("flight driver unit tests: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
