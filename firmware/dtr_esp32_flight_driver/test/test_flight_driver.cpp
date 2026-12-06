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
           Phase ph = Phase::BALLOON) {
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
    g.lost_100ms = kNotLost;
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
  // SEARCH default left; bounded turn-and-observe; repeated frames never restart.
  const uint32_t period = kSearchTurnMs + kSearchObserveMs;
  for (uint32_t t = 0; t < period * (kSearchMaxSteps + 1); t += 20) {
    const E2Frame g = decoded(pi.e2(Cmd::SEARCH));  // a brand-new frame every call
    const BodyCmd c = ag.update(g, true, 1000 + t);
    const uint32_t step = t / period;
    const bool turning = step < kSearchMaxSteps && (t % period) < kSearchTurnMs;
    CHECK_NEAR(c.yaw, turning ? -kSearchYaw : 0.0f, 1e-6);
    CHECK(c.forward == 0.0f && c.up == 0.0f && c.right == 0.0f && !c.fan_on);
  }
  CHECK(ag.search_exhausted(1000 + period * kSearchMaxSteps));
  // Non-SEARCH command resets the sweep; SEARCH_RIGHT turns right.
  ag.update(decoded(pi.e2(Cmd::LOST)), true, 50000);
  CHECK(!ag.searching());
  CHECK_NEAR(ag.update(decoded(pi.e2(Cmd::SEARCH, E2_SEARCH_RIGHT)), true, 50020).yaw, kSearchYaw, 1e-6);
  // Direction latches per step: a mid-turn flip waits for the next step.
  CHECK_NEAR(ag.update(decoded(pi.e2(Cmd::SEARCH, E2_SEARCH_LEFT)), true, 50400).yaw, kSearchYaw, 1e-6);
  CHECK_NEAR(ag.update(decoded(pi.e2(Cmd::SEARCH, E2_SEARCH_LEFT)), true, 50020 + period).yaw, -kSearchYaw,
             1e-6);
  // Stale resets the sweep too.
  CHECK(ag.update(decoded(pi.e2(Cmd::SEARCH)), false, 60000).neutral());
  CHECK(!ag.searching());
  ag.update(decoded(pi.e2(Cmd::SEARCH)), true, 60020);
  CHECK(ag.searching() && ag.search_step() == 0);

  // TRACK: yaw-first, yaw-gated forward.
  BodyCmd c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 1000, 50)), true, 70000);
  CHECK_NEAR(c.yaw, (10.0f - kYawDeadbandDeg) * kYawKpPerDeg, 1e-5);
  CHECK_NEAR(c.up, (50.0f - kElevDeadbandCm) * kElevKpPerCm, 1e-5);
  CHECK_NEAR(c.forward, kTrackForward * (1.0f - 10.0f / kYawGateDeg), 1e-5);
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 150, 3)), true, 70020);
  CHECK(c.yaw == 0.0f && c.up == 0.0f);  // inside deadbands
  CHECK_NEAR(c.forward, kTrackForward * (1.0f - 1.5f / kYawGateDeg), 1e-5);
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, -1500)), true, 70040);
  CHECK(c.forward == 0.0f && c.yaw < 0.0f);  // outside the yaw gate: turn only
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 0, kMissingSigned, 30)), true, 70060);
  CHECK_NEAR(c.forward, kTrackForward * kApproachMinScale, 1e-5);  // close: slow approach
  c = ag.update(decoded(pi.e2(Cmd::TRACK, 0, 500, 50, kMissingTravel, 900)), true, 70080);
  CHECK(c.neutral());  // frozen sighting (not fresh, age > 800): never chase
  c = ag.update(decoded(pi.e2(Cmd::TRACK, 0, 500, kMissingSigned, kMissingTravel, 800)), true, 70100);
  CHECK(c.forward > 0.0f && c.yaw > 0.0f);  // recent sighting by age
  c = ag.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, kMissingSigned, 40)), true, 70120);
  CHECK(c.forward == 0.0f && c.yaw == 0.0f && c.up > 0.0f);  // no bearing: no forward

  // LOST: immediate neutral; fan only if requested during CAPTURE.
  c = ag.update(decoded(pi.e2(Cmd::LOST, E2_FAN_REQUESTED, 400)), true, 71000);
  CHECK(c.neutral() && !c.fan_on);
  c = ag.update(decoded(pi.e2(Cmd::LOST, E2_FAN_REQUESTED, 400, kMissingSigned, kMissingTravel, kUnknownAge,
                              kSourceVision, Phase::CAPTURE)),
                true, 71020);
  CHECK(c.neutral() && c.fan_on);

  // FAN_ON: gentler centering, slow forward, fan on.
  c = ag.update(decoded(pi.e2(Cmd::FAN_ON, E2_FOLLOW_FRESH, 1000, 50)), true, 72000);
  CHECK(c.fan_on);
  CHECK_NEAR(c.yaw, (10.0f - kYawDeadbandDeg) * kYawKpPerDeg * kFanCenterGainScale, 1e-5);
  CHECK_NEAR(c.forward, kFanForward * (1.0f - 10.0f / kYawGateDeg), 1e-5);
  CHECK(c.forward < kTrackForward);

  // ENTER: aligned pass-through, then bounded coast when frozen.
  c = ag.update(decoded(pi.e2(Cmd::ENTER, E2_FOLLOW_FRESH, 0)), true, 73000);
  CHECK_NEAR(c.forward, kEnterForward, 1e-5);
  c = ag.update(decoded(pi.e2(Cmd::ENTER, 0, 300)), true, 73020);
  CHECK(ag.coasting());
  CHECK_NEAR(c.forward, kEnterCoastForward, 1e-5);
  CHECK(c.yaw == 0.0f && c.up == 0.0f);  // never steers toward a frozen target
  c = ag.update(decoded(pi.e2(Cmd::ENTER, 0, 300)), true, 73020 + kEnterCoastMs - 20);
  CHECK(c.forward > 0.0f);
  c = ag.update(decoded(pi.e2(Cmd::ENTER, 0, 300)), true, 73020 + kEnterCoastMs);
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
    const BodyCmd s2 = damp.update(decoded(pi.e2(Cmd::TRACK, E2_FOLLOW_FRESH, 700, 0)), true, 90100);
    const float pure_p = AutoGuidance::yaw_cmd(7.0f, 1.0f);
    CHECK(s1.yaw > pure_p);
    CHECK(s2.yaw < pure_p && s2.yaw > 0.0f);
    CHECK(damp.yaw_rate_deg_s() < 0.0f);
  }

  // GOAL phase ENTER: coasts with suction, then pulses reverse blow to eject balloon.
  {
    AutoGuidance goal_ag;
    BodyCmd g1 = goal_ag.update(
        decoded(pi.e2(Cmd::ENTER, E2_FOLLOW_FRESH | E2_FAN_REQUESTED, 0, 0, 80, 20, kSourceVision, Phase::GOAL)),
        true, 95000);
    CHECK(g1.forward > 0.0f && g1.fan > 0.0f && g1.fan_on);
    BodyCmd g2 = goal_ag.update(
        decoded(pi.e2(Cmd::ENTER, E2_FAN_REQUESTED, 0, 0, 40, 20, kSourceVision, Phase::GOAL)), true, 95020);
    CHECK(goal_ag.coasting() && g2.forward > 0.0f && g2.fan > 0.0f);
    // After coast finishes, blow reverses for kEnterBlowMs while forward is neutral.
    BodyCmd g3 = goal_ag.update(
        decoded(pi.e2(Cmd::ENTER, E2_FAN_REQUESTED, 0, 0, 40, 20, kSourceVision, Phase::GOAL)),
        true, 95020 + kEnterCoastMs);
    CHECK(g3.neutral() && g3.fan < 0.0f && g3.fan_on);
    BodyCmd g4 = goal_ag.update(
        decoded(pi.e2(Cmd::ENTER, E2_FAN_REQUESTED, 0, 0, 40, 20, kSourceVision, Phase::GOAL)),
        true, 95020 + kEnterCoastMs + kEnterBlowMs);
    CHECK(g4.neutral() && !g4.fan_on && g4.fan == 0.0f);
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
  CHECK(pulse_us_for(500) == 1125);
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
  rig.run(1000, [&] {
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
  rig.run(500, [&] {
    rig.send(pi.autonomy());
    rig.send(pi.e2(Cmd::SEARCH));
  });
  CHECK(rig.a.body().yaw < 0.0f);  // default-left sweep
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

int main() {
  test_golden_vectors();
  test_e1_validation();
  test_e2_validation();
  test_wrap_helpers();
  test_guidance();
  test_mixer_and_slew();
  test_boot_and_session();
  test_arming();
  test_manual_flight();
  test_auto_and_takeover();
  test_auto_entry_pi_cycle();
  test_pause_estop_failsafe();
  test_session_change_and_switch_cycle();
  test_hard_cuts();
  test_bad_frames_and_faults();
  test_wraps();
  test_full_lifecycle();
  std::printf("flight driver unit tests: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
