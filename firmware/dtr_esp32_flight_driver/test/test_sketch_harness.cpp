// Compiles the real .ino as C++ against test/arduino_shim and drives it as the
// Pi master would. Built twice: -DDTR_BENCH_DRY_RUN=0 and =1.
#include "Arduino.h"
#include "Wire.h"

#include "../dtr_esp32_flight_driver.ino"

#include <cstdio>

static int g_checks = 0;
static int g_failures = 0;
#define CHECK(cond)                                               \
  do {                                                            \
    ++g_checks;                                                   \
    if (!(cond)) {                                                \
      ++g_failures;                                               \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    }                                                             \
  } while (0)

using namespace dtr;

static uint16_t g_seq = 0;
static uint16_t g_e2seq = 0;
static const uint32_t kSession = 0x2468ACE1u;

static void master_e1(uint32_t epoch, Mode mode, uint8_t flags, int up = 0, uint8_t ttl = 0) {
  E1Frame e;
  e.session = kSession;
  e.seq = ++g_seq;
  e.control_epoch = epoch;
  e.requested_mode = static_cast<uint8_t>(mode);
  e.flags = flags;
  e.ttl_10ms = ttl;
  e.up_milli = static_cast<int16_t>(up);
  uint8_t f[kFrameSize];
  encode_e1(e, f);
  Wire.master_write(f, kFrameSize);
}

static void master_e2_track(uint32_t epoch) {
  E2Frame g;
  g.session = kSession;
  g.seq = ++g_e2seq;
  g.cmd = static_cast<uint8_t>(Cmd::TRACK);
  g.label = 1;
  g.flags = E2_YAW_VALID | E2_FOLLOW_FRESH;
  g.control_epoch_low = static_cast<uint8_t>(epoch);
  g.yaw_cd = 300;
  g.age_ms = 20;
  uint8_t f[kFrameSize];
  encode_e2(g, f);
  Wire.master_write(f, kFrameSize);
}

static E3Frame master_read() {
  const std::vector<uint8_t> r = Wire.master_read();
  E3Frame s;
  CHECK(r.size() == kFrameSize);
  CHECK(r.size() == kFrameSize && decode_e3(r.data(), s));
  return s;
}

static E5Frame master_diag() {
  uint8_t request[kFrameSize] = {kMagicE4, kVersion};
  request[kCrcOffset] = crc8(request);
  Wire.master_write(request, sizeof(request));
  const auto reply = Wire.master_read();
  E5Frame diag;
  CHECK(reply.size() == kFrameSize && decode_e5(reply.data(), diag));
  return diag;
}

// One Pi cycle (50 ms): write E1 (+E2), let the sketch loop run, read E3.
static E3Frame cycle(uint32_t epoch, Mode mode, uint8_t flags, int up = 0, uint8_t ttl = 0, bool e2 = false) {
  master_e1(epoch, mode, flags, up, ttl);
  if (e2) master_e2_track(epoch);
  loop();
  const E3Frame s = master_read();
  while (millis() % 50 != 0) loop();
  return s;
}

[[maybe_unused]] static uint32_t duty(int pin) { return shim::ledc_duty[static_cast<uint8_t>(pin)]; }

int main() {
  shim::pin_level[static_cast<uint8_t>(ENABLE_PIN)] = HIGH;  // switch open
  setup();
  CHECK(Wire.began && Wire.receive_before_begin && Wire.request_before_begin);
  CHECK(Wire.slave_address == 0x42 && Wire.sda_pin == 5 && Wire.scl_pin == 6 && Wire.hz == 100000);
#if DTR_IMU_ENABLED
#if DTR_IMU_UART
  CHECK(Serial1.began && Serial1.baud() == IMU_UART_BAUD && Serial1.rx_pin == IMU_UART_RX_PIN &&
        Serial1.tx_pin == IMU_UART_TX_PIN && Serial1.timeout_ms == IMU_UART_TIMEOUT_MS);
#else
  CHECK(Wire1.began && Wire1.master_mode && Wire1.sda_pin == IMU_SDA_PIN && Wire1.scl_pin == IMU_SCL_PIN &&
        Wire1.timeout_ms == IMU_I2C_TIMEOUT_MS);
#endif
  // No IMU attached yet -> graceful backoff, never blocks outputsReady!
  CHECK(!imuDriver.ready() && outputsReady);
#endif
  CHECK(shim::pin_mode[static_cast<uint8_t>(ENABLE_PIN)] == INPUT_PULLUP);
#if DTR_BENCH_DRY_RUN
  CHECK(shim::ledc_attach_calls == 0 && shim::ledc_write_calls == 0);
  CHECK(Serial.output.find("DRY RUN") != std::string::npos);
#else
  const uint32_t expected_idle_duty = duty_for_pulse_us(idle_pulse_us_for_channel(0));
  CHECK(shim::ledc_attach_calls == 4);
  for (int pin : {1, 2, 4, 7}) CHECK(shim::ledc_attached[static_cast<uint8_t>(pin)] && duty(pin) == expected_idle_duty);
#endif

  E3Frame s = master_read();
  CHECK(s.actual_mode == static_cast<uint8_t>(Mode::PAUSE) && s.ack_result == 0 && !(s.flags & E3_PHYSICAL_ENABLE));

  shim::pin_level[static_cast<uint8_t>(ENABLE_PIN)] = LOW;  // close D9
  s = cycle(1, Mode::PAUSE, E1_SESSION_SYNC);
  CHECK(s.session == kSession && s.ack_result == static_cast<uint8_t>(AckResult::APPLIED));
  CHECK(s.flags & E3_PHYSICAL_ENABLE);
  const auto beforeDiag = Wire.master_read();
  const uint32_t beforeDiagFaults = arbiter.rx_faults();
  const uint32_t beforeDiagEpoch = arbiter.control_epoch();
  E5Frame diag = master_diag();
  CHECK(rxCount == 0 && Wire.master_read() == beforeDiag);
  CHECK((diag.build_flags & E5_DRY_RUN) == (DTR_BENCH_DRY_RUN ? E5_DRY_RUN : 0));
  CHECK((diag.build_flags & E5_AIRFRAME_4FAN) == (DTR_AIRFRAME_4FAN ? E5_AIRFRAME_4FAN : 0));
  CHECK((diag.build_flags & E5_ESC_3D) == (DTR_ESC_3D_MODE ? E5_ESC_3D : 0));
  CHECK((diag.build_flags & E5_IMU_ENABLED) == (DTR_IMU_ENABLED ? E5_IMU_ENABLED : 0));
  CHECK((diag.build_flags & E5_IMU_UART) == (DTR_IMU_UART ? E5_IMU_UART : 0));
  CHECK((diag.build_flags & (E5_OUTPUTS_READY | E5_HW_FAULT)) == E5_OUTPUTS_READY);
  CHECK((diag.state_flags & (E5_HAS_SESSION | E5_PAUSE_LATCHED)) == (E5_HAS_SESSION | E5_PAUSE_LATCHED));
  CHECK(!(diag.state_flags & E5_IMU_FRESH) && diag.gz == INT16_MIN && diag.pitch == INT16_MIN &&
        diag.roll == INT16_MIN);
  loop();
  E3Frame afterDiag = master_read();
  CHECK(arbiter.rx_faults() == beforeDiagFaults && arbiter.control_epoch() == beforeDiagEpoch);
  CHECK(afterDiag.session == s.session && afterDiag.actual_mode == s.actual_mode && afterDiag.flags == s.flags &&
        afterDiag.last_e1_seq == s.last_e1_seq && afterDiag.last_e2_seq == s.last_e2_seq &&
        afterDiag.ack_magic == s.ack_magic && afterDiag.ack_seq == s.ack_seq && afterDiag.ack_result == s.ack_result);
  // SESSION_SYNC disarmed: an ARM_HOLD carried straight across it is ignored.
  for (int i = 0; i < 44; ++i) {
    s = cycle(2, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID | E1_ARM_HOLD, 0, 20);
  }
  CHECK(!(s.flags & E3_ARMED) && arbiter.need_arm_release());
  s = cycle(2, Mode::MANUAL, 0);  // ARM released
  CHECK(!arbiter.need_arm_release());
  for (int i = 0; i < 44; ++i) {
    s = cycle(2, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID | E1_ARM_HOLD, 0, 20);
    if (i == 10) {
      diag = master_diag();
      CHECK((diag.state_flags & E5_ARM_HOLDING) && diag.arm_hold_10ms > 0 &&
            diag.arm_hold_10ms == arbiter.arm_hold_ms(lastStatusPubMs) / 10u);
    }
  }
  CHECK(s.flags & E3_ARMED);
  for (int i = 0; i < 8; ++i) s = cycle(2, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID, 600, 20);
  CHECK((s.flags & E3_MANUAL_FRESH) && s.ack_result == static_cast<uint8_t>(AckResult::APPLIED));
  diag = master_diag();
  CHECK(diag.motors[MOTOR_LIFT] > 0 && diag.uptime_s == millis() / 1000u);
  for (int i = 0; i < kMotorCount; ++i) CHECK(diag.motors[i] == hal.last.m[i]);
#if DTR_BENCH_DRY_RUN
  CHECK(shim::ledc_write_calls == 0 && hal.last.m[MOTOR_LIFT] >= 550);
#else
#if DTR_AIRFRAME_4FAN
  CHECK(duty(1) == duty_for_pulse_us(pulse_us_for_channel(MOTOR_LIFT, hal.last.m[MOTOR_LIFT])) &&
        duty(1) > expected_idle_duty && duty(2) == expected_idle_duty && duty(4) == expected_idle_duty);
#else
  CHECK(duty(1) == duty_for_pulse_us(pulse_us_for_channel(0, 600)) && duty(2) == duty(1) &&
        duty(4) == expected_idle_duty);
#endif
#endif

  // AUTO with live vision, then instant manual takeover.
  s = cycle(3, Mode::MANUAL, 0, 0, 0, true);
  s = cycle(3, Mode::AUTO, 0, 0, 0, true);
  s = cycle(3, Mode::AUTO, 0, 0, 0, true);
  CHECK(s.actual_mode == static_cast<uint8_t>(Mode::AUTO) && s.owner == static_cast<uint8_t>(Owner::VISION));
  CHECK(s.ack_magic == kMagicE2 && s.ack_result == static_cast<uint8_t>(AckResult::APPLIED));
  s = cycle(4, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID, 200, 20);
  CHECK(s.actual_mode == static_cast<uint8_t>(Mode::MANUAL) && (s.flags & E3_ARMED));

  // Serial monitor: status works; there is no way to arm or resume from serial.
  Serial.output.clear();
  Serial.feed("status\nverbose on\narm\nresume\n");
  loop();
  CHECK(Serial.output.find("DTR mode=MANUAL") != std::string::npos);
  CHECK(Serial.output.find("verbose on") != std::string::npos);
  CHECK(Serial.output.find("commands:") != std::string::npos);
  // A full serial buffer never blocks: lines are dropped instead.
  Serial.write_room = 0;
  Serial.output.clear();
  Serial.feed("status\n");
  loop();
  CHECK(Serial.output.empty());
  Serial.write_room = 4096;

  // E-stop takes effect inside the same loop() that drains the frame.
  for (int i = 0; i < 5; ++i) s = cycle(4, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID, 800, 20);
  master_e1(4, Mode::ESTOP, 0);
  loop();
  s = master_read();
  CHECK(s.actual_mode == static_cast<uint8_t>(Mode::ESTOP) && !(s.flags & E3_ARMED));
#if DTR_BENCH_DRY_RUN
  CHECK(hal.last.zero());
#else
  for (int pin : {1, 2, 4, 7}) CHECK(duty(pin) == expected_idle_duty);
#endif

  // RX ring overflow: newest frames dropped and counted; the sticky E-stop bit survives.
  uint32_t faults_before = arbiter.rx_faults();
  for (int i = 0; i < kRxSlots + 2; ++i) master_e1(4, Mode::PAUSE, 0);
  loop();
  CHECK(arbiter.rx_faults() == faults_before + 2);
  shim::now_ms += 1;
  master_e1(5, Mode::PAUSE, E1_RESET_ESTOP);
  loop();
  CHECK(!arbiter.estop_latched());
  for (int i = 0; i < kRxSlots; ++i) master_e1(5, Mode::PAUSE, 0);
  master_e1(5, Mode::ESTOP, 0);  // dropped by the full ring...
  loop();
  CHECK(arbiter.estop_latched());  // ...but latched through the sticky bit

  // D9 opened: hard cut.
  shim::pin_level[static_cast<uint8_t>(ENABLE_PIN)] = HIGH;
  loop();
  CHECK(!(master_read().flags & E3_PHYSICAL_ENABLE));

  // Wrong-length write is a counted fault, not a crash.
  faults_before = arbiter.rx_faults();
  uint8_t shortFrame[3] = {0xE1, 2, 0};
  Wire.master_write(shortFrame, sizeof(shortFrame));
  loop();
  CHECK(arbiter.rx_faults() == faults_before + 1);
  faults_before = arbiter.rx_faults();
  uint8_t malformedDiag[kFrameSize] = {kMagicE4, kVersion};
  malformedDiag[kCrcOffset] = crc8(malformedDiag) ^ 1;
  Wire.master_write(malformedDiag, sizeof(malformedDiag));
  Wire.master_write(malformedDiag, sizeof(malformedDiag) - 1);
  loop();
  master_read();
  CHECK(arbiter.rx_faults() == faults_before + 2);

#if !DTR_BENCH_DRY_RUN
  // ---- LEDC failures (real HAL only) ----
  // Re-arm and fly: close D9, reset the E-stop, release, hold ARM, lift.
  shim::pin_level[static_cast<uint8_t>(ENABLE_PIN)] = LOW;
  s = cycle(6, Mode::PAUSE, E1_RESET_ESTOP);
  CHECK(!(s.flags & E3_ESTOP_LATCHED));
  s = cycle(7, Mode::MANUAL, 0);
  for (int i = 0; i < 44; ++i) s = cycle(7, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID | E1_ARM_HOLD, 0, 20);
  CHECK(s.flags & E3_ARMED);
  for (int i = 0; i < 8; ++i) s = cycle(7, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID, 600, 20);
  CHECK(duty(1) == duty_for_pulse_us(pulse_us_for_channel(MOTOR_LIFT, hal.last.m[MOTOR_LIFT])) &&
        duty(1) > expected_idle_duty && outputsReady && !hal.hwFault());

  // (a) A throttle write fails but the idle fallback succeeds: every channel
  // idles, arming is inhibited, no hardware fault.
  const uint32_t idle = expected_idle_duty;
  shim::ledc_write_hook = [idle](uint8_t pin, uint32_t d) { return !(pin == 1 && d != idle); };
  Serial.output.clear();
  cycle(7, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID, 700, 20);
  s = master_read();
  CHECK(!outputsReady && !(s.flags & E3_ARMED) && !hal.hwFault());
  for (int pin : {1, 2, 4, 7}) CHECK(duty(pin) == idle && shim::ledc_attached[static_cast<uint8_t>(pin)]);
  CHECK(Serial.output.find("PWM write failed") != std::string::npos);
  for (int i = 0; i < 44; ++i) s = cycle(8, Mode::MANUAL, E1_DEADMAN | E1_MANUAL_AXES_VALID | E1_ARM_HOLD, 0, 20);
  CHECK(!(s.flags & E3_ARMED));  // never re-arms until restart

  // (b) The idle write itself fails on one channel: that pin is detached and
  // held LOW, hw_fault latches and the serial status reports it.
  shim::ledc_write_hook = [](uint8_t pin, uint32_t) { return pin != 4; };
  const uint32_t detaches = shim::ledc_detach_calls;
  Serial.output.clear();
  for (int i = 0; i < 3; ++i) cycle(8, Mode::MANUAL, 0);
  CHECK(hal.hwFault() && !outputsReady && shim::ledc_detach_calls == detaches + 1);
  diag = master_diag();
  CHECK((diag.build_flags & (E5_OUTPUTS_READY | E5_HW_FAULT)) == E5_HW_FAULT);
  CHECK(!shim::ledc_attached[4] && shim::pin_mode[4] == OUTPUT && shim::pin_out.count(4) && shim::pin_out[4] == LOW);
  for (int pin : {1, 2, 7}) CHECK(duty(pin) == idle && shim::ledc_attached[static_cast<uint8_t>(pin)]);
  CHECK(Serial.output.find("hw_fault=1") != std::string::npos);
  CHECK(!hal.disable() && hal.last.zero());  // never reported as cleanly idle
  shim::ledc_write_hook = nullptr;            // even if LEDC recovers, the fault stays latched
  CHECK(!hal.disable() && hal.hwFault());
  Serial.output.clear();
  Serial.feed("status\n");
  loop();
  CHECK(Serial.output.find("hwf=1") != std::string::npos && Serial.output.find("ready=0") != std::string::npos);
#else
  Serial.output.clear();
  Serial.feed("status\n");
  loop();
  CHECK(Serial.output.find("hwf=0") != std::string::npos);
#endif

#if DTR_IMU_ENABLED
#if DTR_IMU_UART
  // ---- Mock BNO055 UART hot-attach (D6/D7), IMUPLUS boot, burst read, and hot-unplug ----
  Serial1.attach_mock_bno055(IMU_UART_RX_PIN, IMU_UART_TX_PIN);
  Serial1.mock_regs[kBnoRegUnitSel] = 0x02;  // radians per second
  Serial1.mock_regs[0x41] = 0x21;            // swapped X/Y axes
  Serial1.mock_regs[0x42] = 0x04;            // inverted X axis
  Serial1.set_mock_bno055_motion(18.5f, 1.5f, -2.0f, 45.0f);
  // Allow up to two backoff windows (in case retry alternates swapped/normal orientation).
  for (int i = 0; i < 2400; ++i) loop();
  CHECK(imuDriver.ready());
  CHECK(Serial1.mock_regs[kBnoRegOprMode] == kBnoModeImuPlus);
  CHECK(Serial1.mock_regs[kBnoRegUnitSel] == kBnoUnitDefault);
  CHECK(Serial1.mock_regs[0x41] == 0x24 && Serial1.mock_regs[0x42] == 0x00);
  CHECK(arbiter.imu().valid && fabsf(arbiter.imu().yaw_rate_deg_s - 18.5f) < 0.1f);
  diag = master_diag();
  CHECK(diag.imu_state == static_cast<uint8_t>(ImuState::READY) && (diag.state_flags & E5_IMU_FRESH));
  CHECK(diag.gz == 185 && diag.pitch == 15 && diag.roll == -20);
  Serial.output.clear();
  Serial.feed("status\n");
  loop();
  CHECK(Serial.output.find("imu=ok") != std::string::npos);
  Serial1.set_mock_bno055_motion(0.0f);
  for (int i = 0; i < 120; ++i) loop();
  CHECK(arbiter.imu().valid && arbiter.imu().yaw_rate_deg_s == 0.0f);
  Serial1.mock_regs[kBnoRegOprMode] = static_cast<uint8_t>(0x10u | kBnoModeImuPlus);
  for (int i = 0; i < 120; ++i) loop();
  CHECK(imuDriver.ready() && arbiter.imu().valid);
  Serial1.mock_regs[kBnoRegOprMode] = kBnoModeConfig;
  for (int i = 0; i < 100; ++i) loop();
  CHECK(imuDriver.state() == ImuState::BACKOFF && !arbiter.imu().valid);
  for (int i = 0; i < 2400; ++i) loop();
  CHECK(Serial1.mock_regs[kBnoRegOprMode] == kBnoModeImuPlus && arbiter.imu().valid);
  Serial1.mock_regs[kBnoRegUnitSel] = 0x02;
  for (int i = 0; i < 100; ++i) loop();
  CHECK(imuDriver.state() == ImuState::BACKOFF && !arbiter.imu().valid);
  for (int i = 0; i < 2400; ++i) loop();
  CHECK(Serial1.mock_regs[kBnoRegUnitSel] == kBnoUnitDefault && arbiter.imu().valid);
  Serial1.detach_mock_bno055();
  for (int i = 0; i < 200; ++i) loop();
  CHECK(!imuDriver.ready() && !arbiter.imu().valid);
#else
  // ---- Mock BNO055 I2C hot-attach, IMUPLUS boot, burst read, and hot-unplug ----
  Wire1.attach_mock_bno055(IMU_I2C_ADDRESS);
  // Start with settings from a previous user of the chip.
  Wire1.mock_regs[kBnoRegUnitSel] = 0x02;  // radians per second
  Wire1.mock_regs[0x41] = 0x21;            // swapped X/Y axes
  Wire1.mock_regs[0x42] = 0x04;            // inverted X axis
  Wire1.set_mock_bno055_motion(18.5f, 1.5f, -2.0f, 45.0f);
  for (int i = 0; i < 1200; ++i) loop();  // passes 1000 ms retry + 25 ms config + 20 ms IMUPLUS waits
  CHECK(imuDriver.ready());
  CHECK(Wire1.mock_regs[kBnoRegOprMode] == kBnoModeImuPlus);
  CHECK(Wire1.mock_regs[kBnoRegUnitSel] == kBnoUnitDefault);
  CHECK(Wire1.mock_regs[0x41] == 0x24 && Wire1.mock_regs[0x42] == 0x00);
  CHECK(arbiter.imu().valid && fabsf(arbiter.imu().yaw_rate_deg_s - 18.5f) < 0.1f);
  diag = master_diag();
  CHECK(diag.imu_state == static_cast<uint8_t>(ImuState::READY) && (diag.state_flags & E5_IMU_FRESH));
  CHECK(diag.gz == 185 && diag.pitch == 15 && diag.roll == -20);
  Serial.output.clear();
  Serial.feed("status\n");
  loop();
  CHECK(Serial.output.find("imu=ok") != std::string::npos);
  // A stationary sensor may report all zeroes. A reset chip ACKs those same
  // bytes in CONFIGMODE, while the aircraft may still be turning.
  Wire1.set_mock_bno055_motion(0.0f);
  for (int i = 0; i < 120; ++i) loop();
  CHECK(arbiter.imu().valid && arbiter.imu().yaw_rate_deg_s == 0.0f);
  // Bosch BNO055 firmware may read back reserved upper bits (e.g. bit 4 = 0x18 for IMUPLUS).
  Wire1.mock_regs[kBnoRegOprMode] = static_cast<uint8_t>(0x10u | kBnoModeImuPlus);
  for (int i = 0; i < 120; ++i) loop();
  CHECK(imuDriver.ready() && arbiter.imu().valid);
  Wire1.mock_regs[kBnoRegOprMode] = kBnoModeConfig;
  for (int i = 0; i < 100; ++i) loop();
  CHECK(imuDriver.state() == ImuState::BACKOFF && !arbiter.imu().valid);
  for (int i = 0; i < 1200; ++i) loop();
  CHECK(Wire1.mock_regs[kBnoRegOprMode] == kBnoModeImuPlus && arbiter.imu().valid);

  // A successful write ACK at startup also needs mode readback.
  TwoWire boot_bus;
  boot_bus.attach_mock_bno055();
  Bno055Driver<TwoWire> boot_driver;
  CHECK(boot_driver.begin(boot_bus, IMU_SDA_PIN, IMU_SCL_PIN, IMU_I2C_HZ, IMU_I2C_ADDRESS, 0));
  boot_driver.poll(kBnoConfigWaitMs);
  CHECK(boot_driver.state() == ImuState::WAIT_MODE);
  boot_bus.mock_regs[kBnoRegOprMode] = kBnoModeConfig;
  CHECK(!boot_driver.poll(kBnoConfigWaitMs + kBnoModeWaitMs).valid);
  CHECK(boot_driver.state() == ImuState::BACKOFF);
  // A sensor in IMUPLUS with gyro units changed to radians/s can still ACK.
  Wire1.mock_regs[kBnoRegUnitSel] = 0x02;
  for (int i = 0; i < 100; ++i) loop();
  CHECK(imuDriver.state() == ImuState::BACKOFF && !arbiter.imu().valid);
  for (int i = 0; i < 1200; ++i) loop();
  CHECK(Wire1.mock_regs[kBnoRegUnitSel] == kBnoUnitDefault && arbiter.imu().valid);
  // Hot-unplug BNO055 -> falls back cleanly after kImuFaultThreshold consecutive read misses.
  Wire1.detach_mock_bno055();
  for (int i = 0; i < 200; ++i) loop();
  CHECK(!imuDriver.ready() && !arbiter.imu().valid);
#endif
#endif

  std::printf("sketch harness (DTR_BENCH_DRY_RUN=%d): %d checks, %d failures\n", DTR_BENCH_DRY_RUN, g_checks,
              g_failures);
  return g_failures == 0 ? 0 : 1;
}
