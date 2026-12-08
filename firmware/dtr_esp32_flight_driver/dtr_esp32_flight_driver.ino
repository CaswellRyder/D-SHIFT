// DTR ESP32-S3 flight driver: E1/E2/E4 in, E3/E5 out over I2C (slave 0x42).
// Board: Seeed XIAO ESP32-S3 (esp32:esp32:XIAO_ESP32S3), Arduino-ESP32 3.3.12.
// Build with DTR_BENCH_DRY_RUN=1 (dtr_config.h) for a serial-only bench checkout.
#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

#include "dtr_config.h"
#include "dtr_flight_protocol.h"
#include "dtr_bno055.h"
#include "dtr_auto_guidance.h"
#include "dtr_actuator_hal.h"
#include "dtr_flight_arbiter.h"

static const uint8_t kRxSlots = 8;

// ---- Shared with the I2C callbacks (guarded by the two muxes) ----------------
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t rxRing[kRxSlots][dtr::kFrameSize];
static uint8_t rxHead = 0;
static uint8_t rxCount = 0;
static uint32_t rxFaultsPending = 0;
static bool estopSticky = false;
static uint8_t latestStatus[dtr::kFrameSize];
static uint8_t latestDiag[dtr::kFrameSize];
static bool diagNext = false;

// ---- Main-loop state ---------------------------------------------------------
static dtr::FlightArbiter arbiter;
#if DTR_IMU_UART
static dtr::Bno055UartDriver<HardwareSerial> imuDriver;
#else
static dtr::Bno055Driver<TwoWire> imuDriver;
#endif
#if DTR_BENCH_DRY_RUN
static dtr::DryRunHal hal;
#else
static dtr::LedcPwmHal hal;
#endif
static bool outputsReady = false;
static bool physicalEnable = false;
static bool prevPhysicalEnable = false;
static bool prevOutputsReady = false;
static bool verbose = false;
static uint32_t lastTickMs = 0;
static uint32_t lastReportMs = 0;
static uint32_t lastStatusPubMs = 0;
static dtr::MotorOutputs lastWritten;
static bool haveWritten = false;
static bool hwFaultReported = false;
static char serialLine[32];
static size_t serialLen = 0;

// Runs in the I2C slave context: select the next read for a valid E4, or queue
// the frame and set the sticky bit for a CRC-valid E1 that requests ESTOP.
static void onI2cReceive(int count) {
  uint8_t frame[dtr::kFrameSize];
  size_t n = 0;
  while (Wire.available()) {
    const int value = Wire.read();
    if (n < dtr::kFrameSize) frame[n] = static_cast<uint8_t>(value);
    ++n;
  }
  const bool sized = count == static_cast<int>(dtr::kFrameSize) && n == dtr::kFrameSize;
  if (sized && dtr::header_ok(frame, dtr::kMagicE4)) {
    portENTER_CRITICAL_SAFE(&statusMux);
    diagNext = true;
    portEXIT_CRITICAL_SAFE(&statusMux);
    return;
  }
  const bool estop = sized && frame[0] == dtr::kMagicE1 && frame[1] == dtr::kVersion &&
                     frame[12] == static_cast<uint8_t>(dtr::Mode::ESTOP) &&
                     frame[dtr::kCrcOffset] == dtr::crc8(frame);
  portENTER_CRITICAL_SAFE(&rxMux);
  if (estop) estopSticky = true;
  if (sized && rxCount < kRxSlots) {
    memcpy(rxRing[(rxHead + rxCount) % kRxSlots], frame, dtr::kFrameSize);
    ++rxCount;
  } else {
    ++rxFaultsPending;  // wrong length or ring full (newest dropped)
  }
  portEXIT_CRITICAL_SAFE(&rxMux);
}

// Zero work: serve a prebuilt reply. The BCM2835 master cannot tolerate
// clock stretching, so nothing here may compute or block. The core still
// stretches briefly around this callback: see FLIGHT_INTEGRATION.txt.
static void onI2cRequest() {
  uint8_t frame[dtr::kFrameSize];
  portENTER_CRITICAL_SAFE(&statusMux);
  memcpy(frame, diagNext ? latestDiag : latestStatus, dtr::kFrameSize);
  diagNext = false;
  portEXIT_CRITICAL_SAFE(&statusMux);
  Wire.write(frame, dtr::kFrameSize);
}

static void publishStatus(uint32_t now) {
  uint8_t frame[dtr::kFrameSize];
  arbiter.encode_status(frame, now);
  dtr::E5Frame diag;
  diag.build_flags = (DTR_BENCH_DRY_RUN ? dtr::E5_DRY_RUN : 0) |
                     (DTR_AIRFRAME_4FAN ? dtr::E5_AIRFRAME_4FAN : 0) |
                     (DTR_ESC_3D_MODE ? dtr::E5_ESC_3D : 0) |
                     (outputsReady ? dtr::E5_OUTPUTS_READY : 0) |
                     (hal.hwFault() ? dtr::E5_HW_FAULT : 0) |
                     (DTR_IMU_ENABLED ? dtr::E5_IMU_ENABLED : 0) |
                     (DTR_IMU_UART ? dtr::E5_IMU_UART : 0);
  diag.state_flags = (arbiter.arm_holding() ? dtr::E5_ARM_HOLDING : 0) |
                     (arbiter.need_arm_release() ? dtr::E5_NEED_ARM_RELEASE : 0) |
                     (arbiter.stopping() ? dtr::E5_STOPPING : 0) |
                     (arbiter.imu_fresh(now) ? dtr::E5_IMU_FRESH : 0) |
                     (arbiter.session() != 0 ? dtr::E5_HAS_SESSION : 0) |
                     (arbiter.pause_latched() ? dtr::E5_PAUSE_LATCHED : 0);
#if DTR_IMU_ENABLED
  diag.imu_state = static_cast<uint8_t>(imuDriver.state());
  const dtr::ImuSample imu = arbiter.imu();
  diag.gz = dtr::diag_tenths(imu.yaw_rate_deg_s, imu.valid);
  diag.pitch = dtr::diag_tenths(imu.pitch_deg, imu.valid);
  diag.roll = dtr::diag_tenths(imu.roll_deg, imu.valid);
#endif
  const dtr::MotorOutputs outputs = arbiter.outputs();
  for (int i = 0; i < dtr::kMotorCount; ++i) diag.motors[i] = outputs.m[i];
  const uint32_t armHold = arbiter.arm_hold_ms(now) / 10u;
  diag.arm_hold_10ms = static_cast<uint8_t>(armHold > 255u ? 255u : armHold);
  diag.uptime_s = static_cast<uint16_t>(now / 1000u);
  uint8_t diagFrame[dtr::kFrameSize];
  dtr::encode_e5(diag, diagFrame);
  portENTER_CRITICAL(&statusMux);
  memcpy(latestStatus, frame, dtr::kFrameSize);
  memcpy(latestDiag, diagFrame, dtr::kFrameSize);
  portEXIT_CRITICAL(&statusMux);
  lastStatusPubMs = now;
}

// Never blocks: drops the line if the USB/UART buffer cannot take it now.
static void say(const char* text) {
  if (!Serial) return;
  const int need = static_cast<int>(strlen(text)) + 2;
  if (Serial.availableForWrite() < need) return;
  Serial.println(text);
}

static bool sameOutputs(const dtr::MotorOutputs& a, const dtr::MotorOutputs& b) {
  for (int i = 0; i < dtr::kMotorCount; ++i) {
    if (a.m[i] != b.m[i]) return false;
  }
  return true;
}

static void writeOutputs(uint32_t now, bool force) {
  const dtr::MotorOutputs out = arbiter.outputs();
  if (!force && haveWritten && sameOutputs(out, lastWritten)) return;
  if (outputsReady && hal.write(out)) {
    lastWritten = out;
    haveWritten = true;
    return;
  }
  // Output fault: inhibit arming until restart, and drive everything to idle.
  // disable() is retried on every forced tick; a channel that cannot confirm
  // idle is detached and held LOW, and hal.hwFault() latches.
  if (outputsReady) {
    outputsReady = false;
    arbiter.update(now, physicalEnable, false);
    say("PWM write failed; outputs idled, arming inhibited until restart");
  }
  const bool idle = hal.disable();
  lastWritten = dtr::MotorOutputs();
  haveWritten = true;
  if (!idle && !hwFaultReported) {
    hwFaultReported = true;
    say("PWM idle failed: ESC pins detached and held LOW (hw_fault=1)");
  }
}

static const char* modeName(dtr::Mode m) {
  switch (m) {
    case dtr::Mode::ESTOP: return "ESTOP";
    case dtr::Mode::PAUSE: return "PAUSE";
    case dtr::Mode::MANUAL: return "MANUAL";
    case dtr::Mode::AUTO: return "AUTO";
    case dtr::Mode::FAILSAFE: return "FAILSAFE";
  }
  return "?";
}

static const char* ownerName(dtr::Owner o) {
  switch (o) {
    case dtr::Owner::NONE: return "none";
    case dtr::Owner::LOCAL_PILOT: return "local_pilot";
    case dtr::Owner::REMOTE_MANUAL: return "remote_manual";
    case dtr::Owner::VISION: return "vision";
  }
  return "?";
}

// Format a float to one decimal place without invoking software double/dtoa.
static void formatTenths(float v, char* buf, size_t n) {
  const long tenths = isfinite(v) ? lroundf(v * 10.0f) : 0L;
  const unsigned long mag = tenths < 0 ? static_cast<unsigned long>(-tenths) : static_cast<unsigned long>(tenths);
  snprintf(buf, n, "%s%lu.%lu", tenths < 0 ? "-" : "", mag / 10ul, mag % 10ul);
}

static void reportStatus(uint32_t now) {
  if (!Serial || Serial.availableForWrite() < 288) return;
  const dtr::MotorOutputs o = arbiter.outputs();
  const dtr::ImuSample imu = arbiter.imu();
  char gzBuf[16], pitchBuf[16], rollBuf[16];
  formatTenths(imu.valid ? imu.yaw_rate_deg_s : 0.0f, gzBuf, sizeof(gzBuf));
  formatTenths(imu.valid ? imu.pitch_deg : 0.0f, pitchBuf, sizeof(pitchBuf));
  formatTenths(imu.valid ? imu.roll_deg : 0.0f, rollBuf, sizeof(rollBuf));
  char line[384];
  snprintf(line, sizeof(line),
           "DTR mode=%s owner=%s armed=%d stop=%d pause=%d estop=%d failsafe=%d enable=%d ready=%d "
           "cycle=%d arm_ms=%lu manual=%d vision=%d session=%08lx epoch=%lu m=%d,%d,%d,%d airframe=%s esc=%s "
           "imu=%s gz=%s pitch=%s roll=%s hal=%s hwf=%d rxf=%lu",
           modeName(arbiter.actual_mode(now)), ownerName(arbiter.owner(now)), arbiter.armed() ? 1 : 0,
           arbiter.stopping() ? 1 : 0, arbiter.pause_latched() ? 1 : 0, arbiter.estop_latched() ? 1 : 0,
           arbiter.failsafe_active(now) ? 1 : 0, physicalEnable ? 1 : 0, outputsReady ? 1 : 0,
           arbiter.needs_switch_cycle() ? 1 : 0, static_cast<unsigned long>(arbiter.arm_hold_ms(now)),
           arbiter.manual_fresh(now) ? 1 : 0, arbiter.vision_fresh(now) ? 1 : 0,
           static_cast<unsigned long>(arbiter.session()), static_cast<unsigned long>(arbiter.control_epoch()),
           static_cast<int>(o.m[0]), static_cast<int>(o.m[1]), static_cast<int>(o.m[2]),
           static_cast<int>(o.m[3]), DTR_AIRFRAME_4FAN ? "4fan" : "legacy",
           DTR_ESC_3D_MODE ? "3d" : "1d", dtr::imu_state_name(imuDriver.state()), gzBuf, pitchBuf, rollBuf,
           hal.name(), hal.hwFault() ? 1 : 0, static_cast<unsigned long>(arbiter.rx_faults()));
  say(line);
}

// Serial monitor: status | disarm | estop | verbose on | verbose off | help.
// There is deliberately no arm, resume or E-stop reset here.
static void handleCommand(const char* cmd, uint32_t now) {
  if (strcmp(cmd, "status") == 0) {
    reportStatus(now);
  } else if (strcmp(cmd, "disarm") == 0) {
    arbiter.local_disarm();
    say("disarmed (re-arm needs ARM released, then a fresh 2 s neutral ARM_HOLD from the Pi)");
  } else if (strcmp(cmd, "estop") == 0) {
    arbiter.local_estop();
    say("E-STOP latched (reset needs a newer-epoch PAUSE+RESET_ESTOP from the Pi)");
  } else if (strcmp(cmd, "verbose on") == 0) {
    verbose = true;
    say("verbose on");
  } else if (strcmp(cmd, "verbose off") == 0) {
    verbose = false;
    say("verbose off");
  } else if (cmd[0] != '\0') {
    say("commands: status | disarm | estop | verbose on | verbose off");
  }
}

static void serviceSerial(uint32_t now) {
  int budget = 32;  // bounded work per loop
  while (budget-- > 0 && Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) break;
    if (c == '\n' || c == '\r') {
      serialLine[serialLen] = '\0';
      handleCommand(serialLine, now);
      serialLen = 0;
    } else if (serialLen + 1 < sizeof(serialLine)) {
      serialLine[serialLen++] = static_cast<char>(c);
    } else {
      serialLen = 0;  // overlong line: discard
    }
  }
  const uint32_t period = verbose ? 200u : 2000u;
  if (dtr::elapsed_ms(now, lastReportMs, period)) {
    lastReportMs = now;
    reportStatus(now);
  }
}

void setup() {
#if defined(ARDUINO_ARCH_ESP32)
  // Default XIAO ESP32-S3 USB HWCDC TX buffer is 256 B; reportStatus() can reach ~280 B.
  Serial.setTxBufferSize(512);
#endif
  Serial.begin(115200);
  pinMode(dtr::ENABLE_PIN, INPUT_PULLUP);
  outputsReady = hal.begin();
  if (!outputsReady) say("PWM attach failed; arming inhibited");
  physicalEnable = digitalRead(dtr::ENABLE_PIN) == LOW;
  prevPhysicalEnable = physicalEnable;
  prevOutputsReady = outputsReady;
  const uint32_t now = millis();
  arbiter.update(now, physicalEnable, outputsReady);
  writeOutputs(now, true);
  publishStatus(now);
  lastTickMs = now;
  // Callbacks must be registered before Wire.begin() in slave mode.
  Wire.onReceive(onI2cReceive);
  Wire.onRequest(onI2cRequest);
  if (!Wire.begin(dtr::I2C_ADDRESS, dtr::SDA_PIN, dtr::SCL_PIN, dtr::I2C_HZ)) {
    outputsReady = false;
    prevOutputsReady = false;
    arbiter.update(now, physicalEnable, outputsReady);
    publishStatus(now);
    say("I2C init failed; arming inhibited");
  }
#if DTR_IMU_ENABLED
#if DTR_IMU_UART
  imuDriver.begin(Serial1, dtr::IMU_UART_RX_PIN, dtr::IMU_UART_TX_PIN, dtr::IMU_UART_BAUD, now);
#else
  imuDriver.begin(Wire1, dtr::IMU_SDA_PIN, dtr::IMU_SCL_PIN, dtr::IMU_I2C_HZ, dtr::IMU_I2C_ADDRESS, now);
#endif
#endif
#if DTR_BENCH_DRY_RUN
  say(DTR_AIRFRAME_4FAN
          ? (DTR_ESC_3D_MODE ? "DTR flight driver DRY RUN (4fan, 3D ESC): no PWM attached. Boots PAUSED + disarmed."
                             : "DTR flight driver DRY RUN (4fan, 1D ESC): no PWM attached. Boots PAUSED + disarmed.")
          : "DTR flight driver DRY RUN: no PWM attached. Boots PAUSED + disarmed.");
#else
  say(DTR_AIRFRAME_4FAN
          ? (DTR_ESC_3D_MODE ? "DTR flight driver (4fan, 3D ESC 1500us neutral): boots PAUSED + disarmed."
                             : "DTR flight driver (4fan, 1D ESC 1000us idle): boots PAUSED + disarmed.")
          : "DTR flight driver: boots PAUSED + disarmed. Close D9, resume, hold neutral ARM 2 s.");
#endif
}

void loop() {
  uint8_t frames[kRxSlots][dtr::kFrameSize];
  uint8_t count = 0;
  uint32_t faults = 0;
  bool estop = false;
  portENTER_CRITICAL(&rxMux);
  count = rxCount;
  for (uint8_t i = 0; i < count; ++i) {
    memcpy(frames[i], rxRing[(rxHead + i) % kRxSlots], dtr::kFrameSize);
  }
  rxHead = static_cast<uint8_t>((rxHead + count) % kRxSlots);
  rxCount = 0;
  faults = rxFaultsPending;
  rxFaultsPending = 0;
  estop = estopSticky;
  estopSticky = false;
  portEXIT_CRITICAL(&rxMux);

  const uint32_t now = millis();
  physicalEnable = digitalRead(dtr::ENABLE_PIN) == LOW;  // raw: an open cuts this loop
  if (hal.hwFault()) outputsReady = false;              // permanent until restart
  if (estop) arbiter.on_isr_estop();
  for (uint32_t i = 0; i < faults; ++i) arbiter.on_receive_fault();
  arbiter.update(now, physicalEnable, outputsReady);
  for (uint8_t i = 0; i < count; ++i) arbiter.on_frame(frames[i], dtr::kFrameSize, now);
  arbiter.update(now, physicalEnable, outputsReady);
  // Apply D9/E-stop/failsafe cuts to LEDC immediately before any synchronous Wire1 IMU poll.
  writeOutputs(now, false);
  bool tick = false;
  uint32_t outNow = now;
  if (dtr::elapsed_ms(now, lastTickMs, dtr::kControlPeriodMs)) {
#if DTR_IMU_ENABLED
    arbiter.set_imu(imuDriver.poll(now));
#endif
    outNow = millis();
    lastTickMs += dtr::kControlPeriodMs;
    if (dtr::elapsed_ms(outNow, lastTickMs, dtr::kControlPeriodMs * 2u)) lastTickMs = outNow;
    arbiter.control_tick(outNow);
    tick = true;
  }
  // Force periodic disable() retries only when outputs are faulted; otherwise write on change.
  writeOutputs(outNow, tick && !outputsReady);
  const bool stateChanged = (physicalEnable != prevPhysicalEnable) || (outputsReady != prevOutputsReady);
  prevPhysicalEnable = physicalEnable;
  prevOutputsReady = outputsReady;
  if (count > 0 || faults > 0 || estop || tick || stateChanged ||
      dtr::elapsed_ms(outNow, lastStatusPubMs, 10u)) {
    publishStatus(outNow);
  }
  serviceSerial(outNow);
  delay(1);
}
