// Register-level Bosch BNO055 driver over Wire1 (Adafruit STEMMA QT, 0x28).
// Uses IMUPLUS mode (6-DoF accel + gyro fusion, magnetometer disabled) so indoor steel
// structures and brushless motor magnets cannot corrupt heading or yaw-rate damping.
// Pure C++17 header; zero external Arduino libraries required.
#ifndef DTR_BNO055_H
#define DTR_BNO055_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "dtr_config.h"
#include "dtr_flight_protocol.h"

namespace dtr {

// BNO055 Page-0 registers (Bosch BST-BNO055-DS000-14).
constexpr uint8_t kBnoRegChipId = 0x00;
constexpr uint8_t kBnoRegPageId = 0x07;
constexpr uint8_t kBnoRegGyrDataXLsb = 0x14;  // 12-byte burst: GYR X/Y/Z (0x14..0x19) + EUL H/R/P (0x1A..0x1F)
constexpr uint8_t kBnoRegCalibStat = 0x35;
constexpr uint8_t kBnoRegUnitSel = 0x3B;
constexpr uint8_t kBnoRegOprMode = 0x3D;
constexpr uint8_t kBnoRegPwrMode = 0x3E;
constexpr uint8_t kBnoRegSysTrigger = 0x3F;
constexpr uint8_t kBnoRegAxisMap = 0x41;
constexpr uint8_t kBnoRegAxisSign = 0x42;

constexpr uint8_t kBnoChipIdExpected = 0xA0;
constexpr uint8_t kBnoModeMask = 0x0F;     // OPR_MODE bits 3:0; upper reserved bits may read non-zero on silicon
constexpr uint8_t kBnoUnitMask = 0x97;     // UNIT_SEL defined bits 7,4,2,1,0 (ORI,TEMP,EUL,GYR,ACC)
constexpr uint8_t kBnoModeConfig = 0x00;
constexpr uint8_t kBnoModeImuPlus = 0x08;  // Accel + Gyro relative orientation (mag off)
constexpr uint8_t kBnoPwrNormal = 0x00;
constexpr uint8_t kBnoUnitDefault = 0x00;  // m/s^2, deg/s (16 LSB/dps), deg (16 LSB/deg), C, Windows

constexpr float kBnoLsbPerDegS = 16.0f;
constexpr float kBnoLsbPerDeg = 16.0f;
constexpr size_t kBnoBurstBytes = 12;

constexpr uint32_t kBnoConfigWaitMs = 25;  // datasheet >= 19 ms any mode -> CONFIGMODE
constexpr uint32_t kBnoModeWaitMs = 20;    // datasheet >= 7 ms CONFIGMODE -> IMUPLUS
constexpr uint32_t kBnoStatusPeriodMs = 100;

enum class ImuState : uint8_t {
  OFF = 0,
  PROBING = 1,
  WAIT_CONFIG = 2,
  WAIT_MODE = 3,
  READY = 4,
  BACKOFF = 5,
};

// Body yaw rate is positive when turning right (clockwise viewed from above).
// Euler angles are diagnostic readings in the chip frame.
struct ImuSample {
  bool valid = false;
  float yaw_rate_deg_s = 0.0f;
  float pitch_deg = 0.0f;
  float roll_deg = 0.0f;
  float heading_deg = 0.0f;
  uint8_t calib_gyro = 0;
  uint8_t calib_accel = 0;
  uint32_t sample_ms = 0;
};

// Pure burst decoder (12 bytes starting at 0x14: GYR_X, GYR_Y, GYR_Z, EUL_H, EUL_R, EUL_P).
// Rejects implausible gyro spikes so transient bus glitches never kick the tail motor.
inline bool decode_bno055_burst(const uint8_t buf[kBnoBurstBytes], uint32_t now, ImuSample& out,
                                float yaw_rate_sign = kImuYawRateSign) {
  const float gz_chip = static_cast<float>(rdi16(buf + 4)) / kBnoLsbPerDegS;
  const float yaw_rate = yaw_rate_sign * gz_chip;
  const float heading = static_cast<float>(rdi16(buf + 6)) / kBnoLsbPerDeg;
  const float roll = static_cast<float>(rdi16(buf + 8)) / kBnoLsbPerDeg;
  const float pitch = static_cast<float>(rdi16(buf + 10)) / kBnoLsbPerDeg;
  if (!isfinite(yaw_rate) || !isfinite(heading) || !isfinite(roll) || !isfinite(pitch) ||
      fabsf(yaw_rate) > kImuMaxPlausibleDegS) {
    return false;
  }
  out.valid = true;
  out.yaw_rate_deg_s = yaw_rate;
  out.heading_deg = heading;
  out.roll_deg = roll;
  out.pitch_deg = pitch;
  out.sample_ms = now;
  return true;
}

inline const char* imu_state_name(ImuState s) {
  switch (s) {
    case ImuState::OFF: return "off";
    case ImuState::PROBING: return "probe";
    case ImuState::WAIT_CONFIG: return "cfg";
    case ImuState::WAIT_MODE: return "init";
    case ImuState::READY: return "ok";
    case ImuState::BACKOFF: return "retry";
  }
  return "?";
}

// Boot and recovery waits advance on control ticks. Wire transactions are synchronous.
template <typename BusT>
class Bno055Driver {
 public:
  bool begin(BusT& bus, int sda, int scl, uint32_t hz, uint8_t addr, uint32_t now) {
    bus_ = &bus;
    addr_ = addr;
    sample_ = ImuSample();
    faults_ = 0;
    bus_->setTimeOut(IMU_I2C_TIMEOUT_MS);
    if (!bus_->begin(sda, scl, hz)) {
      state_ = ImuState::OFF;
      return false;
    }
    state_ = ImuState::PROBING;
    state_since_ms_ = now;
    try_probe(now);
    return true;
  }

  // Call at 50 Hz (every control tick). Advances boot/recovery or reads 12-byte burst.
  ImuSample poll(uint32_t now) {
    if (bus_ == nullptr || state_ == ImuState::OFF) return ImuSample();
    switch (state_) {
      case ImuState::OFF:
        return ImuSample();
      case ImuState::BACKOFF:
        if (elapsed_ms(now, state_since_ms_, kImuRetryMs)) {
          state_ = ImuState::PROBING;
          state_since_ms_ = now;
          try_probe(now);
        }
        return ImuSample();
      case ImuState::PROBING:
        try_probe(now);
        return ImuSample();
      case ImuState::WAIT_CONFIG:
        if (elapsed_ms(now, state_since_ms_, kBnoConfigWaitMs)) {
          if (configure_imuplus(now)) {
            state_ = ImuState::WAIT_MODE;
            state_since_ms_ = now;
          } else {
            enter_backoff(now);
          }
        }
        return ImuSample();
      case ImuState::WAIT_MODE:
        if (elapsed_ms(now, state_since_ms_, kBnoModeWaitMs)) {
          state_ = ImuState::READY;
          state_since_ms_ = now;
          faults_ = 0;
          read_sample(now);
        }
        return sample_.valid && !elapsed_ms(now, sample_.sample_ms, kImuSampleStaleMs) ? sample_ : ImuSample();
      case ImuState::READY:
        read_sample(now);
        return sample_.valid && !elapsed_ms(now, sample_.sample_ms, kImuSampleStaleMs) ? sample_ : ImuSample();
    }
    return ImuSample();
  }

  ImuState state() const { return state_; }
  bool ready() const { return state_ == ImuState::READY && sample_.valid; }
  const ImuSample& latest() const { return sample_; }
  uint32_t total_faults() const { return total_faults_; }

 private:
  bool write_reg(uint8_t reg, uint8_t value) {
    bus_->beginTransmission(addr_);
    bus_->write(reg);
    bus_->write(value);
    return bus_->endTransmission(true) == 0;
  }

  bool read_regs(uint8_t start_reg, uint8_t* out, size_t count) {
    // Standard STOP-START avoids double-timeout retries on bus stalls while staying
    // cleanly supported by Bosch BNO055 and Arduino-ESP32 3.x.
    bus_->beginTransmission(addr_);
    bus_->write(start_reg);
    if (bus_->endTransmission(true) != 0) return false;
    const size_t got = bus_->requestFrom(addr_, count);
    if (got != count) return false;
    for (size_t i = 0; i < count; ++i) {
      const int v = bus_->read();
      if (v < 0) return false;
      out[i] = static_cast<uint8_t>(v);
    }
    return true;
  }

  void enter_backoff(uint32_t now) {
    state_ = ImuState::BACKOFF;
    state_since_ms_ = now;
    sample_.valid = false;
    faults_ = 0;
    ++total_faults_;
  }

  void try_probe(uint32_t now) {
    uint8_t chip_id = 0;
    if (!write_reg(kBnoRegPageId, 0x00) || !read_regs(kBnoRegChipId, &chip_id, 1) ||
        chip_id != kBnoChipIdExpected) {
      enter_backoff(now);
      return;
    }
    if (!write_reg(kBnoRegOprMode, kBnoModeConfig)) {
      enter_backoff(now);
      return;
    }
    state_ = ImuState::WAIT_CONFIG;
    state_since_ms_ = now;
  }

  bool configure_imuplus(uint32_t /*now*/) {
    return write_reg(kBnoRegPwrMode, kBnoPwrNormal) &&
           write_reg(kBnoRegPageId, 0x00) &&
           write_reg(kBnoRegUnitSel, kBnoUnitDefault) &&
           write_reg(kBnoRegAxisMap, 0x24) &&  // identity XYZ map for the keyed chip-down cradle
           write_reg(kBnoRegAxisSign, 0x00) &&
           write_reg(kBnoRegSysTrigger, 0x00) &&
           write_reg(kBnoRegOprMode, kBnoModeImuPlus);
  }

  void read_sample(uint32_t now) {
    uint8_t buf[kBnoBurstBytes];
    if (!read_regs(kBnoRegGyrDataXLsb, buf, kBnoBurstBytes)) {
      record_read_fault(now);
      return;
    }
    ImuSample next = sample_;
    if (!decode_bno055_burst(buf, now, next)) {
      record_read_fault(now);
      return;
    }
    // CONFIGMODE can ACK a motion burst of zeroes after a sensor reset. Verify
    // mode and units before publishing the first sample and during operation.
    if (!sample_.valid || elapsed_ms(now, last_status_ms_, kBnoStatusPeriodMs)) {
      uint8_t status[kBnoRegOprMode - kBnoRegCalibStat + 1];
      if (!read_regs(kBnoRegCalibStat, status, sizeof(status))) {
        record_read_fault(now);
        return;
      }
      const uint8_t opr_mode = static_cast<uint8_t>(status[kBnoRegOprMode - kBnoRegCalibStat] & kBnoModeMask);
      const uint8_t unit_sel = static_cast<uint8_t>(status[kBnoRegUnitSel - kBnoRegCalibStat] & kBnoUnitMask);
      if (opr_mode != kBnoModeImuPlus || unit_sel != kBnoUnitDefault) {
        enter_backoff(now);
        return;
      }
      next.calib_gyro = static_cast<uint8_t>((status[0] >> 4) & 0x03u);
      next.calib_accel = static_cast<uint8_t>((status[0] >> 2) & 0x03u);
      last_status_ms_ = now;
    }
    sample_ = next;
    faults_ = 0;
  }

  void record_read_fault(uint32_t now) {
    ++total_faults_;
    if (++faults_ >= kImuFaultThreshold) enter_backoff(now);
  }

  BusT* bus_ = nullptr;
  uint8_t addr_ = IMU_I2C_ADDRESS;
  ImuState state_ = ImuState::OFF;
  uint32_t state_since_ms_ = 0;
  ImuSample sample_;
  uint8_t faults_ = 0;
  uint32_t total_faults_ = 0;
  uint32_t last_status_ms_ = 0;
};

// ---- BNO055 Binary UART Register Protocol (BST-BNO055-DS000-14 Section 4.7) ----
// Requires PS1 = HIGH (3.3 V) and PS0 = LOW on the BNO055 breakout (115200 8N1).
// Auto-swaps RX/TX pins on backoff retry if D6/D7 are reversed.
constexpr uint8_t kBnoUartStart = 0xAA;
constexpr uint8_t kBnoUartCmdWrite = 0x00;
constexpr uint8_t kBnoUartCmdRead = 0x01;
constexpr uint8_t kBnoUartRespRead = 0xBB;
constexpr uint8_t kBnoUartRespAck = 0xEE;
constexpr uint8_t kBnoUartStatusWriteOk = 0x01;
constexpr uint8_t kBnoUartStatusBusOverrun = 0x07;

#ifdef SERIAL_8N1
constexpr uint32_t kBnoUartSerialConfig = SERIAL_8N1;
#else
constexpr uint32_t kBnoUartSerialConfig = 0x800001c;  // ESP32 SERIAL_8N1 constant for host tests
#endif

template <typename SerialT>
class Bno055UartDriver {
 public:
  using ClockFn = uint32_t (*)();

  bool begin(SerialT& serial, int rx_pin, int tx_pin, uint32_t baud, uint32_t now,
             ClockFn clock_fn = nullptr) {
    serial_ = &serial;
    rx_pin_ = rx_pin;
    tx_pin_ = tx_pin;
    baud_ = baud;
    clock_fn_ = clock_fn;
    swapped_ = false;
    sample_ = ImuSample();
    faults_ = 0;
    start_port();
    state_ = ImuState::PROBING;
    state_since_ms_ = now;
    try_probe(now);
    return true;
  }

  ImuSample poll(uint32_t now) {
    if (serial_ == nullptr || state_ == ImuState::OFF) return ImuSample();
    switch (state_) {
      case ImuState::OFF:
        return ImuSample();
      case ImuState::BACKOFF:
        if (elapsed_ms(now, state_since_ms_, kImuRetryMs)) {
          swapped_ = !swapped_;  // alternate normal (D7=RX,D6=TX) and swapped (D6=RX,D7=TX)
          start_port();
          state_ = ImuState::PROBING;
          state_since_ms_ = now;
          try_probe(now);
        }
        return ImuSample();
      case ImuState::PROBING:
        try_probe(now);
        return ImuSample();
      case ImuState::WAIT_CONFIG:
        if (elapsed_ms(now, state_since_ms_, kBnoConfigWaitMs)) {
          if (configure_imuplus(now)) {
            state_ = ImuState::WAIT_MODE;
            state_since_ms_ = now;
          } else {
            enter_backoff(now);
          }
        }
        return ImuSample();
      case ImuState::WAIT_MODE:
        if (elapsed_ms(now, state_since_ms_, kBnoModeWaitMs)) {
          state_ = ImuState::READY;
          state_since_ms_ = now;
          faults_ = 0;
          read_sample(now);
        }
        return sample_.valid && !elapsed_ms(now, sample_.sample_ms, kImuSampleStaleMs) ? sample_ : ImuSample();
      case ImuState::READY:
        read_sample(now);
        return sample_.valid && !elapsed_ms(now, sample_.sample_ms, kImuSampleStaleMs) ? sample_ : ImuSample();
    }
    return ImuSample();
  }

  ImuState state() const { return state_; }
  bool ready() const { return state_ == ImuState::READY && sample_.valid; }
  bool pins_swapped() const { return swapped_; }
  const ImuSample& latest() const { return sample_; }
  uint32_t total_faults() const { return total_faults_; }

 private:
  uint32_t clock_now() const {
    if (clock_fn_ != nullptr) return clock_fn_();
#if defined(ARDUINO)
    return millis();
#else
    return 0;
#endif
  }

  void start_port() {
    if (port_started_) serial_->end();
    const int8_t rx = static_cast<int8_t>(swapped_ ? tx_pin_ : rx_pin_);
    const int8_t tx = static_cast<int8_t>(swapped_ ? rx_pin_ : tx_pin_);
    serial_->begin(baud_, kBnoUartSerialConfig, rx, tx);
    port_started_ = true;
    serial_->setTimeout(IMU_UART_TIMEOUT_MS);
    drain_rx();
  }

  void drain_rx() {
    int budget = 64;
    while (budget-- > 0 && serial_->available() > 0) {
      (void)serial_->read();
    }
  }

  bool read_exact(uint8_t* dst, size_t count) {
    const uint32_t start = clock_now();
    size_t got = 0;
    while (got < count) {
      if (serial_->available() > 0) {
        const int v = serial_->read();
        if (v >= 0) {
          dst[got++] = static_cast<uint8_t>(v);
          continue;
        }
      }
      if (clock_fn_ == nullptr) {
#if !defined(ARDUINO) || defined(DTR_SHIM_ARDUINO_H)
        return false;  // host test with static clock: immediate EOF on empty buffer
#endif
      }
      if (elapsed_ms(clock_now(), start, IMU_UART_TIMEOUT_MS)) return false;
    }
    return true;
  }

  bool write_reg_once(uint8_t reg, uint8_t value, bool& overrun) {
    overrun = false;
    drain_rx();
    const uint8_t req[5] = {kBnoUartStart, kBnoUartCmdWrite, reg, 0x01, value};
    if (serial_->write(req, sizeof(req)) != sizeof(req)) return false;
    uint8_t resp[2] = {0, 0};
    if (!read_exact(resp, sizeof(resp))) return false;
    if (resp[0] == kBnoUartRespAck && resp[1] == kBnoUartStatusWriteOk) return true;
    if (resp[0] == kBnoUartRespAck && resp[1] == kBnoUartStatusBusOverrun) overrun = true;
    return false;
  }

  bool write_reg(uint8_t reg, uint8_t value) {
    bool overrun = false;
    if (write_reg_once(reg, value, overrun)) return true;
    if (overrun) return write_reg_once(reg, value, overrun);
    return false;
  }

  bool read_regs_once(uint8_t start_reg, uint8_t* out, size_t count, bool& overrun) {
    overrun = false;
    if (count == 0 || count > 128) return false;
    drain_rx();
    const uint8_t req[4] = {kBnoUartStart, kBnoUartCmdRead, start_reg, static_cast<uint8_t>(count)};
    if (serial_->write(req, sizeof(req)) != sizeof(req)) return false;
    uint8_t hdr[2] = {0, 0};
    if (!read_exact(hdr, sizeof(hdr))) return false;
    if (hdr[0] == kBnoUartRespAck) {
      if (hdr[1] == kBnoUartStatusBusOverrun) overrun = true;
      return false;
    }
    if (hdr[0] != kBnoUartRespRead || hdr[1] != static_cast<uint8_t>(count)) {
      drain_rx();
      return false;
    }
    return read_exact(out, count);
  }

  bool read_regs(uint8_t start_reg, uint8_t* out, size_t count) {
    bool overrun = false;
    if (read_regs_once(start_reg, out, count, overrun)) return true;
    if (overrun) return read_regs_once(start_reg, out, count, overrun);
    return false;
  }

  void enter_backoff(uint32_t now) {
    state_ = ImuState::BACKOFF;
    state_since_ms_ = now;
    sample_.valid = false;
    faults_ = 0;
    ++total_faults_;
  }

  void try_probe(uint32_t now) {
    uint8_t chip_id = 0;
    if (!write_reg(kBnoRegPageId, 0x00) || !read_regs(kBnoRegChipId, &chip_id, 1) ||
        chip_id != kBnoChipIdExpected) {
      enter_backoff(now);
      return;
    }
    if (!write_reg(kBnoRegOprMode, kBnoModeConfig)) {
      enter_backoff(now);
      return;
    }
    state_ = ImuState::WAIT_CONFIG;
    state_since_ms_ = now;
  }

  bool configure_imuplus(uint32_t /*now*/) {
    return write_reg(kBnoRegPwrMode, kBnoPwrNormal) &&
           write_reg(kBnoRegPageId, 0x00) &&
           write_reg(kBnoRegUnitSel, kBnoUnitDefault) &&
           write_reg(kBnoRegAxisMap, 0x24) &&
           write_reg(kBnoRegAxisSign, 0x00) &&
           write_reg(kBnoRegSysTrigger, 0x00) &&
           write_reg(kBnoRegOprMode, kBnoModeImuPlus);
  }

  void read_sample(uint32_t now) {
    uint8_t buf[kBnoBurstBytes];
    if (!read_regs(kBnoRegGyrDataXLsb, buf, kBnoBurstBytes)) {
      record_read_fault(now);
      return;
    }
    ImuSample next = sample_;
    if (!decode_bno055_burst(buf, now, next)) {
      record_read_fault(now);
      return;
    }
    if (!sample_.valid || elapsed_ms(now, last_status_ms_, kBnoStatusPeriodMs)) {
      uint8_t status[kBnoRegOprMode - kBnoRegCalibStat + 1];
      if (!read_regs(kBnoRegCalibStat, status, sizeof(status))) {
        record_read_fault(now);
        return;
      }
      const uint8_t opr_mode = static_cast<uint8_t>(status[kBnoRegOprMode - kBnoRegCalibStat] & kBnoModeMask);
      const uint8_t unit_sel = static_cast<uint8_t>(status[kBnoRegUnitSel - kBnoRegCalibStat] & kBnoUnitMask);
      if (opr_mode != kBnoModeImuPlus || unit_sel != kBnoUnitDefault) {
        enter_backoff(now);
        return;
      }
      next.calib_gyro = static_cast<uint8_t>((status[0] >> 4) & 0x03u);
      next.calib_accel = static_cast<uint8_t>((status[0] >> 2) & 0x03u);
      last_status_ms_ = now;
    }
    sample_ = next;
    faults_ = 0;
  }

  void record_read_fault(uint32_t now) {
    ++total_faults_;
    if (++faults_ >= kImuFaultThreshold) enter_backoff(now);
  }

  SerialT* serial_ = nullptr;
  int rx_pin_ = IMU_UART_RX_PIN;
  int tx_pin_ = IMU_UART_TX_PIN;
  uint32_t baud_ = IMU_UART_BAUD;
  ClockFn clock_fn_ = nullptr;
  bool port_started_ = false;
  bool swapped_ = false;
  ImuState state_ = ImuState::OFF;
  uint32_t state_since_ms_ = 0;
  ImuSample sample_;
  uint8_t faults_ = 0;
  uint32_t total_faults_ = 0;
  uint32_t last_status_ms_ = 0;
};

}  // namespace dtr

#endif  // DTR_BNO055_H
