// Minimal host shim of the Arduino-ESP32 3.x TwoWire slave & master APIs. Test-only.
#ifndef DTR_SHIM_WIRE_H
#define DTR_SHIM_WIRE_H

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include <array>
#include <vector>

class TwoWire {
 public:
  void onReceive(void (*cb)(int)) {
    receive_cb_ = cb;
    if (!began) receive_before_begin = true;
  }
  void onRequest(void (*cb)()) {
    request_cb_ = cb;
    if (!began) request_before_begin = true;
  }
  // Slave-mode begin(addr, sda, scl, freq).
  bool begin(uint8_t address, int sda, int scl, uint32_t frequency) {
    began = true;
    master_mode = false;
    slave_address = address;
    sda_pin = sda;
    scl_pin = scl;
    hz = frequency;
    return begin_ok;
  }
  // Master-mode begin(sda, scl, freq) used by Wire1 (BNO055).
  bool begin(int sda, int scl, uint32_t frequency = 100000) {
    began = true;
    master_mode = true;
    sda_pin = sda;
    scl_pin = scl;
    hz = frequency;
    return begin_ok;
  }
  void setTimeOut(uint16_t ms) { timeout_ms = ms; }

  // ---- Master transaction API ----
  void beginTransmission(uint8_t addr) {
    tx_addr_ = addr;
    master_tx_.clear();
  }
  size_t write(uint8_t b) {
    master_tx_.push_back(b);
    return 1;
  }
  uint8_t endTransmission(bool /*stop*/ = true) {
    if (!mock_present || tx_addr_ != mock_addr) return 2;  // NACK address
    if (master_tx_.empty()) return 0;
    mock_reg_ptr_ = master_tx_[0];
    if (master_tx_.size() >= 2) {
      for (size_t i = 1; i < master_tx_.size(); ++i) {
        const uint8_t reg = static_cast<uint8_t>(mock_reg_ptr_ + (i - 1));
        mock_regs[reg] = master_tx_[i];
      }
      ++mock_writes;
    }
    return 0;
  }
  size_t requestFrom(uint8_t addr, size_t count) {
    rx_.clear();
    rx_pos_ = 0;
    if (!mock_present || addr != mock_addr) return 0;
    for (size_t i = 0; i < count; ++i) {
      const uint8_t reg = static_cast<uint8_t>(mock_reg_ptr_ + i);
      rx_.push_back(mock_regs[reg]);
    }
    return rx_.size();
  }

  int available() const { return static_cast<int>(rx_.size() - rx_pos_); }
  int read() { return rx_pos_ < rx_.size() ? rx_[rx_pos_++] : -1; }
  size_t write(const uint8_t* data, size_t n) {
    tx_.insert(tx_.end(), data, data + n);
    return n;
  }

  // ---- test hooks: act as the Pi master (for slave Wire) ----
  void master_write(const uint8_t* data, size_t n) {
    rx_.assign(data, data + n);
    rx_pos_ = 0;
    if (receive_cb_) receive_cb_(static_cast<int>(n));
  }
  std::vector<uint8_t> master_read() {
    tx_.clear();
    if (request_cb_) request_cb_();
    return tx_;
  }

  // ---- test hooks: simulate a Bosch BNO055 on master Wire1 ----
  void attach_mock_bno055(uint8_t addr = 0x28) {
    mock_addr = addr;
    mock_present = true;
    mock_regs.fill(0);
    mock_regs[0x00] = 0xA0;  // CHIP_ID
    mock_regs[0x35] = 0x3C;  // CALIB_STAT: gyro=3, accel=3
    mock_writes = 0;
  }
  void detach_mock_bno055() { mock_present = false; }
  void set_mock_bno055_motion(float yaw_rate_deg_s, float pitch_deg = 0.0f, float roll_deg = 0.0f,
                              float heading_deg = 0.0f) {
    auto put_i16 = [this](uint8_t reg, float val_16lsb) {
      const int16_t raw = static_cast<int16_t>(lroundf(val_16lsb * 16.0f));
      mock_regs[reg] = static_cast<uint8_t>(static_cast<uint16_t>(raw) & 0xFFu);
      mock_regs[static_cast<uint8_t>(reg + 1)] = static_cast<uint8_t>(static_cast<uint16_t>(raw) >> 8);
    };
    put_i16(0x18, yaw_rate_deg_s);  // GYR_DATA_Z
    put_i16(0x1A, heading_deg);     // EUL_HEADING
    put_i16(0x1C, roll_deg);        // EUL_ROLL
    put_i16(0x1E, pitch_deg);       // EUL_PITCH
  }

  bool began = false;
  bool master_mode = false;
  bool begin_ok = true;
  bool receive_before_begin = false;
  bool request_before_begin = false;
  uint8_t slave_address = 0;
  int sda_pin = -1, scl_pin = -1;
  uint32_t hz = 0;
  uint16_t timeout_ms = 0;

  bool mock_present = false;
  uint8_t mock_addr = 0x28;
  std::array<uint8_t, 256> mock_regs{};
  uint32_t mock_writes = 0;

 private:
  void (*receive_cb_)(int) = nullptr;
  void (*request_cb_)() = nullptr;
  std::vector<uint8_t> rx_;
  size_t rx_pos_ = 0;
  std::vector<uint8_t> tx_;
  uint8_t tx_addr_ = 0;
  uint8_t mock_reg_ptr_ = 0;
  std::vector<uint8_t> master_tx_;
};

inline TwoWire Wire;
inline TwoWire Wire1;

#endif  // DTR_SHIM_WIRE_H
