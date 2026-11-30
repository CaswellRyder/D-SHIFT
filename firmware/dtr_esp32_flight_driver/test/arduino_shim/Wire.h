// Minimal host shim of the Arduino-ESP32 3.x TwoWire slave API. Test-only.
#ifndef DTR_SHIM_WIRE_H
#define DTR_SHIM_WIRE_H

#include <stddef.h>
#include <stdint.h>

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
    slave_address = address;
    sda_pin = sda;
    scl_pin = scl;
    hz = frequency;
    return begin_ok;
  }
  int available() const { return static_cast<int>(rx_.size() - rx_pos_); }
  int read() { return rx_pos_ < rx_.size() ? rx_[rx_pos_++] : -1; }
  size_t write(const uint8_t* data, size_t n) {
    tx_.insert(tx_.end(), data, data + n);
    return n;
  }

  // ---- test hooks: act as the Pi master ----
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

  bool began = false;
  bool begin_ok = true;
  bool receive_before_begin = false;
  bool request_before_begin = false;
  uint8_t slave_address = 0;
  int sda_pin = -1, scl_pin = -1;
  uint32_t hz = 0;

 private:
  void (*receive_cb_)(int) = nullptr;
  void (*request_cb_)() = nullptr;
  std::vector<uint8_t> rx_;
  size_t rx_pos_ = 0;
  std::vector<uint8_t> tx_;
};

inline TwoWire Wire;

#endif  // DTR_SHIM_WIRE_H
