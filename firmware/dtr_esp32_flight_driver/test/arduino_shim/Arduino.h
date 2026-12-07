// Minimal host shim of the Arduino-ESP32 3.x API used by the flight driver.
// Test-only: lets the .ino compile and run as C++17 on a desktop.
#ifndef DTR_SHIM_ARDUINO_H
#define DTR_SHIM_ARDUINO_H

#define ARDUINO 10819

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <array>
#include <deque>
#include <functional>
#include <map>
#include <math.h>
#include <string>

#define LOW 0x0
#define HIGH 0x1
#define INPUT 0x01
#define OUTPUT 0x03
#define INPUT_PULLUP 0x05

namespace shim {
inline uint32_t now_ms = 0;
inline std::map<uint8_t, int> pin_level;      // digitalRead values (default HIGH = pulled up)
inline std::map<uint8_t, uint8_t> pin_mode;
inline std::map<uint8_t, uint32_t> ledc_duty; // last duty per attached pin
inline std::map<uint8_t, bool> ledc_attached;
inline uint32_t ledc_attach_calls = 0;
inline uint32_t ledc_write_calls = 0;
inline bool ledc_attach_ok = true;
inline bool ledc_write_ok = true;
inline uint32_t ledc_detach_calls = 0;
inline std::map<uint8_t, int> pin_out;  // last digitalWrite level per pin
// Injectable LEDC failure: return false to make that ledcWrite(pin, duty) fail.
inline std::function<bool(uint8_t pin, uint32_t duty)> ledc_write_hook;
}  // namespace shim

inline uint32_t millis() { return shim::now_ms; }
inline void delay(uint32_t ms) { shim::now_ms += ms; }
inline void pinMode(uint8_t pin, uint8_t mode) { shim::pin_mode[pin] = mode; }
inline int digitalRead(uint8_t pin) {
  const auto it = shim::pin_level.find(pin);
  return it == shim::pin_level.end() ? HIGH : it->second;
}

inline bool ledcAttach(uint8_t pin, uint32_t freq, uint8_t resolution) {
  ++shim::ledc_attach_calls;
  const bool ok = shim::ledc_attach_ok && freq == 50 && resolution == 14;
  shim::ledc_attached[pin] = ok;
  return ok;
}
inline void digitalWrite(uint8_t pin, uint8_t val) { shim::pin_out[pin] = val; }
inline bool ledcDetach(uint8_t pin) {
  ++shim::ledc_detach_calls;
  const bool was = shim::ledc_attached[pin];
  shim::ledc_attached[pin] = false;
  return was;
}
inline bool ledcWrite(uint8_t pin, uint32_t duty) {
  ++shim::ledc_write_calls;
  if (!shim::ledc_write_ok || !shim::ledc_attached[pin]) return false;
  if (shim::ledc_write_hook && !shim::ledc_write_hook(pin, duty)) return false;
  shim::ledc_duty[pin] = duty;
  return true;
}

typedef struct {
  int owner;
} portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {0}
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#ifndef portENTER_CRITICAL_SAFE
#define portENTER_CRITICAL_SAFE(mux) portENTER_CRITICAL(mux)
#define portEXIT_CRITICAL_SAFE(mux) portEXIT_CRITICAL(mux)
#endif

class HardwareSerial {
 public:
  void begin(unsigned long baud) {
    began = true;
    baud_ = baud;
  }
  void begin(unsigned long baud, uint32_t, int8_t rx = -1, int8_t tx = -1) {
    began = true;
    baud_ = baud;
    rx_pin = rx;
    tx_pin = tx;
  }
  void end() {}
  void setTimeout(unsigned long ms) { timeout_ms = ms; }
  explicit operator bool() const { return connected; }
  int available() const { return static_cast<int>(input.size()); }
  int read() {
    if (input.empty()) return -1;
    const char c = input.front();
    input.pop_front();
    return static_cast<unsigned char>(c);
  }
  int availableForWrite() const { return write_room; }
  size_t write(const uint8_t* data, size_t n) {
    output.append(reinterpret_cast<const char*>(data), n);
    if (mock_bno_present && rx_pin == mock_expected_rx && tx_pin == mock_expected_tx && n >= 4 && data[0] == 0xAA) {
      if (data[1] == 0x00 && n >= 5 && data[3] == 0x01) {
        mock_regs[data[2]] = data[4];
        input.push_back(static_cast<char>(0xEE));
        input.push_back(static_cast<char>(0x01));
      } else if (data[1] == 0x01) {
        const uint8_t reg = data[2];
        const uint8_t len = data[3];
        input.push_back(static_cast<char>(0xBB));
        input.push_back(static_cast<char>(len));
        for (uint8_t i = 0; i < len; ++i) {
          input.push_back(static_cast<char>(mock_regs[static_cast<uint8_t>(reg + i)]));
        }
      }
    }
    return n;
  }
  size_t print(const char* s) {
    output += s;
    return strlen(s);
  }
  size_t println(const char* s) {
    output += s;
    output += "\r\n";
    return strlen(s) + 2;
  }
  size_t printf(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    output += buf;
    return n > 0 ? static_cast<size_t>(n) : 0;
  }
  void feed(const std::string& s) {
    for (char c : s) input.push_back(c);
  }
  void attach_mock_bno055(int8_t expected_rx = 44, int8_t expected_tx = 43) {
    mock_bno_present = true;
    mock_expected_rx = expected_rx;
    mock_expected_tx = expected_tx;
    mock_regs.fill(0);
    mock_regs[0x00] = 0xA0;  // CHIP_ID
    mock_regs[0x35] = 0x3C;  // CALIB_STAT: gyro=3, accel=3
  }
  void detach_mock_bno055() { mock_bno_present = false; }
  void set_mock_bno055_motion(float yaw_rate_deg_s, float pitch_deg = 0.0f, float roll_deg = 0.0f,
                              float heading_deg = 0.0f) {
    auto put_i16 = [this](uint8_t reg, float val_16lsb) {
      const int16_t raw = static_cast<int16_t>(lroundf(val_16lsb * 16.0f));
      mock_regs[reg] = static_cast<uint8_t>(static_cast<uint16_t>(raw) & 0xFFu);
      mock_regs[static_cast<uint8_t>(reg + 1)] = static_cast<uint8_t>(static_cast<uint16_t>(raw) >> 8);
    };
    put_i16(0x18, yaw_rate_deg_s);
    put_i16(0x1A, heading_deg);
    put_i16(0x1C, roll_deg);
    put_i16(0x1E, pitch_deg);
  }

  bool began = false;
  int8_t rx_pin = -1;
  int8_t tx_pin = -1;
  unsigned long timeout_ms = 0;
  bool connected = true;
  int write_room = 4096;
  std::string output;
  std::deque<char> input;
  bool mock_bno_present = false;
  int8_t mock_expected_rx = 44;
  int8_t mock_expected_tx = 43;
  std::array<uint8_t, 256> mock_regs{};

  unsigned long baud() const { return baud_; }

 private:
  unsigned long baud_ = 0;
};

inline HardwareSerial Serial;
inline HardwareSerial Serial1;

#endif  // DTR_SHIM_ARDUINO_H
