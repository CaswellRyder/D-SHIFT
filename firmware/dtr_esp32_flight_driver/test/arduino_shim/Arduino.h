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

#include <deque>
#include <functional>
#include <map>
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

class HardwareSerial {
 public:
  void begin(unsigned long baud) { baud_ = baud; }
  explicit operator bool() const { return connected; }
  int available() const { return static_cast<int>(input.size()); }
  int read() {
    if (input.empty()) return -1;
    const char c = input.front();
    input.pop_front();
    return static_cast<unsigned char>(c);
  }
  int availableForWrite() const { return write_room; }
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

  bool connected = true;
  int write_room = 4096;
  std::string output;
  std::deque<char> input;

 private:
  unsigned long baud_ = 0;
};

inline HardwareSerial Serial;

#endif  // DTR_SHIM_ARDUINO_H
