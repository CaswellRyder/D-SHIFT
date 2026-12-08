// The Go paired simulation drives the sketch through the Wire callbacks.
#include "../dtr_esp32_flight_driver.ino"

#include <chrono>
#include <cstdio>

static_assert(DTR_BENCH_DRY_RUN == 1, "the paired host requires dry run");

namespace {
using Clock = std::chrono::steady_clock;

bool remains_safe() {
  const auto now = millis();
  const bool automatic = arbiter.actual_mode(now) == dtr::Mode::AUTO;
  bool auto_ok = !automatic || (arbiter.body().neutral() && hal.last.zero());
#if defined(DTR_TEST_AUTO_PLANT) && DTR_TEST_AUTO_PLANT
  // Host-only plant trials may observe the four simulated HAL channels when
  // the actual arbiter has accepted fresh vision and owns those channels.
  static_assert(DTR_AIRFRAME_4FAN, "requires the four-fan plant profile");
  if (automatic && !auto_ok) {
    auto_ok = physicalEnable && arbiter.armed() && arbiter.outputs_ready() &&
              arbiter.owner(now) == dtr::Owner::VISION && arbiter.vision_fresh(now);
  }
#endif
  for (int i = 0; i < dtr::kMotorCount; ++i) {
    if (!dtr::kMotorBidirectional[i] && hal.last.m[i] < 0) return false;
  }
  const bool aux_ok = DTR_AIRFRAME_4FAN ? (arbiter.armed() || hal.last.m[dtr::MOTOR_AUX] == 0)
                                        : (hal.last.m[dtr::MOTOR_AUX] == 0);
  return shim::ledc_attach_calls == 0 && shim::ledc_write_calls == 0 &&
         (physicalEnable || (!arbiter.armed() && hal.last.zero())) &&
         auto_ok && aux_ok;
}

bool run_loop() {
  loop();
  if (remains_safe()) return true;
  std::fputs("paired sketch violated a dry-run safety invariant\n", stderr);
  return false;
}
}  // namespace

int main() {
  shim::pin_level[dtr::ENABLE_PIN] = HIGH;
  setup();
  if (!Wire.began || !remains_safe()) return 1;
  const auto start = Clock::now();
  for (int op; (op = std::getchar()) != EOF;) {
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start).count();
    while (millis() < static_cast<uint32_t>(elapsed)) {
      if (!run_loop()) return 1;
    }

    if (op == 'w') {
      uint8_t frame[dtr::kFrameSize];
      if (std::fread(frame, 1, sizeof(frame), stdin) != sizeof(frame)) return 1;
#if defined(DTR_TEST_OLD_FIRMWARE)
      // Exercise the old receive path: E4 went to the arbiter as an unknown
      // frame and the request callback continued to return E3.
      if (dtr::header_ok(frame, dtr::kMagicE4)) frame[dtr::kCrcOffset] ^= 1;
#endif
      Wire.master_write(frame, sizeof(frame));
      if (!run_loop() || std::putchar('w') == EOF) return 1;
    } else if (op == 'r') {
      const auto frame = Wire.master_read();
      if (frame.size() != dtr::kFrameSize ||
          std::fwrite(frame.data(), 1, frame.size(), stdout) != frame.size()) return 1;
    } else if (op == 's') {
      // Inspect E3 without consuming a pending E5 on the simulated bus.
      if (std::fwrite(latestStatus, 1, sizeof(latestStatus), stdout) != sizeof(latestStatus)) return 1;
    } else if (op == 'e') {
      const int enable = std::getchar();
      if (enable != '0' && enable != '1') return 1;
      shim::pin_level[dtr::ENABLE_PIN] = enable == '1' ? LOW : HIGH;
      if (!run_loop() || std::putchar('e') == EOF) return 1;
    } else if (op == 'p') {
      if (std::putchar(DTR_AIRFRAME_4FAN ? (DTR_ESC_3D_MODE ? '3' : '1') : 'L') == EOF) return 1;
    } else if (op == 'o') {
      uint8_t outputs[2 * dtr::kMotorCount];
      for (int i = 0; i < dtr::kMotorCount; ++i) dtr::wri16(outputs + 2 * i, hal.last.m[i]);
      if (std::fwrite(outputs, 1, sizeof(outputs), stdout) != sizeof(outputs)) return 1;
    } else if (op == 'i') {
      // Optional 6-byte BNO055 motion injection: int16 LE gz_cdeg_s, pitch_cdeg, roll_cdeg.
      uint8_t raw[6];
      if (std::fread(raw, 1, sizeof(raw), stdin) != sizeof(raw)) return 1;
      const float gz = static_cast<float>(dtr::rdi16(raw)) / 100.0f;
      const float pitch = static_cast<float>(dtr::rdi16(raw + 2)) / 100.0f;
      const float roll = static_cast<float>(dtr::rdi16(raw + 4)) / 100.0f;
#if DTR_IMU_UART
      if (!Serial1.mock_bno_present) Serial1.attach_mock_bno055(dtr::IMU_UART_RX_PIN, dtr::IMU_UART_TX_PIN);
      Serial1.set_mock_bno055_motion(gz, pitch, roll);
#else
      if (!Wire1.mock_present) Wire1.attach_mock_bno055(dtr::IMU_I2C_ADDRESS);
      Wire1.set_mock_bno055_motion(gz, pitch, roll);
#endif
      if (std::putchar('i') == EOF) return 1;
    } else {
      std::fputs("unknown paired sketch operation\n", stderr);
      return 1;
    }
    if (std::fflush(stdout) != 0) return 1;
  }
  return std::ferror(stdin) ? 1 : 0;
}
