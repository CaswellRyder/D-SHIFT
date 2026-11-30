// DTR ESP32-S3 flight driver configuration.
// Board: Seeed XIAO ESP32-S3 (esp32:esp32:XIAO_ESP32S3), Arduino-ESP32 3.3.12.
#ifndef DTR_CONFIG_H
#define DTR_CONFIG_H

#include <stdint.h>

// 0 = real LEDC PWM, still gated by the physical D9 switch and the 2 s arm hold.
// 1 = dry-run bench checkout: no PWM is attached; motor values go to Serial only.
#ifndef DTR_BENCH_DRY_RUN
#define DTR_BENCH_DRY_RUN 0
#endif

namespace dtr {

// ---- I2C slave (Pi is the master) -------------------------------------------
constexpr uint8_t I2C_ADDRESS = 0x42;
constexpr int SDA_PIN = 5;  // D4
constexpr int SCL_PIN = 6;  // D5
constexpr uint32_t I2C_HZ = 100000;

// ---- ESC outputs (50 Hz, 14-bit LEDC) ---------------------------------------
constexpr int kMotorCount = 4;
constexpr int MOTOR_LEFT = 0;     // GPIO1 / D0, left thrust
constexpr int MOTOR_RIGHT = 1;    // GPIO2 / D1, right thrust
constexpr int MOTOR_FORWARD = 2;  // GPIO4 / D3, forward thrust
constexpr int MOTOR_AUX = 3;      // GPIO7 / D8, auxiliary / capture fan
constexpr int ESC_PIN[kMotorCount] = {1, 2, 4, 7};
constexpr uint32_t PWM_HZ = 50;
constexpr uint8_t PWM_BITS = 14;
constexpr uint32_t PWM_PERIOD_US = 20000;
constexpr uint16_t PWM_MIN_US = 1000;
// Conservative 25% cap. Raise only after tethered testing proves it necessary.
constexpr uint16_t PWM_MAX_US = 1250;

// ---- Physical enable ----------------------------------------------------------
// D9 / GPIO8, INPUT_PULLUP, normally-open switch to GND. Open = hard cutoff.
constexpr int ENABLE_PIN = 8;

// ---- Timing -----------------------------------------------------------------
constexpr uint32_t kControlPeriodMs = 20;    // 50 Hz guidance + slew
constexpr uint32_t kE1TimeoutMs = 250;       // E1 silence longer than this = FAILSAFE
constexpr uint32_t kManualLeaseMaxMs = 250;  // cap on ttl_10ms * 10
constexpr uint32_t kE2TimeoutMs = 400;       // live vision freshness
constexpr uint32_t kArmHoldMs = 2000;        // neutral ARM_HOLD duration
constexpr bool kRequireSwitchCycleOnSessionChange = true;
constexpr uint32_t kSwitchDebounceMs = 40;    // stable D9 open, then stable closed, clears a cycle
constexpr uint32_t kAutoEntryWindowMs = 400;  // AUTO request expires without fresh 'V' E2 by then

// ---- Slew rates (full scale per second) -------------------------------------
constexpr float kStopSlewPerS = 5.0f;       // magnitude decrease (all modes)
constexpr float kManualSlewPerS = 4.0f;     // manual magnitude increase
constexpr float kAutoAccelSlewPerS = 2.0f;  // auto magnitude increase
constexpr uint32_t kMaxSlewDtMs = 100;      // clamp dt after a stalled loop

// ---- Autonomous guidance ----------------------------------------------------
// PROVISIONAL — tune during tethered flight
constexpr float kYawKpPerDeg = 0.02f;         // 10 deg error -> 0.20 yaw
constexpr float kYawDeadbandDeg = 2.0f;
constexpr float kYawMaxCmd = 0.45f;
constexpr float kYawGateDeg = 12.0f;          // forward drive only inside this cone
// PROVISIONAL — tune during tethered flight
constexpr float kElevKpPerCm = 0.008f;        // 50 cm error -> 0.40 up
constexpr float kElevDeadbandCm = 5.0f;
constexpr float kUpMaxCmd = 0.5f;
// PROVISIONAL — tune during tethered flight
constexpr float kTrackForward = 0.45f;
constexpr uint16_t kTrackFreshAgeMs = 800;    // forward needs FOLLOW_FRESH or age <= this
constexpr float kApproachSlowCm = 150.0f;     // forward scales down inside this range
constexpr float kApproachMinScale = 0.4f;
// PROVISIONAL — tune during tethered flight
constexpr float kFanCenterGainScale = 0.6f;   // gentler centering while capturing
constexpr float kFanForward = 0.2f;
constexpr float kEnterForward = 0.35f;
constexpr float kEnterCoastForward = 0.2f;
constexpr uint32_t kEnterCoastMs = 1500;
constexpr float kAvoidYaw = 0.35f;
// PROVISIONAL — tune during tethered flight
constexpr float kSearchYaw = 0.35f;
constexpr uint32_t kSearchTurnMs = 900;
constexpr uint32_t kSearchObserveMs = 1000;
constexpr uint32_t kSearchMaxSteps = 6;
// PROVISIONAL — tune during tethered flight
constexpr float kAutoAuthority = 0.6f;        // max |axis| any AUTO command may reach
constexpr float kFanThrottle = 0.5f;          // aux ESC level when the fan is on

}  // namespace dtr

#endif  // DTR_CONFIG_H
