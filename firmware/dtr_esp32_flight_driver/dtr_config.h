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

// 1 = 4-fan centerline blimp (Black deck Z, Yellow tail Yaw, Yellow mid-aft X, White front Capture/Score).
// 0 = legacy differential left/right bench layout.
#ifndef DTR_AIRFRAME_4FAN
#define DTR_AIRFRAME_4FAN 1
#endif

// 1 = 3D bidirectional micro ESC PWM (1500 us neutral, 1500 +/- PWM_3D_HALF_SPAN_US).
// 0 = 1D unidirectional ESC PWM (1000 us idle, 1000..PWM_MAX_US).
#ifndef DTR_ESC_3D_MODE
#define DTR_ESC_3D_MODE 1
#endif

// 1 = poll Adafruit BNO055 for AUTO gyro yaw damping (fails open if disconnected).
#ifndef DTR_IMU_ENABLED
#define DTR_IMU_ENABLED 1
#endif

// 1 = BNO055 over UART on XIAO D6 (GPIO43 TX) / D7 (GPIO44 RX) @ 115200 baud (PS1=3V).
// 0 = BNO055 over I2C Wire1 on XIAO D2 (GPIO3 SDA) / D10 (GPIO9 SCL) @ 0x28.
#ifndef DTR_IMU_UART
#define DTR_IMU_UART 1
#endif

namespace dtr {

// ---- I2C slave (Pi is the master) -------------------------------------------
constexpr uint8_t I2C_ADDRESS = 0x42;
constexpr int SDA_PIN = 5;  // D4
constexpr int SCL_PIN = 6;  // D5
constexpr uint32_t I2C_HZ = 100000;

// ---- BNO055 UART (XIAO D6/D7, 115200 8N1; bridge BNO055 PS1 -> 3V) ----------
// Standard wiring: XIAO D6 (TX) -> BNO055 SCL (RX), XIAO D7 (RX) <- BNO055 SDA (TX).
// Driver auto-swaps RX/TX pins on retry if D6/D7 are reversed.
constexpr int IMU_UART_TX_PIN = 43;           // D6 / GPIO43
constexpr int IMU_UART_RX_PIN = 44;           // D7 / GPIO44
constexpr uint32_t IMU_UART_BAUD = 115200;
constexpr uint32_t IMU_UART_TIMEOUT_MS = 6;   // 14 B @ 115200 ~ 1.2 ms + chip response

// ---- I2C master bus 1 (legacy Wire1 fallback when DTR_IMU_UART=0) -----------
// Separate pins leave Wire dedicated to Pi slave 0x42. GPIO3 also serves as a JTAG strap.
constexpr uint8_t IMU_I2C_ADDRESS = 0x28;  // 0x29 jumper open (default)
constexpr int IMU_SDA_PIN = 3;             // D2 / GPIO3 (STEMMA QT blue)
constexpr int IMU_SCL_PIN = 9;             // D10 / GPIO9 (STEMMA QT yellow)
constexpr uint32_t IMU_I2C_HZ = 100000;
constexpr uint16_t IMU_I2C_TIMEOUT_MS = 4;   // stays inside Pi E3 ACK window (12 B @ 100 kHz ~ 1.3 ms + stretch)

// ---- ESC outputs (50 Hz, 14-bit LEDC) ---------------------------------------
constexpr int kMotorCount = 4;
// Physical 4-fan centerline channel map (same XIAO header pins: D0, D1, D3, D8).
constexpr int MOTOR_LIFT = 0;     // GPIO1 / D0: Black recessed deck fan (Altitude Z)
constexpr int MOTOR_YAW = 1;      // GPIO2 / D1: Yellow rear tail fan (Yaw, 90 deg lateral on rear boom)
constexpr int MOTOR_FORWARD = 2;  // GPIO4 / D3: Yellow mid-aft fan (Forward / Brake X)
constexpr int MOTOR_CAPTURE = 3;  // GPIO7 / D8: White front fan (Capture suction / Score blow)
// Legacy aliases preserved for shared diagnostics and host tests.
constexpr int MOTOR_LEFT = MOTOR_LIFT;
constexpr int MOTOR_RIGHT = MOTOR_YAW;
constexpr int MOTOR_AUX = MOTOR_CAPTURE;
constexpr int ESC_PIN[kMotorCount] = {1, 2, 4, 7};

constexpr uint32_t PWM_HZ = 50;
constexpr uint8_t PWM_BITS = 14;
constexpr uint32_t PWM_PERIOD_US = 20000;

// 1D unidirectional ESC bounds (full range; the AUTO/manual command limits cap actual output).
constexpr uint16_t PWM_MIN_US = 1000;
constexpr uint16_t PWM_MAX_US = 2000;

// 3D bidirectional micro ESC bounds: full ESC range. Actual output stays lower because
// manual keys stop at 60%, AUTO at kAutoAuthority and the capture fan at kFanThrottle.
// Was +/-150 us (1350..1650) for the bench; lower this to cap thrust for fragile props.
constexpr uint16_t PWM_3D_NEUTRAL_US = 1500;
constexpr uint16_t PWM_3D_HALF_SPAN_US = 500;  // 1000..2000 us

// Per-channel bidirectional capability and spin polarity (+1 normal, -1 inverted).
#if DTR_ESC_3D_MODE
constexpr bool kMotorBidirectional[kMotorCount] = {true, true, true, true};
#else
constexpr bool kMotorBidirectional[kMotorCount] = {false, false, false, false};
#endif
constexpr int8_t kMotorInvert[kMotorCount] = {1, 1, 1, 1};

// ---- Micro-brushless / cambered 3-blade prop conditioning -------------------
// Curved 3-blade props deliver ~55-65% thrust in reverse: compensate asymmetrically.
constexpr float kMotorFwdScale[kMotorCount] = {1.0f, 1.0f, 1.0f, 1.0f};
constexpr float kMotorRevScale[kMotorCount] = {1.25f, 1.35f, 1.30f, 1.25f};
// Sensorless 18000KV minimum spin floor & neutral deadband to prevent low-RPM cogging.
constexpr float kMotorDeadband = 0.02f;
constexpr float kMotorMinSpin[kMotorCount] = {0.08f, 0.08f, 0.08f, 0.10f};
// Zero-crossing dwell and cross-motor reversal stagger (prevents ESC desync and supply brownouts).
constexpr uint32_t kZeroCrossDwellMs = 80;
constexpr uint32_t kReversalStaggerMs = 40;

// ---- Centerline aerodynamic coupling & hover feedforward trims --------------
// Measure hover trim during tethered flight.
constexpr float kHoverTrimZ = 0.0f;               // steady lift trim when ballast is negatively buoyant
constexpr float kFrontFanSuctionCounterX = 0.10f; // mid-aft counter-thrust when front white fan sucks
constexpr float kFrontFanBlowCounterX = -0.10f;   // mid-aft counter-thrust when front white fan blows

// ---- Physical enable ----------------------------------------------------------
// D9 / GPIO8, INPUT_PULLUP, normally-open switch to GND. Open = hard cutoff.
constexpr int ENABLE_PIN = 8;

// ---- Timing -----------------------------------------------------------------
constexpr uint32_t kControlPeriodMs = 20;    // 50 Hz guidance + slew + conditioning
constexpr uint32_t kE1TimeoutMs = 250;       // E1 silence longer than this = FAILSAFE
constexpr uint32_t kManualLeaseMaxMs = 250;  // cap on ttl_10ms * 10
constexpr uint32_t kE2TimeoutMs = 400;       // live vision freshness
constexpr uint32_t kArmHoldMs = 2000;        // neutral ARM_HOLD duration
constexpr bool kRequireSwitchCycleOnSessionChange = true;
constexpr uint32_t kSwitchDebounceMs = 40;    // stable D9 open, then stable closed, clears a cycle
constexpr uint32_t kAutoEntryWindowMs = 400;  // AUTO request expires without fresh 'V' E2 by then

// ---- Boom-safe per-axis slew rates (full scale per second) ------------------
constexpr float kStopSlewPerS = 5.0f;         // fast magnitude decrease (all modes)
constexpr float kManualSlewPerS = 4.0f;       // legacy/max manual magnitude increase
constexpr float kManualFwdSlewPerS = 3.0f;
constexpr float kManualLiftSlewPerS = 3.0f;
constexpr float kManualYawSlewPerS = 2.5f;    // gentler on 25 cm rear boom
constexpr float kAutoAccelSlewPerS = 2.0f;    // legacy/max auto magnitude increase
constexpr float kAutoFwdSlewPerS = 1.8f;
constexpr float kAutoLiftSlewPerS = 1.5f;
constexpr float kAutoYawSlewPerS = 1.6f;      // damps pendulum swing under helium envelope
constexpr float kFanRampUpPerS = 3.33f;       // ~300 ms soft-start ramp on front capture fan
constexpr float kFanRampDownPerS = 5.0f;
constexpr uint32_t kMaxSlewDtMs = 100;        // clamp dt after a stalled loop

// ---- Autonomous guidance ----------------------------------------------------
// Tune yaw response during tethered flight.
constexpr float kYawKpPerDeg = 0.02f;         // 10 deg error -> 0.20 yaw
constexpr float kYawKdPerDegS = 0.003f;       // fallback vision-rate damping when IMU absent
constexpr float kYawRateFilterAlpha = 0.35f;  // low-pass smoothing on vision dyaw/dt
constexpr float kYawDampMaxCmd = 0.15f;       // cap vision derivative contribution
constexpr uint32_t kYawRateMinDtMs = 30;
constexpr uint32_t kYawRateMaxDtMs = 350;
// ---- BNO055 gyro yaw-rate damping (AUTO mode only; IMUPLUS 6-DoF fusion) ----
// Mounted flat chip-down under aft bay with plugged STEMMA QT facing +X forward:
// chip axes form exact NED (+X fwd, +Y right, +Z down), so +gz = yaw right.
constexpr float kImuYawRateSign = 1.0f;
constexpr float kImuYawRateFilterAlpha = 0.45f;   // 50 Hz light smoothing on gyro gz
constexpr float kImuYawKdPerDegS = 0.014f;        // critically damped for Izz ~ 0.068 kg*m^2
constexpr float kImuHoldKdPerDegS = 0.010f;       // spin brake during SEARCH observe / LOST / ENTER coast
constexpr float kImuYawDampMaxCmd = 0.30f;        // cap gyro braking contribution
constexpr float kImuYawRateDeadbandDegS = 0.6f;   // residual spin stop threshold inside deadband
constexpr float kImuMaxPlausibleDegS = 500.0f;    // reject corrupted burst reads
constexpr uint32_t kImuSampleStaleMs = 150;
constexpr uint32_t kImuRetryMs = 1000;
constexpr uint8_t kImuFaultThreshold = 5;
constexpr float kYawDeadbandDeg = 2.0f;
constexpr float kYawMaxCmd = 0.45f;
constexpr float kYawGateDeg = 12.0f;          // forward drive only inside this cone
// Tune elevation response during tethered flight.
constexpr float kElevKpPerCm = 0.008f;        // 50 cm error -> 0.40 up
constexpr float kElevDeadbandCm = 5.0f;
constexpr float kUpMaxCmd = 0.5f;
// Tune forward approach speed during tethered flight.
constexpr float kTrackForward = 0.45f;
constexpr uint16_t kTrackFreshAgeMs = 800;    // forward needs FOLLOW_FRESH or age <= this
constexpr float kApproachSlowCm = 150.0f;     // forward scales down inside this range
constexpr float kApproachMinScale = 0.4f;
// Tune capture and goal entry during tethered flight.
constexpr float kFanCenterGainScale = 0.6f;   // gentler centering while capturing
constexpr float kFanForward = 0.2f;
constexpr float kEnterForward = 0.35f;
constexpr float kEnterCoastForward = 0.2f;
constexpr uint32_t kEnterCoastMs = 1500;
constexpr uint32_t kEnterBlowMs = 1000;       // reverse blow pulse after GOAL coast to eject balloon
constexpr float kAvoidYaw = 0.35f;
// Tune the timed search and launch commands during tethered flight.
constexpr float kSearchYaw = 0.35f;
constexpr uint32_t kSearchTurnMs = 900;
constexpr uint32_t kSearchObserveMs = 1000;
constexpr uint32_t kSearchMaxSteps = 6;
constexpr uint32_t kSearchRelocateMoveMs = 1400;
constexpr float kSearchRelocateForward = 0.24f;
constexpr float kSearchRelocateUp = 0.25f;
constexpr uint32_t kAutoLaunchClimbMs = 2500;
constexpr float kAutoLaunchUp = 0.35f;
constexpr float kAutoLaunchForward = 0.22f;
// Check autonomous command limits during tethered flight.
constexpr float kAutoAuthority = 0.6f;        // max |axis| any AUTO command may reach
constexpr float kFanThrottle = 0.5f;          // front capture fan suction level (+0.5)
constexpr float kFanBlowThrottle = -0.55f;    // front capture fan reverse blow level (-0.55)

}  // namespace dtr

#endif  // DTR_CONFIG_H
