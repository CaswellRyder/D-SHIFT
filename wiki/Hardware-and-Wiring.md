# Hardware and Wiring

This page lists every electrical connection on the final vehicle. Pin assignments come
from `firmware/dtr_esp32_flight_driver/dtr_config.h` and `src/dtr/ultrasonic.py`. Wire
it, then run the tethered checkout in
[[Bench Testing and Verification|Bench-Testing-and-Verification]] before props go on.

## Bill of electronics

| Part | Role |
| --- | --- |
| Raspberry Pi Zero 2 W | Vision, mission logic, Wi-Fi hotspot, I2C master |
| 120 degree diagonal fisheye CSI camera | Forward camera, mounted upside down |
| Seeed XIAO ESP32-S3 | Flight controller, I2C slave `0x42` |
| Adafruit BNO055 9-DoF breakout (Rev D, STEMMA QT) | Gyro yaw-rate damping |
| 4x brushless motors with 3D (bidirectional) micro ESCs | Lift, yaw, forward, capture fans |
| Normally-open switch | Physical motor enable on XIAO `D9` |
| Elegoo HC-SR04 (optional) | Ultrasonic range in the capture funnel |
| 1 kOhm and 2 kOhm resistors, or a 5 V to 3.3 V level shifter | HC-SR04 echo protection |

## Raspberry Pi Zero 2 W

| Header pin | BCM GPIO | Connects to | Notes |
| --- | --- | --- | --- |
| 3 | GPIO2 (SDA1) | XIAO `D4` (SDA) | Hardware I2C bus 1, 100 kHz |
| 5 | GPIO3 (SCL1) | XIAO `D5` (SCL) | Same bus |
| 2 or 4 | 5V | HC-SR04 `VCC` | Optional sonar |
| 6 or 9 | GND | XIAO GND, HC-SR04 GND | Common ground with the whole vehicle |
| 16 | GPIO23 | HC-SR04 `Trig` | 3.3 V output drives the trigger directly |
| 18 | GPIO24 | HC-SR04 `Echo` through divider | Never connect the 5 V echo directly |
| CSI | none | Camera ribbon | 45 mm or 150 mm ribbon depending on the camera layout |

I2C must be enabled (`dtparam=i2c_arm=on`). `start-pi-link.sh` passes
`--motor-i2c-bus 1` automatically when `/dev/i2c-1` is readable and writable.

**Clock stretching.** The XIAO, as an Arduino-ESP32 3.3.12 I2C slave, briefly stretches
SCL while it answers a read. The Pi's hardware controller (`i2c-bcm2835`) handles
stretching poorly. If you see bus errors or bad `E3` CRCs on `/dev/i2c-1`, switch to
the bit-banged driver on the same pins. In `/boot/firmware/config.txt`, disable
`dtparam=i2c_arm=on` and add:

```
dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=2,i2c_gpio_scl=3,i2c_gpio_delay_us=5
```

Reboot, confirm `/dev/i2c-3` exists, and start `pi-link` with `--motor-i2c-bus 3`.

## Seeed XIAO ESP32-S3

| XIAO pin | GPIO | Function | Firmware constant |
| --- | --- | --- | --- |
| `D0` | 1 | ESC channel 0: black deck **lift** fan (Z) | `MOTOR_LIFT`, `ESC_PIN[0]` |
| `D1` | 2 | ESC channel 1: yellow rear **tail yaw** fan | `MOTOR_YAW`, `ESC_PIN[1]` |
| `D3` | 4 | ESC channel 2: yellow mid-aft **forward** fan (X) | `MOTOR_FORWARD`, `ESC_PIN[2]` |
| `D8` | 7 | ESC channel 3: white front **capture / score** fan | `MOTOR_CAPTURE`, `ESC_PIN[3]` |
| `D4` | 5 | I2C slave SDA (to Pi pin 3) | `SDA_PIN` |
| `D5` | 6 | I2C slave SCL (to Pi pin 5) | `SCL_PIN` |
| `D6` | 43 | UART TX to BNO055 `SCL` pin (sensor RX) | `IMU_UART_TX_PIN` |
| `D7` | 44 | UART RX from BNO055 `SDA` pin (sensor TX) | `IMU_UART_RX_PIN` |
| `D9` | 8 | Physical enable: `INPUT_PULLUP`, normally-open switch to GND | `ENABLE_PIN` |
| `D2` / `D10` | 3 / 9 | Fallback BNO055 I2C on `Wire1` at `0x28` (only with `DTR_IMU_UART=0`) | `IMU_SDA_PIN`, `IMU_SCL_PIN` |
| USB-C | none | Flashing and serial monitor at 115200 | |

Do not put the BNO055 on `D4`/`D5`. That bus belongs to the Pi, and the XIAO is a
slave on it.

### Physical enable switch (`D9`)

Closed to ground means enabled. The firmware reads `D9` raw on every loop:

- An open switch cuts all four outputs and disarms on the first sample, with no
  debounce on the cut.
- After a Pi session change, the switch must be cycled: open for at least 40 ms, then
  closed for at least 40 ms. A contact glitch cannot satisfy this.
- The switch cuts the PWM signal. It does not disconnect the battery, so keep a
  separate battery-level kill on the vehicle.

## BNO055 IMU (UART mode)

The default build (`DTR_IMU_UART=1`) talks to the BNO055 over its binary UART protocol
at **115200 8N1**.

| BNO055 pin | Connects to |
| --- | --- |
| `VIN` / `3V` (red) | XIAO 3V3 |
| `GND` (black) | XIAO GND |
| `SCL` (acts as sensor RX in UART mode) | XIAO `D6` (TX) |
| `SDA` (acts as sensor TX in UART mode) | XIAO `D7` (RX) |
| `PS1` | Bridge to 3V (HIGH) |
| `PS0` | Leave LOW (default) |

- **`PS1` must be tied to 3V** or the chip stays in I2C mode and never answers.
- **RX/TX auto-swap.** If `D6`/`D7` are reversed, the driver alternates between the
  normal and swapped pin assignment on each 1 s retry, so a crossed pair still comes up.
- The driver puts the chip in **IMUPLUS** mode (`OPR_MODE = 0x08`, accelerometer plus
  gyro, magnetometer off) so the steel building and motor magnets cannot bend the
  yaw estimate. It checks the mode and unit registers at startup and every 100 ms; a
  mismatch invalidates the gyro and starts recovery.
- **Mounting.** Flat under the left aft bay at deck `(-72, -24, -8) mm`, chip face down,
  STEMMA QT socket pointing forward toward the white nose fan. In that orientation the
  chip axes are +X forward, +Y right, +Z down, and a right turn seen from above reads
  as positive `gz` (`kImuYawRateSign = 1.0`).
- The IMU is optional. If it is missing, AUTO falls back to vision-rate damping.

![Split D aft bay BNO055 and XIAO underside layout](https://raw.githubusercontent.com/CaswellRyder/d-shift/main/mechanical/splitdeck-mount/bno055-split-d-underside.png)

## Optional HC-SR04 ultrasonic sensor

The sensor runs on the Pi, not the ESP32. It uses pigpio DMA edge timing so CPU load
from OpenCV and Wi-Fi does not add jitter to the echo measurement.

| HC-SR04 pin | Connects to |
| --- | --- |
| `VCC` | Pi 5V (pin 2 or 4) |
| `GND` | Pi GND (pin 6) |
| `Trig` | Pi GPIO23 (pin 16) |
| `Echo` | 1 kOhm in series to Pi GPIO24 (pin 18), plus 2 kOhm from GPIO24 to GND |

```
HC-SR04 Echo (5 V) ──[ 1 kOhm ]──┬── Pi GPIO24 (pin 18)   ≈ 3.33 V high
                                 │
                              [ 2 kOhm ]
                                 │
                                GND
```

The Split-Deck kit also has a seat for a small 15 x 13 mm Echo level shifter board if
you prefer that to a divider. Measure the logic-side Echo voltage before connecting
the Pi either way.

Enable the gate with `pi_flight_lab.py --ultrasonic-trig 23 --ultrasonic-echo 24` and
set the threshold with `--ultrasonic-capture-cm` (default 25 cm). The `pigpiod` daemon
must be running. If it is not, the sensor reports unavailable and the gate never fires,
so the mission falls back to camera-only capture confirmation.

## Motors and 3D ESCs

| Channel | Fan | Axis | Reverse scale | Minimum spin |
| --- | --- | --- | --- | --- |
| 0 | Black recessed deck fan | Lift (Z) | 1.25 | 0.08 |
| 1 | Yellow rear tail fan, mounted 90 degrees on the boom | Yaw | 1.35 | 0.08 |
| 2 | Yellow mid-aft fan | Forward / brake (X) | 1.30 | 0.08 |
| 3 | White front fan in the funnel | Capture suction (+) / score blow (-) | 1.25 | 0.10 |

**PWM.** 50 Hz, 14-bit LEDC, 20 ms period.

| Build flag | Neutral | Range | Reverse |
| --- | --- | --- | --- |
| `DTR_ESC_3D_MODE=1` (default) | `1500 us` | `1500 +/- 500 us` = `1000..2000 us` (`PWM_3D_HALF_SPAN_US`) | Yes |
| `DTR_ESC_3D_MODE=0` | `1000 us` | `1000..2000 us` (`PWM_MAX_US`) | No. Negative commands clamp to 0 |

For a conditioned command `m` in `[-1000, 1000]` the 3D mapping is
`1500 + m * 500 / 1000` microseconds, with integer division. The range
describes the firmware mapping. The mixer, throttle limits and conditioning
determine the command. The controller does not measure thrust.

**Conditioning applied before PWM** (`dtr_actuator_hal.h`):

- **Deadband** of 0.02 around zero, then a **minimum spin floor** so sensorless high-KV
  motors start cleanly instead of cogging.
- **Asymmetric reverse scaling.** Curved props give roughly 55 to 65% thrust in reverse,
  so reverse commands are multiplied by the scale in the table above.
- **Zero-cross dwell.** A channel that changes direction holds neutral (`1500 us`) for
  80 ms first (`kZeroCrossDwellMs`). This prevents sensorless ESC desync.
- **Reversal stagger.** Two channels may not reverse within 40 ms of each other
  (`kReversalStaggerMs`), which avoids stacking current spikes on the battery.
- **Capture coupling.** The front fan sits directly ahead of the forward fan. While it
  sucks, the forward channel gets `+0.10` feedforward; while it blows, `-0.10`.

**ESC arming.** On boot every channel idles at `1500 us` (3D) or `1000 us` (1D), so the
ESCs arm on a valid neutral signal. Remove props and disconnect ESC power before every
firmware upload.

## Power and grounding

- Tie the Pi, XIAO, BNO055 and every ESC signal ground together.
- The I2C bus needs 3.3 V pull-ups. Do not pull the bus to 5 V.
- Feed the HC-SR04 from 5 V but protect the Pi input as shown above.
- The motor battery sits on the trim sled described in
  [[Mechanical Split-Deck CAD|Mechanical-SplitDeck-CAD]]. Its position sets the
  fore/aft balance, so re-trim the suspended vehicle after any wiring change.
- Keep a battery-level disconnect that works independently of the `D9` signal cutoff.
