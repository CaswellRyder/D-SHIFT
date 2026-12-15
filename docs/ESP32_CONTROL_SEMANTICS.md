# Pause, Resume, E-stop, and Autonomous

The flight driver is `firmware/dtr_esp32_flight_driver/` on a Seeed XIAO
ESP32-S3 (Arduino-ESP32 3.3.12). Priority is ESTOP, then FAILSAFE, then PAUSE,
then MANUAL, then AUTO. Wiring, PWM bounds, and the 2.5 s launch climb are in
`dtr_config.h` and `FLIGHT_INTEGRATION.txt`.

| Request | What the driver does |
| --- | --- |
| PAUSE | Disarm and ramp every ESC toward neutral at 5/s. Motors are not held at a position or an altitude. Resume is a new control epoch. A held stick from before Pause is not replayed. |
| RESUME | Clear Pause when the epoch is newer than the pause. Arming starts over: close D9 if needed, release ARM, then hold neutral ARM for 2 s. |
| ESTOP | Cut all ESC outputs immediately and latch the cutoff. This overrides Pause, Resume, Autonomous, and manual input. Reset does not clear Pause and does not arm the motors. |
| RESET_ESTOP | Clear the E-stop latch with PAUSE plus RESET_ESTOP at an epoch newer than the latch. Pause stays latched. Resume is a separate action. |
| Autonomous | `POST /api/mode` with `{"mode":"auto"}`. The driver enters AUTO when it is armed, Pause and E-stop are clear, no manual axes are held, and a live vision `E2` (`source` `V`) matches the epoch within 400 ms. If that entry is balloon phase with no fan request, it runs the 2.5 s launch climb once for the arming (`kAutoLaunchClimbMs`, forward 0.22, up 0.35). Disarm clears the latch. |

`POST /api/launch` still answers HTTP 409 `launch_unavailable`. Hands-free
flight is the Autonomous button, not that route.

D9 (`GPIO8`, normally open to ground) is a hardware motor cutoff. Open cuts
outputs on the first raw sample and disarms. It is not a battery disconnect.
After any disarm, the driver ignores ARM until it sees a frame without ARM, so
a hold carried across the cut cannot re-arm.

Manual axes apply only with deadman and `MANUAL_AXES_VALID`, for
`min(ttl * 10 ms, 250 ms)`. If no E1 is accepted for 250 ms the driver enters
FAILSAFE, disarms, and latches Pause. Any accepted manual E1 leaves AUTO in
that frame. Returning to AUTO needs a newer epoch.

The legacy `POST /api/stop` path is an alias for Pause. Changing a label or
clearing an unknown-mission flag on the laptop does not clear Pause, E-stop,
or the D9 cutoff.

## Wire

- Laptop to Pi: authenticated UDP, protocol v5, port 47110. Update both peers
  together.
- Pi to ESP32: I2C v2, 24-byte `E1` and `E2` (Pi to ESP32) and `E3` (ESP32 to
  Pi), slave `0x42`, 100 kHz, SDA on XIAO `D4` (`GPIO5`), SCL on `D5`
  (`GPIO6`), CRC-8 poly `0x07` over bytes 0..22. `E3` reports software mode,
  owner, and ack. It does not measure ESC current, PWM at the motor, or RPM.
- The Pi can also write a 24-byte `E4` diagnostic request. The next read
  returns `E5` (revision 1) with the firmware profile, output readiness,
  fault flags, IMU data, arming state, uptime and four motor commands. These
  use the same CRC as `E3`. Dry-run builds simulate the outputs.
- Replay or simulation `E2` frames (`source` `S`) are logged and do not move
  motors.

## Airframe the driver expects

`DTR_AIRFRAME_4FAN` and `DTR_ESC_3D_MODE` default on.

| XIAO pin | GPIO | Role |
| --- | --- | --- |
| D0 | 1 | Black deck lift fan (Z) |
| D1 | 2 | Yellow tail yaw fan |
| D3 | 4 | Yellow mid-aft forward fan (X) |
| D8 | 7 | White front capture / score fan |
| D4 / D5 | 5 / 6 | I2C slave `0x42` to the Pi |
| D6 / D7 | 43 / 44 | BNO055 UART, 115200 8N1. Tie `PS1` to 3V. If TX and RX are swapped, the driver alternates pins on retry. |
| D9 | 8 | Enable switch to GND. Open is cutoff. |

The default 3D ESC mapping runs at 50 Hz with 1500 us neutral and a
500 us half-span (1000 to 2000 us). In 1D mode, idle is 1000 us and the
maximum is 2000 us. These are the limits of the firmware mapping. Actual
commands depend on the mixer and output conditioning.

AUTO uses IMUPLUS gyro damping when the UART sample is valid. If the IMU
is absent, the controller falls back to the vision yaw-rate term.

## Autonomous body commands

After the launch climb, fresh vision `E2` selects the maneuver:

- `SEARCH`: right-blade yaw (`kSearchYaw` 0.35) unless `E2_SEARCH_LEFT` is set.
  Six steps of 900 ms turn and 1000 ms observe, then a 1400 ms relocate. The
  relocate cycles a four-step altitude pattern (up, down, down, up) so the
  sweep is mid, high, mid, low, mid.
- `TRACK` and `FAN_ON`: yaw and elevation toward the live target, forward only
  inside the 12 degree yaw gate. `FAN_ON` runs the front fan at suction 0.50.
- `ENTER` on a goal: approach, then 1500 ms coast with suction, then 1000 ms
  reverse blow at -0.55.
- `LOST`: hold the fan only in capture or goal. Gyro damping brakes residual
  yaw when the IMU is valid.
- `AVOID`: yaw away from the other goal color.

Gains marked provisional in `dtr_config.h` are the values in the flashed
driver. Change them in that header and reflash. Do not treat a zero manual
vector as a hover.

Console routes: `POST /api/pause`, `/api/resume`, `/api/estop`,
`/api/estop/reset`, and `/api/mode`. Resume and E-stop reset require the
current `X-DTR-Control-Generation` token.

[ArduPilot blimp flight modes](https://ardupilot.org/blimp/docs/flight-modes.html)
describe a position hold this driver does not implement. Pause here is a
motor ramp to neutral.
