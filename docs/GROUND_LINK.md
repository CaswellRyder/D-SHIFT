# Laptop, Pi, and ESP32 link

Traffic runs laptop to Pi over the hotspot, then Pi to ESP32 over I2C. The Pi
access point is SSID `DTR-Drone-Bench`, `192.168.50.1/24`, brought up by
`dtr-hotspot-boot.service`. See [hotspot boot](PI_HOTSPOT_BOOT.md).

```text
Pi camera lab :8771
    read by pi-link
        UDP v5 :47110  <-->  laptop-link
                                  HTTP 127.0.0.1:8782  operator console
        I2C v2 0x42    -->  XIAO ESP32-S3
        E3 status      <--  XIAO ESP32-S3
        E4 request     -->  XIAO ESP32-S3
        E5 diagnostics <--  XIAO ESP32-S3
```

## Go services

`network/` is the flight link. Protocol version is 5 (`network/protocol`).
Both peers share one 32-byte key, mode `0600`. HMAC-SHA256 authenticates
packets. It does not encrypt them. Port is 47110.

`network/service/start-pi-link.sh` waits for `192.168.50.1` on `wlan0`, then
starts `pi-link` paused, with the camera telemetry URL
`http://127.0.0.1:8771/api/telemetry` and a navigation page on
`192.168.50.1:8782`. If `/dev/i2c-1` is readable and writable it adds
`--motor-i2c-bus 1`. That bus carries 24-byte `E1` and `E2` to the ESP32 and
reads `E3`. Simulation `E2` frames (`source` `S`) are logged and are not
written as motor commands. Build this binary for the Zero 2 W with
`CGO_ENABLED=0 GOOS=linux GOARCH=arm64`.

When synchronized, the bridge normally polls diagnostics every 500 ms.
An `E4` request selects a 24-byte `E5` reply for the next read. The reply
includes the build profile, IMU readings and four signed output commands.
It is separate from the `E3` acknowledgement. After three consecutive
failures the bridge waits five seconds between diagnostic attempts.

The laptop process is `network/cmd/laptop-link`, listening on
`127.0.0.1:8782`. The flight-laptop kit and the development launcher are in
[flight laptop setup](FLIGHT_LAPTOP_SETUP.md) and [Wi-Fi console](WIFI_CONSOLE.md).

Manual samples are normalized body axes `forward`, `right`, `up`, and `yaw` in
`[-1, 1]`, plus a deadman hold. They are not PWM widths. The Pi drops a held
manual command about 300 ms after the last fresh sample. The ESP32 failsafe is
250 ms without an accepted `E1`.

Mission intent (`SEARCH`, `TRACK`, `LOST`, `FAN_ON`, `ENTER`, `AVOID`) rides
in the camera telemetry the bridge turns into vision `E2`. Pause, Resume,
E-stop, and Autonomous are separate safety and mode messages. A UDP receipt
means the Pi accepted the datagram. The `esp_status` fields on
`GET http://127.0.0.1:8782/api/state` report controller state. Neither the
receipt nor the commanded outputs establish motor rotation.

## What stays off this path

`src/dtr/ground_link.py` and `scripts/ground_link.py` are an older
recording-only UDP bench relay on port 47100. They do not forward I2C and they
are not the operator console. Do not point a flight laptop at port 47100.

Historical JSONL journals are evidence. Do not replay them as motor commands.
The hotspot unit, the camera lab, and `pi-link` are three services. Starting
one does not start the other two.
