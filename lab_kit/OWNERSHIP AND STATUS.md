# Ownership and status

| Original team section | Owner | Repository entry points |
| --- | --- | --- |
| Find_Target | Ryder | [Perception and mission code](../src/dtr/), [camera lab](../scripts/pi_flight_lab.py), [capture launcher](Laptop/) |
| Vector_Creation and navigation | Connor | [Submitted lost-target procedure](../contributions/connor/), [target-vector interface](../src/dtr/target_vector.py) |
| Send_to_Arduino and Pi-to-ESP32 transport | Josh | [Pi bridge](../network/pibridge/), [I2C protocol header](../firmware/dtr_esp32_flight_driver/dtr_flight_protocol.h) |
| Actuator control, IMU and airframe | ESP32 and mechanical team | [XIAO flight driver](../firmware/dtr_esp32_flight_driver/), [Split-Deck mount](../mechanical/splitdeck-mount/) |

The flight stack uses the Pi camera service for perception and mission state,
the Go bridge for authenticated network and I2C transport, and the XIAO for
actuator control. The [firmware integration guide](../firmware/dtr_esp32_flight_driver/FLIGHT_INTEGRATION.txt)
covers the deployed interfaces at the controller.

The [portable lab kit](README.md) is a separate capture workflow. It uses the
Pi camera and target estimates without commanding actuators.
