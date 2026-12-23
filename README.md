# 3D-Printed WiFi Parallel Gripper for a UR10 Robot Arm

A custom rack-and-pinion parallel gripper for a Universal Robots UR10 (CB3). The project covers the full stack: mechanical design, embedded firmware, wireless control and robot integration.

One DYNAMIXEL XL330-M288-T servo drives the jaws through a 3D-printed rack and pinion. An OpenRB-150 controller runs the servo, and an ESP32 adds WiFi so the gripper can be controlled from a phone, a laptop or the robot's Python program, with no extra wiring to the robot controller.

<!-- TODO: add a photo or GIF of the gripper here, e.g. ![Gripper](docs/gripper.jpg) -->

## Key features

- **Mechanical design:** rack-and-pinion parallel jaws modeled in Onshape as a fully mated assembly and printed in-house.
- **Adjustable grip force:** the servo runs in current-based position mode, so the jaws stop on contact and hold with a set force (50-1000 mA motor current) instead of stalling. Force can be changed live over WiFi or serial.
- **Wireless control:** the ESP32 hosts its own WiFi network with a captive-portal web page (open, close and live status) and accepts firmware updates over WiFi (OTA).
- **Reliable command protocol:** a custom UART protocol between the ESP32 and the OpenRB reports when each move actually finishes, so the robot waits for confirmation instead of using fixed delays.
- **Robot integration:** Python (`ur_rtde`) scripts run pick-and-place over WiFi, with a teach mode where the arm is hand-guided to save waypoints. A full pick-and-place cycle runs in about 15 seconds.

## System overview

```
Phone / Laptop / UR10 Python program
              |  WiFi
              v
        ESP32 (WiFi AP, captive portal, OTA)
              |  UART (custom protocol, move-complete confirmation)
              v
        OpenRB-150 controller
              |  DYNAMIXEL bus
              v
   DYNAMIXEL XL330-M288-T  ->  3D-printed rack and pinion  ->  parallel jaws
```

## Hardware

| Part | Role |
|------|------|
| Universal Robots UR10 (CB3) | Robot arm |
| DYNAMIXEL XL330-M288-T | Servo that drives the jaws |
| OpenRB-150 | Servo controller |
| ESP32 | WiFi, web interface, OTA updates |
| 3D-printed rack, pinion, jaws and housing | Gripper mechanism |

## Tools and technologies

Onshape, 3D printing, C++ (PlatformIO), DYNAMIXEL SDK, ESP32 (WiFi, DNS captive portal, OTA), Python (`ur_rtde`), UR10 CB3.

## Repository structure

<!-- TODO: update to match your actual folders -->

```
.
├── cad/           # Onshape exports (STEP / STL) for the printed parts
├── firmware/
│   ├── openrb/    # OpenRB-150 firmware (PlatformIO, DYNAMIXEL SDK)
│   └── esp32/     # ESP32 firmware (WiFi, captive portal, OTA, UART bridge)
├── python/        # ur_rtde scripts: pick-and-place and teach mode
└── docs/          # Photos and extra documentation
```

## Getting started

<!-- TODO: fill in the exact steps for your setup -->

1. **Print the parts** from the files in `cad/`.
2. **Assemble** the servo, rack, pinion and jaws, and wire the ESP32 to the OpenRB-150 over UART.
3. **Flash the firmware** with PlatformIO: first the OpenRB-150, then the ESP32. After the first flash, the ESP32 can be updated over WiFi (OTA).
4. **Connect** to the gripper's WiFi network. The captive-portal page opens automatically, with open, close and live status controls.
5. **Run the robot scripts** from `python/` to run pick-and-place or to record waypoints in teach mode.

## Adjusting grip force

The gripper holds objects using a set motor current between 50 and 1000 mA. Change it live from the web page, over WiFi, or over serial.

## Results

- Full pick-and-place cycle in about 15 seconds.
- The robot waits for confirmation that each gripper move has finished, so no fixed delays are needed.

## Author

**Gabriel Melgarejo**: [github.com/Gabomel2006](https://github.com/Gabomel2006)

## License

<!-- TODO: choose a license (e.g. MIT) or remove this section -->
