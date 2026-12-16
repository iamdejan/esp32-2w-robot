# ESP32 Two-Wheel (2W) Robot

This is a simple ESP32 project to control 2 brushed DC motors using ESP32.

## Prerequisites

- Operating system: Windows 11
    - Linux should be possible, as long as you have Visual Studio Code and/or PlatformIO IDE. But I haven't tested it.
- Driver: [Silicon Labs CP210x Universal Windows Driver](https://www.silabs.com/software-and-tools/usb-to-uart-bridge-vcp-drivers)
    - ESP32 might be connected in another port. Make sure you adjust [platformio.ini](./platformio.ini).
- Gamepad: Any DualShock-compatible gamepad. In my case, I am able to use Chinese knockoff gamepad.

## Build the Code

Use PlatformIO to build and upload the code.
