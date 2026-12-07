# Electric Vehicle 2026

A four-wheel, Arduino-controlled prototype that pushes a bottle past a target line, then reverses to stop at a separate finish line. A wheel-linked encoder measures vehicle travel, and a bidirectional electronic speed controller (ESC) drives the motor. The firmware estimates bottle position from the pusher geometry and saves the latest run to the Uno's EEPROM.

## Default run

| Setting | Firmware default |
| --- | ---: |
| Bottle starting line | 4.00 m |
| Bottle target line | 11.00 m |
| Planned travel past the bottle target | 20 mm |
| Rear finish line | 8.00 m |
| Rear reference to pusher face | 0.50 m |
| Requested start-to-stop time | 10.0 s |

These values are configuration defaults. Actual position, timing and bottle placement are measured during field testing.

## Get started

1. Verify the [hardware and signal wiring](docs/hardware.md), including the ESC neutral setting and encoder direction.
2. Open [ElectricVehicle2026.ino](firmware/ElectricVehicle2026/ElectricVehicle2026.ino) in Arduino IDE. Install **Arduino AVR Boards** and the Arduino **Servo** library, then select **Arduino Uno** and the board's port. EEPROM is included with the AVR core.
3. Measure the vehicle geometry and check the encoder scale before a powered run. Follow the [calibration and testing procedure](docs/calibration.md).
4. Open Serial Monitor at **115200 baud**. Wait at least three seconds after power-up. Press the start button or send `s` to start, and press the button again or send `x` to request a stop. Send `d` while idle to retrieve the saved run.

The [firmware reference](docs/firmware.md) explains the run sequence, serial commands, and log format. The [hardware guide](docs/hardware.md) also records observations from the build, CAD, and slicer photos.
