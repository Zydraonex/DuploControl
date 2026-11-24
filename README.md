# DuploControl

A handheld control box for LEGO® DUPLO® Bluetooth trains, built around an
ESP32 (NodeMCU ESP-32S). It controls two trains, alone or coupled back to back,
with knobs for speed, light colour and sound.

![Control box](duplo/docs/ControlBox.jpeg)

## Features

- Two trains, selected with ENABLE 1 / ENABLE 2
- Speed knob, FORWARD / BACKWARD buttons, light colour and sound knobs, horn
- Sync mode: two coupled trains drive together; the LIGHT knob sets the speed
  of the following train
- Movement supervision: a blocked train stops by itself
- Supports the original DUPLO train hub and the newer Hub No. 16 (2023+ trains)

## Documentation

| Document                                      | Content                                  |
|-----------------------------------------------|------------------------------------------|
| [User guide](duplo/docs/ControlGuide.png)     | How to use the control (for kids/parents)|
| [Soldering guide](duplo/docs/Soldering.md)    | Wiring of the NodeMCU ESP-32S board      |

![User guide](duplo/docs/ControlGuide.png)

## Repository layout

| Path                    | Content                                           |
|-------------------------|---------------------------------------------------|
| `src/main.cpp`          | Firmware                                          |
| `platformio.ini`        | PlatformIO project (board, pinned libraries)      |
| `duplo/Huelle.FCStd`    | Housing (FreeCAD), `Huelle-Body.stl` for printing |
| `duplo/Deckel.FCStd`    | Lid / control panel (FreeCAD), `Deckel-Body.stl`  |
| `duplo/docs/`           | User guide, soldering guide, photos               |

## Build and flash

1. Install [PlatformIO](https://platformio.org/) (e.g. the VS Code extension).
2. Open this folder and build/upload the `nodemcu-32s` environment, or from the
   command line:

   ```sh
   pio run -t upload
   pio device monitor        # 115200 baud
   ```

3. If the upload fails with "Failed to connect", turn the LIGHT knob fully
   left (GPIO 2 is a strapping pin, see the soldering guide) and hold the
   BOOT button of the board while the upload starts.

### Libraries

PlatformIO installs the libraries automatically, pinned to these versions
(unmodified upstream releases):

- `h2zero/NimBLE-Arduino@1.4.2` (must stay 1.4.x, 2.x has an incompatible API)
- `corneliusmunz/Legoino@1.1.0`
- `thomasfredericks/Bounce2@2.71`

The platform is pinned to `espressif32@6.9.0` (Arduino-ESP32 core 2.0.17),
which NimBLE-Arduino 1.4.x needs. When building with the Arduino IDE instead,
install the same library versions:

![Required libraries](duplo/docs/RequiredLibs.png)

## Serial monitor

At 115200 baud the firmware logs button presses, connection state, hub/port
info and speed commands. Diagnostic command:

```
run<1|2> <speed -100..100> <seconds 1..10>     e.g.  run2 50 2
```

drives the given (connected, not synced) train for the given time and prints
the speedometer values. Any character aborts.
