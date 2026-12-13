# DuploControl

A handheld control box for LEGO® DUPLO® Bluetooth trains, built around an
ESP32 (NodeMCU ESP-32S). It controls up to four trains, two of them also
coupled back to back, with knobs for speed, light colour and sound.

![Control box](duplo/docs/ControlBox.jpeg)

## Features

- Up to four trains: ENABLE 1 / ENABLE 2 step backward / forward through
  train 1, 2, 3, 4 and SYNC (trains 1 + 2 coupled; only offered when both are
  connected)
- The two LEDs show the selection: train 1 = LED 1, train 2 = LED 2,
  train 3 = both, train 4 = alternating, SYNC = both blinking together.
  Steady = connected, fast flicker = connecting, short flash = empty slot
- DRIVE on an empty slot connects the next hub found to it; holding HORN
  for 3 s shuts down the hub of the selected train
- When a train is selected its light blinks 3 times in its current colour
- DRIVE button (formerly FORWARD): on a stopped train short press = drive
  forward, hold 2 s = drive backward; on a moving train a press stops it.
  Turning the speed knob below 20 % for 2 s stops the train as well
- SET COLOUR button (formerly BACKWARD): applies the LIGHT knob colour to the
  selected train (the knob alone no longer changes the colour)
- After switching trains the speed knob is locked: the train keeps its speed
  until DRIVE is pressed once (on a moving train this first press only
  confirms the knob, it does not stop the train)
- Speed knob, DRIVE and SET COLOUR buttons, light colour and sound knobs, horn
- Sync mode: two coupled trains drive together; the LIGHT knob sets the speed
  of the following train. While stopped, both lights blink yellow
- Movement supervision: a blocked train stops by itself
- Green tile: a train driving over a green tile stops and honks once; press
  DRIVE to drive off it again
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
| `duplo/docs/make_guide.py` | Generates the user guide `ControlGuide.png` (`python3 duplo/docs/make_guide.py`) |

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
run<1..4> <speed -100..100> <seconds 1..10>    e.g.  run2 50 2
```

drives the given (connected, not synced) train for the given time and prints
the speedometer values. Any character aborts.

## License

© 2026 Timo Klein

| Part | License |
|---|---|
| Enclosure (STL, FCStd), images, documentation | [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/) – see [`LICENSE`](LICENSE) |
| Firmware (`src/`, `platformio.ini`) | [PolyForm Noncommercial 1.0.0](https://polyformproject.org/licenses/noncommercial/1.0.0) – see [`src/LICENSE`](src/LICENSE) |

You may build, modify and share the project, **but not use it commercially**.
This includes selling printed parts, kits or finished control boxes. When
sharing, credit the author, for example:

> DuploControl by Timo Klein, CC BY-NC 4.0, with a link to this project

Modified versions must state that they were changed. For commercial use,
please contact the author.

**Contact:** [info@etechnik-klein.de](mailto:info@etechnik-klein.de)

LEGO® and DUPLO® are trademarks of the LEGO Group, which does not sponsor,
authorize or endorse this project.
