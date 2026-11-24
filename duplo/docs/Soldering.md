# Soldering guide – NodeMCU ESP-32S

The control box uses an **ESP32 NodeMCU ESP-32S** development board
(PlatformIO board `nodemcu-32s`). This page lists every connection that the
firmware in `src/main.cpp` expects. If you change a pin, change
`trainPins` in `src/main.cpp` as well.

![Inside of the control box](ControlBoxInside.jpeg)

## Pin overview

| Function        | Part                    | ESP32 GPIO | Other side of the part | Notes                                  |
|-----------------|-------------------------|-----------:|------------------------|----------------------------------------|
| SPEED knob      | potentiometer (wiper)   | **4**      | ends: 3V3 and GND      | ADC2                                   |
| LIGHT knob      | potentiometer (wiper)   | **2**      | ends: 3V3 and GND      | ADC2, strapping pin (see below)        |
| SOUND knob      | potentiometer (wiper)   | **15**     | ends: 3V3 and GND      | ADC2, strapping pin                    |
| ENABLE 1        | push button             | **23**     | 3V3                    | internal pull-down                     |
| ENABLE 2        | push button             | **22**     | 3V3                    | internal pull-down                     |
| FORWARD         | push button             | **17**     | 3V3                    | internal pull-down                     |
| BACKWARD        | push button             | **16**     | 3V3                    | internal pull-down                     |
| HORN            | push button             | **21**     | 3V3                    | internal pull-down                     |
| LED train 1     | LED (+ resistor)        | **19**     | GND                    | active HIGH                            |
| LED train 2     | LED (+ resistor)        | **18**     | GND                    | active HIGH                            |
| Main LED        | LED (+ resistor)        | **5**      | GND                    | active HIGH, strapping pin             |

## Potentiometers

Each poti has three pins:

```
  3V3 ──── outer pin ┐
                     ├── wiper (middle pin) ──── GPIO 4 / 2 / 15
  GND ──── outer pin ┘
```

- Use **3V3**, never 5 V / VIN: the ESP32 ADC input must not exceed 3.3 V.
- Solder GND to the outer pin that is reached when the knob is turned fully
  **left**. Then left = 0 (stop / first colour / first sound) and right = maximum.
  If a knob works the wrong way round, swap its two outer wires.
- GPIO 4, 2 and 15 are ADC2 pins. They work together with Bluetooth, but
  **not with WiFi** – keep that in mind if WiFi is ever added.

## Push buttons

The buttons are **active HIGH**: one contact goes to **3V3**, the other to the
GPIO. The firmware enables the internal pull-down resistors, so no external
resistors are needed.

```
  3V3 ──── button ──── GPIO 23 / 22 / 17 / 16 / 21
```

All buttons are momentary push buttons. FORWARD/BACKWARD behave like toggles,
but that is done in software.

## LEDs

The LEDs are driven directly by the GPIO (HIGH = on):

```
  GPIO 19 / 18 / 5 ──── resistor ──── LED anode (+)   LED cathode (–) ──── GND
```

- A bare LED needs a series resistor. At 3.3 V roughly 100–220 Ω is a good
  start (keep the current below ~12 mA per pin).
- Many arcade button LEDs already have a built-in resistor (often for 5 V or
  12 V). Check yours: with a built-in 5 V resistor they light up on 3.3 V, just
  a bit dimmer; 12 V types are usually too dark.

## Power supply

As built (see photo):

```
  9 V battery ──── on/off switch ──── LM2596 step-down module (IN)
                                       LM2596 (OUT, set to 5 V) ──── NodeMCU VIN / 5V
                                                                ──── NodeMCU GND
```

- **Adjust the LM2596 output to 5 V before connecting the NodeMCU** (trimmer
  on the module, the display shows the voltage).
- The NodeMCU creates 3.3 V for the potis, buttons and LEDs itself (3V3 pin).
- To be safe, switch the box off while the board is connected to the PC by
  USB, so the battery supply and USB do not feed the 5 V line at the same time.

## Strapping pins – things to know

GPIO 2, 5 and 15 are ESP32 strapping pins. They are read once at reset:

- **GPIO 2 (LIGHT knob):** must be LOW for flashing over USB. If uploading
  fails with "Failed to connect", **turn the LIGHT knob fully left** and try
  again. On many NodeMCU boards the on-board blue LED is also on GPIO 2, so it
  may glow depending on the knob position – this is normal.
- **GPIO 15 (SOUND knob):** when LOW at reset, the boot log on the serial port is
  suppressed. No effect on the firmware.
- **GPIO 5 (Main LED):** the LED to GND is fine; do not connect a pull-up here.
- Do not use GPIO 6–11 (internal flash) and avoid GPIO 12 (boot voltage
  selection) for additions.

## Checklist after soldering

1. Without the NodeMCU plugged in: check with a multimeter that 3V3 and GND are
   not shorted, and that the LM2596 output is 5 V.
2. Flash the firmware (see the README) and open the serial monitor (115200 baud).
3. Press every button: each press is logged on the serial monitor.
4. Turn every knob from left to right and check that the values change in the
   expected direction.
5. The main LED is on when the control is ready.
