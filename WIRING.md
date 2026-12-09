# Photon flower – motor prototype wiring (ESP32-S3 DevKitC-1, ESP32-S3-WROOM-1 N16R8)

Both motors drive the same slider. Sketch: `steppertest_sync.ino`. Control page: `steppertest_control.html` (Chrome/Edge).
Arduino IDE: board **ESP32S3 Dev Module**, Flash Size **16MB**, PSRAM **OPI PSRAM**.
USB CDC On Boot: **Enabled** if the cable is in the port marked USB, **Disabled** if it is in the port marked COM/UART.
(Board history: ESP32-C6 → classic ESP32 → ESP32-S3 on 2026-12-09.)

| What | ESP32-S3 pin | Header | Goes to |
|---|---|---|---|
| Motor 1 STEP / DIR / EN | **4 / 5 / 6** | left (3V3 side) | driver 1 S pins |
| Motor 2 STEP / DIR / EN | **15 / 16 / 17** | left | driver 2 S pins |
| End stop MIN (bottom, 0 mm) | **1** | right (GND/TX/RX side) | switch S (G → GND, V not connected) |
| End stop MAX (top) | **2** | right | switch S (G → GND, V not connected) |
| LED strip data (DI, green wire) | **38** | right | **330 Ω** → strip DI |
| Driver 1 UART TX / RX | **10 / 11** | left | TX via **1 kΩ** → driver 1 UA, RX direct to UA |
| Driver 2 UART TX / RX | **12 / 13** | left | TX via **1 kΩ** → driver 2 UA, RX direct to UA |
| GND | GND | both | drivers' G, switches' G, PSU −V (common ground) |

Don't use: 19/20 (native USB), 0/3/45/46 (boot pins), 35/36/37 (octal PSRAM on N16R8), 43/44 (TX/RX, COM port), 48 (RGB LED).
Spare safe pins: 7, 8, 9, 14, 18, 21, 39, 40, 41, 42, 47.

Notes
- End stops use the ESP32's internal pull-ups. Default: a pressed switch reads HIGH (normally-closed contact, so a
  loose cable also counts as "pressed" and stops the motors). If the page shows a switch pressed when it isn't,
  tick **Switch reads LOW when pressed** under Advanced.
- Drivers are **TMC2209** (S2209 V4.0 boards). UART: keep one line per driver. The TMC2209 could share one line
  using MS1/MS2 as an address, but in standalone mode those pins also set the microstepping, so changing them would
  change 1/8 stepping. On each driver the TX wire goes through
  a 1 kΩ resistor and the RX wire connects straight to the same UA pin. All grounds common.
  The diagnostics only read (open coil, short to ground/supply, overheating, supply lost, coil current); they don't
  change any driver setting.
- The board's 3V3 pin can power the switch modules' V pin if ever needed; never connect 12 V or 24 V to the ESP32.
- End stops are on by default (untick *Use end stops* under **Advanced** to run without them). Turn on *Driver diagnostics* there once the UA wires are in. Then **Measure travel**
  once (homes to MIN, drives to MAX, saves the distance).

## Power and LED strip (12 V, WS2815-type, solid white)

```
Mean Well LRS-150-24 (24 V)
  +V ──┬──────────────────────────► driver VIN (both, 12–24 V)
       └──► XL4015 IN+    XL4015 OUT+ (set to 12.0 V) ──► strip 12V (red)
  −V ──┬──► XL4015 IN−    XL4015 OUT− ─────────────────► strip GND/− (white)
       ├──────────────────────────► driver GND
       └──────────────────────────► ESP32 GND   (one common ground!)
ESP32 GPIO 38 ──[330 Ω]────────────────────────────────► strip DI (green)
strip FI (backup data in, first pixel) ──► GND
```

1. **Before** connecting the strip: power the XL4015 from the 24 V supply, put a multimeter on OUT+/OUT− and turn
   the CV pot until it reads **12.0 V**. Turn the CC pot fully up (max current). Never feed 24 V to the strip.
2. Connect the strip at its **input end** (the DC12V arrow points away from it). DI and FI are the inputs; DO/FO
   on the other end go to the next strip only.
3. Tie **FI to GND** at the input (WS2815 backup line). Leaving it floating can cause flicker.
4. Data: GPIO 38 through 330 Ω to DI, keep the wire short. 3.3 V data normally works; if the first LEDs
   flicker, add a 74AHCT125 level shifter (powered from 5 V).
5. Current: about 0.9–1 A per metre at full white for a 60 LED/m 12 V strip. The XL4015 is fine up to about 3–4 A
   without extra cooling. For long strips, feed 12 V in at both ends.
6. Sketch: needs the **Adafruit NeoPixel** library (Library Manager). The strip turns solid white at start-up.
   Set the real LED count with `leds <n>` (or *LEDs* under **Advanced**) and brightness with `light <0..100>`
   (0 = off). Both are saved.
