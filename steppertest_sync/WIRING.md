# Photon flower – motor prototype wiring (ESP32-C6-DevKitC-1)

Both motors drive the same slider. Sketch: `steppertest_sync.ino`. Control page: `steppertest_control.html` (Chrome/Edge).
Arduino IDE: **Tools → USB CDC On Boot = Enabled**.

| What | ESP32-C6 pin | Goes to |
|---|---|---|
| Motor 1 STEP / DIR / EN | 4 / 5 / 6 | driver 1 S pins |
| Motor 2 STEP / DIR / EN | 18 / 19 / 20 | driver 2 S pins |
| End stop MIN (bottom, 0 mm) | **2** | switch S (G → GND, V not connected) |
| End stop MAX (top) | **3** | switch S (G → GND, V not connected) |
| Driver 1 UART TX | **21** | **1 kΩ** → driver 1 **UA** |
| Driver 1 UART RX | **22** | driver 1 **UA** (direct) |
| Driver 2 UART TX | **10** | **1 kΩ** → driver 2 **UA** |
| Driver 2 UART RX | **11** | driver 2 **UA** (direct) |
| LED strip data (other sketch) | 23 | via 330 Ω |

Notes
- End stops use the ESP32's internal pull-ups. Default: a pressed switch reads HIGH (normally-closed contact, so a
  loose cable also counts as "pressed" and stops the motors). If the page shows a switch pressed when it isn't,
  tick **Switch reads LOW when pressed** under Advanced.
- UART: the TMC2225 has a fixed address, so each driver needs its own line. On each driver the TX wire goes through
  a 1 kΩ resistor and the RX wire connects straight to the same UA pin. All grounds common.
  The diagnostics only read (open coil, short to ground/supply, overheating, supply lost, coil current); they don't
  change any driver setting.
- Pins to avoid on the C6: 8, 9, 15 (strapping), 12, 13 (USB), 16, 17 (UART0).
- Turn the features on in the page under **Advanced**: *Use end stops*, *Driver diagnostics*. Then **Measure travel**
  once (homes to MIN, drives to MAX, saves the distance).
