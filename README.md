# Mega16TOXOutputs — Mega 16TO + IO LCC node

Firmware that turns an **Arduino Mega 2560** with an **MCP2515 CAN module** into an
[OpenLCB / LCC](https://openlcb.org) node for a model railroad layout. It provides:

| Function | Count | Events |
|---|---|---|
| Turnouts (dual-coil, pulsed output pairs) | 16 | Closed / Thrown (consumed) |
| PWM outputs (lights, signals) | 11 | On / Off (consumed), intensity set in config |
| Configurable IO channels | 16 | On / Off (produced as inputs, consumed as outputs) |

Everything is configured over the bus with any LCC configuration tool (for example JMRI's
*Configure* window). No re-flashing is needed to change event IDs, channel types or timing.

Built on [OpenLCB_Single_Thread](https://github.com/openlcb/OpenLCB_Single_Thread) and
[ACAN2515](https://github.com/pierremolinaro/acan2515).

---

## Hardware

- Arduino Mega 2560 (or compatible)
- MCP2515 CAN module (TJA1050 or similar transceiver). Most cheap modules have an **8 MHz**
  crystal; if yours says 16.000, set `ACAN_FREQ` in `src/Config.h`.
- Driver stages for the turnout coils and any load heavier than an LED. The Mega's pins are
  rated 20 mA (40 mA absolute max), so use a ULN2803, MOSFETs, relays or a dual-coil
  turnout driver board, with flyback diodes on inductive loads.

### Pin map

| Use | Pins |
|---|---|
| CAN (MCP2515) | INT **2**, CS **53**, MOSI **51**, MISO **50**, SCK **52** |
| PWM outputs 1–11 | 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 |
| Turnouts 1–16 (close/throw) | 14/15, 16/17, 18/19, 20/23, 24/25, 26/27, 28/29, 30/31, 32/33, 34/35, 36/37, 38/39, 40/41, 42/43, 44/45, 46/47 |
| IO channels 1–16 | 48, 49, A0, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11, A12, A13 |
| Debug serial | 0/1 (USB) |

Pin 20 (SDA) is used for turnout 4, so I²C is not available. Pins 21 and 22 are free.
Pin 13 also drives the Mega's on-board LED. The pin map is in `src/BoardPins.h`.

---

## Building and flashing

Install [PlatformIO](https://platformio.org) (VS Code extension or CLI), then:

```sh
pio run -t upload                                   # release build
pio run -e megaatmega2560_debug -t upload -t monitor # debug build, prints to serial at 115200
```

Library versions are pinned in `platformio.ini` (OpenLCB_Single_Thread 0.1.23, ACAN2515 2.1.5).
Every push is also built by GitHub Actions (`.github/workflows/build.yml`), which
attaches the `.hex` files to the run.

### First-time setup of a new board

1. Edit `NODE_ADDRESS` in `src/Config.h`. Every node needs a unique ID from a range you own
   (see the [OpenLCB unique ID registry](https://registry.openlcb.org/uniqueidranges)).
2. Set `RESET_TO_FACTORY_DEFAULTS` to `1` and flash. This writes default names and settings
   to EEPROM.
3. Set it back to `0` and flash again. **If you leave it at 1, every power-up erases your
   configuration.**
4. Connect to the bus and open the node in your configuration tool.

---

## Configuration (over LCC)

### Turnouts
Each turnout has a description and two events. **Closed-Event** pulses the close pin,
**Thrown-Event** pulses the throw pin, each for 200 ms (`TO_PULSE_MS`). The node remembers
the last commanded position and reports it when asked; after power-up the position is
reported as unknown.

### PWM outputs
Each has a description, an **Intensity** (1–255, 255 = full on) and On/Off events.
Intensity changes take effect immediately on outputs that are on.

### IO channels
Each channel has a description, a **Channel type**, two timing values and On/Off events.
Timing values are in tenths of a second: 1–255 = 0.1–25.5 s.

| Type | Name | Pin mode | Behaviour |
|---|---|---|---|
| 0 | None | input, no pull-up | Ignored |
| 1 | Input | input | On-Event when pin goes **LOW**, Off-Event when HIGH |
| 2 | Input Inverted | input | On-Event when pin goes **HIGH**, Off-Event when LOW |
| 3 | Input with pull-up | input + pull-up | As type 1 (switch to ground) |
| 4 | Input with pull-up Inverted | input + pull-up | As type 2 |
| 5 | Toggle | input | Each press (pin going LOW) alternates On-Event / Off-Event, starting with On |
| 6 | Toggle with pull-up | input + pull-up | As type 5 (push button to ground) |
| 7 | Output | output | On-Event drives the pin HIGH, Off-Event LOW |
| 8 | Output Inverted | output | On-Event drives the pin LOW, Off-Event HIGH |

How the two timing values are used depends on the type:

| | First value | Second value |
|---|---|---|
| **Outputs** | *On-Duration*: on-time of the pulse. 0 = stay on until the Off-Event | *Off-Period*: off-time before the next pulse. 0 = single pulse. Both set = flashing |
| **Inputs / toggles** | *On-delay*: wait before sending the On-Event. 0 = immediately | *Off-delay*: wait before sending the Off-Event. 0 = immediately |

With a delay set, the event sent when the delay ends reflects the input's state *at that
moment*, which makes the delays useful for filtering contact bounce or brief detector drop-outs.

Input pins are each read every ~48 ms, which also debounces mechanical contacts. A changed
channel type takes effect as soon as the configuration is written; no reboot needed.

### Event index layout

Event indices (used in debug output) are assigned in this order, two per channel:

| Indices | Channels | Even index | Odd index |
|---|---|---|---|
| 0–31 | Turnouts 1–16 | Closed | Thrown |
| 32–53 | PWM 1–11 | On | Off |
| 54–85 | IO 1–16 | On | Off |

---

## Code layout

| File | Contents |
|---|---|
| `src/Config.h` | Everything a builder changes: node ID, factory reset, debug, CAN settings, timing |
| `src/BoardPins.h` | Channel counts and pin map, with compile-time size checks |
| `src/ACan.h` | MCP2515 driver for the OpenLCB library (local copy of the library's, tuned) |
| `src/main.cpp` | CDI (config menu), EEPROM layout, event table, library callbacks, IO logic |

`main.cpp` is a single translation unit by necessity: the library's `OpenLCBHeader.h` and
`OpenLCBMid.h` create globals that depend on the `MemStruct`, `eidtab` and callbacks
defined there.

**Main loop.** `Olcb_process()` handles CAN and the OpenLCB protocols and calls
`pceCallback()` for consumed events. Then, without blocking:

- `scanInputs()` reads one IO channel every 3 ms and produces events (or starts a delay) on change;
- `processOutputs()` ends turnout pulses and runs output pulse/flash timers;
- `processDelayedInputs()` sends input events whose delay has expired.

All timing uses `millis()` with rollover-safe comparisons.

### Changing the number of channels
1. Change `NUM_TO`, `NUM_PWM` or `NUM_IO` and the pin lists in `BoardPins.h`.
2. Add or remove `REG_TO(n)` / `REG_PWM(n)` / `REG_IO(n)` entries in `eidtab` in `main.cpp`.
3. Factory reset the node (the EEPROM layout has changed).

`static_assert`s stop the build if the pin lists or the event table don't match the counts.

---

## Troubleshooting

- **Node doesn't appear on the bus.** Check `ACAN_FREQ` matches the module's crystal, the bus
  is terminated (120 Ω at each end), and INT is on pin 2. The debug build prints
  `MCP2515 configuration error 0x…` if the module didn't start.
- **Settings lost at every power-up.** `RESET_TO_FACTORY_DEFAULTS` is still `1`.
- **A gateway or computer misses frames when the node replies to "Identify events".**
  Set `ACAN_TX_DELAY_MS` to 10 in `Config.h` (the original driver's behaviour).

## License

GPL-3.0, see [LICENSE](LICENSE). The OpenLCB_Single_Thread library is LGPL-2.1-or-later and
ACAN2515 is MIT licensed.
