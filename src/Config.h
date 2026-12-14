// Config.h -- user settings for the Mega 16TO + IO node.
//
// Everything a builder is expected to change lives in this file:
// node identity, factory reset, debugging, CAN hardware and timing.
// The pin map lives in BoardPins.h.

#ifndef CONFIG_H
#define CONFIG_H

//==============================================================
// Node identity
//==============================================================

// Node ID -- must come from a range you control.
// See: https://registry.openlcb.org/uniqueidranges
// Every node on the bus needs its own unique ID.
#define NODE_ADDRESS 0x02,0x01,0x0D,0x12,0x08,0x01   // DIY range example, not for global use.

// 1 = wipe the configuration EEPROM back to factory defaults at every boot.
// Must be done at least once for each new board; then set back to 0 and
// re-flash, or every power-up will erase your settings.
#define RESET_TO_FACTORY_DEFAULTS 0

//==============================================================
// Debugging
//==============================================================

// Uncomment to print debug output on the USB serial port (115200 baud),
// or build the "megaatmega2560_debug" PlatformIO environment instead.
// Leave it off in service: every debug print waits for the UART to drain.
// #define DEBUG Serial

//==============================================================
// CAN interface (MCP2515 module on the SPI bus)
//==============================================================

#define ACAN_FREQ    8000000UL  // crystal on the MCP2515 module (8 MHz or 16 MHz)
#define ACAN_CS_PIN  53         // MCP2515 chip select
#define ACAN_INT_PIN 2          // MCP2515 interrupt (must be an external-interrupt pin)
#define ACAN_RX_NBUF 8          // software receive queue, in frames (16 bytes RAM each)
#define ACAN_TX_NBUF 16         // software transmit queue, in frames (16 bytes RAM each)

// Pause after each transmitted frame, in ms. 0 lets the transmit queue
// absorb bursts (e.g. the ~90 frames sent in reply to Identify Events).
// Raise it (the original driver used 10) only if a slow CAN gateway on
// your bus is dropping frames; every frame then blocks the main loop.
#define ACAN_TX_DELAY_MS 0

//==============================================================
// Timing
//==============================================================

#define TO_PULSE_MS       200   // turnout coil pulse length
#define SCAN_MS           3     // one IO channel read every SCAN_MS (~48 ms per full pass)
#define PRODUCER_POLL_MS  20    // how often delayed input events are checked

#endif // CONFIG_H
