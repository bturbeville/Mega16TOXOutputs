// ACan.h -- OpenLCB CAN driver for an MCP2515 using Pierre Molinaro's ACAN2515.
//
// Based on ACan.h by David Harris (2024-11-02) from OpenLCB_Single_Thread.
// This local copy takes precedence over the library's and differs in that:
//   - the 10 ms pause after every transmitted frame is configurable
//     (ACAN_TX_DELAY_MS, default 0), with a deeper transmit queue instead;
//   - configuration errors are reported through the debug output;
//   - unused members and compile-time chatter are removed.
//
// Define before including: ACAN_FREQ, ACAN_CS_PIN, ACAN_INT_PIN, and
// optionally ACAN_RX_NBUF, ACAN_TX_NBUF, ACAN_TX_DELAY_MS.
//
// Must be included in exactly one translation unit (it defines globals).

#ifndef ACan_H
#define ACan_H

#include <ACAN2515.h>
#include <SPI.h>
#include "OlcbCan.h"

#if !defined(ACAN_FREQ) || !defined(ACAN_CS_PIN) || !defined(ACAN_INT_PIN)
  #error "Define ACAN_FREQ, ACAN_CS_PIN and ACAN_INT_PIN before including ACan.h"
#endif
#ifndef ACAN_RX_NBUF
  #define ACAN_RX_NBUF 4
#endif
#ifndef ACAN_TX_NBUF
  #define ACAN_TX_NBUF 2
#endif
#ifndef ACAN_TX_DELAY_MS
  #define ACAN_TX_DELAY_MS 0
#endif

#define ACAN_BITRATE 125000UL   // OpenLCB/LCC CAN bit rate

// Stops processCAN.h from selecting the library's own MCP2515 driver.
#define NOCAN

ACAN2515 acan_can(ACAN_CS_PIN, SPI, ACAN_INT_PIN);

class OlcbCanClass : public OlcbCan {
  public:
    void init();                    // start SPI and the MCP2515
    uint8_t avail()   { return 1; } // read() reports whether a frame was there
    uint8_t read();                 // fetch one extended data frame; 0 if none
    uint8_t txReady() { return 1; } // write() queues and waits if needed
    uint8_t write(long timeout);    // queue this frame (timeout ignored)
    uint8_t write()   { return write(0L); }
    void process()    { acan_can.poll(); }
};

void OlcbCanClass::init() {
  SPI.begin();
  ACAN2515Settings settings(ACAN_FREQ, ACAN_BITRATE);
  settings.mRequestedMode       = ACAN2515Settings::NormalMode;
  settings.mReceiveBufferSize   = ACAN_RX_NBUF;
  settings.mTransmitBuffer0Size = ACAN_TX_NBUF;
  const uint16_t errorCode = acan_can.begin(settings, [] { acan_can.isr(); });
#ifdef DEBUG
  if (errorCode != 0) {
    DEBUG.print(F("\nMCP2515 configuration error 0x"));
    DEBUG.println(errorCode, HEX);
  }
#else
  (void)errorCode;
#endif
}

uint8_t OlcbCanClass::read() {
  CANMessage frame;
  if (!acan_can.receive(frame)) return 0;
  if (frame.rtr || !frame.ext) return 0;    // OpenLCB uses extended data frames only
  id     = frame.id;
  length = frame.len;
  memcpy(data, frame.data, length);
  return 1;
}

uint8_t OlcbCanClass::write(long /*timeout*/) {
  CANMessage frame;
  frame.id  = id;
  frame.ext = true;
  frame.rtr = false;
  frame.len = length;
  memcpy(frame.data, data, length);
  while (!acan_can.tryToSend(frame)) { }    // queue full: wait for the ISR to drain it
#if ACAN_TX_DELAY_MS > 0
  delay(ACAN_TX_DELAY_MS);
#endif
  return 1;
}

#endif // ACan_H
