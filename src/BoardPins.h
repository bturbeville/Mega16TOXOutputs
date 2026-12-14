// BoardPins.h -- channel counts and pin map for the Mega 16TO + IO board
// (Arduino Mega 2560).
//
// Reserved pins:
//   0/1      USB serial (debug output)
//   2        MCP2515 INT        (see Config.h)
//   50-53    SPI: MISO, MOSI, SCK, CS to the MCP2515
//   20/21    SDA/SCL -- 20 is used for a turnout, so Wire/I2C is unavailable
//   21, 22   unused
//
// If you change a channel count here you must also update the event
// table (eidtab) in main.cpp; static_asserts below and in main.cpp
// catch a mismatch at compile time.

#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <Arduino.h>

#define NUM_TO  16   // turnouts: pulsed output pairs
#define NUM_PWM 11   // dimmable PWM outputs
#define NUM_IO  16   // configurable input/output channels

// PWM outputs. All are hardware PWM pins on the Mega.
// (Pins 4 and 13 run on Timer0 at ~980 Hz; the rest at ~490 Hz.)
const uint8_t pwmPin[] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 };

// Turnouts: { close pin, throw pin }. Pin 21 is skipped (SCL) and 22 is unused.
const uint8_t toPin[][2] = {
  {14, 15}, {16, 17}, {18, 19}, {20, 23}, {24, 25}, {26, 27}, {28, 29}, {30, 31},
  {32, 33}, {34, 35}, {36, 37}, {38, 39}, {40, 41}, {42, 43}, {44, 45}, {46, 47}
};

// Configurable IO channels.
const uint8_t ioPin[] = { 48, 49, A0, A1, A2, A3, A4, A5,
                          A6, A7, A8, A9, A10, A11, A12, A13 };

static_assert(sizeof(pwmPin) == NUM_PWM,              "pwmPin[] must list NUM_PWM pins");
static_assert(sizeof(toPin)  == NUM_TO * 2,           "toPin[] must list NUM_TO pin pairs");
static_assert(sizeof(ioPin)  == NUM_IO,               "ioPin[] must list NUM_IO pins");

#endif // BOARD_PINS_H
