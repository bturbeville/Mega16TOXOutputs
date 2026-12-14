/*
  Mega 16TO + IO  --  OpenLCB / LCC node on CAN bus (MCP2515), Arduino Mega 2560

  Provides:
    - 16 turnouts   (pulsed output pairs, TO_PULSE_MS pulse)
    - 11 PWM outputs (on/off events, configurable intensity)
    - 16 configurable input/output channels

  Files:
    Config.h     user settings: node ID, factory reset, debug, CAN, timing
    BoardPins.h  channel counts and pin map
    ACan.h       MCP2515 CAN driver (ACAN2515)
    main.cpp     this file: CDI, EEPROM layout, event table and node logic

  The OpenLCB_Single_Thread library is header-driven: OpenLCBHeader.h and
  OpenLCBMid.h define globals that depend on the MemStruct, eidtab and
  callbacks declared here, so everything stays in this one translation unit.

  Event layout (index = 2 * channel + n, channels numbered in this order):
    Turnouts  0..15   n: 0 = Closed-Event, 1 = Thrown-Event   (consumed)
    PWM       0..10   n: 0 = On-Event,     1 = Off-Event      (consumed)
    IO        0..15   n: 0 = On-Event,     1 = Off-Event      (produced or consumed)
*/
#include <Arduino.h>

#include "Config.h"
#include "BoardPins.h"

// User callbacks required by the OpenLCB library
void userInitAll();
uint8_t userState(uint16_t index);
void pceCallback(uint16_t index);
void userSoftReset();
void userHardReset();
void userConfigWritten(uint32_t address, uint16_t length, uint16_t func);

#include "ACan.h"            // must precede processCAN.h (defines NOCAN)

// ===== Node description (SNIP) =====
#define MANU      "WBRR"
#define MODEL     "MEGA 16TO + IO"
#define HWVERSION "0.1"
#define SWVERSION "0.4"

#define NUM_EVENT ((NUM_TO + NUM_PWM + NUM_IO) * 2)

// Blue/gold LEDs and button are not used: the library's default pins
// (13-16, 39, 40) clash with PWM and turnout pins on this board.
#define OLCB_NO_BLUE_GOLD

#include "mdebugging.h"      // dP() debug helpers (no-ops unless DEBUG)
#include "processCAN.h"      // CAN library selection
#include "processor.h"       // processor type, EEPROM library etc.
#include "OpenLCBHeader.h"   // system house-keeping

//==============================================================
// IO channel types (CDI "Channel type")
//
//   Outputs (events consumed):
//     On-Duration: 1-255 = 100 ms - 25.5 s pulse, 0 = stay on
//     Off-Period:  1-255 = 100 ms - 25.5 s before the next pulse, 0 = no repeat
//   Inputs (events produced):
//     On-delay:  delay before the On-Event is sent,  0 = immediate
//     Off-delay: delay before the Off-Event is sent, 0 = immediate
//
//   Plain inputs: types 1 and 3 send the On-Event when the pin is LOW,
//     types 2 and 4 when it is HIGH (see inputEvent()).
//   Toggles: each press (pin going LOW) alternates On-Event / Off-Event,
//     starting with On-Event.
//==============================================================
enum IoType : uint8_t {
  T_NONE      = 0,
  T_IN        = 1,
  T_IN_INV    = 2,
  T_IN_PU     = 3,
  T_IN_PU_INV = 4,
  T_TOGGLE    = 5,
  T_TOGGLE_PU = 6,
  T_OUT       = 7,
  T_OUT_INV   = 8,
  T_LAST      = T_OUT_INV
};

// ===== CDI (Configuration Description Information) -- must match MemStruct =====
extern "C" {
  #define N(x) xN(x)
  #define xN(x) #x
  const char configDefInfo[] PROGMEM =
  CDIheader R"(
    <group replication=')" N(NUM_TO) R"('>
      <name>Turnouts</name>
      <repname>Turnout</repname>
      <string size='16'><name>Description</name></string>
      <eventid><name>Closed-Event</name></eventid>
      <eventid><name>Thrown-Event</name></eventid>
    </group>
    <group replication=')" N(NUM_PWM) R"('>
      <name>PWM Outputs</name>
      <repname>PWM Output</repname>
      <string size='16'><name>Description</name></string>
      <int size='1'>
        <name>Intensity 1-255 255=Max</name>
        <hints><slider tickSpacing='50' immediate='yes' showValue='yes'> </slider></hints>
      </int>
      <eventid><name>On-Event</name></eventid>
      <eventid><name>Off-Event</name></eventid>
    </group>
    <group replication=')" N(NUM_IO) R"('>
      <name>Input/Outputs</name>
      <repname>IO</repname>
      <string size='16'><name>Description</name></string>
      <int size='1'>
        <name>Channel type</name>
        <map>
          <relation><property>0</property><value>None</value></relation>
          <relation><property>1</property><value>Input</value></relation>
          <relation><property>2</property><value>Input Inverted</value></relation>
          <relation><property>3</property><value>Input with pull-up</value></relation>
          <relation><property>4</property><value>Input with pull-up Inverted</value></relation>
          <relation><property>5</property><value>Toggle</value></relation>
          <relation><property>6</property><value>Toggle with pull-up</value></relation>
          <relation><property>7</property><value>Output</value></relation>
          <relation><property>8</property><value>Output Inverted</value></relation>
        </map>
      </int>
      <int size='1'>
        <name>On-Duration/On-delay 1-255 = 100ms-25.5s, 0=steady-state</name>
        <hints><slider tickSpacing='50' immediate='yes' showValue='yes'> </slider></hints>
      </int>
      <int size='1'>
        <name>Off-Period/Off-delay 1-255 = 100ms-25.5s, 0=No repeat</name>
        <hints><slider tickSpacing='50' immediate='yes' showValue='yes'> </slider></hints>
      </int>
      <eventid><name>On-Event</name></eventid>
      <eventid><name>Off-Event</name></eventid>
    </group>
    )" CDIfooter;
} // extern "C"

// ===== MemStruct -- EEPROM layout, must match the CDI above =====
typedef struct {
  EVENT_SPACE_HEADER eventSpaceHeader; // MUST BE AT THE TOP OF STRUCT - DO NOT REMOVE!!!
  char nodeName[20];                   // node name, used by ACDI
  char nodeDesc[24];                   // node description, used by ACDI
  struct {
    char desc[16];
    EventID closedEid;
    EventID thrownEid;
  } to[NUM_TO];
  struct {
    char desc[16];
    uint8_t intens;                    // PWM duty when on, 1-255
    EventID onEid;
    EventID offEid;
  } pwm[NUM_PWM];
  struct {
    char desc[16];
    uint8_t type;                      // IoType
    uint8_t duration;                  // tenths of a second; 0 = steady / immediate
    uint8_t period;                    // tenths of a second; 0 = no repeat / immediate
    EventID onEid;
    EventID offEid;
  } io[NUM_IO];
} MemStruct;

// ===== Event table -- order must match the event layout in the header =====
extern "C" {
  #define REG_TO(i)  PCEID(to[i].closedEid), PCEID(to[i].thrownEid)
  #define REG_PWM(i) PCEID(pwm[i].onEid),    PCEID(pwm[i].offEid)
  #define REG_IO(i)  PCEID(io[i].onEid),     PCEID(io[i].offEid)
  const EIDTab eidtab[] PROGMEM = {
    REG_TO(0),  REG_TO(1),  REG_TO(2),  REG_TO(3),  REG_TO(4),  REG_TO(5),  REG_TO(6),  REG_TO(7),
    REG_TO(8),  REG_TO(9),  REG_TO(10), REG_TO(11), REG_TO(12), REG_TO(13), REG_TO(14), REG_TO(15),
    REG_PWM(0), REG_PWM(1), REG_PWM(2), REG_PWM(3), REG_PWM(4), REG_PWM(5),
    REG_PWM(6), REG_PWM(7), REG_PWM(8), REG_PWM(9), REG_PWM(10),
    REG_IO(0),  REG_IO(1),  REG_IO(2),  REG_IO(3),  REG_IO(4),  REG_IO(5),  REG_IO(6),  REG_IO(7),
    REG_IO(8),  REG_IO(9),  REG_IO(10), REG_IO(11), REG_IO(12), REG_IO(13), REG_IO(14), REG_IO(15)
  };

  // SNIP short node description for the Simple Node Information Protocol
  extern const char SNII_const_data[] PROGMEM =
      "\001" MANU "\000" MODEL "\000" HWVERSION "\000" OlcbCommonVersion;
} // extern "C"

static_assert(sizeof(eidtab) / sizeof(eidtab[0]) == NUM_EVENT,
              "eidtab[] must list one entry per event; update it when NUM_TO/NUM_PWM/NUM_IO change");

// ===== PIP (Protocol Identification Protocol) =====
uint8_t protocolIdentValue[6] = {
  pSimple | pDatagram | pMemConfig | pPCEvents | !pIdent    | pTeach     | !pStream   | !pReservation, // 1st byte
  pACDI   | pSNIP     | pCDI       | !pRemote  | !pDisplay  | !pTraction | !pFunction | !pDCC        , // 2nd byte
  0, 0, 0, 0
};

//==============================================================
// Runtime state
//==============================================================

// Turnouts
uint16_t toPulsing = 0;              // bit i set: turnout i's coil is energised
unsigned long toPulseStart[NUM_TO];  // when that pulse started
uint8_t toState[NUM_TO];             // 0 = unknown, 1 = closed, 2 = thrown

// PWM
bool pwmOn[NUM_PWM];                 // commanded on

// IO channels
uint8_t ioType[NUM_IO];              // cached channel type (from EEPROM)
uint8_t ioLevel[NUM_IO];             // inputs: last pin level read (0xFF = force a report)
                                     // outputs: current phase, 1 = on
bool ioLogic[NUM_IO];                // toggles: logical state; outputs: commanded state
bool ioTimer[NUM_IO];                // a delay/flash timer is running
unsigned long ioTimerAt[NUM_IO];     // when it expires

//==============================================================
// Helpers
//==============================================================
static inline bool isInput(uint8_t t)  { return t >= T_IN && t <= T_IN_PU_INV; }
static inline bool isToggle(uint8_t t) { return t == T_TOGGLE || t == T_TOGGLE_PU; }
static inline bool isOutput(uint8_t t) { return t == T_OUT || t == T_OUT_INV; }

// Rollover-safe "has time t been reached"
static inline bool timeReached(unsigned long now, unsigned long t) {
  return (long)(now - t) >= 0;
}

// Global event index of an IO channel's event (ev: 0 = On-Event, 1 = Off-Event)
static inline uint16_t ioEventIndex(uint8_t c, uint8_t ev) {
  return (uint16_t)(NUM_TO + NUM_PWM + c) * 2 + ev;
}

// Event for a plain input at pin level s: 0 = On-Event, 1 = Off-Event.
// Types 1 and 3 give On-Event for LOW, types 2 and 4 give On-Event for HIGH.
static inline uint8_t inputEvent(uint8_t type, uint8_t s) {
  return (!s) ^ (type & 1);
}

// Event matching a toggle's or output's logical state
static inline uint8_t logicEvent(uint8_t c) { return ioLogic[c] ? 0 : 1; }

static inline uint8_t readDuration(uint8_t c) { return NODECONFIG.read(EEADDR(io[c].duration)); }
static inline uint8_t readPeriod(uint8_t c)   { return NODECONFIG.read(EEADDR(io[c].period)); }

// Delay before sending event ev: On-delay for On-Events, Off-delay for Off-Events
static inline uint8_t eventDelay(uint8_t c, uint8_t ev) {
  return ev == 0 ? readDuration(c) : readPeriod(c);
}

// Start (tenths > 0) or cancel (tenths == 0) a channel's timer
static void startTimer(uint8_t c, uint8_t tenths) {
  if (tenths) ioTimerAt[c] = millis() + 100UL * tenths;
  ioTimer[c] = tenths != 0;
}

// Drive an IO output on/off, honouring inversion
static void outputWrite(uint8_t c, bool on) {
  bool level = on ^ (ioType[c] == T_OUT_INV);
  digitalWrite(ioPin[c], level ? HIGH : LOW);
  ioLevel[c] = on;
}

static void applyPwm(uint8_t p) {
  analogWrite(pwmPin[p], pwmOn[p] ? NODECONFIG.read(EEADDR(pwm[p].intens)) : 0);
}

// Send an input event now, or schedule it after a delay
static void sendOrDelay(uint8_t c, uint8_t ev, uint8_t tenths) {
  if (tenths == 0) {
    ioTimer[c] = false;                 // cancel anything pending for this channel
    OpenLcb.produce(ioEventIndex(c, ev));
  } else {
    startTimer(c, tenths);              // processDelayedInputs() sends the then-current state
  }
}

//==============================================================
// Library callbacks
//==============================================================

// Initialise the EEPROM to factory defaults
void userInitAll() {
  char desc[17];
  NODECONFIG.put(EEADDR(nodeName), ESTRING("Mega 16TO + IO"));
  NODECONFIG.put(EEADDR(nodeDesc), ESTRING("16TO + IO"));
  for (uint8_t i = 0; i < NUM_TO; i++) {
    snprintf(desc, sizeof desc, "Turnout %d", i + 1);
    NODECONFIG.put(EEADDR(to[i].desc), ESTRING(desc));
  }
  for (uint8_t i = 0; i < NUM_PWM; i++) {
    snprintf(desc, sizeof desc, "PWM Pin %d", pwmPin[i]);
    NODECONFIG.put(EEADDR(pwm[i].desc), ESTRING(desc));
    NODECONFIG.write(EEADDR(pwm[i].intens), 255);
  }
  for (uint8_t i = 0; i < NUM_IO; i++) {
    snprintf(desc, sizeof desc, "Pin %d", ioPin[i]);
    NODECONFIG.put(EEADDR(io[i].desc), ESTRING(desc));
    NODECONFIG.write(EEADDR(io[i].type), T_NONE);
    NODECONFIG.write(EEADDR(io[i].duration), 0);
    NODECONFIG.write(EEADDR(io[i].period), 0);
  }
}

// Report the state of an event (answers Identify Producer/Consumer)
enum EventState : uint8_t { VALID = 4, INVALID = 5, UNKNOWN = 7 };

uint8_t userState(uint16_t index) {
  uint8_t ch = index / 2;
  uint8_t n  = index & 1;

  if (ch < NUM_TO) {                                // turnouts: last commanded position
    if (toState[ch] == 0) return UNKNOWN;
    return (toState[ch] - 1 == n) ? VALID : INVALID;
  }
  ch -= NUM_TO;

  if (ch < NUM_PWM)                                 // PWM: commanded on/off
    return ((pwmOn[ch] ? 0 : 1) == n) ? VALID : INVALID;
  ch -= NUM_PWM;

  uint8_t type = ioType[ch];
  uint8_t cur;
  if (type == T_NONE) return UNKNOWN;
  if (isOutput(type) || isToggle(type)) cur = logicEvent(ch);
  else                                  cur = inputEvent(type, digitalRead(ioPin[ch]));
  return (cur == n) ? VALID : INVALID;
}

// A consumed event arrived
void pceCallback(uint16_t index) {
  dP("\npceCallback: Event Index: "); dP((uint16_t)index);
  uint8_t ch = index / 2;
  uint8_t n  = index & 1;

  if (ch < NUM_TO) {                                // n: 0 = closed, 1 = thrown
    digitalWrite(toPin[ch][0], n == 0 ? HIGH : LOW);
    digitalWrite(toPin[ch][1], n == 1 ? HIGH : LOW);
    toPulseStart[ch] = millis();
    toPulsing |= (1u << ch);
    toState[ch] = n + 1;
    return;
  }
  ch -= NUM_TO;

  if (ch < NUM_PWM) {                               // n: 0 = on, 1 = off
    pwmOn[ch] = (n == 0);
    applyPwm(ch);
    return;
  }
  ch -= NUM_PWM;

  if (!isOutput(ioType[ch])) return;                // inputs ignore consumed events
  if (n) {                                          // Off-Event
    ioLogic[ch] = false;
    ioTimer[ch] = false;
    outputWrite(ch, false);
  } else {                                          // On-Event
    ioLogic[ch] = true;
    outputWrite(ch, true);
    startTimer(ch, readDuration(ch));               // 0 = stay on
  }
}

void userSoftReset() {}
void userHardReset() {}

NodeID nodeid(NODE_ADDRESS);   // this node's ID; library 0.1.18+ needs it global, before OpenLCBMid.h
#include "OpenLCBMid.h"        // Essential, do not move or delete

//==============================================================
// Pin setup
//==============================================================

static void setupIoChannel(uint8_t i, uint8_t type) {
  ioType[i]  = type;
  ioTimer[i] = false;
  ioLogic[i] = false;
  switch (type) {
    case T_IN: case T_IN_INV:
    case T_IN_PU: case T_IN_PU_INV:
      pinMode(ioPin[i], (type == T_IN_PU || type == T_IN_PU_INV) ? INPUT_PULLUP : INPUT);
      ioLevel[i] = 0xFF;                            // force an initial report
      break;
    case T_TOGGLE: case T_TOGGLE_PU:
      pinMode(ioPin[i], type == T_TOGGLE_PU ? INPUT_PULLUP : INPUT);
      delayMicroseconds(20);                        // let the pin settle
      ioLevel[i] = digitalRead(ioPin[i]);           // no spurious toggle at start-up
      break;
    case T_OUT: case T_OUT_INV:
      outputWrite(i, false);                        // set the off level first ...
      pinMode(ioPin[i], OUTPUT);                    // ... then enable the driver
      break;
    default:                                        // None
      pinMode(ioPin[i], INPUT);
      ioLevel[i] = 0;
      break;
  }
  dP(ioPin[i]); dP(":"); dP(type); dP(", ");
}

// Reconfigure IO channels; with force == false only channels whose type changed
static void setupIo(bool force) {
  for (uint8_t i = 0; i < NUM_IO; i++) {
    uint8_t type = NODECONFIG.read(EEADDR(io[i].type));
    if (type > T_LAST) type = T_NONE;
    if (force || type != ioType[i]) setupIoChannel(i, type);
  }
}

static void setupPins() {
  dP("\nPins: ");
  for (uint8_t i = 0; i < NUM_TO; i++) {
    for (uint8_t k = 0; k < 2; k++) {
      digitalWrite(toPin[i][k], LOW);               // coil off before enabling the driver
      pinMode(toPin[i][k], OUTPUT);
    }
    toState[i] = 0;
  }
  toPulsing = 0;
  for (uint8_t i = 0; i < NUM_PWM; i++) {
    pwmOn[i] = false;
    analogWrite(pwmPin[i], 0);                      // also sets the pin to OUTPUT
  }
  setupIo(true);
}

// A configuration tool wrote to the node's memory
void userConfigWritten(uint32_t address, uint16_t length, uint16_t func) {
  dPS("\nuserConfigWritten: Addr: ", (uint32_t)address);
  dPS(" Len: ", (uint16_t)length);
  dPS(" Func: ", (uint8_t)func);
  setupIo(false);                                   // only channels whose type changed
  for (uint8_t p = 0; p < NUM_PWM; p++)             // apply new intensities live
    if (pwmOn[p]) applyPwm(p);
}

//==============================================================
// Periodic work, called from loop()
//==============================================================

// Scan one input channel every SCAN_MS and produce events on change.
// The ~48 ms between reads of the same pin also debounces it.
static void scanInputs(unsigned long now) {
  static uint8_t c = 0;
  static unsigned long last = 0;
  if (now - last < SCAN_MS) return;
  last = now;

  uint8_t type = ioType[c];
  if (isInput(type) || isToggle(type)) {
    uint8_t s = digitalRead(ioPin[c]);
    if (s != ioLevel[c]) {
      ioLevel[c] = s;
      if (isToggle(type)) {
        if (s == LOW) {                             // a press
          ioLogic[c] = !ioLogic[c];
          uint8_t ev = logicEvent(c);
          sendOrDelay(c, ev, eventDelay(c, ev));
        }
      } else {
        uint8_t ev = inputEvent(type, s);
        sendOrDelay(c, ev, eventDelay(c, ev));
      }
    }
  }
  if (++c >= NUM_IO) c = 0;
}

// Send input events whose On-delay/Off-delay has expired
static void processDelayedInputs(unsigned long now) {
  static unsigned long last = 0;
  if (now - last < PRODUCER_POLL_MS) return;
  last = now;

  for (uint8_t c = 0; c < NUM_IO; c++) {
    uint8_t type = ioType[c];
    if (isOutput(type)) continue;                   // output timers belong to processOutputs()
    if (!ioTimer[c] || !timeReached(now, ioTimerAt[c])) continue;
    ioTimer[c] = false;
    uint8_t ev = isToggle(type) ? logicEvent(c) : inputEvent(type, ioLevel[c]);
    OpenLcb.produce(ioEventIndex(c, ev));
  }
}

// End turnout pulses; run output pulse/flash timing
static void processOutputs(unsigned long now) {
  if (toPulsing) {
    for (uint8_t i = 0; i < NUM_TO; i++) {
      if ((toPulsing & (1u << i)) && now - toPulseStart[i] >= TO_PULSE_MS) {
        digitalWrite(toPin[i][0], LOW);
        digitalWrite(toPin[i][1], LOW);
        toPulsing &= ~(1u << i);
      }
    }
  }

  for (uint8_t i = 0; i < NUM_IO; i++) {
    if (!isOutput(ioType[i])) continue;
    if (!ioTimer[i] || !timeReached(now, ioTimerAt[i])) continue;
    if (ioLevel[i]) {                               // end of on-pulse
      outputWrite(i, false);
      startTimer(i, readPeriod(i));                 // 0 = no repeat
    } else {                                        // end of off-period: pulse again
      outputWrite(i, true);
      startTimer(i, readDuration(i));
    }
  }
}

//==============================================================
// Arduino entry points
//==============================================================

void setup() {
#ifdef DEBUG
  Serial.begin(115200);
  delay(500);
  dP("\n Mega 16TO + IO");
#endif
  Olcb_init(nodeid, RESET_TO_FACTORY_DEFAULTS);
  setupPins();
  dP("\n NUM_EVENT="); dP((uint16_t)NUM_EVENT);
}

void loop() {
  Olcb_process();                 // CAN traffic and OpenLCB protocols
  unsigned long now = millis();
  scanInputs(now);                // read inputs, produce events on change
  processOutputs(now);            // turnout pulses, output pulse/flash timing
  processDelayedInputs(now);      // send delayed input events
}
