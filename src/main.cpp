/*
  Mega 16TO + IO  --  OpenLCB / LCC node on CAN bus (MCP2515)

  Provides:
    - 16 turnouts   (pulsed output pairs, 200 ms pulse)
    - 11 PWM outputs
    - 16 configurable input/output channels

  Pins:
    CAN (MCP2515): 2 = INT, 53 = CS, 51 = MOSI, 50 = MISO, 52 = SCK
    PWM:           3,4,5,6,7,8,9,10,11,12,13
    Turnouts:      14/15, 16/17, 18/19, 20/23, 24/25, 26/27, 28/29, 30/31,
                   32/33, 34/35, 36/37, 38/39, 40/41, 42/43, 44/45, 46/47
                   (21 skipped; 20/21 are SDA/SCL, so don't use Wire)
    IO:            48,49,A0,A1,A2,A3,A4,A5,A6,A7,A8,A9,A10,A11,A12,A13
*/
// PlatformIO: plain C++ file, so Arduino.h and the prototypes the Arduino IDE
// would generate automatically must be written out explicitly.
#include <Arduino.h>

// User callbacks required by the OpenLCB library
void userInitAll();
uint8_t userState(uint16_t index);
void pceCallback(uint16_t index);
void userSoftReset();
void userHardReset();
void userConfigWritten(uint32_t address, uint16_t length, uint16_t func);

// Local functions used before their definitions
void setupPins();
void setupIo(bool force);
void appProcess();

//==============================================================
// IO channel types:
//   0 = None
//   1 = Input,              2 = Input inverted
//   3 = Input with pull-up, 4 = Input with pull-up inverted
//   5 = Toggle,             6 = Toggle with pull-up
//   7 = Output,             8 = Output inverted
//
// Outputs (events consumed):
//   On-Duration: 1-255 = 100 ms - 25.5 s pulse, 0 = stay on
//   Off-Period:  1-255 = 100 ms - 25.5 s before the next pulse, 0 = no repeat
//
// Inputs (events produced):
//   On-delay:  delay before the On-Event is sent,  0 = immediate
//   Off-delay: delay before the Off-Event is sent, 0 = immediate
//
// Plain inputs: types 1 and 3 send the On-Event when the pin is LOW,
//   types 2 and 4 send the On-Event when the pin is HIGH (see inputEvent()).
// Toggles: each press (pin going LOW) alternates On-Event / Off-Event,
//   starting with On-Event.
//==============================================================

// Debugging -- uncomment to activate debugging statements:
#define DEBUG Serial

// ACan for MCP2515
#define ACAN_FREQ 8000000UL  // crystal frequency feeding the MCP2515
#define ACAN_CS_PIN 53       // MCP2515 chip select
#define ACAN_INT_PIN 2       // MCP2515 interrupt
#define ACAN_RX_NBUF 2       // number of receive buffers
#define ACAN_TX_NBUF 2       // number of transmit buffers
#include "ACan.h"

#include "Config.h"

// Board definitions
#define MANU "WBRR"
#define MODEL "MEGA 16TO + IO"
#define HWVERSION "0.1"
#define SWVERSION "0.3"

#define NUM_PWM 11
#define NUM_TO 16
#define NUM_IO 16

#define NUM_EVENT (NUM_PWM + NUM_TO + NUM_IO) * 2

#include "mdebugging.h"      // debugging
#include "processCAN.h"      // auto-select CAN library
#include "processor.h"       // auto-selects processor type, EEPROM lib etc.
#include "OpenLCBHeader.h"   // system house-keeping

#define PV(x) { dP(" " #x "="); dP(x); }

// CDI (Configuration Description Information), must match MemStruct
extern "C" {
    #define N(x) xN(x)
    #define xN(x) #x
const char configDefInfo[] PROGMEM =
// ===== Enter User definitions below =====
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
// ===== Enter User definitions above =====
} // end extern

// ===== MemStruct =====
//   Memory structure of EEPROM, must match CDI above
typedef struct {
      EVENT_SPACE_HEADER eventSpaceHeader; // MUST BE AT THE TOP OF STRUCT - DO NOT REMOVE!!!
      char nodeName[20];  // optional node-name, used by ACDI
      char nodeDesc[24];  // optional node-description, used by ACDI
  // ===== Enter User definitions below =====
      struct {
        char desc[16];
        EventID closedEid;
        EventID thrownEid;
      } to[NUM_TO];
      struct {
        char desc[16];
        uint8_t intens;
        EventID onEid;
        EventID offEid;
      } pwm[NUM_PWM];
      struct {
        char desc[16];
        uint8_t type;
        uint8_t duration;    // 100ms-25.5s, 0=solid / immediate
        uint8_t period;      // 100ms-25.5s, 0=no repeat / immediate
        EventID onEid;
        EventID offEid;
      } io[NUM_IO];
  // ===== Enter User definitions above =====
} MemStruct;

extern "C" {
    // ===== eventid Table =====
    #define REG_TO(i)  PCEID(to[i].closedEid), PCEID(to[i].thrownEid)
    #define REG_PWM(i) PCEID(pwm[i].onEid),    PCEID(pwm[i].offEid)
    #define REG_IO(i)  PCEID(io[i].onEid),     PCEID(io[i].offEid)
    const EIDTab eidtab[NUM_EVENT] PROGMEM = {
        REG_TO(0), REG_TO(1), REG_TO(2), REG_TO(3), REG_TO(4), REG_TO(5), REG_TO(6), REG_TO(7),
        REG_TO(8), REG_TO(9), REG_TO(10), REG_TO(11), REG_TO(12), REG_TO(13), REG_TO(14), REG_TO(15),
        REG_PWM(0), REG_PWM(1), REG_PWM(2), REG_PWM(3), REG_PWM(4), REG_PWM(5),
        REG_PWM(6), REG_PWM(7), REG_PWM(8), REG_PWM(9), REG_PWM(10),
        REG_IO(0), REG_IO(1), REG_IO(2), REG_IO(3), REG_IO(4), REG_IO(5), REG_IO(6), REG_IO(7),
        REG_IO(8), REG_IO(9), REG_IO(10), REG_IO(11), REG_IO(12), REG_IO(13), REG_IO(14), REG_IO(15)
      };

    // SNIP Short node description for the Simple Node Information Protocol
    extern const char SNII_const_data[] PROGMEM = "\001" MANU "\000" MODEL "\000" HWVERSION "\000" OlcbCommonVersion ;
} // end extern "C"

// PIP Protocol Identification Protocol
uint8_t protocolIdentValue[6] = {
        pSimple | pDatagram | pMemConfig | pPCEvents | !pIdent    | pTeach     | !pStream   | !pReservation, // 1st byte
        pACDI   | pSNIP     | pCDI       | !pRemote  | !pDisplay  | !pTraction | !pFunction | !pDCC        , // 2nd byte
        0, 0, 0, 0
    };

// Blue/gold LEDs are not used. The library's default blue/gold/button pins
// (13-16, 39, 40) would clash with the PWM and turnout pins on this board.
#define OLCB_NO_BLUE_GOLD

// ===== Pin tables =====
const uint8_t pwmpin[NUM_PWM] = {3,4,5,6,7,8,9,10,11,12,13};
const uint8_t iopin[NUM_IO]   = {48,49,A0,A1,A2,A3,A4,A5,A6,A7,A8,A9,A10,A11,A12,A13};

#define TO_PULSE_MS 200   // turnout coil pulse length
#define SCAN_MS     3     // one IO channel scanned every SCAN_MS (~48 ms per full pass)

struct {
  uint8_t close_pin;
  uint8_t throw_pin;
  unsigned long start;    // when the current pulse started
  bool active;            // pulse in progress
  uint8_t state;          // 0 = unknown, 1 = closed, 2 = thrown
} topin[NUM_TO] = {
  {14,15},{16,17},{18,19},{20,23},{24,25},{26,27},{28,29},{30,31},
  {32,33},{34,35},{36,37},{38,39},{40,41},{42,43},{44,45},{46,47}
};

// ===== IO channel types =====
#define T_NONE       0
#define T_IN         1
#define T_IN_INV     2
#define T_IN_PU      3
#define T_IN_PU_INV  4
#define T_TOGGLE     5
#define T_TOGGLE_PU  6
#define T_OUT        7
#define T_OUT_INV    8

// ===== Runtime state =====
bool pwmOn[NUM_PWM] = {0};         // PWM channel commanded on

uint8_t ioType[NUM_IO] = {0};      // cached channel type (from EEPROM)
uint8_t iostate[NUM_IO] = {0};     // inputs: last pin level (0xFF = force report)
                                   // outputs: current phase, 1 = on
bool logstate[NUM_IO] = {0};       // toggles: logical state; outputs: commanded state
bool ioTimer[NUM_IO] = {0};        // a delay/flash timer is running
unsigned long ioTimerAt[NUM_IO] = {0};

// ===== Helpers =====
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

static inline uint8_t readDuration(uint8_t c) { return NODECONFIG.read(EEADDR(io[c].duration)); }
static inline uint8_t readPeriod(uint8_t c)   { return NODECONFIG.read(EEADDR(io[c].period)); }

// Start (tenths > 0) or cancel (tenths == 0) a channel's timer
void startTimer(uint8_t c, uint8_t tenths) {
  if (tenths) {
    ioTimerAt[c] = millis() + 100UL * tenths;
    ioTimer[c] = true;
  } else {
    ioTimer[c] = false;
  }
}

// Drive an IO output on/off, honouring inversion
void outputWrite(uint8_t c, bool on) {
  bool level = on ^ (ioType[c] == T_OUT_INV);
  digitalWrite(iopin[c], level ? HIGH : LOW);
  iostate[c] = on;
}

void applyPwm(uint8_t p) {
  analogWrite(pwmpin[p], pwmOn[p] ? NODECONFIG.read(EEADDR(pwm[p].intens)) : 0);
}

// Send an input event now, or schedule it after a delay
void sendOrDelay(uint8_t c, uint8_t ev, uint8_t tenths) {
  if (tenths == 0) {
    ioTimer[c] = false;                 // cancel anything pending for this channel
    OpenLcb.produce(ioEventIndex(c, ev));
  } else {
    startTimer(c, tenths);              // processProducer() sends the then-current state
  }
}

// This is called to initialize the EEPROM to Factory Reset
void userInitAll()
{
  char desc[17];
  NODECONFIG.put(EEADDR(nodeName), ESTRING("Mega 16TO + IO"));
  NODECONFIG.put(EEADDR(nodeDesc), ESTRING("16TO + IO"));
  for (uint8_t i = 0; i < NUM_TO; i++) {
    sprintf(desc, "Turnout %d", i + 1);
    NODECONFIG.put(EEADDR(to[i].desc), ESTRING(desc));
  }
  for (uint8_t i = 0; i < NUM_PWM; i++) {
    sprintf(desc, "PWM Pin %d", pwmpin[i]);
    NODECONFIG.put(EEADDR(pwm[i].desc), ESTRING(desc));
    NODECONFIG.write(EEADDR(pwm[i].intens), 255);
  }
  for (uint8_t i = 0; i < NUM_IO; i++) {
    sprintf(desc, "Pin %d", iopin[i]);
    NODECONFIG.put(EEADDR(io[i].desc), ESTRING(desc));
    NODECONFIG.write(EEADDR(io[i].type), T_NONE);
    NODECONFIG.write(EEADDR(io[i].duration), 0);
    NODECONFIG.write(EEADDR(io[i].period), 0);
  }
}

// ===== Report the state of each event =====
enum evStates { VALID=4, INVALID=5, UNKNOWN=7 };

uint8_t userState(uint16_t index) {
  uint8_t ch = index / 2;
  uint8_t n  = index & 1;

  if (ch < NUM_TO) {                                // turnouts: last commanded position
    if (topin[ch].state == 0) return UNKNOWN;
    return (topin[ch].state - 1 == n) ? VALID : INVALID;
  }
  ch -= NUM_TO;

  if (ch < NUM_PWM)                                 // PWM: commanded on/off
    return ((pwmOn[ch] ? 0 : 1) == n) ? VALID : INVALID;
  ch -= NUM_PWM;

  uint8_t type = ioType[ch];
  uint8_t cur;
  if (type == T_NONE)       return UNKNOWN;
  if (isOutput(type))       cur = logstate[ch] ? 0 : 1;   // last consumed event
  else if (isToggle(type))  cur = logstate[ch] ? 0 : 1;
  else                      cur = inputEvent(type, digitalRead(iopin[ch]));
  return (cur == n) ? VALID : INVALID;
}

// ===== Process Consumer-eventIDs =====
void pceCallback(uint16_t index) {
  dP("\npceCallback: Event Index: "); dP((uint16_t)index);
  uint8_t ch = index / 2;
  uint8_t n  = index & 1;

  if (ch < NUM_TO) {                                // n: 0 = closed, 1 = thrown
    digitalWrite(topin[ch].close_pin, n == 0 ? HIGH : LOW);
    digitalWrite(topin[ch].throw_pin, n == 1 ? HIGH : LOW);
    topin[ch].start  = millis();
    topin[ch].active = true;
    topin[ch].state  = n + 1;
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
    logstate[ch] = false;
    ioTimer[ch]  = false;
    outputWrite(ch, false);
  } else {                                          // On-Event
    logstate[ch] = true;
    outputWrite(ch, true);
    startTimer(ch, readDuration(ch));               // 0 = stay on
  }
}

// ==== Scan inputs ====
// Called from loop(); scans one channel every SCAN_MS and produces events on change.
void produceFromInputs() {
  static uint8_t c = 0;
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < SCAN_MS) return;
  last = now;

  uint8_t type = ioType[c];
  if (isInput(type) || isToggle(type)) {
    uint8_t s = digitalRead(iopin[c]);
    if (s != iostate[c]) {
      iostate[c] = s;
      if (isToggle(type)) {
        if (s == LOW) {                             // a press
          logstate[c] = !logstate[c];
          uint8_t ev = logstate[c] ? 0 : 1;
          sendOrDelay(c, ev, ev == 0 ? readDuration(c) : readPeriod(c));
        }
      } else {
        uint8_t ev = inputEvent(type, s);
        sendOrDelay(c, ev, ev == 0 ? readDuration(c) : readPeriod(c));
      }
    }
  }
  if (++c >= NUM_IO) c = 0;
}

// ==== Send delayed input events ====
void processProducer() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < 20) return;
  last = now;

  for (uint8_t c = 0; c < NUM_IO; c++) {
    uint8_t type = ioType[c];
    if (isOutput(type)) continue;                   // output timers belong to appProcess()
    if (!ioTimer[c] || !timeReached(now, ioTimerAt[c])) continue;
    ioTimer[c] = false;
    uint8_t ev = isToggle(type) ? (logstate[c] ? 0 : 1) : inputEvent(type, iostate[c]);
    OpenLcb.produce(ioEventIndex(c, ev));
  }
}

void userSoftReset() {}
void userHardReset() {}

#include "OpenLCBMid.h"    // Essential, do not move or delete

// ===== Pin setup =====
void setupIoChannel(uint8_t i, uint8_t type) {
  ioType[i]   = type;
  ioTimer[i]  = false;
  logstate[i] = false;
  switch (type) {
    case T_IN: case T_IN_INV:
      pinMode(iopin[i], INPUT);
      iostate[i] = 0xFF;                            // force an initial report
      break;
    case T_IN_PU: case T_IN_PU_INV:
      pinMode(iopin[i], INPUT_PULLUP);
      iostate[i] = 0xFF;                            // force an initial report
      break;
    case T_TOGGLE:
    case T_TOGGLE_PU:
      pinMode(iopin[i], type == T_TOGGLE_PU ? INPUT_PULLUP : INPUT);
      delayMicroseconds(20);                        // let the pin settle
      iostate[i] = digitalRead(iopin[i]);           // no spurious toggle at start-up
      break;
    case T_OUT: case T_OUT_INV:
      outputWrite(i, false);                        // set the off level first ...
      pinMode(iopin[i], OUTPUT);                    // ... then enable the driver
      break;
    default:                                        // None
      pinMode(iopin[i], INPUT);
      iostate[i] = 0;
      break;
  }
  dP(iopin[i]); dP(":"); dP(type); dP(", ");
}

// Reconfigure IO channels; with force == false only channels whose type changed
void setupIo(bool force) {
  for (uint8_t i = 0; i < NUM_IO; i++) {
    uint8_t type = NODECONFIG.read(EEADDR(io[i].type));
    if (type > T_OUT_INV) type = T_NONE;
    if (force || type != ioType[i]) setupIoChannel(i, type);
  }
}

// Called once from setup()
void setupPins() {
  dP("\nPins: ");
  for (uint8_t i = 0; i < NUM_TO; i++) {
    digitalWrite(topin[i].close_pin, LOW);
    digitalWrite(topin[i].throw_pin, LOW);
    pinMode(topin[i].close_pin, OUTPUT);
    pinMode(topin[i].throw_pin, OUTPUT);
    topin[i].active = false;
    topin[i].state  = 0;
  }
  for (uint8_t i = 0; i < NUM_PWM; i++) {
    pinMode(pwmpin[i], OUTPUT);
    pwmOn[i] = false;
    analogWrite(pwmpin[i], 0);
  }
  setupIo(true);
}

// Callback from a Configuration write
void userConfigWritten(uint32_t address, uint16_t length, uint16_t func)
{
  dPS("\nuserConfigWritten: Addr: ", (uint32_t)address);
  dPS(" Len: ", (uint16_t)length);
  dPS(" Func: ", (uint8_t)func);
  setupIo(false);                                   // only channels whose type changed
  for (uint8_t p = 0; p < NUM_PWM; p++)             // apply new intensities live
    if (pwmOn[p]) applyPwm(p);
}

// ==== Setup ======================
void setup()
{
  #ifdef DEBUG
    Serial.begin(115200);
    delay(500);
    dP("\n Mega 16TO + IO");
  #endif

  NodeID nodeid(NODE_ADDRESS);
  Olcb_init(nodeid, RESET_TO_FACTORY_DEFAULTS);
  setupPins();
  dP("\n NUM_EVENT="); dP(NUM_EVENT);
}

// ==== Loop ==========================
void loop() {
  Olcb_process();
  produceFromInputs();  // scans inputs and produces events on change
  appProcess();         // turnout pulses and output timing/flashing
  processProducer();    // sends delayed input events
}

// ==== Turnout pulses and output timing ====
void appProcess() {
  unsigned long now = millis();

  for (uint8_t i = 0; i < NUM_TO; i++) {
    if (topin[i].active && now - topin[i].start >= TO_PULSE_MS) {
      digitalWrite(topin[i].close_pin, LOW);
      digitalWrite(topin[i].throw_pin, LOW);
      topin[i].active = false;
    }
  }

  for (uint8_t i = 0; i < NUM_IO; i++) {
    if (!isOutput(ioType[i])) continue;
    if (!ioTimer[i] || !timeReached(now, ioTimerAt[i])) continue;
    if (iostate[i]) {                               // end of on-pulse
      outputWrite(i, false);
      startTimer(i, readPeriod(i));                 // 0 = no repeat
    } else {                                        // end of off-period: pulse again
      outputWrite(i, true);
      startTimer(i, readDuration(i));
    }
  }
}