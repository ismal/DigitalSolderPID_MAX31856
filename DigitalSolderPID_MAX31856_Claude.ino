// =====================================================
// Digital PID soldering station (StarTec ST-801 retrofit)
//   ESP32 + MAX31856 thermocouple amplifier + SSD1306 OLED
//   EC11 rotary encoder + push button
//   Optional WiFi web interface (live chart, event log, setpoint, PID gains)
//
// Controls
//   Encoder         : setpoint +/- SETPOINT_STEP_ENCODER
//   Short press     : setpoint + SETPOINT_STEP_BUTTON
//   Long press      : heater OFF (setpoint 0), clears a latched fault
//   Any input while in standby / sleep only wakes the station.
//
// Heater drive
//   OUTPUT_PIN drives the LED of a MOC3041 zero-cross optotriac, which fires
//   the BT137 triac. The heater gets only the positive half-waves (series
//   diode V1). A hardware timer decides once per mains cycle (20 ms) whether
//   that cycle's pulse is ON, spreading the pulses evenly (pulse-density
//   modulation). The MOC3041 synchronises to the mains itself.
//
// Hardware notes
//   * Fit a pull-down resistor (10k) on the heater driver input:
//     the GPIO floats during reset and while the firmware is being flashed.
//   * Check the pins below against your board's strapping pins
//     (ESP32-C3: GPIO2/8/9, ESP32-S3: GPIO0/3/45/46). A button or encoder
//     contact that pulls a strapping pin low during reset can stop the boot.
//
// Web interface
//   Copy secrets.example.h to secrets.h and fill in your WiFi network and a
//   web password. Without secrets.h the station builds without WiFi.
// =====================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MAX31856.h>
#include <Preferences.h>
#include <math.h>
#include <stdarg.h>

#if __has_include("secrets.h")
  #include "secrets.h"
  #define ENABLE_WIFI 1
#else
  #define ENABLE_WIFI 0
#endif

#if ENABLE_WIFI
  #include <WiFi.h>
  #include <WebServer.h>
  #include <ESPmDNS.h>
  #include "webui.h"
#endif

// =====================================================
// BUILD OPTIONS
// =====================================================

// 1 = log to the serial port, 0 = silent (the web event log still works)
#define DEBUG_SERIAL 1

// Set to 1 if the tip's thermocouple shares a wire with the heater current.
// The heater is then kept off for TC_MEASURE_GAP_MS at the end of every
// MEASURE_PERIOD_MS and the temperature is sampled only inside that gap.
#define TC_IN_SERIES_WITH_HEATER 0

// 1 = resume heating to the saved setpoint at power-up,
// 0 = always power up with the heater OFF (saved setpoint is still loaded
//     and restored by the first button press or encoder turn).
#define HEAT_ON_POWER_UP 1

// Mains frequency (Hz) of the heater supply
#define MAINS_HZ 50

// =====================================================
// PINS
// =====================================================
#define OLED_SDA      8
#define OLED_SCL      9
#define ENCODER_A     0
#define ENCODER_B     1
#define BUTTON_PIN    2
#define MAX31856_DI   3   // ESP32 output -> MAX31856 SDI
#define MAX31856_CLK  4
#define MAX31856_DO   5   // MAX31856 SDO -> ESP32 input
#define MAX31856_CS   7
#define OUTPUT_PIN    10  // heater driver (MOC3041 LED)

// =====================================================
// OLED
// =====================================================
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define OLED_ADDRESS  0x3C

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// =====================================================
// THERMOCOUPLE
// =====================================================
const max31856_thermocoupletype_t TC_TYPE = MAX31856_TCTYPE_E;

Adafruit_MAX31856 thermocouple(MAX31856_CS, MAX31856_DI, MAX31856_DO, MAX31856_CLK);

// =====================================================
// TEMPERATURE / SETPOINT LIMITS
// =====================================================
constexpr int   SETPOINT_MIN          = 0;     // 0 = heater off
constexpr int   SETPOINT_MAX          = 480;   // °C
constexpr int   SETPOINT_STEP_ENCODER = 5;
constexpr int   SETPOINT_STEP_BUTTON  = 50;
constexpr int   STANDBY_TEMPERATURE   = 150;   // °C (never above the active setpoint)

constexpr float MIN_VALID_TEMPERATURE = -10.0f;
constexpr float MAX_SAFE_TEMPERATURE  = 530.0f;  // latching over-temperature cutoff
static_assert(MAX_SAFE_TEMPERATURE >= SETPOINT_MAX + 25,
              "Over-temperature cutoff must be well above the maximum setpoint");

// =====================================================
// TIMING
// =====================================================
constexpr unsigned long SENSOR_PERIOD_MS     = 250;    // sensor read + PID update
constexpr unsigned long SAVE_DELAY_MS        = 2000;   // save setpoint 2 s after last change
constexpr unsigned long SLEEP_TIMEOUT_MS     = 15UL * 60UL * 1000UL;  // idle -> standby
constexpr unsigned long AUTO_OFF_TIMEOUT_MS  = 30UL * 60UL * 1000UL;  // standby -> off
constexpr unsigned long COUNTDOWN_SHOW_MS    = 60000;  // show countdown in the last minute
constexpr unsigned long WAKE_SETTLE_MS       = 400;    // encoder stillness to "commit" a wake
constexpr unsigned long BUTTON_DEBOUNCE_MS   = 30;
constexpr unsigned long LONG_PRESS_MS        = 1000;
constexpr unsigned long SERIAL_LOG_PERIOD_MS = 1000;
constexpr unsigned long HISTORY_PERIOD_MS    = 1000;   // web chart sample period

// Series-thermocouple mode only
constexpr unsigned long MEASURE_PERIOD_MS    = 2000;   // one reading per period
constexpr unsigned long TC_MEASURE_GAP_MS    = 300;    // heater forced off before reading

// Bad readings: the heater is switched off on the FIRST bad reading; the PID
// is only reset and ERROR shown after this many consecutive bad readings.
constexpr uint8_t BAD_READINGS_BEFORE_ERROR  = 4;
constexpr uint8_t OVERTEMP_READINGS_TO_LATCH = 2;

// Thermal-runaway protection: if the output stays >= RUNAWAY_OUTPUT_PCT while
// the tip is more than RUNAWAY_MIN_ERROR below the setpoint and the temperature
// does not rise by RUNAWAY_MIN_RISE within RUNAWAY_TIME_MS, latch a fault.
constexpr double        RUNAWAY_OUTPUT_PCT = 80.0;
constexpr double        RUNAWAY_MIN_ERROR  = 30.0;   // °C
constexpr double        RUNAWAY_MIN_RISE   = 5.0;    // °C
constexpr unsigned long RUNAWAY_TIME_MS    = 20000;

// Tip "ready": within READY_BAND of the setpoint with low heater demand
constexpr double READY_BAND       = 5.0;   // °C
constexpr double READY_MAX_OUTPUT = 20.0;  // %

// =====================================================
// PID
// =====================================================
constexpr double KP_DEFAULT = 5.0;    // proportional band = 20 °C
constexpr double KI_DEFAULT = 0.1;    // %/(°C·s)
constexpr double KD_DEFAULT = 8.0;    // %/(°C/s)
constexpr double KP_MAX = 50.0, KI_MAX = 5.0, KD_MAX = 200.0;  // accepted from the web UI

double Kp = KP_DEFAULT;
double Ki = KI_DEFAULT;
double Kd = KD_DEFAULT;

constexpr double INTEGRAL_LIMIT  = 50.0;  // max integral contribution, % output
constexpr double TEMP_FILTER_TAU = 0.75;  // s, temperature filter for the D term
constexpr double RATE_FILTER_TAU = 0.50;  // s, rate filter for the D term

// =====================================================
// HEATER DRIVE (hardware timer, pulse-density modulation)
// =====================================================
constexpr uint32_t TICKS_PER_CYCLE  = 20;                         // timer ticks per mains cycle
constexpr uint32_t TICK_HZ          = MAINS_HZ * TICKS_PER_CYCLE; // 1000 Hz at 50 Hz mains
// The MOC3041 can only fire in a short window just after the zero-crossing.
// Ending every ON run that much early makes each ON cycle give exactly one
// heater pulse, whatever the (unsynchronised) phase of the timer.
constexpr uint32_t GUARD_TICKS      = 2;                          // ≈ 2 ms
constexpr uint32_t HEATER_KEEPALIVE_TICKS = TICK_HZ / 2;          // heater off if loop() stalls 0.5 s

#if TC_IN_SERIES_WITH_HEATER
constexpr uint32_t CYCLES_PER_WINDOW = MEASURE_PERIOD_MS * MAINS_HZ / 1000;
constexpr uint32_t ACTIVE_CYCLES     = (MEASURE_PERIOD_MS - TC_MEASURE_GAP_MS) * MAINS_HZ / 1000;
constexpr uint32_t MEASURE_AT_CYCLE  = CYCLES_PER_WINDOW - 3;     // read ~60 ms before the gap ends
#else
constexpr uint32_t CYCLES_PER_WINDOW = 1;
constexpr uint32_t ACTIVE_CYCLES     = 1;
#endif
constexpr double MAX_OUTPUT_PCT = 100.0 * ACTIVE_CYCLES / CYCLES_PER_WINDOW;
static_assert(RUNAWAY_OUTPUT_PCT < MAX_OUTPUT_PCT, "Runaway threshold must be reachable");

hw_timer_t       *heaterTimer     = nullptr;
volatile bool     heaterEnable    = false;  // set by loop(); false = heater off
volatile uint16_t heaterLevelPm   = 0;      // 0..1000 ‰ of full power
volatile uint32_t heaterKeepAlive = 0;      // refreshed by loop(), counted down by the ISR
volatile bool     heaterPinState  = false;
volatile bool     measureRequest  = false;  // series mode: "read the sensor now"

// =====================================================
// STATE
// =====================================================
Preferences preferences;

enum PowerState : uint8_t { POWER_ACTIVE, POWER_STANDBY, POWER_SLEEP_OFF };
enum LatchedFault : uint8_t { FAULT_NONE, FAULT_OVERTEMP, FAULT_RUNAWAY };
enum SensorError : uint8_t { SENSOR_OK, SENSOR_OPEN, SENSOR_FAULT, SENSOR_NO_CHIP, SENSOR_RANGE };

// Setpoint / power state
int        setpoint        = 0;
int        activeSetpoint  = 0;     // setpoint to return to after standby / sleep
PowerState powerState      = POWER_ACTIVE;
unsigned long lastActivityTime = 0;

bool          setpointDirty      = false;
unsigned long lastSetpointChange = 0;

// Sensor
float       temperature      = NAN;    // last good reading (°C)
float       cjTemperature    = NAN;    // cold-junction (board) temperature
bool        readingValid     = false;  // was the most recent reading good?
uint8_t     badReadingCount  = 0;
uint8_t     overtempCount    = 0;
SensorError sensorError      = SENSOR_OK;   // shown once BAD_READINGS_BEFORE_ERROR reached
LatchedFault latchedFault    = FAULT_NONE;

// PID
bool          pidInitialized       = false;
double        pidOutput            = 0;    // % of full power (0..MAX_OUTPUT_PCT)
double        integralTerm         = 0;    // stored as % output contribution
double        filteredTemperature  = NAN;
double        prevFilteredTemperature = NAN;
double        filteredRate         = 0;
unsigned long pidLastTime          = 0;
bool          tipReady             = false;

// Runaway monitor
bool          runawayArmed     = false;
unsigned long runawayStartTime = 0;
double        runawayStartTemp = 0;

// Autotune (relay method, Åström–Hägglund): the heater is switched between
// AT_OUTPUT_LOW and AT_OUTPUT_HIGH around the setpoint; the period Pu and
// amplitude a of the resulting oscillation give the ultimate gain
// Ku = 4·d / (π·a), with d = half the relay step.
enum AutotuneState : uint8_t { AT_IDLE, AT_RUNNING, AT_DONE, AT_FAILED };

constexpr double        AT_OUTPUT_HIGH     = MAX_OUTPUT_PCT;
constexpr double        AT_OUTPUT_LOW      = 0.0;
constexpr double        AT_HYSTERESIS      = 1.0;    // °C either side of the setpoint
constexpr uint8_t       AT_CYCLES_MEASURED = 3;      // averaged, after one discarded cycle
constexpr unsigned long AT_TIMEOUT_MS      = 10UL * 60UL * 1000UL;
constexpr double        AT_MAX_OVERSHOOT   = 40.0;   // °C above setpoint: abort
constexpr int           AT_MIN_SETPOINT    = 100;

// Suggested gains: Kp = p·Ku, Ki = i·Ku/Pu, Kd = d·Ku·Pu
// (Ziegler–Nichols family: the textbook "no overshoot", "some overshoot"
// and classic rules, named here by how strongly they react)
struct TuningRule { const char *name; double p, i, d; };
const TuningRule TUNING_RULES[] = {
  { "gentle",     0.20, 0.40, 0.0667 },
  { "medium",     0.33, 0.66, 0.11   },
  { "fast (Z-N)", 0.60, 1.20, 0.075  },
};
constexpr size_t TUNING_RULE_COUNT = sizeof(TUNING_RULES) / sizeof(TUNING_RULES[0]);

struct Autotune {
  AutotuneState state = AT_IDLE;
  char          message[64] = "";
  int           setpoint = 0;
  bool          heating = false;
  unsigned long startMs = 0;
  unsigned long lastSwitchMs = 0;
  uint8_t       switches = 0;      // heater-off switches so far
  uint8_t       cycles = 0;        // measured (not discarded) cycles
  double        peak = -1e9;
  double        trough = 1e9;
  double        periodSum = 0;
  double        ampSum = 0;
  double        ku = NAN;
  double        pu = NAN;
  double        amplitude = NAN;
};
Autotune at;

// Encoder (ISR)
volatile uint8_t encoderState       = 0;
volatile int     encoderAccumulator = 0;
bool             justWoke           = false;
unsigned long    lastEncoderActivity = 0;

// Button
int           buttonStable      = HIGH;
int           buttonLastRaw     = HIGH;
unsigned long buttonLastChange  = 0;
unsigned long buttonPressTime   = 0;
bool          longPressHandled  = false;

bool displayDirty = true;

// OLED overlay with the IP address after WiFi comes up
char          ipHeader[24] = "";
char          ipAddr[20]   = "";
char          ipFooter[32] = "";
unsigned long ipShowUntil  = 0;

// =====================================================
// EVENT LOG (serial + ring buffer for the web UI)
// =====================================================
constexpr size_t LOG_LINES    = 40;
constexpr size_t LOG_LINE_LEN = 96;
char     logLines[LOG_LINES][LOG_LINE_LEN];
uint32_t logCount = 0;   // total lines ever written

void logEvent(const char *fmt, ...) {
  char msg[LOG_LINE_LEN - 12];
  va_list args;
  va_start(args, fmt);
  vsnprintf(msg, sizeof(msg), fmt, args);
  va_end(args);

  char *line = logLines[logCount % LOG_LINES];
  snprintf(line, LOG_LINE_LEN, "[%6lus] %s", millis() / 1000, msg);
  logCount++;
#if DEBUG_SERIAL
  Serial.println(line);
#endif
}

// =====================================================
// HISTORY (web chart): one sample per second, last 10 minutes
// =====================================================
constexpr size_t HISTORY_LEN = 600;
struct HistorySample {
  int16_t temp10;   // °C × 10, INT16_MIN = no valid reading
  int16_t setpoint;
  uint8_t output;   // %
};
HistorySample history[HISTORY_LEN];
uint32_t      historyCount = 0;

void recordHistory() {
  HistorySample &s = history[historyCount % HISTORY_LEN];
  bool valid = sensorError == SENSOR_OK && latchedFault == FAULT_NONE && !isnan(temperature);
  s.temp10   = valid ? (int16_t)lroundf(temperature * 10.0f) : INT16_MIN;
  s.setpoint = (int16_t)setpoint;
  s.output   = (uint8_t)lround(constrain(pidOutput, 0.0, 100.0));
  historyCount++;
}

// =====================================================
// ENCODER QUADRATURE TABLE
// =====================================================
//     Clockwise:          00 → 01 → 11 → 10 → 00
//     Counter-clockwise:  00 → 10 → 11 → 01 → 00
// Invalid (double) transitions count as 0.
static const DRAM_ATTR int8_t transitionTable[4][4] = {
  // New:  00   01   10   11
  {         0,  -1,   1,   0 },   // Old = 00
  {         1,   0,   0,  -1 },   // Old = 01
  {        -1,   0,   0,   1 },   // Old = 10
  {         0,   1,  -1,   0 }    // Old = 11
};

void IRAM_ATTR encoderISR() {
  uint8_t newState = (digitalRead(ENCODER_A) << 1) | digitalRead(ENCODER_B);
  if (newState != encoderState) {
    encoderAccumulator += transitionTable[encoderState][newState];
    encoderState = newState;
  }
}

// =====================================================
// HEATER OUTPUT
// =====================================================
// Timer ISR, TICKS_PER_CYCLE times per mains cycle. Runs independently of
// loop(), so WiFi, the web server and the display cannot disturb the timing.
void ARDUINO_ISR_ATTR onHeaterTick() {
  static uint8_t  tick   = 0;
  static uint16_t cycle  = 0;    // cycle index within the measurement window
  static uint32_t acc    = 0;    // pulse-density accumulator
  static bool     curOn  = false;
  static bool     nextOn = false;

  uint32_t keepAlive = heaterKeepAlive;
  if (keepAlive > 0) heaterKeepAlive = keepAlive - 1;
  bool enabled = heaterEnable && heaterKeepAlive > 0;

  if (tick == 0) {
    curOn = enabled && nextOn;
    // Decide the NEXT cycle now, so an ON run can be ended GUARD_TICKS early
    uint16_t nextCycle = (cycle + 1) % CYCLES_PER_WINDOW;
    nextOn = false;
    if (!enabled) {
      acc = 0;
    } else if (nextCycle < ACTIVE_CYCLES) {
      acc += (uint32_t)heaterLevelPm * CYCLES_PER_WINDOW;
      if (acc >= 1000UL * ACTIVE_CYCLES) {
        acc -= 1000UL * ACTIVE_CYCLES;
        nextOn = true;
      }
    }
  }

  bool endRunEarly = !nextOn && tick >= TICKS_PER_CYCLE - GUARD_TICKS;
  bool on = enabled && curOn && !endRunEarly;
  if (on != heaterPinState) {
    heaterPinState = on;
    digitalWrite(OUTPUT_PIN, on ? HIGH : LOW);
  }

  if (++tick >= TICKS_PER_CYCLE) {
    tick = 0;
    if (++cycle >= CYCLES_PER_WINDOW) cycle = 0;
#if TC_IN_SERIES_WITH_HEATER
    if (cycle == MEASURE_AT_CYCLE) measureRequest = true;
#endif
  }
}

void forceHeaterOff() {
  heaterEnable = false;           // first: stops the ISR from switching back on
  heaterPinState = false;
  digitalWrite(OUTPUT_PIN, LOW);
}

void startHeaterTimer() {
  heaterTimer = timerBegin(1000000);                 // 1 MHz timer clock
  timerAttachInterrupt(heaterTimer, &onHeaterTick);
  timerAlarm(heaterTimer, 1000000 / TICK_HZ, true, 0);
}

// Called every loop(): hands the PID output to the ISR
void updateHeater() {
  bool allowed = latchedFault == FAULT_NONE && readingValid &&
                 setpoint > 0 && pidInitialized;
  heaterKeepAlive = HEATER_KEEPALIVE_TICKS;
  if (!allowed) {
    if (heaterEnable) forceHeaterOff();
    return;
  }
  heaterLevelPm = (uint16_t)lround(constrain(pidOutput, 0.0, 100.0) * 10.0);
  heaterEnable = true;
}

bool heaterActive() {
  return heaterEnable && pidOutput > 0;
}

// =====================================================
// SETUP
// =====================================================
void haltWithMessage(const char *line1, const char *line2, bool displayOk) {
  forceHeaterOff();
  logEvent("HALT: %s %s", line1, line2);
  if (displayOk) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(2);
    display.setCursor(0, 10);
    display.print(line1);
    display.setCursor(0, 34);
    display.print(line2);
    display.display();
  }
  while (true) {
    forceHeaterOff();
    delay(100);
  }
}

void loadPidGains() {
  double kp = preferences.getDouble("kp", KP_DEFAULT);
  double ki = preferences.getDouble("ki", KI_DEFAULT);
  double kd = preferences.getDouble("kd", KD_DEFAULT);
  if (isfinite(kp) && kp >= 0 && kp <= KP_MAX) Kp = kp;
  if (isfinite(ki) && ki >= 0 && ki <= KI_MAX) Ki = ki;
  if (isfinite(kd) && kd >= 0 && kd <= KD_MAX) Kd = kd;
  logEvent("PID gains: Kp=%.3f Ki=%.3f Kd=%.3f", Kp, Ki, Kd);
}

void setup() {
  // Heater OFF before anything else
  pinMode(OUTPUT_PIN, OUTPUT);
  forceHeaterOff();

#if DEBUG_SERIAL
  Serial.begin(115200);
  delay(500);
#endif
  logEvent("System starting");

  // OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    haltWithMessage("OLED", "failed", false);
  }

  // Encoder
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  encoderState = (digitalRead(ENCODER_A) << 1) | digitalRead(ENCODER_B);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), encoderISR, CHANGE);

  // Button (ignore a button that is already held at power-up)
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  buttonStable = buttonLastRaw = digitalRead(BUTTON_PIN);
  longPressHandled = (buttonStable == LOW);

  // MAX31856. begin() cannot detect a missing chip (software SPI always
  // "succeeds"), so verify by reading the configuration back.
  thermocouple.begin();
  thermocouple.setThermocoupleType(TC_TYPE);
  thermocouple.setNoiseFilter(MAX31856_NOISE_FILTER_50HZ);  // before continuous mode
  thermocouple.setConversionMode(MAX31856_CONTINUOUS);
  if (thermocouple.getThermocoupleType() != TC_TYPE) {
    haltWithMessage("MAX31856", "not found", true);
  }

  // Saved settings (validated)
  preferences.begin("settings", false);
  int saved = preferences.getInt("setpoint", 0);
  saved = constrain(saved, SETPOINT_MIN, SETPOINT_MAX);
  logEvent("Loaded setpoint: %d C", saved);
#if HEAT_ON_POWER_UP
  setpoint = saved;
#else
  // Power up OFF; the first input restores the saved setpoint
  activeSetpoint = saved;
  setpoint = 0;
  if (saved > 0) powerState = POWER_SLEEP_OFF;
#endif
  loadPidGains();

  lastActivityTime = millis();

  showDisplay();

  startHeaterTimer();
#if ENABLE_WIFI
  setupWifi();
#else
  logEvent("No secrets.h: WiFi disabled");
#endif

  // Reset the chip if loop() ever stops running (heater stuck ON otherwise)
  enableLoopWDT();
  logEvent("System ready");
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop() {
  unsigned long now = millis();

  handleEncoder(now);
  handleButton(now);
  handlePowerTimeouts(now);

  if (setpointDirty && (now - lastSetpointChange >= SAVE_DELAY_MS)) {
    saveSetpoint();
    setpointDirty = false;
  }

  if (sampleDue(now)) {
    readTemperature(now);
    updateControl(now);
    displayDirty = true;
  }

  updateHeater();

  static unsigned long lastHistory = 0;
  if (now - lastHistory >= HISTORY_PERIOD_MS) {
    lastHistory = now;
    recordHistory();
  }

#if ENABLE_WIFI
  handleWifi(now);
#endif

  if (displayDirty) {
    displayDirty = false;
    showDisplay();
  }
}

bool sampleDue(unsigned long now) {
#if TC_IN_SERIES_WITH_HEATER
  // Requested by the heater ISR near the end of the forced-off gap
  (void)now;
  if (measureRequest) {
    measureRequest = false;
    return true;
  }
  return false;
#else
  static unsigned long lastSample = 0;
  if (now - lastSample >= SENSOR_PERIOD_MS) {
    lastSample = now;
    return true;
  }
  return false;
#endif
}

// =====================================================
// SETPOINT / POWER STATE
// =====================================================
void saveSetpoint() {
  int value = (powerState == POWER_ACTIVE) ? setpoint : activeSetpoint;
  preferences.putInt("setpoint", value);
  logEvent("Saved setpoint: %d C", value);
}

void applySetpoint(int newSetpoint, const char *source) {
  newSetpoint = constrain(newSetpoint, SETPOINT_MIN, SETPOINT_MAX);
  if (newSetpoint != setpoint) {
    autotuneAbort("setpoint changed");
    setpoint = newSetpoint;
    setpointDirty = true;
    lastSetpointChange = millis();
    logEvent("Setpoint %d C (%s)", setpoint, source);
  }
  displayDirty = true;
}

// Returns true if the station was asleep (the input should only wake it)
bool registerActivity() {
  lastActivityTime = millis();
  if (powerState != POWER_ACTIVE) {
    setpoint = activeSetpoint;
    powerState = POWER_ACTIVE;
    logEvent("Waking -> setpoint %d C", setpoint);
    displayDirty = true;
    return true;
  }
  return false;
}

void handlePowerTimeouts(unsigned long now) {
  unsigned long idle = now - lastActivityTime;

  if (powerState == POWER_ACTIVE && setpoint > 0 && idle >= SLEEP_TIMEOUT_MS) {
    activeSetpoint = setpoint;
    setpoint = min(setpoint, STANDBY_TEMPERATURE);
    powerState = POWER_STANDBY;
    displayDirty = true;
    logEvent("Entering standby (%d C)", setpoint);
  }

  if (powerState == POWER_STANDBY && idle >= SLEEP_TIMEOUT_MS + AUTO_OFF_TIMEOUT_MS) {
    setpoint = 0;
    powerState = POWER_SLEEP_OFF;
    displayDirty = true;
    logEvent("Standby timeout -> heater OFF");
  }
}

// Heater OFF. Only a physical long press may clear a latched fault.
void turnOff(bool clearFault, const char *source) {
  autotuneAbort("heater switched off");
  registerActivity();
  powerState = POWER_ACTIVE;
  if (clearFault && latchedFault != FAULT_NONE) {
    logEvent("Fault cleared (%s)", source);
    latchedFault = FAULT_NONE;
    overtempCount = 0;
  }
  setpoint = 0;
  setpointDirty = true;
  lastSetpointChange = millis();
  resetPid();
  displayDirty = true;
  logEvent("Heater OFF (%s)", source);
}

// =====================================================
// ENCODER
// =====================================================
void handleEncoder(unsigned long now) {
  // After a wake, the knob must be still for WAKE_SETTLE_MS before turns
  // change the setpoint again
  if (justWoke && (now - lastEncoderActivity >= WAKE_SETTLE_MS)) {
    justWoke = false;
  }

  noInterrupts();
  int steps = encoderAccumulator / 4;   // 4 transitions per detent
  encoderAccumulator -= steps * 4;
  interrupts();

  if (steps == 0) return;

  lastEncoderActivity = now;
  if (registerActivity()) justWoke = true;
  if (justWoke || latchedFault != FAULT_NONE) {
    displayDirty = true;
    return;
  }
  applySetpoint(setpoint + steps * SETPOINT_STEP_ENCODER, "encoder");
}

// =====================================================
// BUTTON (debounced)
// =====================================================
void onShortPress() {
  if (registerActivity()) return;            // wake only
  if (latchedFault != FAULT_NONE) return;    // only a long press clears a fault
  applySetpoint(setpoint + SETPOINT_STEP_BUTTON, "button");
}

void handleButton(unsigned long now) {
  int raw = digitalRead(BUTTON_PIN);
  if (raw != buttonLastRaw) {
    buttonLastRaw = raw;
    buttonLastChange = now;
  }

  if ((now - buttonLastChange >= BUTTON_DEBOUNCE_MS) && raw != buttonStable) {
    buttonStable = raw;
    if (buttonStable == LOW) {               // pressed
      buttonPressTime = now;
      longPressHandled = false;
    } else if (!longPressHandled) {          // released before long-press time
      onShortPress();
    }
  }

  if (buttonStable == LOW && !longPressHandled &&
      (now - buttonPressTime >= LONG_PRESS_MS)) {
    longPressHandled = true;
    turnOff(true, "long press");
  }
}

// =====================================================
// SENSOR
// =====================================================
const char *latchedFaultText(LatchedFault f) {
  return f == FAULT_OVERTEMP ? "OVERTEMP" : f == FAULT_RUNAWAY ? "NO HEAT RISE" : "";
}

const char *sensorErrorText(SensorError e) {
  switch (e) {
    case SENSOR_OK:      return "";
    case SENSOR_OPEN:    return "OPEN";
    case SENSOR_NO_CHIP: return "NOCHIP";
    case SENSOR_RANGE:   return "RANGE";
    default:             return "ERROR";
  }
}

void latchFault(LatchedFault f) {
  forceHeaterOff();
  autotuneAbort(latchedFaultText(f));
  latchedFault = f;
  resetPid();
  displayDirty = true;
  logEvent("!!! FAULT LATCHED: %s !!!", latchedFaultText(f));
}

void readTemperature(unsigned long now) {
  uint8_t fault      = thermocouple.readFault();
  float   measured   = thermocouple.readThermocoupleTemperature();
  float   cj         = thermocouple.readCJTemperature();
  bool    chipOk     = thermocouple.getThermocoupleType() == TC_TYPE;

  SensorError reason = SENSOR_OK;
  if (!chipOk)                                  reason = SENSOR_NO_CHIP;
  else if (fault & MAX31856_FAULT_OPEN)         reason = SENSOR_OPEN;
  else if (fault != 0)                          reason = SENSOR_FAULT;
  else if (!isfinite(measured) || measured < MIN_VALID_TEMPERATURE ||
           measured > MAX_SAFE_TEMPERATURE)     reason = SENSOR_RANGE;

  // Over-temperature: heater off now, latch after confirmation
  if (chipOk && fault == 0 && isfinite(measured) && measured > MAX_SAFE_TEMPERATURE) {
    if (++overtempCount >= OVERTEMP_READINGS_TO_LATCH && latchedFault == FAULT_NONE) {
      temperature = measured;
      latchFault(FAULT_OVERTEMP);
    }
  } else {
    overtempCount = 0;
  }

  if (reason != SENSOR_OK) {
    readingValid = false;
    forceHeaterOff();
    if (badReadingCount < 255) badReadingCount++;
    if (badReadingCount == 1 || badReadingCount == BAD_READINGS_BEFORE_ERROR) {
      logEvent("Bad reading #%u: %s, fault 0x%02X, T=%.1f",
               (unsigned)badReadingCount, sensorErrorText(reason), (unsigned)fault, measured);
    }
    if (badReadingCount >= BAD_READINGS_BEFORE_ERROR) {
      autotuneAbort("sensor error");
      sensorError = reason;
      resetPid();
    }
    return;
  }

  if (sensorError != SENSOR_OK) logEvent("Sensor OK again");
  readingValid    = true;
  badReadingCount = 0;
  sensorError     = SENSOR_OK;
  temperature     = measured;
  cjTemperature   = cj;

#if DEBUG_SERIAL
  static unsigned long lastTrace = 0;
  if (now - lastTrace >= SERIAL_LOG_PERIOD_MS) {
    lastTrace = now;
    Serial.printf("T: %.1f C  Set: %d C  CJ: %.1f C  Out: %.1f%%\n",
                  temperature, setpoint, cjTemperature, pidOutput);
  }
#else
  (void)now;
#endif
}

// =====================================================
// PID CONTROL
// =====================================================
void resetPid() {
  pidInitialized = false;
  pidOutput = 0;
  integralTerm = 0;
  filteredTemperature = NAN;
  prevFilteredTemperature = NAN;
  filteredRate = 0;
  tipReady = false;
  runawayArmed = false;
}

void updateControl(unsigned long now) {
  if (latchedFault != FAULT_NONE || !readingValid || setpoint == 0) {
    // Keep the PID state through a short run of bad readings; readTemperature()
    // resets it once the error is confirmed.
    if (latchedFault != FAULT_NONE || setpoint == 0) {
      autotuneAbort(setpoint == 0 ? "heater switched off" : "fault");
      resetPid();
    }
    tipReady = false;
    return;
  }

  double error = (double)setpoint - temperature;

  if (autotuneRunning()) {
    autotuneStep(now, error);
    return;
  }

  if (!pidInitialized) {
    pidInitialized = true;
    pidLastTime = now;
    filteredTemperature = temperature;
    prevFilteredTemperature = temperature;
    filteredRate = 0;
    integralTerm = 0;
    pidOutput = constrain(Kp * error, 0.0, MAX_OUTPUT_PCT);
    tipReady = false;
    return;
  }

  double dt = (now - pidLastTime) / 1000.0;
  if (dt <= 0) return;
  pidLastTime = now;

  // Proportional
  double P = Kp * error;

  // Derivative on the filtered measurement (no kick on setpoint changes)
  double alphaT = dt / (TEMP_FILTER_TAU + dt);
  filteredTemperature += alphaT * (temperature - filteredTemperature);
  double rate = (filteredTemperature - prevFilteredTemperature) / dt;
  prevFilteredTemperature = filteredTemperature;
  double alphaD = dt / (RATE_FILTER_TAU + dt);
  filteredRate += alphaD * (rate - filteredRate);
  double D = -Kd * filteredRate;

  // Integral with conditional integration (anti-windup): only accept the new
  // integral if it does not drive the output further into saturation.
  double candidate = constrain(integralTerm + Ki * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  double unclamped = P + candidate + D;
  bool pushesHigh = unclamped > MAX_OUTPUT_PCT && error > 0;
  bool pushesLow  = unclamped < 0 && error < 0;
  if (!pushesHigh && !pushesLow) {
    integralTerm = candidate;
  }

  pidOutput = constrain(P + integralTerm + D, 0.0, MAX_OUTPUT_PCT);

  tipReady = fabs(error) <= READY_BAND && pidOutput < READY_MAX_OUTPUT;

  checkRunaway(now, error);
}

void checkRunaway(unsigned long now, double error) {
  if (pidOutput < RUNAWAY_OUTPUT_PCT || error < RUNAWAY_MIN_ERROR) {
    runawayArmed = false;
    return;
  }
  if (!runawayArmed) {
    runawayArmed = true;
    runawayStartTime = now;
    runawayStartTemp = temperature;
  } else if (temperature - runawayStartTemp >= RUNAWAY_MIN_RISE) {
    // Heating as expected: restart the observation period
    runawayStartTime = now;
    runawayStartTemp = temperature;
  } else if (now - runawayStartTime >= RUNAWAY_TIME_MS) {
    latchFault(FAULT_RUNAWAY);
  }
}

// =====================================================
// AUTOTUNE
// =====================================================
bool autotuneRunning() {
  return at.state == AT_RUNNING;
}

const char *autotuneStateText() {
  switch (at.state) {
    case AT_RUNNING: return "running";
    case AT_DONE:    return "done";
    case AT_FAILED:  return "failed";
    default:         return "idle";
  }
}

void autotuneFinish(AutotuneState s, const char *msg) {
  at.state = s;
  snprintf(at.message, sizeof(at.message), "%s", msg);
  resetPid();                 // the PID restarts cleanly at the setpoint
  displayDirty = true;
  logEvent("Autotune %s: %s", s == AT_DONE ? "done" : "stopped", msg);
}

void autotuneAbort(const char *reason) {
  if (autotuneRunning()) autotuneFinish(AT_FAILED, reason);
}

// nullptr = can start, otherwise the reason it cannot
const char *autotuneStartError() {
  if (autotuneRunning())                         return "Autotune is already running";
  if (latchedFault != FAULT_NONE)                return "A fault is latched";
  if (sensorError != SENSOR_OK || !readingValid) return "No valid temperature reading";
  if (powerState != POWER_ACTIVE)                return "The station is in standby";
  if (setpoint < AT_MIN_SETPOINT)                return "Set a setpoint of at least 100 C first";
  return nullptr;
}

void autotuneStart() {
  at = Autotune();
  at.state    = AT_RUNNING;
  at.setpoint = setpoint;
  at.startMs  = millis();
  at.heating  = temperature < setpoint;
  snprintf(at.message, sizeof(at.message), "running");
  resetPid();
  displayDirty = true;
  logEvent("Autotune started at %d C", setpoint);
}

// Called instead of the PID on every sensor reading while tuning
void autotuneStep(unsigned long now, double error) {
  lastActivityTime = now;     // keep the station awake while tuning
  pidInitialized = true;      // lets updateHeater() drive the relay output
  tipReady = false;

  double t  = temperature;
  double sp = at.setpoint;

  if (now - at.startMs >= AT_TIMEOUT_MS) {
    autotuneFinish(AT_FAILED, "timeout: no stable oscillation");
    return;
  }
  if (t > sp + AT_MAX_OVERSHOOT) {
    autotuneFinish(AT_FAILED, "overshoot too large");
    return;
  }

  if (t > at.peak)   at.peak = t;
  if (t < at.trough) at.trough = t;

  if (at.heating && t > sp + AT_HYSTERESIS) {
    // Heater-off switch: one full cycle runs from here to the next one
    at.heating = false;
    if (at.switches >= 2) {   // the first cycle is a start-up transient
      at.periodSum += (now - at.lastSwitchMs) / 1000.0;
      at.ampSum    += (at.peak - at.trough) / 2.0;
      at.cycles++;
    }
    at.switches++;
    at.lastSwitchMs = now;
    at.peak = t;
    at.trough = t;

    if (at.cycles >= AT_CYCLES_MEASURED) {
      at.pu        = at.periodSum / at.cycles;
      at.amplitude = at.ampSum / at.cycles;
      if (!(at.amplitude > 0.2) || at.pu < 1.0) {
        autotuneFinish(AT_FAILED, "oscillation too small to measure");
        return;
      }
      double d = (AT_OUTPUT_HIGH - AT_OUTPUT_LOW) / 2.0;
      at.ku = 4.0 * d / (M_PI * at.amplitude);
      char msg[64];
      snprintf(msg, sizeof(msg), "Ku=%.2f Pu=%.1fs amplitude=%.1fC", at.ku, at.pu, at.amplitude);
      autotuneFinish(AT_DONE, msg);
      return;
    }
  } else if (!at.heating && t < sp - AT_HYSTERESIS) {
    at.heating = true;
  }

  pidOutput = at.heating ? AT_OUTPUT_HIGH : AT_OUTPUT_LOW;
  checkRunaway(now, error);
}

void setPidGains(double kp, double ki, double kd) {
  Kp = kp;
  Ki = ki;   // integral is stored as % output, so changing Ki causes no jump
  Kd = kd;
  preferences.putDouble("kp", Kp);
  preferences.putDouble("ki", Ki);
  preferences.putDouble("kd", Kd);
  logEvent("PID gains set: Kp=%.3f Ki=%.3f Kd=%.3f", Kp, Ki, Kd);
}

// =====================================================
// WIFI + WEB INTERFACE
// =====================================================
#if ENABLE_WIFI
static_assert(sizeof(AP_PASSWORD) >= 9, "AP_PASSWORD must be at least 8 characters");

constexpr unsigned long WIFI_CONNECT_TIMEOUT_MS = 20000;  // then fall back to access point
constexpr unsigned long IP_SHOW_MS              = 10000;

WebServer server(80);
bool          wifiWasConnected = false;
bool          wifiEverConnected = false;
bool          wifiApMode       = false;
bool          mdnsStarted      = false;
unsigned long wifiStartTime    = 0;

bool checkAuth() {
  if (!server.authenticate(WEB_USER, WEB_PASSWORD)) {
    server.requestAuthentication(BASIC_AUTH, "ST-801");
    return false;
  }
  return true;
}

void appendNumber(String &out, double v, int digits) {
  if (isfinite(v)) out += String(v, digits);
  else             out += "null";
}

void appendJsonString(String &out, const char *s) {
  out += '"';
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') { out += '\\'; out += *s; }
    else if ((uint8_t)*s >= 0x20) out += *s;
  }
  out += '"';
}

const char *powerStateText() {
  if (autotuneRunning()) return "autotune";
  if (setpoint == 0 && powerState == POWER_ACTIVE) return "heater off";
  switch (powerState) {
    case POWER_STANDBY:   return "standby";
    case POWER_SLEEP_OFF: return "sleep (off)";
    default:              return "active";
  }
}

void handleRoot() {
  if (!checkAuth()) return;
  server.send(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  if (!checkAuth()) return;
  String fault;
  if (latchedFault != FAULT_NONE)   fault = String("FAULT: ") + latchedFaultText(latchedFault);
  else if (sensorError != SENSOR_OK) fault = String("SENSOR: ") + sensorErrorText(sensorError);

  bool tValid = sensorError == SENSOR_OK && latchedFault == FAULT_NONE;
  String out;
  out.reserve(900);
  out += "{\"t\":";      appendNumber(out, tValid ? temperature : NAN, 1);
  out += ",\"sp\":";     out += setpoint;
  out += ",\"asp\":";    out += (powerState == POWER_ACTIVE ? setpoint : activeSetpoint);
  out += ",\"out\":";    appendNumber(out, pidOutput, 1);
  out += ",\"cj\":";     appendNumber(out, cjTemperature, 1);
  out += ",\"ready\":";  out += tipReady ? "true" : "false";
  out += ",\"heating\":"; out += heaterActive() ? "true" : "false";
  out += ",\"state\":";  appendJsonString(out, powerStateText());
  out += ",\"fault\":";  appendJsonString(out, fault.c_str());
  out += ",\"kp\":";     appendNumber(out, Kp, 3);
  out += ",\"ki\":";     appendNumber(out, Ki, 3);
  out += ",\"kd\":";     appendNumber(out, Kd, 3);
  out += ",\"max\":";    out += SETPOINT_MAX;
  out += ",\"rssi\":";   out += wifiApMode ? 0 : WiFi.RSSI();
  out += ",\"up\":";     out += millis() / 1000;

  // Autotune
  out += ",\"at\":{\"state\":"; appendJsonString(out, autotuneStateText());
  out += ",\"msg\":";    appendJsonString(out, at.message);
  out += ",\"sp\":";     out += at.setpoint;
  out += ",\"cycles\":"; out += at.cycles;
  out += ",\"need\":";   out += AT_CYCLES_MEASURED;
  out += ",\"el\":";     out += autotuneRunning() ? (millis() - at.startMs) / 1000 : 0;
  if (at.state == AT_DONE) {
    out += ",\"ku\":";   appendNumber(out, at.ku, 3);
    out += ",\"pu\":";   appendNumber(out, at.pu, 2);
    out += ",\"amp\":";  appendNumber(out, at.amplitude, 2);
    out += ",\"rules\":[";
    for (size_t i = 0; i < TUNING_RULE_COUNT; i++) {
      const TuningRule &r = TUNING_RULES[i];
      if (i) out += ',';
      out += "{\"name\":"; appendJsonString(out, r.name);
      out += ",\"kp\":";   appendNumber(out, min(r.p * at.ku, KP_MAX), 3);
      out += ",\"ki\":";   appendNumber(out, min(r.i * at.ku / at.pu, KI_MAX), 4);
      out += ",\"kd\":";   appendNumber(out, min(r.d * at.ku * at.pu, KD_MAX), 2);
      out += '}';
    }
    out += ']';
  }
  out += "}}";
  server.send(200, "application/json", out);
}

// Returns the first sequence number to send, given what the client already has
uint32_t firstToSend(uint32_t since, uint32_t count, uint32_t capacity, bool &reset) {
  uint32_t oldest = count > capacity ? count - capacity : 0;
  reset = since > count;              // station rebooted: client must start over
  if (reset || since < oldest) return oldest;
  return since;
}

void handleHistory() {
  if (!checkAuth()) return;
  bool reset;
  uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
  uint32_t start = firstToSend(since, historyCount, HISTORY_LEN, reset);

  String out;
  out.reserve(64 + (historyCount - start) * 16);
  out += "{\"reset\":"; out += reset ? "true" : "false";
  out += ",\"next\":";  out += historyCount;
  out += ",\"s\":[";
  for (uint32_t i = start; i < historyCount; i++) {
    const HistorySample &s = history[i % HISTORY_LEN];
    if (i != start) out += ',';
    out += '[';
    if (s.temp10 == INT16_MIN) out += "null";
    else                       out += String(s.temp10 / 10.0, 1);
    out += ',';  out += s.setpoint;
    out += ',';  out += s.output;
    out += ']';
  }
  out += "]}";
  server.send(200, "application/json", out);
}

void handleLog() {
  if (!checkAuth()) return;
  bool reset;
  uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
  uint32_t start = firstToSend(since, logCount, LOG_LINES, reset);

  String out;
  out.reserve(64 + (logCount - start) * LOG_LINE_LEN);
  out += "{\"reset\":"; out += reset ? "true" : "false";
  out += ",\"next\":";  out += logCount;
  out += ",\"l\":[";
  for (uint32_t i = start; i < logCount; i++) {
    if (i != start) out += ',';
    appendJsonString(out, logLines[i % LOG_LINES]);
  }
  out += "]}";
  server.send(200, "application/json", out);
}

void handleSetpoint() {
  if (!checkAuth()) return;
  if (!server.hasArg("sp")) { server.send(400, "text/plain", "Missing sp"); return; }
  long sp = server.arg("sp").toInt();
  if (sp < SETPOINT_MIN || sp > SETPOINT_MAX) {
    server.send(400, "text/plain", String("Setpoint must be ") + SETPOINT_MIN + ".." + SETPOINT_MAX);
    return;
  }
  if (latchedFault != FAULT_NONE) {
    server.send(409, "text/plain", "Fault latched: clear it with a long press on the station");
    return;
  }
  registerActivity();
  applySetpoint((int)sp, "web");
  server.send(200, "text/plain", "OK");
}

void handleOff() {
  if (!checkAuth()) return;
  turnOff(false, "web");
  server.send(200, "text/plain", "OK");
}

bool parseGain(const char *name, double maxValue, double &value) {
  if (!server.hasArg(name)) return false;
  String s = server.arg(name);
  s.trim();
  if (s.length() == 0) return false;
  value = s.toDouble();
  return isfinite(value) && value >= 0 && value <= maxValue;
}

void handlePid() {
  if (!checkAuth()) return;
  double kp, ki, kd;
  if (!parseGain("kp", KP_MAX, kp) || !parseGain("ki", KI_MAX, ki) || !parseGain("kd", KD_MAX, kd)) {
    server.send(400, "text/plain",
                String("Gains must be numbers: Kp 0..") + KP_MAX + ", Ki 0.." + KI_MAX + ", Kd 0.." + KD_MAX);
    return;
  }
  setPidGains(kp, ki, kd);
  server.send(200, "text/plain", "OK");
}

void handleAutotuneStart() {
  if (!checkAuth()) return;
  const char *err = autotuneStartError();
  if (err) { server.send(409, "text/plain", err); return; }
  autotuneStart();
  server.send(200, "text/plain", "OK");
}

void handleAutotuneCancel() {
  if (!checkAuth()) return;
  autotuneAbort("cancelled from web");
  server.send(200, "text/plain", "OK");
}

void setupWifi() {
  WiFi.setHostname(HOSTNAME);
  if (strlen(WIFI_SSID) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    logEvent("WiFi: connecting to '%s'", WIFI_SSID);
  }
  wifiStartTime = millis();

  server.on("/",             HTTP_GET,  handleRoot);
  server.on("/api/status",   HTTP_GET,  handleStatus);
  server.on("/api/history",  HTTP_GET,  handleHistory);
  server.on("/api/log",      HTTP_GET,  handleLog);
  server.on("/api/setpoint", HTTP_POST, handleSetpoint);
  server.on("/api/off",      HTTP_POST, handleOff);
  server.on("/api/pid",      HTTP_POST, handlePid);
  server.on("/api/autotune/start",  HTTP_POST, handleAutotuneStart);
  server.on("/api/autotune/cancel", HTTP_POST, handleAutotuneCancel);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
}

void showIp(const char *header, IPAddress ip, const char *footer) {
  snprintf(ipHeader, sizeof(ipHeader), "%s", header);
  snprintf(ipAddr,   sizeof(ipAddr),   "%s", ip.toString().c_str());
  snprintf(ipFooter, sizeof(ipFooter), "%s", footer);
  ipShowUntil = millis() + IP_SHOW_MS;
  displayDirty = true;
}

void handleWifi(unsigned long now) {
  if (!wifiApMode) {
    bool connected = WiFi.status() == WL_CONNECTED;
    if (connected && !wifiWasConnected) {
      logEvent("WiFi connected: http://%s  (http://%s.local)",
               WiFi.localIP().toString().c_str(), HOSTNAME);
      if (!wifiEverConnected) {   // full-screen IP only on the first connection
        showIp("WiFi connected", WiFi.localIP(), "http://" HOSTNAME ".local");
      }
      wifiEverConnected = true;
      if (!mdnsStarted && MDNS.begin(HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
        mdnsStarted = true;
      }
    } else if (!connected && wifiWasConnected) {
      logEvent("WiFi connection lost, reconnecting");
    }
    wifiWasConnected = connected;

    // Never connected: fall back to an own access point (until next reboot)
    if (!connected && !wifiEverConnected &&
        now - wifiStartTime >= (strlen(WIFI_SSID) > 0 ? WIFI_CONNECT_TIMEOUT_MS : 0)) {
      WiFi.disconnect(true);
      WiFi.mode(WIFI_AP);
      WiFi.softAP(HOSTNAME, AP_PASSWORD);
      wifiApMode = true;
      logEvent("WiFi access point '%s' started: http://%s",
               HOSTNAME, WiFi.softAPIP().toString().c_str());
      showIp("WiFi access point", WiFi.softAPIP(), "network: " HOSTNAME);
    }
  }

  server.handleClient();
}
#endif

// =====================================================
// OLED DISPLAY
// =====================================================
void printCentered(const char *text, uint8_t size, int16_t y) {
  int16_t x1, y1;
  uint16_t w, h;
  display.setTextSize(size);
  display.getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
  display.setCursor(max(0, (SCREEN_WIDTH - (int)w) / 2), y);
  display.print(text);
}

void printRightAligned(const char *text, uint8_t size, int16_t y) {
  int16_t x1, y1;
  uint16_t w, h;
  display.setTextSize(size);
  display.getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
  display.setCursor(SCREEN_WIDTH - w, y);
  display.print(text);
}

// Full-screen WiFi info: header, IP address in large text, footer
void showIpScreen() {
  printCentered(ipHeader, 1, 8);
  // Size 2 fits 10 characters per line: split longer addresses after the
  // second dot, e.g. "192.168." / "178.123"
  if (strlen(ipAddr) <= 10) {
    printCentered(ipAddr, 2, 25);
  } else {
    char first[12] = "", *second = ipAddr;
    int dots = 0;
    for (char *p = ipAddr; *p; p++) {
      if (*p == '.' && ++dots == 2) {
        size_t n = min((size_t)(p - ipAddr + 1), sizeof(first) - 1);
        memcpy(first, ipAddr, n);
        first[n] = '\0';
        second = p + 1;
        break;
      }
    }
    printCentered(first, 2, 19);
    printCentered(second, 2, 37);
  }
  printCentered(ipFooter, 1, 56);
  display.display();
}

void showDisplay() {
  char buf[24];
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // ---- Heater demand bar (y 0..4) ----
  display.drawRect(0, 0, SCREEN_WIDTH, 5, SSD1306_WHITE);
  int fillW = (int)lround((SCREEN_WIDTH - 2) * constrain(pidOutput, 0.0, 100.0) / 100.0);
  if (fillW > 0) display.fillRect(1, 1, fillW, 3, SSD1306_WHITE);

  // ---- Latched fault: takes over the whole screen ----
  if (latchedFault != FAULT_NONE) {
    printCentered("FAULT", 3, 11);
    if (latchedFault == FAULT_OVERTEMP) {
      snprintf(buf, sizeof(buf), "OVERTEMP >%.0fC", MAX_SAFE_TEMPERATURE);
    } else {
      snprintf(buf, sizeof(buf), "%s", latchedFaultText(latchedFault));
    }
    printCentered(buf, 1, 36);
    printCentered("hold:reset", 2, 46);
    display.display();
    return;
  }

  // ---- WiFi screen for a few seconds after WiFi comes up ----
  if (ipAddr[0] && (long)(ipShowUntil - millis()) > 0) {
    showIpScreen();
    return;
  }

  // ---- Cold-junction temperature (top right, small) ----
  if (powerState == POWER_ACTIVE && sensorError == SENSOR_OK && !isnan(cjTemperature)) {
    snprintf(buf, sizeof(buf), "%.0fC", cjTemperature);
    printRightAligned(buf, 1, 7);
  }

  // ---- Main area (y 11..42) ----
  if (sensorError != SENSOR_OK) {
    printCentered(sensorErrorText(sensorError), 3, 15);
  } else if (powerState == POWER_STANDBY) {
    printCentered("ZZZ", 4, 11);
  } else if (powerState == POWER_SLEEP_OFF) {
    printCentered("OFF", 4, 11);
  } else if (isnan(temperature)) {
    printCentered("---", 4, 11);
  } else {
    snprintf(buf, sizeof(buf), "%.0f", temperature);
    int16_t x1, y1;
    uint16_t w, h;
    display.setTextSize(4);
    display.getTextBounds(buf, 0, 0, &x1, &y1, &w, &h);
    int x = max(0, (SCREEN_WIDTH - (int)w - 20) / 2);   // 20 px for "°C"
    const int y = 11;
    display.setCursor(x, y);
    display.print(buf);
    display.drawCircle(x + w + 4, y + 3, 2, SSD1306_WHITE);  // degree symbol
    display.setTextSize(2);
    display.setCursor(x + w + 10, y + 8);
    display.print("C");
  }

  // ---- Bottom row (y 45..60) ----
  display.setTextSize(2);
  display.setCursor(1, 45);
  if (powerState == POWER_STANDBY) {
    snprintf(buf, sizeof(buf), "STBY %d", activeSetpoint);
  } else if (powerState == POWER_SLEEP_OFF) {
    snprintf(buf, sizeof(buf), "wake:%d", activeSetpoint);
  } else {
    snprintf(buf, sizeof(buf), "set:%d", setpoint);   // max "set:480" -> x 1..85
  }
  display.print(buf);

  // Right column (x 88..127)
  if (powerState == POWER_ACTIVE) {
    if (autotuneRunning()) {
      display.setTextSize(1);
      display.setCursor(92, 45);
      display.print("TUNE");
      snprintf(buf, sizeof(buf), "%u/%u", (unsigned)at.cycles, (unsigned)AT_CYCLES_MEASURED);
      printRightAligned(buf, 1, 55);
    } else if (tipReady) {
      display.setTextSize(1);
      display.setCursor(92, 45);
      display.print("RDY");
    }
    if (heaterActive()) {
      display.fillCircle(123, 48, 3, SSD1306_WHITE);   // heating
    }

    unsigned long idleMs = millis() - lastActivityTime;
    if (!autotuneRunning() && setpoint > 0 && idleMs < SLEEP_TIMEOUT_MS &&
        SLEEP_TIMEOUT_MS - idleMs <= COUNTDOWN_SHOW_MS) {
      snprintf(buf, sizeof(buf), "%lus", (SLEEP_TIMEOUT_MS - idleMs + 999) / 1000);
      printRightAligned(buf, 1, 55);
    }
  }

  display.display();
}
