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
//   In standby / sleep, a turn or short press only wakes the station.
//   While autotune runs, a turn or short press only cancels it.
//
// Heater drive
//   OUTPUT_PIN drives the LED of a MOC3041 zero-cross optotriac, which fires
//   the BT137 triac. The heater gets only the positive half-waves (series
//   diode V1). A hardware timer decides once per mains cycle (20 ms) whether
//   that cycle's pulse is ON, spreading the pulses evenly (pulse-density
//   modulation). The MOC3041 synchronises to the mains itself.
//
// Restart behaviour
//   Heating resumes by itself only after a normal power-up. After a crash,
//   watchdog or brownout reset, or if the station was in standby / auto-off,
//   it starts OFF and waits for an input. A latched fault survives a restart.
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
//   New firmware can be uploaded from the web page (needs a partition scheme
//   with OTA). The heater stays off during the upload.
// =====================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MAX31856.h>
#include <Preferences.h>
#include <Adafruit_SPIDevice.h>
#include <esp_system.h>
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
  #include <Update.h>
  #include <esp_ota_ops.h>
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

// 1 = resume heating to the saved setpoint at a normal power-up (see
//     "Restart behaviour" above for the exceptions),
// 0 = always power up with the heater OFF (saved setpoint is still loaded
//     and restored by the first button press or encoder turn).
#define HEAT_ON_POWER_UP 1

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

// Second handle on the same pins: the library cannot read back the CR0
// configuration register, which readTemperature() checks on every reading.
Adafruit_SPIDevice tcRegisters(MAX31856_CS, MAX31856_CLK, MAX31856_DO, MAX31856_DI,
                               1000000, SPI_BITORDER_MSBFIRST, SPI_MODE1);

// Expected CR0: automatic conversion, open-circuit detection, 50 Hz filter.
// The one-shot and fault-clear bits clear themselves and are ignored.
constexpr uint8_t TC_CR0_MASK     = 0xBD;
constexpr uint8_t TC_CR0_EXPECTED = 0x91;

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
constexpr unsigned long MEASURE_MAX_AGE_MS   = 40;     // later than this the heater may be back on

#if TC_IN_SERIES_WITH_HEATER
constexpr unsigned long SAMPLE_PERIOD_MS = MEASURE_PERIOD_MS;
#else
constexpr unsigned long SAMPLE_PERIOD_MS = SENSOR_PERIOD_MS;
#endif
// A longer gap between two readings means the control loop was disturbed
constexpr unsigned long SAMPLE_GAP_MS  = SAMPLE_PERIOD_MS * 3 / 2;
constexpr unsigned long SAMPLE_LOST_MS = SAMPLE_PERIOD_MS * 3;   // heater off without a reading

// Bad readings: the heater is switched off on the FIRST bad reading; the PID
// is only reset and ERROR shown after this many consecutive bad readings.
constexpr uint8_t BAD_READINGS_BEFORE_ERROR  = 4;
constexpr uint8_t OVERTEMP_READINGS_TO_LATCH = 2;

// A lasting or repeated sensor error switches the station to "sleep (off)", so
// a loose wire that makes contact again does not restart the heater by itself.
constexpr unsigned long SENSOR_LOST_MS          = 5000;
constexpr uint8_t       SENSOR_ERRORS_TO_SLEEP  = 3;       // confirmed errors ...
constexpr unsigned long SENSOR_ERROR_WINDOW_MS  = 60000;   // ... within this time

// Thermal-runaway protection, two rules that each latch a fault.
// Fast rule: the output stays >= RUNAWAY_OUTPUT_PCT while the tip is more than
// RUNAWAY_MIN_ERROR below the setpoint, or still reads close to ambient, and the
// temperature does not rise by RUNAWAY_MIN_RISE within RUNAWAY_TIME_MS.
constexpr double        RUNAWAY_OUTPUT_PCT = 80.0;
constexpr double        RUNAWAY_MIN_ERROR  = 30.0;   // °C
constexpr double        RUNAWAY_COLD       = 60.0;   // °C above the cold junction
constexpr double        RUNAWAY_MIN_RISE   = 5.0;    // °C
constexpr unsigned long RUNAWAY_TIME_MS    = 20000;

// Power rule, at any error and any gains: the average output over
// POWER_CHECK_MS should hold the tip at least HEAT_GAIN_MIN °C above ambient
// per % of output. A tip that reads colder than that and is not rising means
// the thermocouple does not see the heat. The ST-801 needs about 12 % at
// 200 °C, i.e. roughly 13 °C per %, so this leaves a factor 3 of margin.
constexpr unsigned long POWER_CHECK_MS      = 60000;
constexpr double        HEAT_GAIN_MIN       = 4.0;   // °C per % output
constexpr double        POWER_CHECK_MIN_PCT = 5.0;   // below this: nothing to judge

// Heater stuck on (shorted triac): the tip gets hotter although the output has
// been 0 for STUCK_SETTLE_MS.
constexpr unsigned long STUCK_SETTLE_MS = 20000;
constexpr unsigned long STUCK_REBASE_MS = 60000;     // follow a cooling tip downwards
constexpr double        STUCK_MIN_RISE  = 15.0;      // °C
constexpr double        STUCK_MIN_TEMP  = 60.0;      // °C, ignores warming by hand

// Tip "ready": within READY_BAND of the setpoint and steady for READY_HOLD_MS
constexpr double        READY_BAND     = 5.0;    // °C
constexpr double        READY_MAX_RATE = 1.0;    // °C/s
constexpr unsigned long READY_HOLD_MS  = 2000;

constexpr double HOT_TEMPERATURE = 50.0;         // °C: "HOT" on the display while off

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
// The integral may only grow close to the setpoint, or when the temperature has
// stopped moving. Otherwise it winds up during a large heat-up and overshoots.
constexpr double INTEGRAL_ZONE     = 10.0;  // °C
constexpr double INTEGRAL_MAX_RATE = 0.5;   // °C/s
constexpr double TEMP_FILTER_TAU = 0.75;  // s, temperature filter for the D term
constexpr double RATE_FILTER_TAU = 0.50;  // s, rate filter for the D term

// =====================================================
// HEATER DRIVE (hardware timer, pulse-density modulation)
// =====================================================
constexpr uint32_t MAINS_CYCLE_MS   = 20;                         // 50 Hz mains
constexpr uint32_t TICK_HZ          = 1000;
constexpr uint32_t TICKS_PER_CYCLE  = MAINS_CYCLE_MS * TICK_HZ / 1000;
// The LED is driven for whole mains cycles. The timer is not synchronised to
// the mains, so if a cycle boundary falls inside the MOC3041's short firing
// window an ON cycle can give two pulses, which the PID corrects. Do NOT end
// the ON time early to avoid that: at some phases the window would then fall in
// the gap and the heater would get no pulses at all.
constexpr uint32_t HEATER_KEEPALIVE_TICKS = TICK_HZ / 2;          // heater off if loop() stalls 0.5 s

#if TC_IN_SERIES_WITH_HEATER
constexpr uint32_t CYCLES_PER_WINDOW = MEASURE_PERIOD_MS / MAINS_CYCLE_MS;
constexpr uint32_t ACTIVE_CYCLES     = (MEASURE_PERIOD_MS - TC_MEASURE_GAP_MS) / MAINS_CYCLE_MS;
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
volatile uint32_t measureRequestMs = 0;

// =====================================================
// STATE
// =====================================================
Preferences preferences;

enum PowerState : uint8_t { POWER_ACTIVE, POWER_STANDBY, POWER_SLEEP_OFF };
// Stored in flash: do not renumber
enum LatchedFault : uint8_t { FAULT_NONE, FAULT_OVERTEMP, FAULT_RUNAWAY, FAULT_STUCK_ON };
enum SensorError : uint8_t { SENSOR_OK, SENSOR_OPEN, SENSOR_FAULT, SENSOR_NO_CHIP, SENSOR_CONFIG, SENSOR_RANGE };

// Setpoint / power state
int        setpoint        = 0;
int        activeSetpoint  = 0;     // setpoint to return to after standby / sleep
bool       asleepSaved     = false; // copy of the "asleep" flag in flash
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
unsigned long lastSampleMs        = 0;
unsigned long firstBadReadingMs   = 0;
unsigned long sensorErrorWindowMs = 0;
uint8_t       sensorErrorCount    = 0;      // confirmed errors in the current window
SensorError sensorError      = SENSOR_OK;   // shown once BAD_READINGS_BEFORE_ERROR reached
LatchedFault latchedFault    = FAULT_NONE;

// PID
bool          pidInitialized       = false;
double        pidOutput            = 0;    // % of full power (0..MAX_OUTPUT_PCT)
double        integralTerm         = 0;    // stored as % output contribution
double        filteredTemperature  = NAN;
double        prevFilteredTemperature = NAN;
double        filteredRate         = 0;
double        pidSeedIntegral      = 0;    // integral to start with (after autotune)
unsigned long pidLastTime          = 0;
bool          tipReady             = false;
bool          readyPending         = false;
unsigned long readySince           = 0;

// Runaway monitor
bool          runawayArmed     = false;
unsigned long runawayStartTime = 0;
double        runawayStartTemp = 0;
bool          powerCheckActive = false;
unsigned long powerCheckStart  = 0;
double        powerCheckMin    = 0;     // lowest temperature in this window
double        powerCheckSum    = 0;     // sum of output % over the readings
uint32_t      powerCheckCount  = 0;

// Stuck-heater monitor
bool          stuckTiming   = false;    // output has been 0 since stuckSince
bool          stuckArmed    = false;
unsigned long stuckSince    = 0;
double        stuckBaseTemp = 0;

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

// Suggested gains: Kp = p·Ku, Ki = i·Ku/Pu, Kd = d·Ku·PuD
// (Ziegler–Nichols family: the textbook "no overshoot", "some overshoot"
// and classic rules, named here by how strongly they react).
// The tip heats much faster than it cools, so the relay oscillation is far
// slower than the one the rules assume. For the D term, where a too long period
// is unstable, it is corrected with the heater-on fraction D of a cycle:
// PuD = 4·D·(1-D)·Pu (equal to Pu for a symmetric oscillation, D = 0.5).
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
  unsigned long lastStepMs = 0;
  unsigned long onStartMs = 0;
  bool          disturbed = false; // readings were missed: do not count this cycle
  uint8_t       switches = 0;      // heater-off switches so far
  uint8_t       cycles = 0;        // measured (not discarded) cycles
  double        peak = -1e9;
  double        trough = 1e9;
  double        periodSum = 0;
  double        ampSum = 0;
  double        onSum = 0;
  double        ku = NAN;
  double        pu = NAN;
  double        duty = NAN;        // heater-on fraction of a cycle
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

// Firmware upload from the web page: heater blocked while active
bool     otaActive = false;
uint32_t otaBytes  = 0;

// =====================================================
// FUNCTION DECLARATIONS
// =====================================================
// Normally the Arduino IDE generates these, but the tool in IDE 1.8.x misses
// some of them in this sketch. Add new functions here too.
void logEvent(const char *fmt, ...);
void recordHistory();
void forceHeaterOff();
void startHeaterTimer();
void updateHeater();
bool heaterActive();
void haltWithMessage(const char *line1, const char *line2, bool displayOk);
void loadPidGains();
void configureThermocouple();
bool thermocoupleConfigOk();
bool displayPresent();
const char *resetReasonText(esp_reset_reason_t r);
void controlLoop();
bool sampleDue(unsigned long now);
void saveSetpoint();
void saveAsleep(bool asleep);
void applySetpoint(int newSetpoint, const char *source);
bool registerActivity();
void enterSleepOff(const char *reason);
void handlePowerTimeouts();
void turnOff(bool clearFault, const char *source);
void handleEncoder(unsigned long now);
void onShortPress();
void handleButton(unsigned long now);
const char *latchedFaultText(LatchedFault f);
const char *sensorErrorText(SensorError e);
void latchFault(LatchedFault f);
void readTemperature(unsigned long now);
void resetPid();
void updateControl(unsigned long now);
void checkRunaway(unsigned long now, double error);
void checkHeaterStuck(unsigned long now);
bool autotuneRunning();
const char *autotuneStateText();
void autotuneFinish(AutotuneState s, const char *msg);
void autotuneAbort(const char *reason);
const char *autotuneStartError();
void autotuneStart();
void autotuneStep(unsigned long now, double error);
void setPidGains(double kp, double ki, double kd);
void printCentered(const char *text, uint8_t size, int16_t y);
void printRightAligned(const char *text, uint8_t size, int16_t y);
void showIpScreen();
void showDisplay();

#if ENABLE_WIFI
bool checkAuth();
bool checkPost();
void appendNumber(String &out, double v, int digits);
void appendJsonString(String &out, const char *s);
const char *powerStateText();
void handleRoot();
void handleStatus();
String statusJson();
uint32_t firstToSend(uint32_t since, uint32_t count, uint32_t capacity, bool &reset);
void handleHistory();
String historyJson(uint32_t since);
void handleLog();
String logJson(uint32_t since);
void handleSetpoint();
void handleOff();
bool parseGain(const char *name, double maxValue, double &value);
void handlePid();
void handleAutotuneStart();
void handleAutotuneCancel();
void confirmFirmware();
void otaFail(const String &reason);
bool otaHeaderOk(const uint8_t *b, size_t len);
void handleUpdateUpload();
void otaEnd();
void handleUpdate();
void startAccessPoint();
void setupWifi();
void showIp(const char *header, IPAddress ip, const char *footer);
void handleWifi();
void webTask(void *);
void startWebTask();
#endif

// =====================================================
// STATE LOCK
// =====================================================
// The web server runs in its own task, so a slow or stalled browser can never
// hold up loop(). Everything else in this file belongs to loop(); the web task
// takes this lock to touch it, and never holds it during network traffic.
SemaphoreHandle_t stateMutex = nullptr;

struct StateLock {
  StateLock()  { if (stateMutex) xSemaphoreTakeRecursive(stateMutex, portMAX_DELAY); }
  ~StateLock() { if (stateMutex) xSemaphoreGiveRecursive(stateMutex); }
  StateLock(const StateLock &) = delete;
  StateLock &operator=(const StateLock &) = delete;
};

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
  StateLock lock;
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
//     Clockwise (+):          00 → 10 → 11 → 01 → 00
//     Counter-clockwise (-):  00 → 01 → 11 → 10 → 00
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

  uint32_t keepAlive = heaterKeepAlive;
  if (keepAlive > 0) heaterKeepAlive = keepAlive - 1;
  bool enabled = heaterEnable && heaterKeepAlive > 0;

  if (tick == 0) {
    curOn = false;
    if (!enabled) {
      acc = 0;
    } else if (cycle < ACTIVE_CYCLES) {
      acc += (uint32_t)heaterLevelPm * CYCLES_PER_WINDOW;
      if (acc >= 1000UL * ACTIVE_CYCLES) {
        acc -= 1000UL * ACTIVE_CYCLES;
        curOn = true;
      }
    }
  }

  bool on = enabled && curOn;
  if (on != heaterPinState) {
    heaterPinState = on;
    digitalWrite(OUTPUT_PIN, on ? HIGH : LOW);
  }

  if (++tick >= TICKS_PER_CYCLE) {
    tick = 0;
    if (++cycle >= CYCLES_PER_WINDOW) cycle = 0;
#if TC_IN_SERIES_WITH_HEATER
    if (cycle == MEASURE_AT_CYCLE) {
      measureRequestMs = millis();
      measureRequest = true;
    }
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
  bool allowed = latchedFault == FAULT_NONE && readingValid && !otaActive &&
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

void configureThermocouple() {
  thermocouple.begin();
  thermocouple.setThermocoupleType(TC_TYPE);
  // Before continuous mode: the filter must not be changed while converting
  thermocouple.setNoiseFilter(MAX31856_NOISE_FILTER_50HZ);
  thermocouple.setConversionMode(MAX31856_CONTINUOUS);
}

bool thermocoupleConfigOk() {
  uint8_t reg = 0x00, value = 0;   // CR0
  return tcRegisters.write_then_read(&reg, 1, &value, 1) &&
         (value & TC_CR0_MASK) == TC_CR0_EXPECTED;
}

// Adafruit_SSD1306::begin() does not notice a missing display
bool displayPresent() {
  for (int i = 0; i < 5; i++) {
    Wire.beginTransmission(OLED_ADDRESS);
    if (Wire.endTransmission() == 0) return true;
    delay(50);
  }
  return false;
}

const char *resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power-up";
    case ESP_RST_SW:       return "software";
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:      return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    default:               return "other";
  }
}

void setup() {
  // Heater OFF before anything else
  pinMode(OUTPUT_PIN, OUTPUT);
  forceHeaterOff();
  stateMutex = xSemaphoreCreateRecursiveMutex();

#if DEBUG_SERIAL
  Serial.begin(115200);
  delay(500);
#endif
  esp_reset_reason_t resetReason = esp_reset_reason();
  logEvent("System starting (reset: %s)", resetReasonText(resetReason));

  // OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  if (!displayPresent() || !display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    haltWithMessage("OLED", "failed", false);
  }
  display.setTextWrap(false);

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
  tcRegisters.begin();
  configureThermocouple();
  if (thermocouple.getThermocoupleType() != TC_TYPE || !thermocoupleConfigOk()) {
    haltWithMessage("MAX31856", "not found", true);
  }

  // Saved settings (validated)
  preferences.begin("settings", false);
  int saved = preferences.getInt("setpoint", 0);
  saved = constrain(saved, SETPOINT_MIN, SETPOINT_MAX);
  logEvent("Loaded setpoint: %d C", saved);
  latchedFault = (LatchedFault)constrain((int)preferences.getUChar("fault", FAULT_NONE),
                                         (int)FAULT_NONE, (int)FAULT_STUCK_ON);
  asleepSaved = preferences.getBool("asleep", false);
  if (latchedFault != FAULT_NONE) {
    logEvent("Fault still latched: %s", latchedFaultText(latchedFault));
  }

  bool resumeHeating = HEAT_ON_POWER_UP && !asleepSaved && resetReason == ESP_RST_POWERON;
  if (resumeHeating || saved == 0) {
    setpoint = saved;
  } else {
    // Start OFF; the first input restores the saved setpoint
    activeSetpoint = saved;
    setpoint = 0;
    powerState = POWER_SLEEP_OFF;
    logEvent("Starting with the heater OFF");
  }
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
#if ENABLE_WIFI
  startWebTask();
#endif
  logEvent("System ready");
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop() {
  controlLoop();
  delay(1);        // lets the web task and the idle task run
}

void controlLoop() {
  StateLock lock;
  unsigned long now = millis();   // after taking the lock

  handleEncoder(now);
  handleButton(now);
  handlePowerTimeouts();

  if (setpointDirty && (millis() - lastSetpointChange >= SAVE_DELAY_MS)) {
    saveSetpoint();
  }

  if (sampleDue(now)) {
    lastSampleMs = now;
    readTemperature(now);
    updateControl(now);
    checkHeaterStuck(now);
    displayDirty = true;
  } else if (readingValid && now - lastSampleMs > SAMPLE_LOST_MS) {
    readingValid = false;         // heater off until the next good reading
    logEvent("No sensor reading for %lu ms", now - lastSampleMs);
  }

  updateHeater();

  static unsigned long lastHistory = 0;
  if (now - lastHistory >= HISTORY_PERIOD_MS) {
    lastHistory = now;
    recordHistory();
  }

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
    return millis() - measureRequestMs <= MEASURE_MAX_AGE_MS;   // else: heater is on again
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
  setpointDirty = false;
  logEvent("Saved setpoint: %d C", value);
}

// Remembers across a restart that the station was in standby / auto-off
void saveAsleep(bool asleep) {
  if (asleep == asleepSaved) return;
  asleepSaved = asleep;
  preferences.putBool("asleep", asleep);
}

void applySetpoint(int newSetpoint, const char *source) {
  newSetpoint = constrain(newSetpoint, SETPOINT_MIN, SETPOINT_MAX);
  if (newSetpoint != setpoint) {
    autotuneAbort("setpoint changed");
    setpoint = newSetpoint;
    setpointDirty = true;
    lastSetpointChange = millis();
    logEvent("Setpoint %d C (%s)", setpoint, source);
    if (setpoint == 0) saveSetpoint();   // "off" must survive an immediate power cut
  }
  displayDirty = true;
}

// Returns true if the station was asleep (the input should only wake it)
bool registerActivity() {
  lastActivityTime = millis();
  ipAddr[0] = '\0';            // close the IP screen
  if (powerState != POWER_ACTIVE) {
    setpoint = activeSetpoint;
    powerState = POWER_ACTIVE;
    saveAsleep(false);
    logEvent("Waking -> setpoint %d C", setpoint);
    displayDirty = true;
    return true;
  }
  return false;
}

void enterSleepOff(const char *reason) {
  if (powerState == POWER_ACTIVE) activeSetpoint = setpoint;
  setpoint = 0;
  powerState = POWER_SLEEP_OFF;
  saveAsleep(true);
  displayDirty = true;
  logEvent("%s -> heater OFF", reason);
}

void handlePowerTimeouts() {
  // millis() and not the loop's older timestamp: an input handled in this same
  // pass may be newer than that, and the difference would wrap to 49 days.
  unsigned long idle = millis() - lastActivityTime;

  if (powerState == POWER_ACTIVE && setpoint > 0 && idle >= SLEEP_TIMEOUT_MS) {
    activeSetpoint = setpoint;
    setpoint = min(setpoint, STANDBY_TEMPERATURE);
    powerState = POWER_STANDBY;
    saveAsleep(true);
    displayDirty = true;
    logEvent("Entering standby (%d C)", setpoint);
  }

  if (powerState == POWER_STANDBY && idle >= SLEEP_TIMEOUT_MS + AUTO_OFF_TIMEOUT_MS) {
    enterSleepOff("Standby timeout");
  }
}

// Heater OFF. Only a physical long press may clear a latched fault.
void turnOff(bool clearFault, const char *source) {
  autotuneAbort("heater switched off");
  lastActivityTime = millis();
  ipAddr[0] = '\0';
  powerState = POWER_ACTIVE;
  saveAsleep(false);
  if (clearFault && latchedFault != FAULT_NONE) {
    logEvent("Fault cleared (%s)", source);
    latchedFault = FAULT_NONE;
    preferences.putUChar("fault", FAULT_NONE);
    overtempCount = 0;
    stuckTiming = false;
  }
  setpoint = 0;
  resetPid();
  displayDirty = true;
  logEvent("Heater OFF (%s)", source);
  saveSetpoint();               // now, in case the power is cut right after this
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
  if (autotuneRunning()) {
    autotuneAbort("cancelled with the knob");
    justWoke = true;            // ignore the rest of this turn
  }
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
  if (autotuneRunning()) {
    autotuneAbort("cancelled with the button");
    return;
  }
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

  if (buttonStable == LOW && raw == LOW && !longPressHandled &&
      (now - buttonPressTime >= LONG_PRESS_MS)) {
    longPressHandled = true;
    turnOff(true, "long press");
  }
}

// =====================================================
// SENSOR
// =====================================================
const char *latchedFaultText(LatchedFault f) {
  switch (f) {
    case FAULT_OVERTEMP: return "OVERTEMP";
    case FAULT_RUNAWAY:  return "NO HEAT RISE";
    case FAULT_STUCK_ON: return "HEATER STUCK ON";
    default:             return "";
  }
}

const char *sensorErrorText(SensorError e) {
  switch (e) {
    case SENSOR_OK:      return "";
    case SENSOR_OPEN:    return "OPEN";
    case SENSOR_NO_CHIP: return "NOCHIP";
    case SENSOR_CONFIG:  return "CONFIG";
    case SENSOR_RANGE:   return "RANGE";
    default:             return "ERROR";
  }
}

void latchFault(LatchedFault f) {
  forceHeaterOff();
  autotuneAbort(latchedFaultText(f));
  latchedFault = f;
  preferences.putUChar("fault", f);   // survives a restart
  resetPid();
  displayDirty = true;
  logEvent("!!! FAULT LATCHED: %s !!!", latchedFaultText(f));
}

void readTemperature(unsigned long now) {
  uint8_t fault      = thermocouple.readFault();
  float   measured   = thermocouple.readThermocoupleTemperature();
  float   cj         = thermocouple.readCJTemperature();
  bool    chipOk     = thermocouple.getThermocoupleType() == TC_TYPE;
  bool    configOk   = thermocoupleConfigOk();   // else the reading may be frozen

  SensorError reason = SENSOR_OK;
  if (!chipOk)                                  reason = SENSOR_NO_CHIP;
  else if (!configOk)                           reason = SENSOR_CONFIG;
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
    stuckTiming = false;
    if (reason == SENSOR_NO_CHIP || reason == SENSOR_CONFIG) configureThermocouple();
    if (badReadingCount == 0) firstBadReadingMs = now;
    if (badReadingCount < 255) badReadingCount++;
    if (badReadingCount == 1 || badReadingCount == BAD_READINGS_BEFORE_ERROR) {
      logEvent("Bad reading #%u: %s, fault 0x%02X, T=%.1f",
               (unsigned)badReadingCount, sensorErrorText(reason), (unsigned)fault, measured);
    }
    if (badReadingCount >= BAD_READINGS_BEFORE_ERROR) {
      autotuneAbort("sensor error");
      if (sensorError == SENSOR_OK) {   // newly confirmed
        if (sensorErrorCount == 0 || now - sensorErrorWindowMs >= SENSOR_ERROR_WINDOW_MS) {
          sensorErrorCount = 0;
          sensorErrorWindowMs = now;
        }
        sensorErrorCount++;
      }
      sensorError = reason;
      resetPid();
      if (setpoint > 0 && latchedFault == FAULT_NONE &&
          (now - firstBadReadingMs >= SENSOR_LOST_MS ||
           sensorErrorCount >= SENSOR_ERRORS_TO_SLEEP)) {
        sensorErrorCount = 0;
        enterSleepOff("Sensor error");
      }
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
  pidSeedIntegral = 0;
  tipReady = false;
  readyPending = false;
  runawayArmed = false;
  powerCheckActive = false;
}

void updateControl(unsigned long now) {
  if (latchedFault != FAULT_NONE || !readingValid || setpoint == 0 || otaActive) {
    // Keep the PID state through a short run of bad readings; readTemperature()
    // resets it once the error is confirmed.
    if (latchedFault != FAULT_NONE || setpoint == 0 || otaActive) {
      autotuneAbort(latchedFault != FAULT_NONE ? "fault" : "heater switched off");
      resetPid();
    }
    tipReady = false;
    readyPending = false;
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
    integralTerm = constrain(pidSeedIntegral, 0.0, INTEGRAL_LIMIT);
    pidOutput = constrain(Kp * error + integralTerm, 0.0, MAX_OUTPUT_PCT);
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

  // Integral with conditional integration (anti-windup). It is frozen
  //  - if it would drive the output further into saturation,
  //  - if it would grow far from the setpoint while the tip is still moving,
  //  - after missed readings, when the heater was off for part of dt.
  double candidate = constrain(integralTerm + Ki * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  double unclamped = P + candidate + D;
  bool pushesHigh = unclamped > MAX_OUTPUT_PCT && error > 0;
  bool pushesLow  = unclamped < 0 && error < 0;
  bool windsUp    = fabs(candidate) > fabs(integralTerm) &&
                    fabs(error) > INTEGRAL_ZONE && fabs(filteredRate) >= INTEGRAL_MAX_RATE;
  bool afterGap   = dt * 1000.0 > SAMPLE_GAP_MS;
  if (!pushesHigh && !pushesLow && !windsUp && !afterGap) {
    integralTerm = candidate;
  }

  pidOutput = constrain(P + integralTerm + D, 0.0, MAX_OUTPUT_PCT);

  if (fabs(error) <= READY_BAND && fabs(filteredRate) <= READY_MAX_RATE) {
    if (!readyPending) {
      readyPending = true;
      readySince = now;
    }
    if (now - readySince >= READY_HOLD_MS) tipReady = true;
  } else {
    readyPending = false;
    if (fabs(error) > READY_BAND) tipReady = false;
  }

  checkRunaway(now, error);
}

void checkRunaway(unsigned long now, double error) {
  // Power rule
  if (!powerCheckActive) {
    powerCheckActive = true;
    powerCheckStart  = now;
    powerCheckMin    = temperature;
    powerCheckSum    = 0;
    powerCheckCount  = 0;
  }
  powerCheckSum += pidOutput;
  powerCheckCount++;
  powerCheckMin = min(powerCheckMin, (double)temperature);
  if (now - powerCheckStart >= POWER_CHECK_MS) {
    double average = powerCheckSum / powerCheckCount;
    bool   rising  = temperature - powerCheckMin >= RUNAWAY_MIN_RISE;
    powerCheckActive = false;           // next reading starts a new window
    if (average >= POWER_CHECK_MIN_PCT && !rising &&
        temperature - cjTemperature < HEAT_GAIN_MIN * average) {
      latchFault(FAULT_RUNAWAY);
      return;
    }
  }

  // Fast rule
  bool cold = temperature - cjTemperature < RUNAWAY_COLD;
  if (pidOutput < RUNAWAY_OUTPUT_PCT || (error < RUNAWAY_MIN_ERROR && !cold)) {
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
  } else if (temperature < runawayStartTemp) {
    // A joint cooled the tip: judge the recovery from the lowest point. The
    // timer keeps running, so a tip that only cools down still trips.
    runawayStartTemp = temperature;
  }
}

// Called on every reading, also with the heater off
void checkHeaterStuck(unsigned long now) {
  if (!readingValid || latchedFault != FAULT_NONE || (setpoint > 0 && pidOutput > 0)) {
    stuckTiming = false;
    return;
  }
  if (!stuckTiming) {
    stuckTiming = true;
    stuckArmed  = false;
    stuckSince  = now;
    return;
  }
  if (!stuckArmed) {
    if (now - stuckSince < STUCK_SETTLE_MS) return;
    stuckArmed    = true;
    stuckSince    = now;
    stuckBaseTemp = temperature;
  } else if (temperature > STUCK_MIN_TEMP && temperature - stuckBaseTemp > STUCK_MIN_RISE) {
    latchFault(FAULT_STUCK_ON);
  } else if (now - stuckSince >= STUCK_REBASE_MS) {
    stuckSince    = now;
    stuckBaseTemp = min(stuckBaseTemp, (double)temperature);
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
  at.lastStepMs = at.startMs;
  at.onStartMs  = at.startMs;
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

  // Missed or bad readings (the heater was off meanwhile) spoil this cycle
  if (now - at.lastStepMs > SAMPLE_GAP_MS) at.disturbed = true;
  at.lastStepMs = now;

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
    if (at.switches >= 2 && !at.disturbed) {   // the first cycle is a start-up transient
      at.periodSum += (now - at.lastSwitchMs) / 1000.0;
      at.onSum     += (now - at.onStartMs) / 1000.0;
      at.ampSum    += (at.peak - at.trough) / 2.0;
      at.cycles++;
    }
    at.disturbed = false;
    if (at.switches < 255) at.switches++;
    at.lastSwitchMs = now;
    at.peak = t;
    at.trough = t;

    if (at.cycles >= AT_CYCLES_MEASURED) {
      at.pu        = at.periodSum / at.cycles;
      at.amplitude = at.ampSum / at.cycles;
      at.duty      = at.onSum / at.periodSum;
      if (!(at.amplitude > 0.2) || at.pu < 1.0) {
        autotuneFinish(AT_FAILED, "oscillation too small to measure");
        return;
      }
      double d = (AT_OUTPUT_HIGH - AT_OUTPUT_LOW) / 2.0;
      at.ku = 4.0 * d / (M_PI * at.amplitude);
      char msg[64];
      snprintf(msg, sizeof(msg), "Ku=%.2f Pu=%.1fs amplitude=%.1fC on=%.0f%%",
               at.ku, at.pu, at.amplitude, at.duty * 100.0);
      autotuneFinish(AT_DONE, msg);
      pidSeedIntegral = at.duty * AT_OUTPUT_HIGH;   // about the holding power
      return;
    }
  } else if (!at.heating && t < sp - AT_HYSTERESIS) {
    at.heating = true;
    at.onStartMs = now;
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
constexpr bool sameText(const char *a, const char *b) {
  return *a == *b && (*a == '\0' || sameText(a + 1, b + 1));
}
static_assert(sizeof(AP_PASSWORD) >= 9, "AP_PASSWORD must be at least 8 characters");
static_assert(!sameText(AP_PASSWORD, "change-me-ap"),
              "secrets.h: choose your own AP_PASSWORD (the example one is public)");
static_assert(sizeof(WEB_PASSWORD) > 1 && !sameText(WEB_PASSWORD, "change-me"),
              "secrets.h: choose your own WEB_PASSWORD (the example one is public)");

constexpr unsigned long WIFI_CONNECT_TIMEOUT_MS = 20000;  // then fall back to access point
constexpr unsigned long WIFI_REJOIN_MS          = 30000;  // connection lost: join again this often
constexpr unsigned long AP_RETRY_MS             = 60000;  // access point unused: try WIFI_SSID again
constexpr unsigned long AP_RETRY_TIMEOUT_MS     = 15000;
constexpr unsigned long IP_SHOW_MS              = 10000;
constexpr bool          HAVE_WIFI_SSID          = sizeof(WIFI_SSID) > 1;

WebServer server(80);
bool          wifiWasConnected = false;
bool          wifiEverConnected = false;
bool          wifiApMode       = false;
bool          mdnsStarted      = false;
bool          wifiApRetrying   = false;
unsigned long wifiStartTime    = 0;
unsigned long wifiLastTry      = 0;
uint32_t      bootId           = 0;   // tells the page that the station restarted

bool checkAuth() {
  if (!server.authenticate(WEB_USER, WEB_PASSWORD)) {
    server.requestAuthentication(BASIC_AUTH, "ST-801");
    return false;
  }
  return true;
}

// Every request that changes something must carry the X-ST801 header. Browsers
// do not let another website add it, so no other page can control the heater
// through a browser that is logged in here.
bool checkPost() {
  if (!checkAuth()) return false;
  if (!server.hasHeader("X-ST801")) {
    server.send(403, "text/plain", "Missing X-ST801 header");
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
  String out = statusJson();
  server.send(200, "application/json", out);
}

String statusJson() {
  StateLock lock;
  String fault;
  if (latchedFault != FAULT_NONE)   fault = String("FAULT: ") + latchedFaultText(latchedFault);
  else if (sensorError != SENSOR_OK) fault = String("SENSOR: ") + sensorErrorText(sensorError);

  bool tValid = sensorError == SENSOR_OK && latchedFault == FAULT_NONE;
  String out;
  out.reserve(900);
  out += "{\"b\":";      out += bootId;
  out += ",\"t\":";      appendNumber(out, tValid ? temperature : NAN, 1);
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
  out += ",\"fw\":";     appendJsonString(out, __DATE__ " " __TIME__);
  const esp_partition_t *slot = esp_ota_get_next_update_partition(nullptr);
  out += ",\"ota\":";    out += slot ? slot->size : 0;   // max firmware size, 0 = no OTA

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
      out += ",\"kd\":";   appendNumber(out, min(r.d * at.ku * 4.0 * at.duty * (1.0 - at.duty) * at.pu, KD_MAX), 2);
      out += '}';
    }
    out += ']';
  }
  out += "}}";
  return out;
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
  uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
  String out = historyJson(since);
  server.send(200, "application/json", out);
}

String historyJson(uint32_t since) {
  StateLock lock;
  bool reset;
  uint32_t start = firstToSend(since, historyCount, HISTORY_LEN, reset);

  String out;
  out.reserve(64 + (historyCount - start) * 16);
  out += "{\"b\":";     out += bootId;
  out += ",\"reset\":"; out += reset ? "true" : "false";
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
  return out;
}

void handleLog() {
  if (!checkAuth()) return;
  uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), nullptr, 10) : 0;
  String out = logJson(since);
  server.send(200, "application/json", out);
}

String logJson(uint32_t since) {
  StateLock lock;
  bool reset;
  uint32_t start = firstToSend(since, logCount, LOG_LINES, reset);

  String out;
  out.reserve(64 + (logCount - start) * LOG_LINE_LEN);
  out += "{\"b\":";     out += bootId;
  out += ",\"reset\":"; out += reset ? "true" : "false";
  out += ",\"next\":";  out += logCount;
  out += ",\"l\":[";
  for (uint32_t i = start; i < logCount; i++) {
    if (i != start) out += ',';
    appendJsonString(out, logLines[i % LOG_LINES]);
  }
  out += "]}";
  return out;
}

void handleSetpoint() {
  if (!checkPost()) return;
  String s = server.arg("sp");
  s.trim();
  char *end;
  long sp = strtol(s.c_str(), &end, 10);
  if (s.length() == 0 || *end != '\0' || sp < SETPOINT_MIN || sp > SETPOINT_MAX) {
    server.send(400, "text/plain", String("Setpoint must be a whole number ") +
                SETPOINT_MIN + ".." + SETPOINT_MAX);
    return;
  }
  bool blocked;
  {
    StateLock lock;
    blocked = latchedFault != FAULT_NONE;
    if (!blocked) {
      registerActivity();
      applySetpoint((int)sp, "web");
    }
  }
  if (blocked) server.send(409, "text/plain", "Fault latched: clear it with a long press on the station");
  else         server.send(200, "text/plain", "OK");
}

void handleOff() {
  if (!checkPost()) return;
  {
    StateLock lock;
    turnOff(false, "web");
  }
  server.send(200, "text/plain", "OK");
}

bool parseGain(const char *name, double maxValue, double &value) {
  String s = server.arg(name);
  s.trim();
  char *end;
  value = strtod(s.c_str(), &end);
  return s.length() > 0 && *end == '\0' && isfinite(value) && value >= 0 && value <= maxValue;
}

void handlePid() {
  if (!checkPost()) return;
  double kp, ki, kd;
  if (!parseGain("kp", KP_MAX, kp) || !parseGain("ki", KI_MAX, ki) || !parseGain("kd", KD_MAX, kd)) {
    server.send(400, "text/plain",
                String("Gains must be numbers: Kp 0..") + KP_MAX + ", Ki 0.." + KI_MAX + ", Kd 0.." + KD_MAX);
    return;
  }
  {
    StateLock lock;
    setPidGains(kp, ki, kd);
  }
  server.send(200, "text/plain", "OK");
}

void handleAutotuneStart() {
  if (!checkPost()) return;
  const char *err;
  {
    StateLock lock;
    err = autotuneStartError();
    if (!err) {
      registerActivity();
      autotuneStart();
    }
  }
  if (err) server.send(409, "text/plain", err);
  else     server.send(200, "text/plain", "OK");
}

void handleAutotuneCancel() {
  if (!checkPost()) return;
  {
    StateLock lock;
    autotuneAbort("cancelled from web");
  }
  server.send(200, "text/plain", "OK");
}

// ---- Firmware upload (OTA) ----
// The core would accept a new firmware as soon as it starts. Postpone that:
// if it crashes before confirmFirmware(), the next restart brings the old
// firmware back.
extern "C" bool verifyRollbackLater() { return true; }

// Accept a new firmware once it runs and can be reached over the network
void confirmFirmware() {
  static bool done = false;
  if (done || millis() < 20000 || !(wifiWasConnected || wifiApMode)) return;
  done = true;
  esp_ota_img_states_t state;
  if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &state) == ESP_OK &&
      state == ESP_OTA_IMG_PENDING_VERIFY) {
    esp_ota_mark_app_valid_cancel_rollback();
    logEvent("New firmware confirmed");
  }
}

bool   otaAccepted = false;   // request was allowed to upload
bool   otaDone     = false;   // image written and verified
String otaError;

void otaFail(const String &reason) {
  if (otaError.length() == 0) otaError = reason;
  Update.abort();
}

// The first bytes must be an application image for this chip. This rejects a
// bootloader, a merged image or a file for another ESP32 before it is written.
bool otaHeaderOk(const uint8_t *b, size_t len) {
  static const uint8_t appMagic[4] = { 0x32, 0x54, 0xCD, 0xAB };
  return len >= 36 && b[0] == 0xE9 &&
         (b[12] | (b[13] << 8)) == CONFIG_IDF_FIRMWARE_CHIP_ID &&
         memcmp(b + 32, appMagic, sizeof(appMagic)) == 0;
}

// Called repeatedly while the file comes in, before handleUpdate()
void handleUpdateUpload() {
  HTTPUpload &u = server.upload();
  if (u.status == UPLOAD_FILE_START) {
    otaDone = false;
    otaError = "";
    otaAccepted = server.authenticate(WEB_USER, WEB_PASSWORD) && server.hasHeader("X-ST801");
    if (!otaAccepted) return;
    {
      StateLock lock;
      otaActive = true;
      otaBytes = 0;
      forceHeaterOff();
      if (setpoint > 0) enterSleepOff("Firmware update");
      if (setpointDirty) saveSetpoint();
      displayDirty = true;
      logEvent("Firmware upload started");
    }
    if (!Update.begin()) otaFail(Update.errorString());
  } else if (!otaAccepted) {
    return;
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (otaError.length() > 0) return;
    if (otaBytes == 0 && !otaHeaderOk(u.buf, u.currentSize)) {
      otaFail("This is not a firmware file for this board");
    } else if (Update.write(u.buf, u.currentSize) != u.currentSize) {
      otaFail(Update.errorString());
    } else {
      StateLock lock;
      otaBytes += u.currentSize;
    }
  } else if (u.status == UPLOAD_FILE_END) {
    if (otaError.length() > 0) return;
    if (otaBytes > 0 && Update.end(true)) otaDone = true;   // verifies the image
    else otaFail(otaBytes > 0 ? Update.errorString() : "Empty file");
  } else {                                                  // connection lost
    otaFail("Upload interrupted");
    otaEnd();
  }
}

// Failed or interrupted: the old firmware keeps running
void otaEnd() {
  StateLock lock;
  otaAccepted = false;
  otaActive = false;
  displayDirty = true;
  logEvent("Firmware upload failed: %s", otaError.c_str());
}

void handleUpdate() {
  if (!checkPost()) return;
  if (!otaAccepted) {
    server.send(400, "text/plain", "No firmware file received");
  } else if (!otaDone) {
    otaEnd();
    server.send(400, "text/plain", otaError);
  } else {
    logEvent("Firmware written, restarting");
    server.send(200, "text/plain", "OK");
    delay(500);              // let the reply go out; the heater stays blocked
    ESP.restart();
  }
}

void startAccessPoint() {
  WiFi.disconnect();
  WiFi.setAutoReconnect(false);     // searching would disturb the access point
  WiFi.mode(HAVE_WIFI_SSID ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(HOSTNAME, AP_PASSWORD);
  wifiApMode = true;
  wifiApRetrying = false;
  wifiLastTry = millis();
  logEvent("WiFi access point '%s' started: http://%s",
           HOSTNAME, WiFi.softAPIP().toString().c_str());
  showIp("WiFi access point", WiFi.softAPIP(), "network: " HOSTNAME);
}

void setupWifi() {
  bootId = esp_random();
  WiFi.setHostname(HOSTNAME);
  wifiStartTime = millis();
  if (HAVE_WIFI_SSID) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    logEvent("WiFi: connecting to '%s'", WIFI_SSID);
  } else {
    startAccessPoint();
  }

  static const char *headers[] = { "X-ST801" };
  server.collectHeaders(headers, 1);
  server.on("/",             HTTP_GET,  handleRoot);
  server.on("/api/status",   HTTP_GET,  handleStatus);
  server.on("/api/history",  HTTP_GET,  handleHistory);
  server.on("/api/log",      HTTP_GET,  handleLog);
  server.on("/api/setpoint", HTTP_POST, handleSetpoint);
  server.on("/api/off",      HTTP_POST, handleOff);
  server.on("/api/pid",      HTTP_POST, handlePid);
  server.on("/api/autotune/start",  HTTP_POST, handleAutotuneStart);
  server.on("/api/autotune/cancel", HTTP_POST, handleAutotuneCancel);
  server.on("/api/update",   HTTP_POST, handleUpdate, handleUpdateUpload);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
}

void showIp(const char *header, IPAddress ip, const char *footer) {
  StateLock lock;
  snprintf(ipHeader, sizeof(ipHeader), "%s", header);
  snprintf(ipAddr,   sizeof(ipAddr),   "%s", ip.toString().c_str());
  snprintf(ipFooter, sizeof(ipFooter), "%s", footer);
  ipShowUntil = millis() + IP_SHOW_MS;
  displayDirty = true;
}

void handleWifi() {
  unsigned long now = millis();
  bool connected = WiFi.status() == WL_CONNECTED;

  if (connected && !wifiWasConnected) {
    if (wifiApMode) {
      WiFi.softAPdisconnect(true);
      WiFi.setAutoReconnect(true);
    }
    logEvent("WiFi connected: http://%s  (http://%s.local)",
             WiFi.localIP().toString().c_str(), HOSTNAME);
    if (!wifiEverConnected || wifiApMode) {   // full-screen IP, but not on every reconnect
      showIp("WiFi connected", WiFi.localIP(), "http://" HOSTNAME ".local");
    }
    wifiEverConnected = true;
    wifiApMode = false;
    if (!mdnsStarted && MDNS.begin(HOSTNAME)) {
      MDNS.addService("http", "tcp", 80);
      mdnsStarted = true;
    }
  } else if (!connected && wifiWasConnected) {
    logEvent("WiFi connection lost, reconnecting");
    wifiLastTry = now;
  }
  wifiWasConnected = connected;
  if (connected || !HAVE_WIFI_SSID) return;

  if (wifiApMode) {
    // Own access point: look for the network again while nobody uses it
    if (!wifiApRetrying && now - wifiLastTry >= AP_RETRY_MS && WiFi.softAPgetStationNum() == 0) {
      wifiApRetrying = true;
      wifiLastTry = now;
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    } else if (wifiApRetrying && now - wifiLastTry >= AP_RETRY_TIMEOUT_MS) {
      wifiApRetrying = false;
      wifiLastTry = now;
      WiFi.disconnect();
    }
  } else if (wifiEverConnected) {
    // The core does not retry after every kind of disconnect
    if (now - wifiLastTry >= WIFI_REJOIN_MS) {
      wifiLastTry = now;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
  } else if (now - wifiStartTime >= WIFI_CONNECT_TIMEOUT_MS) {
    startAccessPoint();
  }
}

// WiFi and web server, separate from loop(): handleClient() can block for
// many seconds on a slow client. Same core and priority as loop().
void webTask(void *) {
  for (;;) {
    handleWifi();
    server.handleClient();
    confirmFirmware();
    delay(2);
  }
}

void startWebTask() {
  if (xTaskCreateUniversal(webTask, "web", 8192, nullptr, 1, nullptr, ARDUINO_RUNNING_CORE) != pdPASS) {
    logEvent("Web task could not start");
  }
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
    printCentered(latchedFault == FAULT_STUCK_ON ? "UNPLUG IT!" : "hold:reset", 2, 46);
    display.display();
    return;
  }

  // ---- Firmware upload ----
  if (otaActive) {
    printCentered("UPDATE", 2, 11);
    snprintf(buf, sizeof(buf), "%lu KB", (unsigned long)(otaBytes / 1024));
    printCentered(buf, 2, 32);
    printCentered("do not switch off", 1, 54);
    display.display();
    return;
  }

  // ---- WiFi screen for a few seconds after WiFi comes up ----
  if (ipAddr[0]) {
    if ((long)(ipShowUntil - millis()) > 0) {
      showIpScreen();
      return;
    }
    ipAddr[0] = '\0';   // done; the comparison would be true again after 25 days
  }

  // ---- Cold-junction temperature (top right, small) ----
  if (powerState == POWER_ACTIVE && sensorError == SENSOR_OK && !isnan(cjTemperature)) {
    snprintf(buf, sizeof(buf), "%.0fC", cjTemperature);
    printRightAligned(buf, 1, 7);
  }

  // ---- Main area (y 11..42) ----
  if (sensorError != SENSOR_OK) {
    printCentered(sensorErrorText(sensorError), 3, 15);
  } else if (powerState == POWER_SLEEP_OFF &&
             (isnan(temperature) || temperature < HOT_TEMPERATURE)) {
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

  // Right of "STBY 480" / "wake:480" (x 1..96)
  if (powerState == POWER_STANDBY) {
    printRightAligned("zzz", 1, 45);
  } else if (powerState == POWER_SLEEP_OFF && sensorError == SENSOR_OK &&
             !isnan(temperature) && temperature >= HOT_TEMPERATURE) {
    printRightAligned("HOT", 1, 45);
  }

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
