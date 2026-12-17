// =====================================================
// Digital PID soldering station
//   ESP32 + MAX31856 thermocouple amplifier + SSD1306 OLED
//   EC11 rotary encoder + push button
//
// Controls
//   Encoder         : setpoint +/- SETPOINT_STEP_ENCODER
//   Short press     : setpoint + SETPOINT_STEP_BUTTON
//   Long press      : heater OFF (setpoint 0), clears a latched fault
//   Any input while in standby / sleep only wakes the station.
//
// Hardware notes
//   * Fit a pull-down resistor (10k) on the heater MOSFET gate / SSR input:
//     the GPIO floats during reset and while the firmware is being flashed.
//   * Check the pins below against your board's strapping pins
//     (ESP32-C3: GPIO2/8/9, ESP32-S3: GPIO0/3/45/46). A button or encoder
//     contact that pulls a strapping pin low during reset can stop the boot.
// =====================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MAX31856.h>
#include <Preferences.h>
#include <math.h>

// =====================================================
// BUILD OPTIONS
// =====================================================

// 1 = log to the serial port, 0 = silent
#define DEBUG_SERIAL 1

// Set to 1 if the tip's thermocouple is wired in series with the heater
// (T12 / JBC style tips). The heater is then forced off for TC_MEASURE_GAP_MS
// at the end of every output window and the temperature is sampled only at
// the end of that gap. Leave at 0 for tips with a separate thermocouple.
#define TC_IN_SERIES_WITH_HEATER 0

// 1 = resume heating to the saved setpoint at power-up,
// 0 = always power up with the heater OFF (saved setpoint is still loaded
//     and restored by the first button press or encoder turn).
#define HEAT_ON_POWER_UP 1

#if DEBUG_SERIAL
  #define LOG(...) Serial.printf(__VA_ARGS__)
#else
  #define LOG(...) do {} while (0)
#endif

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
#define OUTPUT_PIN    10  // heater driver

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
constexpr unsigned long PID_WINDOW_MS        = 2000;   // time-proportional output window
constexpr unsigned long TC_MEASURE_GAP_MS    = 300;    // forced-off gap (series TC only)
constexpr unsigned long SAVE_DELAY_MS        = 2000;   // save setpoint 2 s after last change
constexpr unsigned long SLEEP_TIMEOUT_MS     = 15UL * 60UL * 1000UL;  // idle -> standby
constexpr unsigned long AUTO_OFF_TIMEOUT_MS  = 30UL * 60UL * 1000UL;  // standby -> off
constexpr unsigned long COUNTDOWN_SHOW_MS    = 60000;  // show countdown in the last minute
constexpr unsigned long WAKE_SETTLE_MS       = 400;    // encoder stillness to "commit" a wake
constexpr unsigned long BUTTON_DEBOUNCE_MS   = 30;
constexpr unsigned long LONG_PRESS_MS        = 1000;
constexpr unsigned long SERIAL_LOG_PERIOD_MS = 1000;

// Bad readings: the heater is switched off on the FIRST bad reading; the PID
// is only reset and ERROR shown after this many consecutive bad readings.
constexpr uint8_t BAD_READINGS_BEFORE_ERROR  = 4;
constexpr uint8_t OVERTEMP_READINGS_TO_LATCH = 2;

// Thermal-runaway protection: if the output stays >= RUNAWAY_OUTPUT_PCT while
// the tip is more than RUNAWAY_MIN_ERROR below the setpoint and the temperature
// does not rise by RUNAWAY_MIN_RISE within RUNAWAY_TIME_MS, latch a fault.
// Catches a dead/disconnected sensor chip, a shorted thermocouple, a
// thermocouple that fell out of the tip, or a failed heater.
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
double Kp = 5.0;    // proportional band = 20 °C
double Ki = 0.1;    // %/(°C·s)
double Kd = 8.0;    // %/(°C/s)

constexpr double INTEGRAL_LIMIT  = 50.0;  // max integral contribution, % output
constexpr double TEMP_FILTER_TAU = 0.75;  // s, temperature filter for the D term
constexpr double RATE_FILTER_TAU = 0.50;  // s, rate filter for the D term

#if TC_IN_SERIES_WITH_HEATER
constexpr double MAX_OUTPUT_PCT = 100.0 * (PID_WINDOW_MS - TC_MEASURE_GAP_MS) / PID_WINDOW_MS;
static_assert(RUNAWAY_OUTPUT_PCT < 100.0 * (PID_WINDOW_MS - TC_MEASURE_GAP_MS) / PID_WINDOW_MS,
              "Runaway threshold must be reachable with the measurement gap");
#else
constexpr double MAX_OUTPUT_PCT = 100.0;
#endif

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
SensorError lastBadReason    = SENSOR_OK;
uint8_t     lastFaultBits    = 0;
LatchedFault latchedFault    = FAULT_NONE;

// PID
bool          pidInitialized       = false;
double        pidOutput            = 0;    // % (0..MAX_OUTPUT_PCT), applied output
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

// Heater output
bool          heaterOn         = false;
unsigned long windowStart      = 0;
bool          sampledThisWindow = false;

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
void setHeater(bool on) {
  if (on != heaterOn) {
    heaterOn = on;
    digitalWrite(OUTPUT_PIN, on ? HIGH : LOW);
  }
}

void forceHeaterOff() {
  heaterOn = false;
  digitalWrite(OUTPUT_PIN, LOW);
}

// =====================================================
// SETUP
// =====================================================
void haltWithMessage(const char *line1, const char *line2, bool displayOk) {
  forceHeaterOff();
  LOG("HALT: %s %s\n", line1, line2);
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

void setup() {
  // Heater OFF before anything else
  pinMode(OUTPUT_PIN, OUTPUT);
  forceHeaterOff();

#if DEBUG_SERIAL
  Serial.begin(115200);
  delay(500);
#endif
  LOG("\nSystem starting...\n");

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

  // Saved setpoint (validated)
  preferences.begin("settings", false);
  int saved = preferences.getInt("setpoint", 0);
  saved = constrain(saved, SETPOINT_MIN, SETPOINT_MAX);
  LOG("Loaded setpoint: %d\n", saved);
#if HEAT_ON_POWER_UP
  setpoint = saved;
#else
  // Power up OFF; the first input restores the saved setpoint
  activeSetpoint = saved;
  setpoint = 0;
  if (saved > 0) powerState = POWER_SLEEP_OFF;
#endif

  lastActivityTime = millis();
  windowStart = millis();

  showDisplay();

  // Reset the chip if loop() ever stops running (heater stuck ON otherwise)
  enableLoopWDT();
  LOG("System ready.\n");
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

  // Advance the output window
  while (now - windowStart >= PID_WINDOW_MS) {
    windowStart += PID_WINDOW_MS;
    sampledThisWindow = false;
  }

  if (sampleDue(now)) {
    readTemperature(now);
    updateControl(now);
    displayDirty = true;
  }

  updateHeater(now);

  if (displayDirty) {
    displayDirty = false;
    showDisplay();
  }
}

bool sampleDue(unsigned long now) {
#if TC_IN_SERIES_WITH_HEATER
  // Once per window, at the end of the forced-off measurement gap
  if (!sampledThisWindow && (now - windowStart) >= PID_WINDOW_MS - 20) {
    sampledThisWindow = true;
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

// Runs every loop() so the on-time has millisecond resolution
void updateHeater(unsigned long now) {
  bool allowed = latchedFault == FAULT_NONE && readingValid &&
                 setpoint > 0 && pidInitialized;
  if (!allowed) {
    setHeater(false);
    return;
  }
  unsigned long onTime = (unsigned long)(PID_WINDOW_MS * (pidOutput / 100.0));
  setHeater((now - windowStart) < onTime);
}

// =====================================================
// SETPOINT / POWER STATE
// =====================================================
void saveSetpoint() {
  int value = (powerState == POWER_ACTIVE) ? setpoint : activeSetpoint;
  preferences.putInt("setpoint", value);
  LOG("Saved setpoint: %d\n", value);
}

void changeSetpoint(int delta) {
  int newSetpoint = constrain(setpoint + delta, SETPOINT_MIN, SETPOINT_MAX);
  if (newSetpoint != setpoint) {
    setpoint = newSetpoint;
    setpointDirty = true;
    lastSetpointChange = millis();
    LOG("Setpoint: %d\n", setpoint);
  }
  displayDirty = true;
}

// Returns true if the station was asleep (the input should only wake it)
bool registerActivity() {
  lastActivityTime = millis();
  if (powerState != POWER_ACTIVE) {
    setpoint = activeSetpoint;
    powerState = POWER_ACTIVE;
    LOG("Waking -> setpoint %d\n", setpoint);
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
    LOG("Entering standby (%d C)\n", setpoint);
  }

  if (powerState == POWER_STANDBY && idle >= SLEEP_TIMEOUT_MS + AUTO_OFF_TIMEOUT_MS) {
    setpoint = 0;
    powerState = POWER_SLEEP_OFF;
    displayDirty = true;
    LOG("Standby timeout -> heater OFF\n");
  }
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
  changeSetpoint(steps * SETPOINT_STEP_ENCODER);
}

// =====================================================
// BUTTON (debounced)
// =====================================================
void onShortPress() {
  if (registerActivity()) return;            // wake only
  if (latchedFault != FAULT_NONE) return;    // only a long press clears a fault
  changeSetpoint(SETPOINT_STEP_BUTTON);
}

void onLongPress() {
  registerActivity();
  powerState = POWER_ACTIVE;
  if (latchedFault != FAULT_NONE) {
    LOG("Fault cleared by user\n");
    latchedFault = FAULT_NONE;
    overtempCount = 0;
  }
  setpoint = 0;
  setpointDirty = true;
  lastSetpointChange = millis();
  resetPid();
  displayDirty = true;
  LOG("Long press -> heater OFF\n");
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
    onLongPress();
  }
}

// =====================================================
// SENSOR
// =====================================================
void latchFault(LatchedFault f) {
  forceHeaterOff();
  latchedFault = f;
  resetPid();
  displayDirty = true;
  LOG("!!! FAULT LATCHED: %s !!!\n", f == FAULT_OVERTEMP ? "OVER TEMPERATURE" : "THERMAL RUNAWAY");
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
    lastBadReason = reason;
    lastFaultBits = fault;
    if (badReadingCount < 255) badReadingCount++;
    if (badReadingCount == 1 || badReadingCount == BAD_READINGS_BEFORE_ERROR) {
      LOG("Bad reading (%u): reason %u, fault 0x%02X, T=%.1f\n",
          (unsigned)badReadingCount, (unsigned)reason, (unsigned)fault, measured);
    }
    if (badReadingCount >= BAD_READINGS_BEFORE_ERROR) {
      sensorError = reason;
      resetPid();
    }
    return;
  }

  readingValid    = true;
  badReadingCount = 0;
  sensorError     = SENSOR_OK;
  temperature     = measured;
  cjTemperature   = cj;

#if DEBUG_SERIAL
  static unsigned long lastLog = 0;
  if (now - lastLog >= SERIAL_LOG_PERIOD_MS) {
    lastLog = now;
    LOG("T: %.1f C  Set: %d C  CJ: %.1f C  Out: %.0f%%  Heater: %s\n",
        temperature, setpoint, cjTemperature, pidOutput, heaterOn ? "ON" : "OFF");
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
    if (latchedFault != FAULT_NONE || setpoint == 0) resetPid();
    tipReady = false;
    return;
  }

  double error = (double)setpoint - temperature;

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

const char *sensorErrorText(SensorError e) {
  switch (e) {
    case SENSOR_OPEN:    return "OPEN";
    case SENSOR_NO_CHIP: return "NOCHIP";
    case SENSOR_RANGE:   return "RANGE";
    default:             return "ERROR";
  }
}

void showDisplay() {
  char buf[16];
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
      snprintf(buf, sizeof(buf), "NO HEAT RISE");
    }
    printCentered(buf, 1, 36);
    printCentered("hold:reset", 2, 46);
    display.display();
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

  // ---- Bottom row (y 45..60): setpoint on the left ----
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

  // ---- Bottom row, right column (x 88..127) ----
  if (powerState == POWER_ACTIVE) {
    if (tipReady) {
      display.setTextSize(1);
      display.setCursor(92, 45);
      display.print("RDY");
    }
    if (heaterOn || pidOutput > 0) {
      // Filled = heater on right now, outline = heating this window
      if (heaterOn) display.fillCircle(123, 48, 3, SSD1306_WHITE);
      else          display.drawCircle(123, 48, 3, SSD1306_WHITE);
    }

    unsigned long idleMs = millis() - lastActivityTime;
    if (setpoint > 0 && idleMs < SLEEP_TIMEOUT_MS &&
        SLEEP_TIMEOUT_MS - idleMs <= COUNTDOWN_SHOW_MS) {
      snprintf(buf, sizeof(buf), "%lus", (SLEEP_TIMEOUT_MS - idleMs + 999) / 1000);
      printRightAligned(buf, 1, 55);
    }
  }

  display.display();
}
