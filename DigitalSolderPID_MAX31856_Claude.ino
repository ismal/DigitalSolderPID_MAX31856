#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MAX31856.h>
#include <Preferences.h>

Preferences preferences;
// =====================================================
// OLED
// =====================================================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDRESS 0x3C
#define OLED_SDA 8
#define OLED_SCL 9

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// =====================================================
// ROTARY ENCODER - EC11
// =====================================================
#define ENCODER_A 0
#define ENCODER_B 1

volatile uint8_t encoderState = 0;
volatile int encoderAccumulator = 0;

// =====================================================
// PUSH BUTTON
// =====================================================
#define BUTTON_PIN 2
int lastButtonState = HIGH;

// =====================================================
// MAX31856
// =====================================================
#define MAX31856_DO   5  // MAX31856 SDO -> ESP32 input
#define MAX31856_CS   7
#define MAX31856_CLK  4
#define MAX31856_DI   3  // ESP32 output -> MAX31856 SDI

Adafruit_MAX31856 thermocouple(
  MAX31856_CS,
  MAX31856_DI,
  MAX31856_DO,
  MAX31856_CLK
);
const double MIN_SAFE_TEMPERATURE = -10.0;
float cjTemperature = NAN;   // cold-junction (board) temperature
bool tipReady = false;
bool justWokeFromStandby = false;
unsigned long lastEncoderActivity = 0;
const unsigned long WAKE_SETTLE_MS = 400;  // ms of stillness to "commit" the wake

// =====================================================
// OUTPUT
// =====================================================
#define OUTPUT_PIN 10
bool displayDirty = false;

// =====================================================
// VARIABLES
// =====================================================
int setpoint = 100;
double temperature = NAN;

// =====================================================
// PID CONTROLLER
// =====================================================
double pidOutput = 0;
bool pidInitialized = false;

// Start with these values and tune them
//double Kp = 8.0;
//double Ki = 0.05;
//double Kd = 20.0;

// suggested by CLaude 
double Kp = 5.0;    // proportional band = 20°C
double Ki = 0.1;    // faster integral, but halve the windup ceiling below
double Kd = 8.0;    // lighter D gain; the filter taus already do the smoothing

double pidIntegral = 0;
double pidLastTemperature = NAN;
unsigned long pidLastTime = 0;

// Time-proportional output window
const unsigned long PID_WINDOW = 2000;  // 2 seconds
const double MAX_SAFE_TEMPERATURE = 550.0;
unsigned long pidWindowStart = 0;

double filteredTemperature = NAN;
double filteredRate = 0.0;
const double TEMP_FILTER_TAU = 0.75;  // seconds
const double RATE_FILTER_TAU = 0.50;  // seconds

bool setpointDirty = false;
unsigned long lastSetpointChange = 0;
const unsigned long SAVE_DELAY_MS = 2000;  // save 2 s after last change

const unsigned long SLEEP_TIMEOUT_MS = 15UL * 60UL * 1000UL;  // 15 minutes
const int STANDBY_TEMPERATURE = 150;                            // °C while sleeping
unsigned long lastActivityTime = 0;
bool inStandby = false;
int activeSetpoint = 0;  // remembers setpoint before sleep

// =====================================================
// ENCODER QUADRATURE TABLE
// =====================================================
//
//     Clockwise:
//     00 → 01 → 11 → 10 → 00
//
//     Counter-clockwise:
//     00 → 10 → 11 → 01 → 00
//
// =====================================================
static const DRAM_ATTR int8_t transitionTable[4][4] = {

  // New state:
  //  00   01   10   11

  {  0,  -1,   1,   0 },   // Old = 00
  {  1,   0,   0,  -1 },   // Old = 01
  { -1,   0,   0,   1 },   // Old = 10
  {  0,   1,  -1,  0 }     // Old = 11
};

void IRAM_ATTR encoderISR() {
    uint8_t a = digitalRead(ENCODER_A);
    uint8_t b = digitalRead(ENCODER_B);
    uint8_t newState = (a << 1) | b;
    if (newState != encoderState) {
        encoderAccumulator += transitionTable[encoderState][newState];
        encoderState = newState;
    }
}

// =====================================================
// SETUP
// =====================================================
void setup() {

  // ===================================================
  // SERIAL
  // ===================================================
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("System starting...");

  // ===================================================
  // OLED
  // ===================================================
  Wire.begin(OLED_SDA, OLED_SCL);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println("OLED failed!");
    while (true) {
      delay(100);
    }
  }

  // ===================================================
  // ENCODER
  // ===================================================
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B,INPUT_PULLUP);

  
  // Read initial encoder state
  encoderState = (digitalRead(ENCODER_A) << 1) | digitalRead(ENCODER_B);
  Serial.print("Encoder initial state: ");
  Serial.println(encoderState);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), encoderISR, CHANGE);
  
  // ===================================================
  // BUTTON
  // ===================================================
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  lastButtonState = digitalRead(BUTTON_PIN);

  // ===================================================
  // OUTPUT
  // ===================================================
  pinMode(OUTPUT_PIN, OUTPUT);
  digitalWrite(OUTPUT_PIN, LOW);

  if (!thermocouple.begin()) {
    Serial.println("MAX31856 initialization failed");
    while (true) {
      digitalWrite(OUTPUT_PIN, LOW);
      delay(100);
    }
  }
  
  // Select ONE type after you have identified the sensor:
  thermocouple.setThermocoupleType(MAX31856_TCTYPE_E);
  // thermocouple.setThermocoupleType(MAX31856_TCTYPE_J);
  
  thermocouple.setNoiseFilter(MAX31856_NOISE_FILTER_50HZ);
  thermocouple.setConversionMode(MAX31856_CONTINUOUS);
  
  // Open non-volatile storage
  preferences.begin("settings", false);
  
  // Load saved setpoint
  // If nothing has been saved yet, use 0
  setpoint = preferences.getInt("setpoint", 0);
  
  Serial.print("Loaded setpoint: ");
  Serial.println(setpoint);

  lastActivityTime = millis();
  
  // ===================================================
  // INITIAL OLED
  // ===================================================
  showDisplay();
  Serial.println("System ready.");
}

// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  // ---------------------------------------------------
  // Encoder
  // ---------------------------------------------------
  handleEncoder();

  // ---------------------------------------------------
  // Button
  // ---------------------------------------------------
  handleButton();
  
  // Auto-sleep
  if (!inStandby && setpoint > 0 &&
      (millis() - lastActivityTime >= SLEEP_TIMEOUT_MS)) {
      activeSetpoint = setpoint;
      setpoint = STANDBY_TEMPERATURE;
      inStandby = true;
      displayDirty = true;
      Serial.println("Entering standby");
  }

  if (setpointDirty && (millis() - lastSetpointChange >= SAVE_DELAY_MS)) {
    saveSetpoint();
    setpointDirty = false;
  }
  
  // ---------------------------------------------------
  // Read MAX31856 every 250 ms
  // ---------------------------------------------------
  static unsigned long lastTemperatureRead = 0;
  if (millis() - lastTemperatureRead >= 250) {
    lastTemperatureRead = millis();
    readTemperature();
    controlOutput();
    displayDirty = true;  // always redraw on new temperature
  }

  if (displayDirty) {
    displayDirty = false;
    showDisplay();
  }
}

void saveSetpoint() {
  preferences.putInt("setpoint", setpoint);
  Serial.print("Saved setpoint: ");
  Serial.println(setpoint);
}

// =====================================================
// READ MAX31856
// =====================================================
void readTemperature() {
  float measured = thermocouple.readThermocoupleTemperature();
  cjTemperature = thermocouple.readCJTemperature();
  uint8_t fault = thermocouple.readFault();
  
  if (fault != 0 || !isfinite(measured) || measured < MIN_SAFE_TEMPERATURE || measured > MAX_SAFE_TEMPERATURE) {    
    if (measured > MAX_SAFE_TEMPERATURE) {
        Serial.println("!!! OVER TEMPERATURE !!!");
    } else if (fault != 0) {
        Serial.print("MAX31856 fault: 0x");
        Serial.println(fault, HEX);
    } else {
        Serial.println("Temperature out of range");
    }
    temperature = NAN;
  } else {
    temperature = measured;
    Serial.print("Temperature: ");  Serial.print(temperature, 1);
    Serial.print(" C    Setpoint: "); Serial.print(setpoint);
    Serial.print(" C    CJ: ");     Serial.print(cjTemperature, 1);  // ← add
    Serial.print(" C    Output: ");
    Serial.println(digitalRead(OUTPUT_PIN) ? "ON" : "OFF");
  }
}

void wakeFromStandby() {
    if (inStandby) {
        setpoint = activeSetpoint;
        inStandby = false;
        Serial.println("Waking from standby");
        displayDirty = true;
    }
    lastActivityTime = millis();
}

// =====================================================
// HANDLE ENCODER
// =====================================================
void handleEncoder() {
    // Once the knob has been still for WAKE_SETTLE_MS, the wake is "committed"
    // and subsequent turns change the setpoint normally
    if (justWokeFromStandby &&
        (millis() - lastEncoderActivity >= WAKE_SETTLE_MS)) {
        justWokeFromStandby = false;
    }

    noInterrupts();
    int acc = encoderAccumulator;
    interrupts();

    if (acc >= 4) {
        noInterrupts();
        encoderAccumulator -= 4;
        interrupts();

        bool wasInStandby = inStandby;
        wakeFromStandby();
        if (wasInStandby) justWokeFromStandby = true;
        lastEncoderActivity = millis();

        if (!justWokeFromStandby) {
            setpoint = constrain(setpoint + 5, 0, 600);
            setpointDirty = true;
            lastSetpointChange = millis();
            Serial.print("Encoder CW -> Setpoint: ");
            Serial.println(setpoint);
        }
        displayDirty = true;
    }

    if (acc <= -4) {
        noInterrupts();
        encoderAccumulator += 4;
        interrupts();

        bool wasInStandby = inStandby;
        wakeFromStandby();
        if (wasInStandby) justWokeFromStandby = true;
        lastEncoderActivity = millis();

        if (!justWokeFromStandby) {
            setpoint = constrain(setpoint - 5, 0, 600);
            setpointDirty = true;
            lastSetpointChange = millis();
            Serial.print("Encoder CCW -> Setpoint: ");
            Serial.println(setpoint);
        }
        displayDirty = true;
    }
}                                                                                                                                                                                                    

// =====================================================
// HANDLE BUTTON
// =====================================================

void handleButton() {
    static unsigned long pressTime = 0;
    static bool longPressHandled = false;
    int current = digitalRead(BUTTON_PIN);

    if (lastButtonState == HIGH && current == LOW) {
        if (millis() - pressTime > 50) {
            pressTime = millis();
            longPressHandled = false;
        }
    }

    // Long press: turn heater off
    if (current == LOW && !longPressHandled &&
        (millis() - pressTime >= 1000)) {
        longPressHandled = true;
        setpoint = 0;
        inStandby = false;
        wakeFromStandby();   // resets lastActivityTime
        setpointDirty = true;
        lastSetpointChange = millis();
        displayDirty = true;
        Serial.println("Long press -> heater OFF");
    }

    // Short press: increment setpoint (only on release to avoid double-firing)
    if (lastButtonState == LOW && current == HIGH && !longPressHandled) {
        wakeFromStandby();
        setpoint = constrain(setpoint + 50, 0, 600);
        setpointDirty = true;
        lastSetpointChange = millis();
        displayDirty = true;
    }

    lastButtonState = current;
}

// =====================================================
// CONTROL GPIO 10
// =====================================================
void controlOutput() {
  // ---------------------------------------------------
  // Safety: invalid thermocouple reading
  // ---------------------------------------------------
  if (isnan(temperature)) {
    digitalWrite(OUTPUT_PIN, LOW);
    pidIntegral = 0;
    pidOutput = 0;
    pidLastTemperature = NAN;
    filteredTemperature = NAN;
    filteredRate = 0.0;
    pidInitialized = false;
    return;
  }
  
  // NOTE: this block is currently unreachable — readTemperature() already
  // converts out-of-range readings to NaN, which is caught above.
  // Kept as a safety net in case readTemperature() is ever changed.
  if (temperature >= MAX_SAFE_TEMPERATURE) {
    digitalWrite(OUTPUT_PIN, LOW);
    pidOutput = 0;
    pidIntegral = 0;
    pidLastTemperature = NAN;
    pidInitialized = false;
    filteredTemperature = NAN;
    filteredRate = 0.0;
    Serial.println("!!! OVER TEMPERATURE !!!");
    return;
  }
  
  // ---------------------------------------------------
  // Setpoint 0 = heater OFF
  // ---------------------------------------------------
  if (setpoint == 0) {
    digitalWrite(OUTPUT_PIN, LOW);
    pidIntegral = 0;
    pidOutput = 0;
    pidLastTemperature = NAN;
    filteredRate = 0.0;
    filteredTemperature = NAN;
    pidInitialized = false;
    return;
  }

  // ---------------------------------------------------
  // PID timing
  // ---------------------------------------------------
  unsigned long now = millis();
  if (!pidInitialized) {
      pidInitialized = true;
      pidLastTime = now;
      filteredTemperature = temperature;
      pidLastTemperature = temperature;
      filteredRate = 0.0;
      pidWindowStart = now;
      return;
  }

  double dt = (now - pidLastTime) / 1000.0;

  // Don't run PID with an invalid/very small time interval
  if (dt <= 0) {
    return;
  }

  pidLastTime = now;

  // ---------------------------------------------------
  // Error
  // ---------------------------------------------------
  double error = (double)setpoint - temperature;

  // ---------------------------------------------------
  // Proportional
  // ---------------------------------------------------
  double P = Kp * error;

  // ---------------------------------------------------
  // Integral
  // ---------------------------------------------------
  pidIntegral += error * dt;

  // Anti-windup
  // Limit integral contribution
  
  //double maxIntegral = 100.0 / Ki;
  // Suggested by Claude 
  //Anti-windup ceiling: max integral contribution = 50%
  double maxIntegral = 50.0 / Ki;   // = 500
  if (pidIntegral > maxIntegral) {
    pidIntegral = maxIntegral;
  }

  if (pidIntegral < -maxIntegral) {
    pidIntegral = -maxIntegral;
  }

  double I = Ki * pidIntegral;

  // ---------------------------------------------------
  // Derivative
  //
  // Derivative is based on temperature rather than
  // error, which avoids a large derivative kick when
  // the setpoint changes.
  // ---------------------------------------------------

//  double D = 0;
//
//  if (!isnan(pidLastTemperature)) {
//    double temperatureRate = (temperature - pidLastTemperature) / dt;
//    D = -Kd * temperatureRate;
//  }
//  
//  pidLastTemperature = temperature;
    
    // Smooth the measured temperature.
    if (isnan(filteredTemperature)) {
      filteredTemperature = temperature;
      pidLastTemperature = temperature;
      filteredRate = 0.0;
    }
    
    double alphaT = dt / (TEMP_FILTER_TAU + dt);
    filteredTemperature += alphaT * (temperature - filteredTemperature);
    
    // Calculate the rate of change of the smoothed temperature.
    double rate = (filteredTemperature - pidLastTemperature) / dt;
    pidLastTemperature = filteredTemperature;
    
    // Smooth the rate as well, to prevent noisy D output.
    double alphaD = dt / (RATE_FILTER_TAU + dt);
    filteredRate += alphaD * (rate - filteredRate);
    double D = -Kd * filteredRate;


    if (filteredRate < -50.0 / 1.0) {   // faster than 50°C/s drop
      digitalWrite(OUTPUT_PIN, LOW);
      pidInitialized = false;
      Serial.println("Tip removed — heater cut");
      return;
    }
    
  // ---------------------------------------------------
  // PID output
  // ---------------------------------------------------
  pidOutput = P + I + D;
  
  // Tip is "ready" when within 5°C of setpoint and output is low
  tipReady = (!isnan(temperature) &&
            abs((double)setpoint - temperature) <= 5.0 &&
            pidOutput < 20.0);
  // ---------------------------------------------------
  // Limit output to 0-100%
  // ---------------------------------------------------

  if (pidOutput > 100) {
    pidOutput = 100;
  }

  if (pidOutput < 0) {
    pidOutput = 0;
  }

  // ---------------------------------------------------
  // Time-proportional heater control
  // ---------------------------------------------------

  if (now - pidWindowStart >= PID_WINDOW) {
    pidWindowStart = now;
  }

  unsigned long elapsed = now - pidWindowStart;
  unsigned long onTime = (unsigned long)(PID_WINDOW * (pidOutput / 100.0));

  if (elapsed < onTime) {
    digitalWrite(OUTPUT_PIN, HIGH);
  } else {
    digitalWrite(OUTPUT_PIN, LOW);
  }
}

// =====================================================
// OLED DISPLAY
// =====================================================
void showDisplay() {
  display.clearDisplay();

  // PID demand bar: 0–100% across the screen
  const int barX = 0;
  const int barY = 0;
  const int barW = 128;
  const int barH = 5;
  
  display.drawRect(barX, barY, barW, barH, SSD1306_WHITE);
  int fillW = (int)round((barW - 2) * constrain(pidOutput, 0.0, 100.0) / 100.0);
  if (fillW > 0) {
    display.fillRect(barX + 1, barY + 1, fillW, barH - 2, SSD1306_WHITE);
  }
  display.setTextColor(SSD1306_WHITE);

  // Cold-junction temperature: top-right, small text
  if (!isnan(cjTemperature) && !inStandby && !isnan(temperature)) {
    char cjText[8];
    snprintf(cjText, sizeof(cjText), "%.0fC", cjTemperature);
    display.setTextSize(1);
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds(cjText, 0, 0, &x1, &y1, &w, &h);
    display.setCursor(SCREEN_WIDTH - w, 7);  // right-aligned, y=7
    display.print(cjText);
  }
  // ===================================================
  // TEMPERATURE
  // ===================================================
  if (isnan(temperature)) {
    display.setTextSize(3);
    display.setCursor(20, 11);
    display.print("ERROR");
  } else if (inStandby) {
    // Show ZZZ centred in the temperature area
    display.setTextSize(4);
    int16_t x1, y1;
    uint16_t w, h;
    display.getTextBounds("ZZZ", 0, 0, &x1, &y1, &w, &h);
    display.setCursor((SCREEN_WIDTH - w) / 2, 11);
    display.print("ZZZ");

  } else {
    char tempText[8];
    snprintf(tempText, sizeof(tempText), "%.0f", temperature);
    // Large temperature
    display.setTextSize(4);
    int16_t x1;
    int16_t y1;
    uint16_t w;
    uint16_t h;
    display.getTextBounds(tempText, 0, 0, &x1, &y1, &w, &h);

    // Center temperature + °C
    int x = (SCREEN_WIDTH - w - 20) / 2;
    int y = 11;
    display.setCursor(x, y);
    display.print(tempText);

    // -------------------------------------------------
    // Degree symbol
    // -------------------------------------------------
    display.drawCircle( x + w + 4,y + 3, 2,SSD1306_WHITE);
    // -------------------------------------------------
    // C
    // -------------------------------------------------
    display.setTextSize(2);
    display.setCursor(x + w + 10,y + 8);
    display.print("C");
  }
  // ===================================================
  // SETPOINT
  // ===================================================
  display.setTextSize(2);
  display.setCursor(1, 45);
  if (inStandby) {
      display.print("STBY ");
      display.print(activeSetpoint);  // show what it will return to
  } else {
      display.print("set:");
      display.print(setpoint);
  }
  if (!inStandby && tipReady) {
    display.setTextSize(1);
    display.setCursor(90, 49);
    display.print("RDY");
  }
  
  // ===================================================
  // OUTPUT STATUS / IDLE COUNTDOWN
  // ===================================================
  unsigned long idleMs = millis() - lastActivityTime;
  unsigned long remainingMs = (idleMs < SLEEP_TIMEOUT_MS)
                                ? (SLEEP_TIMEOUT_MS - idleMs)
                                : 0;
  
  if (inStandby) {
      // Nothing here — bottom row already shows "STBY xxx"
  
  } else if (setpoint > 0 && remainingMs <= 60000) {
      // Countdown: show remaining seconds in small text
      display.setTextSize(2);
      display.setCursor(101, 45);
      display.print(remainingMs / 1000);
      display.print("s");
  
  } else {
      // Normal heater-active indicator
      display.setTextSize(2);
      display.setCursor(114, 45);
      if (digitalRead(OUTPUT_PIN)) {
          display.print("*");
      }
  }
  display.display();
}
