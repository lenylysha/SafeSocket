/*
  SafeSocket : Smart Overheat Protection Extension (ITT270)
  Same structure as the group sketch, remapped for the ESP32 DevKit (30-pin).
  Board : Tools > Board > esp32 > ESP32 Dev Module
  Libraries (Library Manager): OneWire, DallasTemperature, ESP32Servo,
                               Adafruit SSD1306, Adafruit GFX, Blynk (optional)

  Logic per channel:  Power = NOT(T) AND NOT(O)   (T = over-temp, O = overload)
  States: NORMAL -> WARNING -> TRIPPED (latched until fault cleared + reset pressed)
  On TRIP: relay cuts power FIRST, then servo ejects the plug.
  Alarm:   buzzer + red LED stay ON from WARNING until reset (no time limit).

  Extra safety added to the group sketch
    - Over-temp must be seen on 3 readings in a row (ignores one-off glitches)
    - The DS18B20 power-on value of 85.0 C is ignored
    - A disconnected probe (-127) counts as a fault after 3 readings
    - Reset only works after the probe has cooled below the warning temperature

  Pins (GPIO numbers)
    GPIO4            DS18B20 data (both probes on same bus, 4.7k pull-up to 3.3V)
    GPIO34           Potentiometer middle pin (test mode: fake temperature for CH1)
    GPIO25 / GPIO13  Relay IN1 / IN2   (relay VCC to 5V)
    GPIO18 / GPIO19  Eject servo CH1 / CH2 (power the servo from the buck 5V, not from a pin)
    GPIO27 / GPIO23  Overload button CH1 / CH2 (other leg to GND, LOW = overload)
    GPIO26           Reset button (other leg to GND)
    GPIO14           Active buzzer (+)
    GPIO32           Red LED    (through 220 ohm) = alarm
    GPIO33           Yellow LED (through 220 ohm) = system OK
    GPIO21 (SDA) / GPIO22 (SCL)  0.96" OLED, address 0x3C, VDD to 3V3
  Note: ESP32 pins are 3.3V logic only (not 5V tolerant).
*/

// #define USE_BLYNK   // <- uncomment when Blynk is set up

#ifdef USE_BLYNK
  #define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
  #define BLYNK_TEMPLATE_NAME "SafeSocket"
  #define BLYNK_AUTH_TOKEN    "YOUR_TOKEN"
  #include <WiFi.h>
  #include <BlynkSimpleEsp32.h>
  char ssid[] = "YOUR_WIFI";
  char pass[] = "YOUR_PASSWORD";
#endif

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <ESP32Servo.h>

// ---------- Mode switches ----------
const bool USE_PROBES  = false;  // false = potentiometer fakes CH1 temperature, true = DS18B20 probes
const bool USE_EJECTOR = false;  // set true once the servos are connected
#define NUM_CH 2                 // set to 1 if only one probe/channel is connected

// ---------- Pins ----------
#define ONE_WIRE_PIN 4
#define POT_PIN      34
#define BUZZER_PIN   14
#define RED_LED      32
#define YELLOW_LED   33
#define RESET_PIN    26
const int RELAY_PIN[2]    = {25, 13};
const int SERVO_PIN[2]    = {18, 19};
const int OVERLOAD_PIN[2] = {27, 23};

// Most 2-channel relay modules are active-LOW. Swap these two if yours is not.
#define RELAY_ON  LOW
#define RELAY_OFF HIGH

// Servo angles
const int SERVO_HOME  = 0;    // resting
const int SERVO_EJECT = 90;   // pushes plug out (tune to your mechanism)

// ---------- Thresholds (changeable from dashboard) ----------
float warnTemp = 45.0;   // deg C -> WARNING (buzzer + red LED on)
float tripTemp = 55.0;   // deg C -> TRIP (cut off + eject)

const int CONFIRM_READS = 3;   // readings in a row needed to confirm a fault

enum State { NORMAL, WARNING, TRIPPED };
State state[2] = {NORMAL, NORMAL};
float temp[2]  = {25.0, 25.0};
int hotCount[2]   = {0, 0};
int faultCount[2] = {0, 0};

OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Servo ejector[2];

unsigned long lastRead = 0, lastDisp = 0;

#ifdef USE_BLYNK
BLYNK_WRITE(V10) { warnTemp = param.asFloat(); }   // dashboard sliders
BLYNK_WRITE(V11) { tripTemp = param.asFloat(); }
#endif

// Potentiometer -> fake temperature, 20 to 100 deg C (averaged to reduce noise)
float readPotTemp() {
  long sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(POT_PIN);
  float avg = sum / 16.0;
  return 20.0 + (avg / 4095.0) * 80.0;
}

// Read the sensors and update the confirmation counters
void readTemps() {
  if (USE_PROBES) {
    sensors.requestTemperatures();
    for (int i = 0; i < NUM_CH; i++) {
      float t = sensors.getTempCByIndex(i);
      if (t == DEVICE_DISCONNECTED_C) {          // -127: no sensor
        faultCount[i]++;
        hotCount[i] = 0;
      } else if (t == 85.0) {                    // power-on default value: ignore it
        // keep the previous temperature and counters
      } else {
        temp[i] = t;
        faultCount[i] = 0;
        hotCount[i] = (t >= tripTemp) ? hotCount[i] + 1 : 0;
      }
    }
  } else {
    temp[0] = readPotTemp();                      // CH1 follows the potentiometer
    temp[1] = 25.0;                               // CH2 idle in test mode
    hotCount[0] = (temp[0] >= tripTemp) ? hotCount[0] + 1 : 0;
    hotCount[1] = 0;
    faultCount[0] = faultCount[1] = 0;
  }
}

bool overTemp(int ch) {
  // confirmed hot, or the sensor is missing: treat both as a fault for safety
  return (hotCount[ch] >= CONFIRM_READS) || (faultCount[ch] >= CONFIRM_READS);
}
bool overload(int ch) { return digitalRead(OVERLOAD_PIN[ch]) == LOW; }

void tripChannel(int ch) {
  digitalWrite(RELAY_PIN[ch], RELAY_OFF);   // 1) cut the load
  delay(500);                               // 2) let current stop
  if (USE_EJECTOR) ejector[ch].write(SERVO_EJECT);   // 3) push the plug out
  state[ch] = TRIPPED;
  Serial.printf("CH%d TRIPPED (%.1fC)\n", ch + 1, temp[ch]);
#ifdef USE_BLYNK
  Blynk.logEvent("overheat", String("Channel ") + (ch + 1) + " tripped!");
#endif
}

void resetChannel(int ch) {
  if (USE_EJECTOR) ejector[ch].write(SERVO_HOME);
  digitalWrite(RELAY_PIN[ch], RELAY_ON);
  hotCount[ch] = 0;
  faultCount[ch] = 0;
  state[ch] = NORMAL;
  Serial.printf("CH%d reset\n", ch + 1);
}

void updateChannel(int ch, bool resetPressed) {
  switch (state[ch]) {
    case NORMAL:
      if (overTemp(ch) || overload(ch))       tripChannel(ch);
      else if (temp[ch] >= warnTemp)          state[ch] = WARNING;
      break;
    case WARNING:
      if (overTemp(ch) || overload(ch))       tripChannel(ch);
      else if (temp[ch] < warnTemp - 2.0)     state[ch] = NORMAL; // 2C hysteresis
      break;
    case TRIPPED:
      // latch: reset only when the fault is gone, the probe has cooled, and the button is pressed
      if (resetPressed && !overload(ch) && !overTemp(ch) &&
          faultCount[ch] == 0 && temp[ch] < warnTemp) resetChannel(ch);
      break;
  }
}

void updateAlerts() {
  bool anyAlarm = false;
  for (int i = 0; i < NUM_CH; i++) {
    if (state[i] == WARNING || state[i] == TRIPPED) anyAlarm = true;
  }
  digitalWrite(BUZZER_PIN, anyAlarm ? HIGH : LOW);   // stays on until reset or cooled
  digitalWrite(RED_LED,    anyAlarm ? HIGH : LOW);
  digitalWrite(YELLOW_LED, anyAlarm ? LOW  : HIGH);  // yellow = all OK
}

const char* stateName(State s) {
  return s == NORMAL ? "OK  " : (s == WARNING ? "WARN" : "TRIP");
}

void updateDisplay() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print("SAFESOCKET");
  display.print(USE_PROBES ? "" : "  (test)");
  for (int i = 0; i < 2; i++) {
    char line[24];
    if (USE_PROBES && faultCount[i] >= CONFIRM_READS) {
      snprintf(line, sizeof(line), "CH%d NO SENSOR %s", i + 1, stateName(state[i]));
    } else {
      snprintf(line, sizeof(line), "CH%d %5.1fC %s%s", i + 1, temp[i],
               stateName(state[i]), overload(i) ? " OL" : "");
    }
    display.setCursor(0, 16 + i * 14);
    display.print(line);
  }
  display.setCursor(0, 48);
  display.printf("Warn %.0f  Trip %.0f", warnTemp, tripTemp);
  display.display();
}

void setup() {
  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(RESET_PIN, INPUT_PULLUP);
  for (int i = 0; i < 2; i++) {
    pinMode(RELAY_PIN[i], OUTPUT);
    pinMode(OVERLOAD_PIN[i], INPUT_PULLUP);
    digitalWrite(RELAY_PIN[i], RELAY_ON);
    if (USE_EJECTOR) {
      ejector[i].setPeriodHertz(50);
      ejector[i].attach(SERVO_PIN[i], 500, 2400);
      ejector[i].write(SERVO_HOME);
    }
  }
  sensors.begin();
  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found - check wiring or try address 0x3D");
  }
  display.clearDisplay();
  display.display();
  if (USE_PROBES) {
    Serial.printf("Probes found: %d\n", sensors.getDeviceCount());
  }
#ifdef USE_BLYNK
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
#endif
}

void loop() {
#ifdef USE_BLYNK
  Blynk.run();
#endif
  bool resetPressed = (digitalRead(RESET_PIN) == LOW);

  unsigned long readEvery = USE_PROBES ? 1000 : 100;   // pot is read faster for a snappy demo
  if (millis() - lastRead >= readEvery) {
    lastRead = millis();
    readTemps();
#ifdef USE_BLYNK
    Blynk.virtualWrite(V0, temp[0]);
    Blynk.virtualWrite(V1, temp[1]);
    Blynk.virtualWrite(V2, (int)state[0]);
    Blynk.virtualWrite(V3, (int)state[1]);
#endif
  }

  for (int i = 0; i < NUM_CH; i++) updateChannel(i, resetPressed);
  updateAlerts();

  if (millis() - lastDisp >= 200) { lastDisp = millis(); updateDisplay(); }
}
