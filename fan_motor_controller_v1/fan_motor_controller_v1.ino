/*
                                Tecno Smart
01202786234 - 01093978618

*/ 
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <OneButton.h>
#include <ESP32Encoder.h>

const int PIN_ACS       = 34;   // current sensor
const int PIN_IR        = 35;   // speed sensor
const int PIN_TEMP      = 32;   // temperature sensor
const int PIN_BTN_START = 4;    // bu1 - start / stop
const int PIN_BTN_SPEED = 33;   // bu2 - next speed
const int PIN_BTN_RESET = 14;   // bu3 - clears the alarm (hold 3 sec = restart)
const int PIN_BTN_PAGE  = 13;   // bu4 - next screen (hold = auto flip on/off)
const int PIN_BUZZER    = 23;
const int RELAY_PINS[4] = {16, 17, 18, 19};   // first one is the neutral, then speed 1, 2, 3

// limits, change them to fit your motor
const float TEMP_MAX    = 60.0;   // too hot (C)
const float CURRENT_MAX = 5.0;    // too much current (A)
const float VIB_MAX     = 0.40;   // too much shaking (g)
const int RPM_MIN       = 40;     // too slow, same for all 3 speeds
const int IR_PULSES_PER_REV = 1;  // how many times the beam gets cut in one turn
const int PIN_IR_DUMMY  = 27;     // not used, the encoder library just needs a 2nd pin 

// times in ms
const unsigned long GRACE_MS         = 3000;   // after start, dont check current / vibration / speed yet
const unsigned long FAULT_DELAY_MS   = 2000;   // a problem has to stay this long before we stop the motor
const unsigned long DEAD_TIME_MS     = 80;    // small pause between one speed off and the next one on
const unsigned long LONG_PRESS_MS    = 800;    // long press on bu4
const unsigned long RESTART_PRESS_MS = 3000;   // long press on bu3
const unsigned long AUTO_PAGE_MS     = 2000;   // how long each screen stays in auto mode

// relay module is low trigger, buzzer turns on with HIGH
const int RELAY_ON   = LOW;
const int RELAY_OFF  = HIGH;
const int BUZZER_ON  = HIGH;
const int BUZZER_OFF = LOW;

const float ACS_MV_PER_A = 100.0;   // ACS712 20A gives 100 mV for each amp
const float ACS_RATIO    = 1.5;     // because of the voltage divider (10k on top, 2 x 10k on the bottom)

const int MPU_ADDR = 0x68;

enum State { STOPPED, WAITING, RUNNING, FAULT };   // WAITING = short pause while changing speed
State state = STOPPED;
const char *faultName = "";    // what failed (TEMP, CURRENT...)
char faultReason[20] = "";     // the numbers, shown on line 2 of the lcd
int speedNo = 1;               // selected speed, 1 to 3
int page = 0;                  // which lcd screen, 0 or 1
bool autoPage = false;         // true = screens flip by themselves
unsigned long switchMs = 0, runMs = 0, pageMs = 0;   // time stamps: speed change, motor start, last page flip

float tempC = 0, currentA = 0, vibration = 0;   // latest readings
int rpm = 0;
bool tempOk = false, mpuOk = false;             // false = sensor not answering

ESP32Encoder encoder;   // counts the ir pulses

LiquidCrystal_I2C lcd(0x27, 16, 2);
OneWire oneWire(PIN_TEMP);
DallasTemperature tempSensor(&oneWire);

OneButton btnStart(PIN_BTN_START, true, true);
OneButton btnSpeed(PIN_BTN_SPEED, true, true);
OneButton btnReset(PIN_BTN_RESET, true, true);
OneButton btnPage(PIN_BTN_PAGE, true, true);

void setRelay(int i, bool on) {
  digitalWrite(RELAY_PINS[i], on ? RELAY_ON : RELAY_OFF);
}

void allRelaysOff() {
  for (int i = 3; i >= 0; i--) setRelay(i, false);
}

void startSpeed() {
  for (int i = 1; i <= 3; i++) setRelay(i, false);
  setRelay(0, true);
  switchMs = millis();
  state = WAITING;
}

void stopMotor() {
  allRelaysOff();
  state = STOPPED;
}

void updateMotor() {
  if (state == WAITING && millis() - switchMs >= DEAD_TIME_MS) {
    setRelay(speedNo, true);
    runMs = millis();
    state = RUNNING;
  }
}

void triggerFault(const char *name, const char *reason) {
  faultName = name;
  snprintf(faultReason, sizeof(faultReason), "%s", reason);
  allRelaysOff();
  state = FAULT;
}

void resetAll() {
  allRelaysOff();
  state = STOPPED;
  faultName = "";
  faultReason[0] = 0;
  speedNo = 1;
  page = 0;
  autoPage = false;
}

bool confirmed(bool condition, unsigned long &sinceMs) {
  if (!condition) {
    sinceMs = 0;
    return false;
  }
  if (sinceMs == 0) sinceMs = millis();
  return millis() - sinceMs >= FAULT_DELAY_MS;
}

void checkFaults() {
  static unsigned long tempErrMs = 0, tempHighMs = 0, currentMs = 0;
  static unsigned long mpuMs = 0, vibMs = 0, rpmMs = 0;

  if (state != RUNNING) {
    tempErrMs = tempHighMs = currentMs = mpuMs = vibMs = rpmMs = 0;
    return;
  }
  char reason[20];

  if (confirmed(!tempOk, tempErrMs)) {
    triggerFault("TEMP", "SENSOR ERROR");
    return;
  }
  if (confirmed(tempOk && tempC > TEMP_MAX, tempHighMs)) {
    snprintf(reason, sizeof(reason), "%.1fC > %.1fC", tempC, TEMP_MAX);
    triggerFault("TEMP", reason);
    return;
  }

  if (millis() - runMs < GRACE_MS) {
    currentMs = mpuMs = vibMs = rpmMs = 0;
    return;
  }

  if (confirmed(currentA > CURRENT_MAX, currentMs)) {
    snprintf(reason, sizeof(reason), "%.1fA > %.1fA", currentA, CURRENT_MAX);
    triggerFault("CURRENT", reason);
  } else if (confirmed(!mpuOk, mpuMs)) {
    triggerFault("VIBRATION", "MPU NOT FOUND");
  } else if (confirmed(mpuOk && vibration > VIB_MAX, vibMs)) {
    snprintf(reason, sizeof(reason), "%.2fg > %.2fg", vibration, VIB_MAX);
    triggerFault("VIBRATION", reason);
  } else if (confirmed(rpm < RPM_MIN, rpmMs)) {
    snprintf(reason, sizeof(reason), "RPM %d < %d", rpm, RPM_MIN);
    triggerFault("SPEED", reason);
  }
}

void updateBuzzer() {
  bool beep = (state == FAULT) && ((millis() / 250) % 2 == 0);
  digitalWrite(PIN_BUZZER, beep ? BUZZER_ON : BUZZER_OFF);
}

void readTemperature() {
  static bool waiting = false;
  static unsigned long requestMs = 0;

  if (!waiting) {
    tempSensor.requestTemperatures();
    requestMs = millis();
    waiting = true;
  } else if (millis() - requestMs >= 200) {
    float c = tempSensor.getTempCByIndex(0);
    tempOk = (c != DEVICE_DISCONNECTED_C);
    if (tempOk) tempC = c;
    waiting = false;
  }
}

void readCurrent() {
  static unsigned long startMs = 0;
  static double sum = 0, sumSq = 0;
  static int n = 0;

  double mv = analogReadMilliVolts(PIN_ACS) * ACS_RATIO;
  sum += mv;
  sumSq += mv * mv;
  n++;

  if (millis() - startMs >= 100) {
    double mean = sum / n;
    double variance = sumSq / n - mean * mean;
    if (variance < 0) variance = 0;
    currentA = sqrt(variance) / ACS_MV_PER_A;
    if (currentA < 0.15) currentA = 0;
    sum = 0; sumSq = 0; n = 0;
    startMs = millis();
  }
}

void readRpm() {
  static unsigned long startMs = 0;
  if (millis() - startMs < 1000) return;
  startMs = millis();

  long count = labs((long)encoder.getCount());
  encoder.clearCount();

  rpm = count * 60 / IR_PULSES_PER_REV;
}

bool mpuWake() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  return Wire.endTransmission() == 0;
}

bool mpuRead(float &x, float &y, float &z) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 6) != 6) return false;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  x = ax / 16384.0;
  y = ay / 16384.0;
  z = az / 16384.0;
  return true;
}

void readVibration() {
  static unsigned long lastReadMs = 0, startMs = 0, lastWakeMs = 0;
  static float mx = 0, my = 0, mz = 0;
  static bool first = true;
  static double sumSq = 0;
  static int n = 0;

  if (millis() - lastWakeMs >= 1000) {
    lastWakeMs = millis();
    if (!mpuOk) {
      Wire.end();
      Wire.begin(21, 22, 100000);
    }
    mpuOk = mpuWake();
  }

  if (!mpuOk) return;
  if (millis() - lastReadMs < 10) return;
  lastReadMs = millis();

  float x, y, z;
  if (!mpuRead(x, y, z)) {
    mpuOk = false;
    return;
  }

  if (first) {
    mx = x; my = y; mz = z;
    first = false;
  }
  mx += 0.02 * (x - mx);
  my += 0.02 * (y - my);
  mz += 0.02 * (z - mz);

  float dx = x - mx, dy = y - my, dz = z - mz;
  sumSq += dx * dx + dy * dy + dz * dz;
  n++;

  if (millis() - startMs >= 500) {
    vibration = sqrt(sumSq / n);
    sumSq = 0; n = 0;
    startMs = millis();
  }
}

void printLine(int row, const char *text) {
  char buf[17];
  snprintf(buf, sizeof(buf), "%-16s", text);
  lcd.setCursor(0, row);
  lcd.print(buf);
}

void updateLcd() {
  static unsigned long lastMs = 0;
  if (millis() - lastMs < 300) return;
  lastMs = millis();

  char line1[20], line2[20];

  if (state == FAULT) {
    snprintf(line1, sizeof(line1), "FAULT:%s", faultName);
    snprintf(line2, sizeof(line2), "%s", faultReason);
  } else if (page == 0) {
    if (tempOk) snprintf(line1, sizeof(line1), "T:%4.1fC I:%4.2fA", tempC, currentA);
    else        snprintf(line1, sizeof(line1), "T:--.-C I:%4.2fA", currentA);
    snprintf(line2, sizeof(line2), "V:%4.2fg R:%4d", vibration, rpm);
  } else {
    const char *names[] = {"STOP", "WAIT", "RUN", "FAULT"};
    unsigned long sec = (state == RUNNING) ? (millis() - runMs) / 1000 : 0;
    snprintf(line1, sizeof(line1), "%s  Speed:%d", names[state], speedNo);
    snprintf(line2, sizeof(line2), "Run %02lu:%02lu", sec / 60, sec % 60);
  }
  printLine(0, line1);
  printLine(1, line2);
}

void updateAutoPage() {
  if (!autoPage || state == FAULT) return;
  if (millis() - pageMs >= AUTO_PAGE_MS) {
    page = 1 - page;
    pageMs = millis();
  }
}

void onStartClick() {
  if (state == FAULT) return;
  if (state == STOPPED) startSpeed();
  else stopMotor();
}

void onSpeedClick() {
  if (state == FAULT) return;
  speedNo = speedNo % 3 + 1;
  if (state == RUNNING || state == WAITING) startSpeed();
}

void onResetClick() {
  resetAll();
}

void onResetLongPress() {
  allRelaysOff();
  ESP.restart();
}

void onPageClick() {
  if (state == FAULT || autoPage) return;
  page = 1 - page;
}

void onPageLongPress() {
  if (state == FAULT) return;
  autoPage = !autoPage;
  pageMs = millis();
}

void setupButtons() {
  btnStart.attachClick(onStartClick);
  btnSpeed.attachClick(onSpeedClick);
  btnReset.attachClick(onResetClick);
  btnReset.attachLongPressStart(onResetLongPress);
  btnReset.setPressMs(RESTART_PRESS_MS);
  btnPage.attachClick(onPageClick);
  btnPage.attachLongPressStart(onPageLongPress);
  btnPage.setPressMs(LONG_PRESS_MS);
}

void updateButtons() {
  btnStart.tick();
  btnSpeed.tick();
  btnReset.tick();
  btnPage.tick();
}

void setup() {
  for (int i = 0; i < 4; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    digitalWrite(RELAY_PINS[i], RELAY_OFF);
  }
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, BUZZER_OFF);

  ESP32Encoder::useInternalWeakPullResistors = puType::none;
  encoder.attachSingleEdge(PIN_IR, PIN_IR_DUMMY);
  gpio_pulldown_en((gpio_num_t)PIN_IR_DUMMY);
  encoder.setFilter(1023);
  encoder.clearCount();
  analogSetPinAttenuation(PIN_ACS, ADC_11db);

  Wire.begin(21, 22, 100000);
  lcd.init();
  lcd.backlight();
  printLine(0, "Fan Controller");
  printLine(1, "Starting...");

  mpuOk = mpuWake();

  tempSensor.begin();
  tempSensor.setResolution(10);
  tempSensor.setWaitForConversion(false);

  setupButtons();
  delay(1000);
  encoder.clearCount();
}

void loop() {
  updateButtons();
  readTemperature();
  readCurrent();
  readRpm();
  readVibration();
  updateMotor();
  checkFaults();
  updateBuzzer();
  updateAutoPage();
  updateLcd();
}
