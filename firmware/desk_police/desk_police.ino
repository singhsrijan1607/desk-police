  #include <Wire.h>
  #include <Adafruit_VL53L0X.h>
  #include <Adafruit_GFX.h>
  #include <Adafruit_SH110X.h>
  #include <Adafruit_BNO08x.h>
  #include <Adafruit_NeoPixel.h>
  #include <Preferences.h>
  #include <esp_system.h>
  

  // IMU variables
  Adafruit_BNO08x bno08x(-1);
  const uint8_t BNO_ADDR = 0x4A;

  #define NEOPIXEL_PIN   0
  #define NEOPIXEL_POWER 2
  #define NUMPIXELS      1
  #define BUZZER_PIN     27
  #define BUZZER_FREQ    2350
  #define BUZZER_RES     8
  #define BUZZER_DUTY_QUIET 40
  #define BUZZER_DUTY_LOUD  128
  #define MODE_RESET_BUTTON_PIN 15  // OLED FeatherWing Button A
  #define BUTTON_DEBOUNCE_MS 50
  #define BUTTON_A_PIN 15
  #define BUTTON_B_PIN 32
  #define BUTTON_C_PIN 14
  #define BOOT_BUTTON_PIN 33  // was GPIO0 — collided with NEOPIXEL_PIN (also 0) on the Feather ESP32 V2's onboard pixel; move the reset-button wire to GPIO33

  Adafruit_NeoPixel pixel(NUMPIXELS, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

  Preferences prefs;

  const float GOOD_DEG                  = 10.0;
  const float BAD_DEG                   = 23.0;
  const float EMA_ALPHA                 = 0.1f;
  const unsigned long IMU_TIMEOUT       = 5000;
  const unsigned long WARNING_POSTURE_TIME = 2000;
  const unsigned long BAD_POSTURE_DELAY = 3600;
  const unsigned long BASELINE_TIME     = 3000;
  const unsigned long BASELINE_RESET_TIME = 5000;
  bool postureBad = false;
  unsigned long lastEventMs     = 0;
  unsigned long badPostureStart = 0;
  float smoothedDeviation       = 0;
  bool resetPending = false;
  unsigned long baselineResetStart = 0;

  float baseGx = 0, baseGy = 0, baseGz = 0;
  float sumGx  = 0, sumGy  = 0, sumGz  = 0;
  int   baselineCount    = 0;
  bool  baselineCaptured = false;
  unsigned long baselineStart = 0;

  float magBase         = 1.0f;
  float magBaseInv      = 1.0f;
  int   dominantAxis    = 2;
  float dominantBaseVal = 0.0f;

  //eye distance variables
  Adafruit_VL53L0X sensor;
  Adafruit_SH1107 display = Adafruit_SH1107(64, 128, &Wire);

  float minDistance = 0;
  bool modeSelected = false;
  float WARNING_FACTOR = 1.10; //warning multiplier for percentages

  float tvDistance = 0;
  bool tvConfigured = false;

  unsigned long lastDistanceCheck = 0;
  unsigned long DISTANCE_INTERVAL = 500;

  bool lastButtonAState = HIGH;
  unsigned long lastButtonAChangeMs = 0;
  bool lastButtonBState = HIGH;
  unsigned long lastButtonBChangeMs = 0;
  bool lastButtonCState = HIGH;
  unsigned long lastButtonCChangeMs = 0;
  bool lastButtonBootState = HIGH;
  unsigned long lastButtonBootChangeMS = 0;

  //5 functions used in posture control; not associated with setup or loop. 
  void computeBaselineConstants() {
    magBase    = sqrtf(baseGx*baseGx + baseGy*baseGy + baseGz*baseGz);
    magBaseInv = 1.0f / magBase;
    float absBGx = fabsf(baseGx), absBGy = fabsf(baseGy), absBGz = fabsf(baseGz);
    if (absBGz >= absBGx && absBGz >= absBGy) {
      dominantAxis = 2; dominantBaseVal = absBGz;
    } else if (absBGy >= absBGx) {
      dominantAxis = 1; dominantBaseVal = absBGy;
    } else {
      dominantAxis = 0; dominantBaseVal = absBGx;
    }
  }

  void saveBaseline() {
    prefs.begin("posture", false);
    prefs.putFloat("bgx", baseGx);
    prefs.putFloat("bgy", baseGy);
    prefs.putFloat("bgz", baseGz);
    prefs.putBool("valid", true);
    prefs.end();
  }
  void saveMode() {
    prefs.begin("distMode", false);
    prefs.putFloat("minDist", minDistance);
    prefs.putBool("valid", true);
    prefs.end();
  }
  bool loadBaseline() {
    prefs.begin("posture", true);
    bool valid = prefs.getBool("valid", false);
    if (valid) {
      baseGx = prefs.getFloat("bgx", 0);
      baseGy = prefs.getFloat("bgy", 0);
      baseGz = prefs.getFloat("bgz", 0);
    }
    prefs.end();
    return valid;
  }
  bool loadMode() {
    prefs.begin("distMode", true);
    bool valid = prefs.getBool("valid", false);
    if (valid) {
      minDistance = prefs.getFloat("minDist", 0);
  }
  prefs.end();
  return valid;
  }
  uint32_t postureColor(float deviation) {
    float t = (deviation - GOOD_DEG) / (BAD_DEG - GOOD_DEG);
    t = constrain(t, 0.0f, 1.0f);

    uint8_t r = 0, g = 0, b = 0;
    if (t < 0.33f) {
      float t2 = t / 0.33f;
      r = (uint8_t)(255 * t2);
      g = 255;
    } else if (t < 0.66f) {
      float t2 = (t - 0.33f) / 0.33f;
      r = 255;
      g = (uint8_t)(255 - 90 * t2);
    } else {
      float t2 = (t - 0.66f) / 0.34f;
      r = 255;
      g = (uint8_t)(165 - 165 * t2);
    }
    return pixel.Color(r, g, b);
  }

  void initIMU() {
    unsigned long initStart = millis();
    while (!bno08x.begin_I2C(BNO_ADDR)) {
      Serial.println("# BNO085 not found, retrying...");
      pixel.setPixelColor(0, pixel.Color(255, 80, 0));
      pixel.show();
      delay(500);
      if (millis() - initStart > IMU_TIMEOUT) {
        esp_restart();
      }
    }
    bno08x.enableReport(SH2_GRAVITY, 100000);
    lastEventMs = millis();
  }

  bool checkButtonPress(int pin, bool &lastState, unsigned long &lastChangeMs) {
    bool reading = digitalRead(pin);
    bool pressed = false;
  if ((millis() - lastChangeMs) > BUTTON_DEBOUNCE_MS) {
    lastChangeMs = millis();
    if (reading == LOW && lastState == HIGH) {
      pressed = true;
    }
    lastState = reading;
  }
  return pressed;
}

void saveTvDistance() {
  prefs.begin("tvSetup", false);
  prefs.putFloat("tvDist", tvDistance);
  prefs.putBool("valid", true);
  prefs.end();
}

bool loadTvDistance() {
  prefs.begin("tvSetup", true);
  bool valid = prefs.getBool("valid", false);
  if (valid) {
    tvDistance = prefs.getFloat("tvDist", 0);
  }
  prefs.end();
  return valid;
}

  void setup() {
    Serial.begin(115200);
    delay(500);
    ledcAttach(BUZZER_PIN, BUZZER_FREQ, BUZZER_RES);
    pinMode(NEOPIXEL_POWER, OUTPUT);
    digitalWrite(NEOPIXEL_POWER, HIGH);
    pinMode(MODE_RESET_BUTTON_PIN, INPUT_PULLUP);
    delay(10);

    pixel.begin();
    pixel.setBrightness(40);
    pixel.clear();
    pixel.show();

    pinMode(BUTTON_A_PIN, INPUT_PULLUP);
    pinMode(BUTTON_B_PIN, INPUT_PULLUP);
    pinMode(BUTTON_C_PIN, INPUT_PULLUP);
    pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);

    initIMU();
    tvConfigured = loadTvDistance();
  if (loadMode()) {
    modeSelected = true;
    Serial.println("# Mode restored from flash.");
  } else {
    Serial.println("Select mode: 1=Phone, 2=Computer, 3=TV");
  }

    if (loadBaseline()) {
      computeBaselineConstants();
      baselineCaptured = true;
      Serial.println("# Baseline restored from flash.");
      pixel.setPixelColor(0, pixel.Color(0, 255, 0));
      pixel.show(); delay(200);
      pixel.clear();
      pixel.show(); delay(200);
    } else {
      Serial.println("# Hold horizontal for 3 seconds...");
      pixel.setPixelColor(0, pixel.Color(0, 0, 200));
      pixel.show();
      baselineStart = millis();
    }
    lastEventMs = millis();
   
    if (!sensor.begin()) {
      Serial.println("VL53L0X not found");
      for (;;);
    }

    sensor.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);
    Serial.println("Long range mode enabled");

    if (!display.begin(0x3C, true)) {
      Serial.println("OLED Screen not found");
      for (;;);
    }
  display.setRotation(3);  // rotation 1 + 180° flip for upside-down mounting
  display.clearDisplay();
  display.display();
  }

  void loop() {
    if (Serial.available() > 0 && Serial.peek() == 't') {
      Serial.read();
      while (Serial.available() > 0) { Serial.read(); }
      Serial.println("Enter TV height in mm: ");
      while (Serial.available() == 0) {}
      lastEventMs = millis();
      int tvHeight = Serial.parseInt();
      while (Serial.available() > 0) { Serial.read(); }
      Serial.println("Enter TV length in mm: ");
      while (Serial.available() == 0) {}
      lastEventMs = millis();
      int tvWidth = Serial.parseInt();
      float tvDiag = pow(pow(tvWidth, 2) + pow(tvHeight, 2), 0.5);
      tvDistance = tvDiag * 1.35;
      tvConfigured = true;
      saveTvDistance();
      Serial.println("# TV distance configured and saved.");
    }
    if (checkButtonPress(BUTTON_A_PIN, lastButtonAState, lastButtonAChangeMs)) {
      minDistance = 355;
      modeSelected = true;
      Serial.println("A");
      saveMode();
    } 
    if (checkButtonPress(BUTTON_B_PIN, lastButtonBState, lastButtonBChangeMs)) {
      minDistance = 559;
      modeSelected = true;
      Serial.println("B");
      saveMode();
    } 
    if (checkButtonPress(BUTTON_C_PIN, lastButtonCState, lastButtonCChangeMs)) {
      if (tvConfigured) {
        minDistance = tvDistance;
        modeSelected = true;
        Serial.println("C");
        saveMode();
      } else {
        Serial.println("# TV size not configured yet - type 't' in Serial Monitor first.");
      }
    }
    if (checkButtonPress(BOOT_BUTTON_PIN, lastButtonBootState, lastButtonBootChangeMS)) {
      resetPending = true;
      baselineResetStart = millis();
    }

    if (resetPending && millis() - baselineResetStart >= BASELINE_RESET_TIME) {
      baselineStart = millis();
      baselineCount = 0;
      baselineCaptured = false;
      sumGx = 0;
      sumGy = 0;
      sumGz = 0;
      resetPending = false;
    }

     if (millis() - lastEventMs > IMU_TIMEOUT) {
      Serial.println("# IMU timeout, attempting recovery...");
      if (bno08x.begin_I2C(BNO_ADDR)) {
        bno08x.enableReport(SH2_GRAVITY, 100000);
        lastEventMs = millis();
        Serial.println("# IMU recovered without reboot.");
      } else {
        Serial.println("# IMU recovery failed, rebooting...");
        delay(100);
        esp_restart();
      }
    }
    sh2_SensorValue_t sensorValue;

 if (bno08x.getSensorEvent(&sensorValue) && sensorValue.sensorId == SH2_GRAVITY) {
    lastEventMs = millis();

    float gx = sensorValue.un.gravity.x;
    float gy = sensorValue.un.gravity.y;
    float gz = sensorValue.un.gravity.z;

    if (!baselineCaptured) {
      sumGx += gx; sumGy += gy; sumGz += gz;
      baselineCount++;

      if (millis() - baselineStart >= BASELINE_TIME) {
        baseGx = sumGx / baselineCount;
        baseGy = sumGy / baselineCount;
        baseGz = sumGz / baselineCount;
        baselineCaptured = true;
        computeBaselineConstants();
        saveBaseline();
        Serial.println("# Baseline captured and saved.");

        for (int i = 0; i < 2; i++) {
          pixel.setPixelColor(0, pixel.Color(0, 255, 0));
          pixel.show(); delay(200);
          pixel.clear();
          pixel.show(); delay(200);
        }
      }
      return;
    }

    float dot       = gx*baseGx + gy*baseGy + gz*baseGz;
    float magCur    = sqrtf(gx*gx + gy*gy + gz*gz);
    float cosAngle  = constrain(dot * magBaseInv / magCur, -1.0f, 1.0f);
    float deviation = acosf(cosAngle) * 180.0f / PI;

    float dominantCur;
    if      (dominantAxis == 2) dominantCur = fabsf(gz);
    else if (dominantAxis == 1) dominantCur = fabsf(gy);
    else                        dominantCur = fabsf(gx);

    float signedDeviation = (dominantCur >= dominantBaseVal) ? 0.0f : deviation;
    float alpha = (signedDeviation < smoothedDeviation) ? 0.4f : 0.1f;
    smoothedDeviation = alpha * signedDeviation + (1.0f - alpha) * smoothedDeviation;
    uint32_t newColor;
    if (smoothedDeviation > GOOD_DEG) {
      if (badPostureStart == 0) badPostureStart = millis();
      unsigned long badElapsed = millis() - badPostureStart;
      if (badElapsed < WARNING_POSTURE_TIME) {
        newColor = pixel.Color(0, 255, 0);
      } else if (badElapsed < BAD_POSTURE_DELAY) {
        newColor = pixel.Color(255, 255, 0);
      } else {
        newColor = pixel.Color(255, 0, 0);
      }
    } else {
      badPostureStart  = 0;
      newColor = postureColor(smoothedDeviation);
    }
    postureBad = (badPostureStart != 0) && (millis() - badPostureStart >= BAD_POSTURE_DELAY);
    static unsigned long lastPrint = 0;
  if (modeSelected) {
    if (millis() - lastPrint >= 100) {
      Serial.print("P,"); Serial.print(millis()); Serial.print(","); Serial.println(smoothedDeviation, 2);
      lastPrint = millis();
    }
  }
  static uint32_t lastColor = 0;
  if (newColor != lastColor) {
  pixel.setPixelColor(0, newColor);
  pixel.show();
  lastColor = newColor;
  }
    
    
    if (!modeSelected) {
    if (Serial.available() > 0) {
    char input = Serial.read();
    if (input == '1') {
      minDistance = 355;
      modeSelected = true;
      saveMode();
    } else if (input == '2') {
      minDistance = 559;
      modeSelected = true;
      saveMode();
    } else {
      Serial.println("Invalid input");
    }
  }
  return;
  }
if (millis() - lastDistanceCheck >= DISTANCE_INTERVAL) {
    VL53L0X_RangingMeasurementData_t measure;
    sensor.rangingTest(&measure, false);
    Serial.print("D,"); Serial.print(millis()); Serial.print(","); Serial.println(measure.RangeMilliMeter);
  if (measure.RangeStatus != 4) {
    bool distanceBad = measure.RangeMilliMeter < minDistance;
    if (distanceBad) {
      display.clearDisplay();
      display.setTextSize(2);
      display.setTextColor(SH110X_WHITE);
      display.setCursor(0, 0);
      display.println("TOO CLOSE");
      display.display();
    } else if (measure.RangeMilliMeter < minDistance * WARNING_FACTOR) {
      display.clearDisplay();
      display.setTextSize(2);
      display.setTextColor(SH110X_WHITE);
      display.setCursor(0, 0);
      display.println("WARNING!");
      display.display();
    } else {
      display.clearDisplay();
      display.setTextSize(2);
      display.setTextColor(SH110X_WHITE);
      display.setCursor(0, 0);
      display.println(measure.RangeMilliMeter);
      display.println("SAFE");
      display.display();
    }

    if (postureBad && distanceBad) {
      ledcWriteTone(BUZZER_PIN, BUZZER_FREQ);
      ledcWrite(BUZZER_PIN, BUZZER_DUTY_LOUD);
    } else if (postureBad || distanceBad) {
      ledcWriteTone(BUZZER_PIN, BUZZER_FREQ);
      ledcWrite(BUZZER_PIN, BUZZER_DUTY_QUIET);
    } else {
      ledcWrite(BUZZER_PIN, 0);
    }

    } else {
      Serial.println("TOO FAR TO MEASURE!");
      if (postureBad) {
        ledcWriteTone(BUZZER_PIN, BUZZER_FREQ);
        ledcWrite(BUZZER_PIN, BUZZER_DUTY_QUIET);
      } else {
        ledcWrite(BUZZER_PIN, 0);
      }
    }
    lastDistanceCheck = millis();
  }
  }
  }
