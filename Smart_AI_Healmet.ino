#include <Wire.h>
#include <SoftwareSerial.h>
#include <TinyGPSPlus.h>
#include <math.h>
#include "MAX30105.h"
#include "heartRate.h"

// ==================================================
// AI SMART HELMET
// NodeMCU ESP8266 V3
// MPU6050/6500 (D2/D1) + MAX30102 (D4/D8) + NEO-6M GPS
// + SIM900A + BUZZER/LED (D0) + CANCEL BUTTON (D3)
// ==================================================

// ---------------- PIN CONFIGURATION ----------------

// MPU I2C bus
#define MPU_SDA_PIN 4         // D2 = GPIO4
#define MPU_SCL_PIN 5         // D1 = GPIO5
#define MPU_ADDR 0x68

// MAX30102 I2C bus (separate pins)
#define MAX_SDA_PIN 2         // D4 = GPIO2
#define MAX_SCL_PIN 15        // D8 = GPIO15

// NEO-6M GPS
#define GPS_RX 14             // D5 = GPIO14
SoftwareSerial gpsSerial(GPS_RX, -1);

// SIM900A GSM
#define GSM_RX 12             // D6 = GPIO12
#define GSM_TX 13             // D7 = GPIO13
SoftwareSerial SIM900A(GSM_RX, GSM_TX);

// Buzzer (BC547 base via 1k) + LED (via 220R), both driven from D0
#define BUZZER_PIN 16         // D0 = GPIO16

// Cancel button (to GND, internal pull-up)
#define BUTTON_PIN 0          // D3 = GPIO0

// ---------------- OBJECTS ----------------

TinyGPSPlus gps;
MAX30105 particleSensor;

// ---------------- SETTINGS ----------------

const char phoneNumber[] = "+91XXXXXXXXXX";

const float IMPACT_THRESHOLD_G = 3.0;
const float TILT_THRESHOLD_DEG = 60.0;

const unsigned long CANCEL_DELAY_MS = 5000;
const unsigned long ALERT_COOLDOWN_MS = 60000;
const unsigned long CANCEL_LOCKOUT_MS = 5000;

const long FINGER_THRESHOLD = 50000;   // IR level for "worn / finger present"

// ---------------- VARIABLES ----------------

bool mpuReady = false;
bool maxReady = false;
bool accidentPending = false;

unsigned long accidentTime = 0;
unsigned long lastAlertTime = 0;
unsigned long lastPrintTime = 0;
unsigned long lastCancelTime = 0;

float accelerationG = 1.0;
float tiltAngle = 0.0;

// Heart rate / SpO2
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
int beatAvg = 0;
bool fingerOn = false;

float spo2 = 0;
float dcIR = 0, dcRed = 0;
float acIRsum = 0, acRedsum = 0;
int spo2Count = 0;
unsigned long lastSpo2Time = 0;

// ==================================================
// BUS SELECT (one Wire, two pin sets)
// ==================================================

void selectMPUBus() {
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
  Wire.setClock(100000);
}

void selectMAXBus() {
  Wire.begin(MAX_SDA_PIN, MAX_SCL_PIN);
  Wire.setClock(100000);
}

// ==================================================
// MPU FUNCTIONS
// ==================================================

bool writeMPURegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool initMPU6050() {
  selectMPUBus();

  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("MPU I2C device not responding.");
    return false;
  }

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);
  if (Wire.endTransmission(false) != 0) {
    Serial.println("Cannot access MPU identity register.");
    return false;
  }

  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) {
    Serial.println("Cannot read MPU identity.");
    return false;
  }

  uint8_t identity = Wire.read();

  Serial.print("MPU WHO_AM_I: 0x");
  Serial.println(identity, HEX);

  if (identity != 0x68 && identity != 0x70 &&
      identity != 0x71 && identity != 0x72) {
    Serial.println("WARNING: Unexpected sensor identity.");
    return false;
  }

  if (!writeMPURegister(0x6B, 0x00)) return false;
  delay(100);

  if (!writeMPURegister(0x1C, 0x10)) return false;   // +/- 8 g
  if (!writeMPURegister(0x1B, 0x08)) return false;   // +/- 500 dps
  if (!writeMPURegister(0x1A, 0x03)) return false;   // gyro DLPF
  writeMPURegister(0x1D, 0x03);                      // accel DLPF

  Serial.println("MPU initialized successfully.");
  return true;
}

bool readMPU6050() {
  selectMPUBus();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

  int16_t rawX = (int16_t)(((uint16_t)Wire.read() << 8) | Wire.read());
  int16_t rawY = (int16_t)(((uint16_t)Wire.read() << 8) | Wire.read());
  int16_t rawZ = (int16_t)(((uint16_t)Wire.read() << 8) | Wire.read());

  float x = rawX / 4096.0;
  float y = rawY / 4096.0;
  float z = rawZ / 4096.0;

  accelerationG = sqrt(x * x + y * y + z * z);
  tiltAngle = atan2(sqrt(x * x + y * y), fabs(z)) * 180.0 / PI;

  return true;
}

// ==================================================
// MAX30102 FUNCTIONS
// ==================================================

bool initMAX30102() {
  selectMAXBus();

  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    Serial.println("MAX30102 not found. Check D4/D8 wiring.");
    return false;
  }

  // powerLevel, sampleAverage, ledMode, sampleRate, pulseWidth, adcRange
  particleSensor.setup(0x1F, 4, 2, 100, 411, 4096);

  Serial.println("MAX30102 initialized successfully.");
  return true;
}

void updateMAX30102() {
  if (!maxReady) return;

  selectMAXBus();
  particleSensor.check();

  while (particleSensor.available()) {
    long ir = particleSensor.getFIFOIR();
    long red = particleSensor.getFIFORed();
    particleSensor.nextSample();

    fingerOn = (ir > FINGER_THRESHOLD);

    if (!fingerOn) {
      beatAvg = 0;
      spo2 = 0;
      rateSpot = 0;
      lastBeat = 0;
      dcIR = 0;
      dcRed = 0;
      acIRsum = 0;
      acRedsum = 0;
      spo2Count = 0;
      for (byte i = 0; i < RATE_SIZE; i++) rates[i] = 0;
      continue;
    }

    // ---- Heart rate ----
    if (checkForBeat(ir)) {
      long delta = millis() - lastBeat;
      lastBeat = millis();

      float bpm = 60000.0 / delta;

      if (bpm > 20 && bpm < 255) {
        rates[rateSpot++] = (byte)bpm;
        rateSpot %= RATE_SIZE;

        int total = 0;
        byte count = 0;
        for (byte i = 0; i < RATE_SIZE; i++) {
          if (rates[i] > 0) {
            total += rates[i];
            count++;
          }
        }
        if (count > 0) beatAvg = total / count;
      }
    }

    // ---- SpO2 (approximate ratio-of-ratios) ----
    if (dcIR == 0) {
      dcIR = ir;
      dcRed = red;
    }

    dcIR = dcIR * 0.95 + ir * 0.05;
    dcRed = dcRed * 0.95 + red * 0.05;

    float acIR = ir - dcIR;
    float acRed = red - dcRed;

    acIRsum += acIR * acIR;
    acRedsum += acRed * acRed;
    spo2Count++;

    if (spo2Count >= 100) {
      float rmsIR = sqrt(acIRsum / spo2Count);
      float rmsRed = sqrt(acRedsum / spo2Count);

      if (rmsIR > 0 && dcIR > 0 && dcRed > 0) {
        float R = (rmsRed / dcRed) / (rmsIR / dcIR);
        float est = 110.0 - 25.0 * R;

        if (est > 100) est = 100;
        if (est < 70) est = 70;

        spo2 = (spo2 == 0) ? est : (spo2 * 0.7 + est * 0.3);
        lastSpo2Time = millis();
      }

      acIRsum = 0;
      acRedsum = 0;
      spo2Count = 0;
    }
  }
}

bool heartRateValid() {
  return fingerOn && beatAvg > 0 && lastBeat != 0 &&
         (millis() - lastBeat) < 10000;
}

bool spo2Valid() {
  return fingerOn && spo2 > 0 && (millis() - lastSpo2Time) < 10000;
}

String getVitals() {
  String v = "Heart rate: ";
  v += heartRateValid() ? String(beatAvg) + " bpm" : String("N/A");
  v += ". SpO2: ";
  v += spo2Valid() ? String(spo2, 0) + "%" : String("N/A");
  v += ". ";
  return v;
}

// ==================================================
// GPS FUNCTIONS
// ==================================================

void updateGPS() {
  gpsSerial.listen();

  while (gpsSerial.available()) {
    gps.encode(gpsSerial.read());
  }
}

String getLocation() {
  if (gps.location.isValid() && gps.location.age() < 10000) {
    String link = "https://maps.google.com/?q=";

    link += String(gps.location.lat(), 6);
    link += ",";
    link += String(gps.location.lng(), 6);

    return link;
  }

  return "GPS fix unavailable";
}

// ==================================================
// GSM FUNCTIONS
// ==================================================

String readGSM(unsigned long timeout) {
  String response = "";
  unsigned long startTime = millis();

  while (millis() - startTime < timeout) {
    while (SIM900A.available()) {
      response += (char)SIM900A.read();
    }

    delay(2);
  }

  return response;
}

bool gsmCommand(const char *command, const char *expected, unsigned long timeout) {
  SIM900A.listen();

  while (SIM900A.available()) {
    SIM900A.read();
  }

  SIM900A.println(command);

  String response = readGSM(timeout);

  Serial.print("GSM command: ");
  Serial.println(command);

  Serial.print("GSM response: ");
  Serial.println(response);

  return response.indexOf(expected) >= 0;
}

bool sendSMS(String message) {
  Serial.println("Preparing SMS...");

  if (!gsmCommand("AT", "OK", 3000)) {
    Serial.println("ERROR: GSM not responding.");
    gpsSerial.listen();
    return false;
  }

  if (!gsmCommand("AT+CMGF=1", "OK", 3000)) {
    Serial.println("ERROR: SMS text mode failed.");
    gpsSerial.listen();
    return false;
  }

  SIM900A.listen();

  while (SIM900A.available()) {
    SIM900A.read();
  }

  SIM900A.print("AT+CMGS=\"");
  SIM900A.print(phoneNumber);
  SIM900A.println("\"");

  String response = readGSM(10000);

  Serial.print("SMS prompt response: ");
  Serial.println(response);

  if (response.indexOf('>') < 0) {
    Serial.println("ERROR: SMS prompt not received.");
    gpsSerial.listen();
    return false;
  }

  SIM900A.print(message);
  SIM900A.write(26);

  response = readGSM(30000);

  Serial.print("SMS result: ");
  Serial.println(response);

  bool success = response.indexOf("+CMGS:") >= 0 && response.indexOf("OK") >= 0;

  if (success) {
    Serial.println("SMS SUBMITTED SUCCESSFULLY.");
  } else {
    Serial.println("SMS submission not confirmed.");
  }

  gpsSerial.listen();

  return success;
}

// ==================================================
// BUTTON HELPER
// ==================================================

bool cancelPressed() {
  if (digitalRead(BUTTON_PIN) == LOW) {
    delay(30);
    return digitalRead(BUTTON_PIN) == LOW;
  }
  return false;
}

// ==================================================
// ACCIDENT DETECTION
// ==================================================

void detectAccident() {
  if (accidentPending) return;

  if (lastCancelTime != 0 &&
      millis() - lastCancelTime < CANCEL_LOCKOUT_MS) {
    return;
  }

  if (accelerationG >= IMPACT_THRESHOLD_G &&
      tiltAngle >= TILT_THRESHOLD_DEG) {

    accidentPending = true;
    accidentTime = millis();

    digitalWrite(BUZZER_PIN, HIGH);

    Serial.println();
    Serial.println("POSSIBLE ACCIDENT DETECTED!");
    Serial.println("Buzzer + LED on.");
    Serial.print("Press cancel button within ");
    Serial.print(CANCEL_DELAY_MS / 1000);
    Serial.println(" seconds to stop the SMS.");
  }
}

void handleCancel() {
  if (!accidentPending) return;

  if (cancelPressed()) {
    accidentPending = false;
    lastCancelTime = millis();

    digitalWrite(BUZZER_PIN, LOW);

    Serial.println("ALERT CANCELLED BY USER.");

    while (digitalRead(BUTTON_PIN) == LOW) {
      delay(10);
    }
  }
}

void processAccident() {
  if (!accidentPending) return;

  if (millis() - accidentTime < CANCEL_DELAY_MS) return;

  digitalWrite(BUZZER_PIN, LOW);
  accidentPending = false;

  if (lastAlertTime != 0 && millis() - lastAlertTime < ALERT_COOLDOWN_MS) {
    Serial.println("Alert skipped: cooldown active.");
    return;
  }

  updateGPS();

  String message = "AI SMART HELMET EMERGENCY ALERT. ";
  message += "Possible accident detected. ";

  message += "Acceleration: ";
  message += String(accelerationG, 2);
  message += " g. ";

  message += "Tilt: ";
  message += String(tiltAngle, 1);
  message += " degrees. ";

  message += getVitals();

  message += "Location: ";
  message += getLocation();

  if (sendSMS(message)) {
    lastAlertTime = millis();
  }
}

// ==================================================
// SETUP
// ==================================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Serial.println();
  Serial.println("AI SMART HELMET");
  Serial.println("NodeMCU ESP8266 V3");
  Serial.println("MPU + MAX30102 + NEO-6M GPS + SIM900A");

  Serial.println("Initializing MPU...");

  if (!initMPU6050()) {
    Serial.println("MPU initialization failed.");
    Serial.println("Check wiring and sensor compatibility.");

    while (true) {
      delay(1000);
    }
  }

  mpuReady = true;

  Serial.println("Initializing MAX30102...");
  maxReady = initMAX30102();

  if (!maxReady) {
    Serial.println("Continuing without heart rate / SpO2.");
  }

  gpsSerial.begin(9600);
  SIM900A.begin(9600);

  gpsSerial.listen();

  Serial.println("GPS initialized at 9600 baud.");
  Serial.println("GSM initialized at 9600 baud.");
  Serial.println("Type S to test SMS.");
  Serial.println("Monitoring started.");
}

// ==================================================
// MAIN LOOP
// ==================================================

void loop() {
  if (!mpuReady) {
    delay(1000);
    return;
  }

  updateGPS();
  updateMAX30102();

  if (Serial.available()) {
    char command = Serial.read();

    if (command == 'S' || command == 's') {
      String message = "AI SMART HELMET TEST SMS. ";
      message += getVitals();
      message += "Location: ";
      message += getLocation();

      sendSMS(message);
    }
  }

  if (!readMPU6050()) {
    Serial.println("MPU read error.");
    delay(100);
    return;
  }

  if (millis() - lastPrintTime >= 500) {
    lastPrintTime = millis();

    Serial.print("Acceleration: ");
    Serial.print(accelerationG, 2);
    Serial.print(" g | Tilt: ");
    Serial.print(tiltAngle, 1);
    Serial.print(" deg | HR: ");
    if (heartRateValid()) Serial.print(beatAvg); else Serial.print("N/A");
    Serial.print(" bpm | SpO2: ");
    if (spo2Valid()) Serial.print(spo2, 0); else Serial.print("N/A");
    Serial.println(" %");

    if (gps.location.isValid() && gps.location.age() < 10000) {
      Serial.print("Latitude: ");
      Serial.println(gps.location.lat(), 6);

      Serial.print("Longitude: ");
      Serial.println(gps.location.lng(), 6);
    } else {
      Serial.println("GPS: Waiting for satellite fix.");
    }
  }

  detectAccident();
  handleCancel();
  processAccident();
}