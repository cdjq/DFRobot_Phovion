/*!
 * @file readPose.ino
 * @brief Show one keypoint for each of up to 10 people. The default is the nose.
 * @details The sketch saves body pose mode for the next power-on.
 *          Each person has 17 keypoints. Use a hardware UART for groups.
 * @copyright   Copyright (c) 2026 DFRobot Co.Ltd (http://www.dfrobot.com)
 * @license     The MIT License (MIT)
 * @author [thdyyl](yuanlong.yu@dfrobot.com)
 * @version  V1.0.0
 * @date  2026-12-04
 * @url https://github.com/DFRobot/DFRobot_Phovion
 */

/* ---------------------------------------------------------------------------------------------------------------------
 * Hardware connection table. TX and RX support 3.3 V logic only.
 * Connect VCC according to the sensor supply specifications.
 *    Sensor Pin |        MCU Pin        | ESP8266 |   ESP32   | FireBeetle M0 | microbit |
 *     GND       |          GND           |   GND   |    GND    |      GND      |    X     |
 *     RX        |        MCU TX          |  5/D6   |   26/D3   |  Serial1 TX1  |    X     |
 *     TX        |        MCU RX          |  4/D7   |   25/D2   |  Serial1 RX1  |    X     |
 * ----------------------------------------------------------------------------------------------------------------------*/

#include <DFRobot_Phovion.h>

#if defined(__AVR__)
#error "Phovion UART logic is 3.3 V only. Arduino UNO, Mega and Leonardo are not supported."
#elif defined(ESP8266)
#include <SoftwareSerial.h>
SoftwareSerial phovionSerial(4, 5);
DFRobot_Phovion phovion(phovionSerial);
#elif defined(ESP32)
DFRobot_Phovion phovion(Serial1);
#elif defined(ARDUINO_BBC_MICROBIT) && !defined(ARDUINO_BBC_MICROBIT_V2)
#error "BBC micro:bit (nRF51): Serial1 is not defined. The wiring table marks micro:bit UART pins as X."
#else
DFRobot_Phovion phovion(Serial1);
#endif
uint32_t lastGeneration = 0;
bool haveGeneration = false;

static const uint32_t deviceBaud = 115200; // Match the sensor baud rate.
// Set configureTof to true to apply the mode once at startup, until the sensor restarts.
static const bool configureTof = false;
static const ePhovionTofMode_t tofMode = eTofPrecision; // eTofPrecision indoors, eTofAmbient in bright light.

static bool modelReady = false;

// Change ePoseNose to ePoseLeftWrist to read each person's left wrist.
static const uint8_t pointIndex = ePoseNose;
static const char *const pointNames[] = {
  "nose",                          // 0
  "leftEye", "rightEye",           // 1, 2
  "leftEar", "rightEar",           // 3, 4
  "leftShoulder", "rightShoulder", // 5, 6
  "leftElbow", "rightElbow",       // 7, 8
  "leftWrist", "rightWrist",       // 9, 10
  "leftHip", "rightHip",           // 11, 12
  "leftKnee", "rightKnee",         // 13, 14
  "leftAnkle", "rightAnkle"        // 15, 16
};
static_assert(pointIndex < sizeof(pointNames) / sizeof(pointNames[0]), "Choose a pose point from 0 to 16.");

void setup(void) {
  Serial.begin(115200);
  const uint32_t consoleStart = millis();
  while (!Serial && (uint32_t)(millis() - consoleStart) < 1500) {
    delay(1);
  }
#if defined(ESP32)
  Serial1.begin(deviceBaud, SERIAL_8N1, /*RX pin*/25, /*TX pin*/26);
#elif defined(ESP8266)
  phovionSerial.begin(deviceBaud);
#else
  Serial1.begin(deviceBaud);
#endif
  while (!phovion.begin()) {
    Serial.print("Phovion initialization failed, error=");
    Serial.println((int)phovion.lastError());
    Serial.println("Check power, TX/RX, GND and baud rate. Retrying...");
    delay(1000);
  }
  Serial.println("Phovion connected.");
  modelReady = phovion.setMode(eModePose);
  if (!modelReady) {
    Serial.print("setMode failed, error=");
    Serial.print((int)phovion.lastError());
    Serial.print(", deviceStatus=");
    Serial.println(phovion.lastDeviceStatus());
    Serial.println("Check UART wiring, device baud and firmware, then restart this sketch.");
    return;
  }
  if (configureTof && !phovion.setTofMode(tofMode)) {
    Serial.print("setTofMode failed, error=");
    Serial.print((int)phovion.lastError());
    Serial.print(", deviceStatus=");
    Serial.println(phovion.lastDeviceStatus());
  }
}

void loop(void) {
  if (!modelReady) {
    delay(500);
    return;
  }
  static sPhovionResult_t result;
  if (!phovion.getResult(&result)) {
    static uint32_t lastErrorPrint = 0;
    if ((uint32_t)(millis() - lastErrorPrint) > 1000) {
      lastErrorPrint = millis();
      Serial.print("getResult failed, error=");
      Serial.println((int)phovion.lastError());
      if (phovion.lastError() == ePhovionOverflow) {
        Serial.println("For all 10 people, allow 10 objects and 17 points per object.");
      }
    }
    delay(200);
    return;
  }
  if (result.model != eModePose || (result.flags & PHOVION_FLAG_STALE)) {
    delay(50);
    return;
  }
  if (haveGeneration && result.generation == lastGeneration) {
    delay(20);
    return;
  }
  haveGeneration = true;
  lastGeneration = result.generation;
  Serial.print("people=");
  Serial.println(result.objectCount);
  for (uint8_t i = 0; i < result.objectCount; i++) {
    const sPhovionObject_t *person = &result.objects[i];
    Serial.print("#");
    Serial.print(i + 1);
    if (pointIndex >= person->pointCount) {
      Serial.println(" keypoint unavailable");
      continue;
    }
    const sPhovionPoint_t *point = &person->points[pointIndex];
    Serial.print(" point ");
    Serial.print(pointIndex);
    Serial.print(" ");
    Serial.print(pointNames[pointIndex]);
    Serial.print(" x=");
    Serial.print(point->x);
    Serial.print(" y=");
    Serial.print(point->y);
    Serial.print(" confidence=");
    Serial.print(point->confidence);
    Serial.print("%");
    if (point->status != ePointValid) {
      Serial.println(" depth=none");
      continue;
    }
    Serial.print(" zMm=");
    Serial.println(point->zMm);
  }
}
