/*!
 * @file readDetect.ino
 * @brief Show the name, confidence, box and depth for up to four detections.
 * @details The sketch saves object detection mode for the next power-on.
 *          Class names come from the detection model on the sensor.
 *          Point 0 is the box center. Point 1 is the nearest supported point in the box.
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

// Use 5 to 95 for a percentage, or 0 to keep the sensor's current threshold.
static const uint8_t detectThreshold = 0;

static void printPoint(const char *role, const sPhovionPoint_t *point) {
  Serial.print(role);
  Serial.print(" x=");
  Serial.print(point->x);
  Serial.print(" y=");
  Serial.print(point->y);
  if (point->status != ePointValid) {
    Serial.println(" depth=none");
    return;
  }
  Serial.print(" zMm=");
  Serial.println(point->zMm);
}

static const uint32_t deviceBaud = 115200; // Match the sensor baud rate.
// Set configureTof to true to apply the mode once at startup, until the sensor restarts.
static const bool configureTof = false;
static const ePhovionTofMode_t tofMode = eTofPrecision; // eTofPrecision indoors, eTofAmbient in bright light.

static bool modelReady = false;
static uint32_t lastGeneration = 0;
static bool haveGeneration = false;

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
  modelReady = phovion.setMode(eModeDetect);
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
  if (detectThreshold != 0 && !phovion.setDetectConfidence(detectThreshold)) {
    Serial.print("Could not set detection threshold, error=");
    Serial.println((int)phovion.lastError());
  }
  uint8_t threshold = 0;
  if (phovion.getDetectConfidence(&threshold)) {
    Serial.print("detect threshold=");
    Serial.print(threshold);
    Serial.println("%");
  } else {
    Serial.print("Threshold unavailable, error=");
    Serial.println((int)phovion.lastError());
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
        Serial.println("For all four detections, allow 4 objects and 2 points per object.");
      }
    }
    delay(200);
    return;
  }
  if (result.model != eModeDetect || (result.flags & PHOVION_FLAG_STALE)) {
    delay(50);
    return;
  }
  if (haveGeneration && result.generation == lastGeneration) {
    delay(20);
    return;
  }
  haveGeneration = true;
  lastGeneration = result.generation;
  Serial.print("objects=");
  Serial.println(result.objectCount);
  for (uint8_t i = 0; i < result.objectCount; i++) {
    const sPhovionObject_t *object = &result.objects[i];
    char name[PHOVION_LABEL_SIZE];
    const bool hasName = phovion.getDetectLabelName(object->label, name, sizeof(name));
    Serial.print("#");
    Serial.print(i + 1);
    Serial.print(" label=");
    Serial.print(object->label);
    Serial.print(" name=");
    Serial.print(hasName ? name : "unavailable");
    Serial.print(" confidence=");
    Serial.print(object->confidence);
    Serial.print("%");
    Serial.print(" box=");
    Serial.print(object->x1);
    Serial.print(",");
    Serial.print(object->y1);
    Serial.print(",");
    Serial.print(object->x2);
    Serial.print(",");
    Serial.println(object->y2);
    if (object->pointCount > eDetectCenter) {
      printPoint("point 0 center", &object->points[eDetectCenter]);
    }
    if (object->pointCount > eDetectNearest && (result.flags & PHOVION_FLAG_DETECT_TWO_POINTS) != 0) {
      printPoint("point 1 nearest", &object->points[eDetectNearest]);
    }
  }
}
