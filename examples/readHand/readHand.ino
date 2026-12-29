/*!
 * @file readHand.ino
 * @brief Show the keypoints with valid depth for up to two hands.
 * @details The sketch saves hand mode for the next power-on.
 *          Each hand has 21 points. Coordinates range from 0 to 1000 and depth is in mm.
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

static const uint32_t deviceBaud = 115200; // Match the sensor baud rate.
// Set configureTof to true to apply the mode once at startup, until the sensor restarts.
static const bool configureTof = false;
static const ePhovionTofMode_t tofMode = eTofPrecision; // eTofPrecision indoors, eTofAmbient in bright light.

static bool modelReady = false;
static uint32_t lastGeneration = 0;
static bool haveGeneration = false;

// Each finger runs from its base to its tip. Use points[eHandIndexTip] for point 8.
static const char *const pointNames[] = {
  "wrist",                                            // 0
  "thumbCMC", "thumbMCP", "thumbIP", "thumbTip",      // 1-4
  "indexMCP", "indexPIP", "indexDIP", "indexTip",     // 5-8
  "middleMCP", "middlePIP", "middleDIP", "middleTip", // 9-12
  "ringMCP", "ringPIP", "ringDIP", "ringTip",         // 13-16
  "littleMCP", "littlePIP", "littleDIP", "littleTip"  // 17-20
};

static const char *handSide(uint16_t label) {
  if (label == 0) {
    return "left";
  }
  if (label == 1) {
    return "right";
  }
  return "unknown";
}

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
  modelReady = phovion.setMode(eModeHand);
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
        Serial.println("For both hands, allow 2 objects and 21 points per object.");
      }
    }
    delay(200);
    return;
  }
  if (result.model != eModeHand || (result.flags & PHOVION_FLAG_STALE)) {
    delay(50);
    return;
  }
  if (haveGeneration && result.generation == lastGeneration) {
    delay(20);
    return;
  }
  haveGeneration = true;
  lastGeneration = result.generation;
  Serial.print("objectCount=");
  Serial.println(result.objectCount);
  for (uint8_t i = 0; i < result.objectCount; i++) {
    const sPhovionObject_t *object = &result.objects[i];
    Serial.print("#");
    Serial.print(i + 1);
    Serial.print(" label=");
    Serial.print(object->label);
    Serial.print(" side=");
    Serial.print(handSide(object->label));
    Serial.print(" box=");
    Serial.print(object->x1);
    Serial.print(",");
    Serial.print(object->y1);
    Serial.print(",");
    Serial.print(object->x2);
    Serial.print(",");
    Serial.print(object->y2);
    uint8_t validCount = 0;
    for (uint8_t p = 0; p < object->pointCount; ++p) {
      if (object->points[p].status == ePointValid) ++validCount;
    }
    Serial.print(" validDepth=");
    Serial.print(validCount);
    Serial.print("/");
    Serial.println(object->pointCount);
    for (uint8_t p = 0; p < object->pointCount; p++) {
      if (object->points[p].status != ePointValid) {
        continue;
      }
      Serial.print("  point ");
      Serial.print(p);
      Serial.print(" ");
      Serial.print(pointNames[p]);
      Serial.print(" confidence=");
      Serial.print(object->points[p].confidence);
      Serial.print("%");
      Serial.print(" x=");
      Serial.print(object->points[p].x);
      Serial.print(" y=");
      Serial.print(object->points[p].y);
      Serial.print(" zMm=");
      Serial.println(object->points[p].zMm);
    }
  }
}
