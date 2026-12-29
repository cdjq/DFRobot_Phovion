/*!
 * @file readPoint.ino
 * @brief Read the first keypoint of the first object without changing any settings.
 * @details The Serial Monitor shows the current mode and baud rate,
 *          then x and y (0 to 1000), confidence (%) and depth in mm.
 *          If the point has no valid depth, the sketch prints depth=none.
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
#error "Use a separate UART with 3.3 V logic."
#elif defined(ESP8266)
#include <SoftwareSerial.h>
SoftwareSerial phovionSerial(4, 5);
DFRobot_Phovion sensor(phovionSerial);
#else
DFRobot_Phovion sensor(Serial1);
#endif

static const uint32_t deviceBaud = 115200; // Match the sensor baud rate.
static sPhovionPointResult_t samplePoint;

void setup() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && (uint32_t)(millis() - start) < 1500) delay(1);
#if defined(ESP32)
  Serial1.begin(deviceBaud, SERIAL_8N1, 25, 26);
#elif defined(ESP8266)
  phovionSerial.begin(deviceBaud);
#else
  Serial1.begin(deviceBaud);
#endif
  while (!sensor.begin()) {
    Serial.print("Phovion initialization failed, error=");
    Serial.println((int)sensor.lastError());
    Serial.println("Check power, TX/RX, GND and baud rate. Retrying...");
    delay(1000);
  }
  Serial.println("Phovion connected.");
  sPhovionBaudInfo_t rates;
  if (sensor.getBaud(&rates)) {
    Serial.print("UART current/saved bps: ");
    Serial.print(rates.currentBps);
    Serial.print('/');
    Serial.println(rates.savedBps);
  } else {
    Serial.println("Check UART baud, wiring and firmware.");
  }
  sPhovionModelInfo_t models;
  if (sensor.getMode(&models)) {
    Serial.print("Active/saved model: ");
    Serial.print((int)models.active);
    Serial.print('/');
    Serial.println((int)models.saved);
  } else {
    Serial.print("getMode failed, error=");
    Serial.println((int)sensor.lastError());
  }
}

void loop() {
  // Point 0 is the wrist, nose or box center, depending on the active mode.
  if (!sensor.readPoint(/*objectIndex=*/0, /*pointIndex=*/0, &samplePoint)) {
    if (sensor.lastError() == ePhovionTimeout) {
      Serial.println("No reply. Check sensor power, TX/RX, GND and baud rate.");
    } else {
      Serial.print("Read error: ");
      Serial.println((int)sensor.lastError());
    }
  } else if (samplePoint.flags & PHOVION_FLAG_STALE) {
    Serial.println("Stale frame");
  } else if (!samplePoint.found) {
    Serial.println("No matching point");
  } else {
    const sPhovionPoint_t &p = samplePoint.point;
    Serial.print("point 0 ");
    if (samplePoint.model == eModeHand) Serial.print("wrist ");
    if (samplePoint.model == eModePose) Serial.print("nose ");
    if (samplePoint.model == eModeDetect) Serial.print("center ");
    Serial.print("x=");
    Serial.print(p.x);
    Serial.print(" y=");
    Serial.print(p.y);
    Serial.print(" confidence=");
    Serial.print(p.confidence);
    Serial.print("%");
    if (p.status == ePointValid) {
      Serial.print(" zMm=");
      Serial.println(p.zMm);
    } else {
      Serial.println(" depth=none");
    }
  }
  delay(100);
}
