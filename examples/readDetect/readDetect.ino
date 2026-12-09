/*!
 * @file readDetect.ino
 * @brief Example: select object detection and print each box plus its depth points.
 * @n Wiring is the hardware connection table below. VCC is 3.3 V only.
 * @n UNO, Mega2560 and Leonardo are not supported. The device UART defaults to 115200 8N1.
 * @n setDeviceBaud() stores a rate for the next power-on and is not called here.
 * @n ESP8266 SoftwareSerial can drop long frames at 115200. Ten-person pose needs a hardware UART.
 * @n micro:bit UART pins are marked X. Raspberry Pi 4B uses a Python driver.
 * @details Flow: `Serial.begin(115200)` -> open the sensor port ->
 *          `begin()` -> `setModel(eModelDetect)`. In `loop()`, `read()` until `model` is
 *          DETECT, then print label, confidence, and the box. Point 0 is the box center.
 *          When flags bit7 is set, point 1 is the nearest supported depth inside the box.
 *          Do not copy that depth onto the center. A non-zero status is not a distance.
 * @copyright   Copyright (c) 2026 DFRobot Co.Ltd (http://www.dfrobot.com)
 * @License     The MIT License (MIT)
 * @author [thdyyl](yuanlong.yu@dfrobot.com)
 * @version  V1.0.0
 * @date  2026-12-04
 * @url https://github.com/DFRobot/DFRobot_Phovion
 */

/* ---------------------------------------------------------------------------------------------------------------------
 * Hardware connection table. VCC is 3.3 V only. UNO, Mega2560 and Leonardo are not supported.
 *    Sensor Pin |        MCU Pin        | ESP8266 |   ESP32   | FireBeetle M0 | microbit |
 *     VCC       |         3.3V           |   VCC   |    VCC    |      VCC      |    X     |
 *     GND       |          GND           |   GND   |    GND    |      GND      |    X     |
 *     RX        |        MCU TX          |  5/D6   |   26/D3   |  Serial1 TX1  |    X     |
 *     TX        |        MCU RX          |  4/D7   |   25/D2   |  Serial1 RX1  |    X     |
 * ----------------------------------------------------------------------------------------------------------------------*/

#include <DFRobot_Phovion.h>

#if defined(__AVR__)
#error "Phovion UART is 3.3 V only. Arduino UNO, Mega and Leonardo are not supported."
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

// Match the device's current P2 baud. The USB console uses its own setting.
static const uint32_t deviceBaud = 115200;
static bool modelReady = false;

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
  phovion.begin();
  modelReady = phovion.setModel(eModelDetect);
  if (!modelReady) {
    Serial.print("setModel failed, error=");
    Serial.print((int)phovion.lastError());
    Serial.print(", deviceStatus=");
    Serial.println(phovion.lastDeviceStatus());
    Serial.println("Check P2 wiring, device baud and firmware, then restart this sketch.");
  }
}

void loop(void) {
  if (!modelReady) {
    delay(500);
    return;
  }
  static sPhovionResult_t result;
  if (!phovion.read(&result)) {
    Serial.print("read failed, error=");
    Serial.println((int)phovion.lastError());
    if (phovion.lastError() == ePhovionOverflow) {
      Serial.println("Result exceeds library capacity. See PHOVION_MAX_OBJECTS in the README.");
    }
    delay(200);
    return;
  }
  if (result.model != eModelDetect || (result.flags & PHOVION_FLAG_STALE)) {
    delay(50);
    return;
  }
  Serial.print("objects=");
  Serial.println(result.objectCount);
  for (uint8_t i = 0; i < result.objectCount; i++) {
    const sPhovionObject_t *object = &result.objects[i];
    Serial.print("label=");
    Serial.print(object->label);
    Serial.print(" confidence=");
    Serial.print(object->confidence);
    Serial.print(" box=");
    Serial.print(object->x1);
    Serial.print(",");
    Serial.print(object->y1);
    Serial.print(",");
    Serial.print(object->x2);
    Serial.print(",");
    Serial.println(object->y2);
    if (object->pointCount > 0) {
      printPoint("center", &object->points[0]);
    }
    if (object->pointCount > 1 && (result.flags & PHOVION_FLAG_DETECT_TWO_POINTS) != 0) {
      printPoint("nearest", &object->points[1]);
    }
  }
  delay(200);
}
