/*!
 * @file readHand.ino
 * @brief Example: select the hand model, then print boxes and valid RGB-axis depth.
 * @n Wiring is the hardware connection table below. VCC is 3.3 V only.
 * @n UNO, Mega2560 and Leonardo are not supported. This example stays at 115200 8N1.
 * @n setDeviceBaud() stores a rate for the next power-on and is not called here.
 * @n ESP8266 SoftwareSerial can drop long frames at 115200. Ten-person pose needs a hardware UART.
 * @n micro:bit UART pins are marked X. Raspberry Pi 4B uses a Python driver.
 * @details This is the hand demo. Flow: `Serial.begin(115200)` -> `while (!Serial);` ->
 *          open the sensor port -> `begin()` -> `setModel(eModelHand)`.
 *          `setModel()` activates HAND and saves it for power-on. In `loop()`, `read()` until
 *          `model` is HAND, then print each box and points whose status is valid.
 *          XY is 0..1000 on the 480x360 source image. A non-zero status is not a distance.
 *          A result with objectCount 0 is a successful read.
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

void setup(void) {
  Serial.begin(115200);
  while (!Serial);
#if defined(ESP32)
  Serial1.begin(115200, SERIAL_8N1, /*RX pin*/25, /*TX pin*/26);
#elif defined(ESP8266)
  phovionSerial.begin(115200);
#else
  Serial1.begin(115200);
#endif
  phovion.begin();
  if (!phovion.setModel(eModelHand)) {
    Serial.print("setModel failed, error=");
    Serial.println((int)phovion.lastError());
  }
}

void loop(void) {
  static sPhovionResult_t result;
  if (!phovion.read(&result, 2200)) {
    Serial.print("read failed, error=");
    Serial.println((int)phovion.lastError());
    delay(200);
    return;
  }
  if (result.model != eModelHand) {
    Serial.println("waiting for hand model");
    return;
  }
  Serial.print("objects=");
  Serial.println(result.objectCount);
  for (uint8_t i = 0; i < result.objectCount; i++) {
    const sPhovionObject_t *object = &result.objects[i];
    Serial.print("label=");
    Serial.print(object->label);
    Serial.print(" box=");
    Serial.print(object->x1);
    Serial.print(",");
    Serial.print(object->y1);
    Serial.print(",");
    Serial.print(object->x2);
    Serial.print(",");
    Serial.println(object->y2);
    for (uint8_t p = 0; p < object->pointCount; p++) {
      if (object->points[p].status != ePointValid) {
        continue;
      }
      Serial.print("  point ");
      Serial.print(p);
      Serial.print(" x=");
      Serial.print(object->points[p].x);
      Serial.print(" y=");
      Serial.print(object->points[p].y);
      Serial.print(" zMm=");
      Serial.println(object->points[p].zMm);
    }
  }
  delay(200);
}
