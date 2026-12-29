/*!
 * @file setTofMode.ino
 * @brief Select a ToF measurement mode in the Serial Monitor.
 * @details Send ? to check the mode, p for indoor precision or a for bright light.
 *          Changes last until the sensor restarts.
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

static void printMode() {
  ePhovionTofMode_t mode;
  if (!sensor.getTofMode(&mode)) {
    Serial.print("getTofMode failed, error=");
    Serial.println((int)sensor.lastError());
    return;
  }
  Serial.println(mode == eTofPrecision ? "ToF: PRECISION" : "ToF: AMBIENT");
}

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
  Serial.println("p = indoor precision, a = ambient light, ? = query");
  printMode();
}

void loop() {
  int key = Serial.read();
  if (key == '?') {
    printMode();
  } else if (key == 'p' || key == 'a') {
    ePhovionTofMode_t mode = key == 'p' ? eTofPrecision : eTofAmbient;
    if (!sensor.setTofMode(mode)) {
      Serial.print("setTofMode failed, error=");
      Serial.println((int)sensor.lastError());
      return;
    }
    printMode();
  } else {
    delay(10);
  }
}
