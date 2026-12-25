/*!
 * @file readPoint.ino
 * @brief Read one point via P2 without saving settings or allocating a full result.
 * @details Connect P2 TX to RX, P2 RX to TX and share GND (3.3 V TTL).
 *          ESP32 RX=25 TX=26. FireBeetle M0 uses Serial1.
 * @license MIT
 */
#include <DFRobot_Phovion.h>

#if defined(__AVR__)
#error "Use a supported 3.3 V host with a separate sensor UART."
#elif defined(ESP8266)
#include <SoftwareSerial.h>
SoftwareSerial phovionSerial(4, 5);
DFRobot_Phovion camera(phovionSerial);
#else
DFRobot_Phovion camera(Serial1);
#endif

// Match the rate already active on P2. Set this to 230400 for a camera at 230400.
static const uint32_t deviceBaud = 115200;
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
  camera.begin();
  sPhovionBaudInfo_t rates;
  if (camera.getDeviceBaud(&rates)) {
    Serial.print("P2 current/saved bps: ");
    Serial.print(rates.currentBps);
    Serial.print('/');
    Serial.println(rates.savedBps);
  } else {
    Serial.println("Check P2 baud, wiring and firmware.");
  }
  sPhovionModelInfo_t models;
  if (camera.getModel(&models)) {
    Serial.print("Active/saved model: ");
    Serial.print((int)models.active);
    Serial.print('/');
    Serial.println((int)models.saved);
  }
}

void loop() {
  // DETECT box center, HAND wrist or POSE nose for object zero.
  if (!camera.readPoint(0, 0, &samplePoint)) {
    Serial.print("Read error: ");
    Serial.println((int)camera.lastError());
  } else if (samplePoint.flags & PHOVION_FLAG_STALE) {
    Serial.println("Stale frame");
  } else if (!samplePoint.found) {
    Serial.println("No matching point");
  } else {
    const sPhovionPoint_t &p = samplePoint.point;
    Serial.print("x/1000=");
    Serial.print(p.x);
    Serial.print(" y/1000=");
    Serial.print(p.y);
    if (p.status == ePointValid) {
      Serial.print(" zMm=");
      Serial.println(p.zMm);
    } else {
      Serial.println(" depth unavailable");
    }
  }
  delay(100);
}
