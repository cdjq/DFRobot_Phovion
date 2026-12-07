# DFRobot_Phovion

[中文版](./README_CN.md)

Arduino host library for the Phovion Spatial Perception camera (SKU SEN0770) **P2 data UART**. It selects hand, body-pose, or object-detection mode and reads keypoints with RGB-axis depth. It does not open USB CDC, the log UART, or the video stream. Example baud is fixed at 115200.

The port is 8N1 with no flow control. Module TX is P2 PD15 and module RX is P2 PD14. VCC is 3.3 V only. UNO, Mega2560 and Leonardo are not supported. Share ground.

| Board | MCU TX to module RX | MCU RX from module TX |
|-------|---------------------|------------------------|
| ESP8266 | 5/D6 | 4/D7 (`SoftwareSerial`) |
| ESP32 | 26/D3 | 25/D2 (`Serial1`) |
| FireBeetle M0 | `Serial1` TX | `Serial1` RX |

XY is 0 to 1000 on the full 480×360 source image. `zMm` is millimeters on the RGB optical axis. A point with `status` other than 0 is not a distance of 0 mm. `setModel()` is accepted when the device echoes `0x92`; wait until a later result reports the new model. The default build stores 2 objects and 21 points. Ten-person pose needs `PHOVION_MAX_OBJECTS` set to 10 and a board with enough RAM.

## Methods

```cpp
  /**
   * @brief Does not open the serial port and does not change the baud rate.
   * @n Does not open the serial port and does not change the baud rate.
   * @param stream UART already begun at the baud rate the camera is using.
   */
  DFRobot_Phovion(Stream &stream);

  /**
   * @brief Clears the receive buffer only. It does not probe the camera and does not change either baud rate.
   * @n Clears the receive buffer only. It does not probe the camera and does not change either baud rate.
   * @return true. The port must already be open.
   */
  bool begin(void);

  /**
   * @brief Request an AI model. The echo only means the request was accepted.
   * @n The 0x92 echo only means the switch request was accepted. Keep reading 0x90 until result.model matches.
   *    Frames in between may still belong to the previous model. A HAND label is an estimated left or right hand, not a track id.
   * @param model eModelRgbd, eModelPose, eModelHand, or eModelDetect.
   * @return true when the device echoes the same model byte.
   */
  bool setModel(uint8_t model);

  /**
   * @brief Set the minimum gap between pushed results.
   * @n intervalMs is the minimum gap between pushed 0x90 frames, not a guaranteed frame rate.
   *    Model time and the UART bandwidth still limit the rate. 0 stops the push. 20 to 65535 starts it. 1 to 19 is rejected locally.
   *    After a stop, one 0x90 already on the wire may arrive before 0x91.
   * @param intervalMs 0 or 20..65535.
   * @return true when the device echoes the same interval.
   */
  bool setReportInterval(uint16_t intervalMs);

  /**
   * @brief Read the baud rate the device is using now.
   * @n Echoes the baud this port is already using. A reply can be parsed only when the host UART is at that same rate, so this does not discover an unknown rate. Change the rate with requestDeviceBaud().
   * @param baud Receives the uint32 rate from the 0x82 reply.
   * @return true when a 4-byte 0x82 reply arrives.
   */
  bool getDeviceBaud(uint32_t *baud);

  /**
   * @brief Ask the device to switch baud. The host UART is not changed here.
   * @n After an 0x83 reply the device switches as soon as that frame is sent and waits about 300 ms.
   *    Change the host UART to the new rate and call confirmDeviceBaud() inside that window.
   *    Changing only the host baud does not change the device. An 0x82 reply means the device was already at this rate, so no confirm is required.
   *    The new rate is kept in a backup register and may return to 115200 if that domain loses power.
   * @param baud One of 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600.
   * @param previousBaud Receives the rate before the change. May be null.
   * @return true when the device accepted the request. The host baud is still unchanged.
   */
  bool requestDeviceBaud(uint32_t baud, uint32_t *previousBaud);

  /**
   * @brief Confirm a baud change. Call it only after the host UART is already at the new rate.
   * @n Send this only after the host UART is already at the new rate. The wait is 300 ms, not the normal 2200 ms query timeout.
   * @param baud Receives the rate echoed by 0x82. May be null.
   * @return true when the device confirms the new rate.
   */
  bool confirmDeviceBaud(uint32_t *baud);

  /**
   * @brief Send 0x10 and wait for the next result.
   * @n Sends 0x10 and waits for the next 0x90. That frame is the latest result, not a fresh capture.
   *    objectCount 0 and a 40-byte frame is a successful read, not a link failure.
   *    A point with status other than 0 has zMm 0 and must not be shown as a distance of 0 mm.
   *    x and y are 0..1000 on the full 480x360 source image.
   * @param result Filled only when a legal frame fits this build.
   * @param timeoutMs Wait for the result. Default 2200 ms.
   * @return true when one legal 0x90 is stored in result.
   */
  bool read(sPhovionResult_t *result, uint32_t timeoutMs = PHOVION_QUERY_TIMEOUT_MS);

  /**
   * @brief Take one result that has already arrived. This call does not transmit.
   * @n Does not transmit. Returns one 0x90 that is already in the buffer, or the latest 0x90 cached while a control command was waiting.
   *    Call it often while streaming. The receive buffer holds one frame of this build, not a queue of large pose frames.
   * @param result Filled when a new legal result is ready.
   * @return true when result was written.
   */
  bool poll(sPhovionResult_t *result);

  /**
   * @brief Status of the last completed public call.
   * @n OK after a successful call. TIMEOUT means no reply. CRC means a checksum failed first. REJECTED is an 0xFF ack with no detail code.
   *    OVERFLOW means the frame is legal on the wire but larger than this build. BAD_FRAME is a broken length or depth/status pair. BAD_ARG was rejected locally.
   * @return The most recent completed status.
   */
  ePhovionError_t lastError(void);
```

## Compatibility

| Board | Support | Note |
|-------|---------|------|
| Arduino UNO / Mega2560 / Leonardo | No | 5 V UART. This product is 3.3 V only |
| ESP8266 | Yes | `SoftwareSerial` RX 4/D7, TX 5/D6 |
| ESP32 | Yes | `Serial1` RX 25/D2, TX 26/D3 |
| FireBeetle M0 | Yes | `Serial1` |
| micro:bit | Yes | Pin table marks UART pins as unused in the Arduino sketch |
| Raspberry Pi 4B | Yes | Python driver, not this Arduino library |

## History

- 2026/12/04 - V1.0.0 first release

## Credits

Written by DFRobot, 2026. Protocol source: Phovion P2 UART manual, revision R2, 2026-11-19. SKU SEN0770.
