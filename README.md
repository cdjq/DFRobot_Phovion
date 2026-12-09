# DFRobot_Phovion

[中文版](./README_CN.md)

Arduino host library for the Phovion Spatial Perception camera (SKU SEN0770) **P2 data UART**. The camera runs RGB capture, ToF depth and the AI models on its own MCU, and the host reads the results over one UART. The library selects hand, body-pose, or object-detection mode and reads keypoints with RGB-axis depth in millimeters. It does not open USB CDC, the log UART, or the video stream, and it does not calculate depth itself: the device already pairs each keypoint with a ToF distance.

The port is 8N1, no flow control, 3.3 V TTL, ground shared. Module TX is P2 PD15 and module RX is P2 PD14. The example baud is fixed at 115200. The device also accepts 9600, 19200, 38400, 57600, 230400, 460800 and 921600; `setDeviceBaud()` stores one of them for the next power-on.

| Board | MCU TX to module RX | MCU RX from module TX |
|-------|---------------------|------------------------|
| ESP8266 | 5/D6 | 4/D7 (`SoftwareSerial`) |
| ESP32 | 26/D3 | 25/D2 (`Serial1`) |
| FireBeetle M0 | `Serial1` TX | `Serial1` RX |

UNO, Mega2560 and Leonardo are 5 V boards and are not supported.

## Product Link ([https://www.dfrobot.com](https://www.dfrobot.com))

SKU: SEN0770

## Table of Contents

* [Product Link](#product-link-httpswwwdfrobotcom)
* [Summary](#summary)
* [Installation](#installation)
* [Methods](#methods)
* [Compatibility](#compatibility)
* [History](#history)
* [Credits](#credits)

## Summary

The library opens no port of its own. The sketch opens the UART at the rate the camera is using, then calls `begin()`, then `setModel()` for the mode it wants. Each `read()` sends command `0x10` and parses the next `0x90` result frame: the 32-byte result header, then one 12-byte header per object and 8 bytes per point.

```cpp
  Serial1.begin(115200, SERIAL_8N1, 25, 26);
  phovion.begin();
  phovion.setModel(eModelHand);
```

Call `phovion.setModel(eModelHand)` to activate HAND and save it in Flash. A true result confirms activation and a verified save. The device starts in HAND at the next power-on. Omit `setModel()` in `setup()` to keep the camera's boot selection. In-flight results can still identify the previous model in `result.model`. Use firmware that supports persistent model switching.

XY is 0 to 1000 on the full 480×360 source image, not on a UVC crop. Convert with `u = x * 480 / 1000` and `v = y * 360 / 1000`. `zMm` is millimeters along the RGB optical axis, not radial distance.

A point is a real distance only when its status is `ePointValid`. Any other status means the device could not pair that point with a depth sample, and `zMm` is 0.

A result with `objectCount` 0 and a 40-byte frame is a successful read, not a link failure.

The default build stores 2 objects with 21 points each, so the receive buffer holds frames up to 400 bytes. A ten-person pose frame is about 1520 bytes. Raise `PHOVION_MAX_OBJECTS` to 10 on a board with enough RAM; the buffer grows with it.

Model values in `result.model`:

| Value | Enumerator | Meaning |
| --- | --- | --- |
| `0` | `eModelRgbd` | No AI model. Reads return an empty 40-byte frame with `objectCount` 0. RGB images and raw ToF data are not sent on this port |
| `1` | `eModelPose` | Body, 17 COCO points, up to 10 people |
| `2` | `eModelHand` | Hand, 21 points, 0 to 2 hands in one frame |
| `3` | `eModelDetect` | Detection, 2 points per box on current firmware |

Point status values:

| Value | Enumerator | Meaning |
| --- | --- | --- |
| `0` | `ePointValid` | `zMm` is usable |
| `1` | `ePointNoTimePair` | No ToF frame inside the pairing window |
| `2` | `ePointLowConfidence` | AI confidence below 128/255 or XY out of range |
| `3` | `ePointNoSupport` | Not enough valid ToF neighbors |
| `4` | `ePointDepthEdge` | Depth layer or border inconsistent |
| `5` | `ePointNoProcessing` | Depth processing unavailable |
| `6` | `ePointInconsistent` | Body-segment Z check failed |

Result flags in `result.flags`:

| Bit | Macro | Meaning |
| --- | --- | --- |
| `0x01` | `PHOVION_FLAG_TIME_MATCH` | `dtMs` is meaningful |
| `0x02` | `PHOVION_FLAG_CAL_PROVISIONAL` | RGB geometry calibration is provisional |
| `0x04` | `PHOVION_FLAG_STALE` | Result is older than about 500 ms |
| `0x08` | `PHOVION_FLAG_DEPTH_PROCESSED` | Depth has been through ST processing |
| `0x10` | `PHOVION_FLAG_POSE_XY` | Pose XY mapped back to the full RGB image |
| `0x20` | `PHOVION_FLAG_POSE_Z_CHECK` | Pose Z consistency check enabled |
| `0x40` | `PHOVION_FLAG_SAMPLING_REV2` | Layered sampling revision 2 |
| `0x80` | `PHOVION_FLAG_DETECT_TWO_POINTS` | Point 0 is the box center, point 1 the nearest supported depth |

Read `dtMs` only when `PHOVION_FLAG_TIME_MATCH` is set and the value is not `PHOVION_DT_UNPAIRED`.

## Installation

There are two methods:

1. Search for DFRobot_Phovion in the Arduino Library Manager and install it.
2. Download the library, extract it into the Arduino `libraries` directory, then open the `examples` folder and run a sketch.

This library depends only on the Arduino core and `Stream`. It does not use `DFRobot_RTU`.

Examples: `readHand` reads hand results, `readPose` reads body pose, `readDetect` reads detection boxes. All three stay at 115200 and none of them changes the device baud.

## Methods

The library has one data path: `read()` sends `0x10` and returns the latest result. It does not enable pushed results, so there is no `poll()` and no report-interval setting.

Only one command is in flight at a time. While a control reply is pending, a `0x90` that arrives is validated and discarded instead of being taken as that reply.

Baud changes take effect at the next power-on. `setDeviceBaud()` writes the rate to the device's NOR and returns at once; the UART in use keeps its current rate. Its return value already reports whether the write succeeded, so no extra query is needed.

```cpp
  /**
   * @fn DFRobot_Phovion
   * @brief Does not open the serial port and does not change the baud rate.
   * @param stream UART already begun at the baud rate the camera is using.
   */
  DFRobot_Phovion(Stream &stream);

  /**
   * @fn begin
   * @brief Clears the receive buffer only.
   * @n It does not probe the camera and does not change either baud rate.
   * @return true. The port must already be open.
   */
  bool begin(void);

  /**
   * @brief Switch the AI model and save it for power-on.
   * @return true when the requested model is active and saved.
   */
  bool setModel(ePhovionModel_t model);

  /**
   * @fn setDeviceBaud
   * @brief Store a baud rate that the device uses after the next power-on.
   * @n Sends 0x05 and waits for 0x85. The UART in use stays at its current rate, so the host port is not changed.
   *    Open the host UART at the saved rate only after power has been removed and restored.
   *    Saving the rate that is already stored returns success and does not use another record.
   * @param baud eBaud9600 through eBaud921600. The enumerator value is the bit rate.
   * @return true when 0x85 reports status 0 and echoes the same rate. A non-zero status sets lastError() to ePhovionSaveFailed.
   */
  bool setDeviceBaud(ePhovionBaud_t baud);

  /**
   * @fn read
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
   * @fn lastError
   * @brief Status of the last completed public call.
   * @n OK after a successful call. TIMEOUT means no reply. CRC means a checksum failed first. REJECTED is an 0xFF ack with no detail code.
   *    OVERFLOW means the frame fits the protocol but not this build. SAVE_FAILED means the device reported a Flash save failure.
   *    BAD_FRAME is a broken length or depth/status pair. BAD_ARG was rejected locally.
   * @return The most recent completed status.
   */
  ePhovionError_t lastError(void);
```

Error values returned by `lastError()`:

| Value | Meaning |
| --- | --- |
| `ePhovionOk` | The last call succeeded |
| `ePhovionTimeout` | No matching reply before the wait expired |
| `ePhovionCrc` | A checksum failed and no later good frame completed the call |
| `ePhovionRejected` | The device returned `0xFF`, with no detail code |
| `ePhovionOverflow` | The frame fits the protocol but is larger than this build |
| `ePhovionBadFrame` | Illegal length, reserved byte, model, or depth/status pair |
| `ePhovionBadArg` | The argument was rejected before a frame was sent |
| `ePhovionSaveFailed` | The `0x85` status was not 0; the rate in use is unchanged |

## Compatibility

| MCU | Work Well | Work Wrong | Untested | Remarks |
| ------------------ |:---------:|:----------:|:--------:| ------- |
| Arduino uno | | √ | | 5 V UART, this product is 3.3 V only |
| Mega2560 | | √ | | 5 V UART, this product is 3.3 V only |
| Leonardo | | √ | | 5 V UART, this product is 3.3 V only |
| ESP32 | √ | | | `Serial1` RX 25/D2, TX 26/D3 |
| ESP8266 | √ | | | `SoftwareSerial` RX 4/D7, TX 5/D6. Long frames at 115200 can be dropped; ten-person pose needs a hardware UART |
| FireBeetle M0 | √ | | | `Serial1` |
| micro:bit | | | √ | The wiring table leaves the UART pins unused, and the examples do not assign pins |
| Raspberry Pi 4B | | | | Python driver, outside this Arduino library |

## History

- 2026/12/04 - V1.0.0 first release

## Credits

Written by thdyyl(yuanlong.yu@dfrobot.com), 2026. Protocol source: Phovion P2 UART manual, revision R2, 2026-11-19. SKU SEN0770. (Welcome to our [website](https://www.dfrobot.com/))
