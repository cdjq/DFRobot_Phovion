# DFRobot_Phovion

* [中文版](./README_CN.md)

This Spatial Perception camera module (SKU: SEN0770) runs hand recognition, body pose, object detection and depth processing on the camera itself, and the host reads the results over the **P2 data UART**. The camera pairs an RGB sensor with a ToF sensor and an NPU: it selects the model, runs inference, pairs each keypoint with ToF depth along the RGB optical axis, and keeps the selected model and the UART rate in Flash. The host does not run inference or convert depth itself; it reads boxes, keypoints, confidence, point status and depth in millimeters. This library drives the camera from Arduino and similar hosts: it switches between HAND, POSE, DETECT and the plain RGBD state, saves the model for the next power-on, stores a startup baud rate, and reads the latest result. Examples `readHand`, `readPose` and `readDetect` read one model each.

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

This library is the host side of the P2 data UART. It switches the camera between hand recognition, body pose, object detection and the plain RGBD state, and reads the latest result as normalized XY coordinates with RGB-axis depth in millimeters.

The camera port is 3.3 V TTL, 8N1, no hardware flow control. Cross TX and RX and share ground. The sketch opens the UART at the rate the camera currently uses; the library never changes that rate.

Two settings survive a power cycle, and both are written by the library itself:

* `setModel()` switches the model and saves it. The camera starts in that model the next time it boots.
* `setDeviceBaud()` saves a startup rate. The current connection keeps its rate until the camera is powered off and on again.

Both need camera firmware that supports persistent configuration. Without it, `setModel()` reports a save failure instead of silently succeeding.

The library polls P2 with binary command `0x10`. Use `read()` for a full result or `readPoint()` for one point. Both leave automatic streaming off.

## Installation

1. Download the library from GitHub.
2. Extract the zip file.
3. Move the extracted `DFRobot_Phovion` folder into your Arduino libraries directory.
4. Restart Arduino IDE.
5. Include the library in your sketch: `#include <DFRobot_Phovion.h>`

Alternatively, install the library through the Arduino Library Manager by searching for "DFRobot_Phovion".

The examples assume the camera is at 115200 bit/s. If the camera has already saved another rate, change `deviceBaud` in the sketch to match before uploading. If the first `setModel()` or `read()` times out, check the rate the camera is actually running at against `deviceBaud`, and confirm TX and RX are crossed and ground is shared; the examples stay at 115200.

## Methods

### Binary queries and single-point reads (1.1.0)

The [readPoint example](examples/readPoint/readPoint.ino) reads the current model without writing Flash or changing modes. Open the host UART at the active camera rate first. For example, set `deviceBaud` to 230400 if P2 already uses 230400 bps. The baud query needs a working link.

| Call | P2 request and reply | Output |
| --- | --- | --- |
| `getDeviceBaud(&rates)` | v1 0x06 → 0x86 | `sPhovionBaudInfo_t` with currentBps and savedBps. A saved value of 0 means unset |
| `getModel(&models)` | v2 0x14 → 0x94 | `sPhovionModelInfo_t` with active and saved. A saved value of 0xFF means unset |
| `readPoint(0, 0, &sample)` | v2 0x10 → 0x90 | `sPhovionPointResult_t` with generation, captureMs, model, flags, objectCount, found and point |

These methods return bool and leave the output unchanged on failure. Check `lastError()` for details. Older firmware can reject or time out on unsupported commands. A binary request switches P2 out of AT mode and stops AT events on that port. Keep requests on one port sequential.

```cpp
sPhovionPointResult_t sample;
if (camera.readPoint(0, 0, &sample) && sample.found &&
    !(sample.flags & PHOVION_FLAG_STALE) && sample.point.status == ePointValid) {
  Serial.println(sample.point.zMm);
}
```

Object indices are 0..9 and point indices are 0..20. A valid frame without the selected point returns true with found=false. A point with invalid depth can still have useful XY. Each call issues a separate request. Use `read()` for several points from one frame.

`readPoint()` checks the complete binary frame and CRC while keeping only the requested point. The wire size stays the same. It uses no heap, String or JSON. The following FireBeetle M0 build sizes cover the global driver object and one result variable. Budget separately for the stack, serial buffers and runtime.

| Configuration | Driver | Result | Total |
| --- | ---: | ---: | ---: |
| Default read | 412 B | 392 B | 804 B |
| Default readPoint | 412 B | 20 B | 432 B |
| Small readPoint | 72 B | 20 B | 92 B |

For point-only applications the following command shrinks the receive buffer. Apply both macros to the whole build, including the library. The small build can select any point within the wire limits. Full `read()` reports ePhovionOverflow when a result exceeds the configured capacity.

```sh
arduino-cli compile --fqbn DFRobot:samd:mzero_bl --library . --build-property "compiler.cpp.extra_flags=-DPHOVION_MAX_OBJECTS=1 -DPHOVION_MAX_POINTS=1" examples/readPoint
```

```cpp
/**
 * @fn DFRobot_Phovion
 * @brief Does not open the serial port and does not change the baud rate.
 * @n Open the port at the rate the camera currently uses before the first call.
 *    The library never calls begin() on the Stream and never switches its rate, so a
 *    wrong host rate shows up as lastError() == ePhovionTimeout, not as a compile error.
 * @param stream UART already begun at the baud rate the camera is using.
 */
DFRobot_Phovion(Stream &stream);

/**
 * @fn begin
 * @brief Clears the receive buffer only. It does not probe the camera and does not change either baud rate.
 * @n Bytes already queued when the sketch starts are discarded, so a reply left over from
 *    the previous power-on cannot be mistaken for an answer to the first request.
 *    Call it once after opening the Stream. Communication is proven by the next call that
 *    expects a reply, normally setModel() or read().
 * @return true. The port must already be open.
 */
bool begin(void);

/**
 * @fn setModel
 * @brief Switch the AI model and save it for power-on.
 * @n Frames already in transit may still belong to the previous model.
 *    A HAND label is an estimated left or right hand, not a track id.
 *    eModelRgbd: stops AI inference. Every read returns an empty 40-byte frame with object_count 0, and its model field is 0. RGB images and raw ToF data are not sent on this port.
 *    eModelPose: body, 17 COCO points, up to 10 people.
 *    eModelHand: hand, 21 points, 0 to 2 hands in one RGB frame.
 *    eModelDetect: detection, 2 points per box on new firmware.
 * @param model eModelRgbd, eModelPose, eModelHand, or eModelDetect.
 * @retval true The requested model is active and saved. The camera starts in it at the next power-on.
 * @retval false A rejection, a timeout, or a save that did not read back. Check lastError() and lastDeviceStatus().
 */
bool setModel(ePhovionModel_t model);

/**
 * @fn setDeviceBaud
 * @brief Store a baud rate that the device uses after the next power-on.
 * @n Sends 0x05 and waits for 0x85. The UART in use stays at its current rate, so the host port is not changed.
 *    Open the host UART at the saved rate only after power has been removed and restored.
 *    Saving the rate that is already stored returns success and does not use another record.
 *    eBaud9600, eBaud19200, eBaud38400, eBaud57600, eBaud115200, eBaud230400, eBaud460800, eBaud921600:
 *    each enumerator value is the bit rate sent in the request, and a rate outside this set is rejected locally.
 * @param baud eBaud9600 through eBaud921600. The enumerator value is the bit rate.
 * @retval true 0x85 reported status 0 and echoed the same rate.
 * @retval false The status was non-zero or the reply timed out. A non-zero status sets lastError() to ePhovionSaveFailed.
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
 * @param timeoutMs Positive wait for the result. Default 2200 ms.
 * @retval true One legal 0x90 was stored in result. It may still carry the previous model.
 * @retval false No legal frame arrived. Check lastError() for timeout, CRC, overflow or a bad frame.
 */
bool read(sPhovionResult_t *result, uint32_t timeoutMs = PHOVION_QUERY_TIMEOUT_MS);

/**
 * @fn lastError
 * @brief Status of the last completed public call.
 * @n Use lastDeviceStatus() for a detailed model or baud save error from the device.
 * @return The most recent completed status.
 */
ePhovionError_t lastError(void);

/**
 * @fn lastDeviceStatus
 * @brief Signed error status reported by the device during the last operation.
 * @n Clear it by running a successful call; every request resets it before sending.
 *    For a model change, -11 means the model is unavailable, -12 means the device is busy,
 *    and -13 means activation timed out. With -13 the device may already have saved the
 *    model, so check result.model in a later read() instead of repeating the request.
 *    A reply rejection without a detail code leaves it 0, and lastError() reports
 *    ePhovionRejected in that case.
 * @return The status sent by the device, or 0 if the reply had no detail or the operation succeeded.
 */
int32_t lastDeviceStatus(void) const;
```

### Result and coordinates

`objectCount` is the number of stored objects and `pointCount` the number of keypoints inside one object. Compare `generation` to tell a new inference from a repeated one; the same value is not new. Skip a result when `flags & PHOVION_FLAG_STALE` is set.

`x` and `y` are 0..1000 on the full 480x360 RGB source image, so the pixel is `u = x * 480 / 1000` and `v = y * 360 / 1000`. Do not treat them as UVC crop coordinates. Use `zMm` as a distance only when the point status is `ePointValid`.

| Value | Model | Meaning |
| --- | --- | --- |
| `0` | `eModelRgbd` | No AI model. Reads return an empty 40-byte frame with `objectCount` 0. RGB images and raw ToF data are not sent on this port |
| `1` | `eModelPose` | Body, 17 COCO points, up to 10 people |
| `2` | `eModelHand` | Hand, 21 points, 0 to 2 hands in one frame |
| `3` | `eModelDetect` | Detection, 2 points per box on current firmware |

### Capacity

A build stores 2 objects of up to 21 points each by default. When the camera returns more objects than the build holds, `read()` reports `ePhovionOverflow` and keeps the previous result. Ten-person pose needs `PHOVION_MAX_OBJECTS` raised to 10, which only makes sense on a board with enough RAM and a hardware UART. The sketch and the library must be built with the same value, otherwise the two sides disagree about the size of the result structure.

```sh
arduino-cli compile --fqbn esp32:esp32:firebeetle32 --library . --build-property "compiler.cpp.extra_flags=-DPHOVION_MAX_OBJECTS=10" examples/readPose
```

## Compatibility

| MCU                | Work Well | Work Wrong | Untested | Remarks |
| ------------------ |:---------:|:----------:|:--------:| ------- |
| FireBeetle M0      |     √     |            |          | Verified on hardware with `Serial1` |
| ESP32              |           |            |     √    | Compiles. Hardware UART; raise capacity for ten-person pose |
| ESP8266            |           |            |     √    | Compiles. `SoftwareSerial` may drop long frames at 115200 |
| Arduino uno        |           |            |     √    | 5 V UART, rejected at compile time |
| Mega2560           |           |            |     √    | 5 V UART, rejected at compile time |
| Leonardo           |           |            |     √    | 5 V UART, rejected at compile time |
| micro:bit          |           |            |     √    | No example pinout in this library |
| Raspberry Pi 4B    |           |            |     √    | Use a Python driver instead |

## History

- 2026/12/24 - V1.1.0 adds binary model and baud queries and a low-memory single-point reader.
- 2026/12/04 - V1.0.0 version

## Credits

Written by thdyyl(yuanlong.yu@dfrobot.com), 2026. (Welcome to our [website](https://www.dfrobot.com/))
