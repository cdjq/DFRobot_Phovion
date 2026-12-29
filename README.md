# DFRobot_Phovion

* [中文版](./README_CN.md)

The Phovion 3D AI Spatial Perception Sensor combines an STM32N6, a VL53L9CX multizone dToF sensor and an RGB image sensor. RGB and depth acquisition can approach 30 FPS. Inference speed depends on the mode and scene. The UART baud rate and object count also affect how often a host can read results.

The onboard NPU runs body pose estimation, hand landmark detection or object detection. The sensor matches depth to the results. An Arduino can read boxes, labels, keypoints, confidence percentages and valid depths in millimeters over UART without running a model or processing raw images.

**The AI mode and startup baud rate survive a power cycle.** The detection threshold and ToF measurement mode apply to the current session.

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

### Wiring

**P2 TX and RX require 3.3 V logic.** Do not connect a 5 V UART directly. Follow the sensor's power supply specification for VCC.

| Sensor pin | FireBeetle M0 | ESP32 example | ESP8266 example |
| --- | --- | --- | --- |
| TX | Serial1 RX | GPIO25 (RX) | GPIO4 (RX) |
| RX | Serial1 TX | GPIO26 (TX) | GPIO5 (TX) |
| GND | GND | GND | GND |

### Run an example

In the Arduino IDE, select a sketch under **File → Examples → DFRobot_Phovion**. The sensor UART defaults to 115200 bit/s, 8N1. If you changed the sensor's baud rate, update `deviceBaud` before uploading. Open Serial Monitor at 115200 bit/s.

Run `readPoint` to check the connection. `Phovion connected.` confirms communication. `No matching point` means the requested point was absent from that frame. `depth=none` means the point was found but its depth is unavailable.

| Example | Serial output | Effect on sensor |
| --- | --- | --- |
| [readHand](examples/readHand/readHand.ino) (main example) | Hand count, estimated side, boxes and landmarks with valid depth | Selects and saves HAND |
| [readPose](examples/readPose/readPose.ino) | Person count and one keypoint per person, the nose by default | Selects and saves POSE |
| [readDetect](examples/readDetect/readDetect.ino) | Threshold, classes, confidence, boxes and depths at the center and nearest point | Selects and saves DETECT |
| [readPoint](examples/readPoint/readPoint.ino) | Baud rates, active and saved modes, and point 0 of the first object | Read only |
| [setTofMode](examples/setTofMode/setTofMode.ino) | ToF mode. Send `?` to query, `p` for precision or `a` for ambient | Queries on startup. Changes stay in RAM |

`readHand`, `readPose` and `readDetect` keep the current ToF mode by default. To set it at sketch startup, change `configureTof` to `true` and set `tofMode` to `eTofPrecision` for indoor precision or `eTofAmbient` for bright light. The setting lasts until the sensor restarts. If the change fails, the sketch prints an error and continues reading recognition results.

Run `readHand` and hold an open hand in view. The normalized coordinates `x` and `y` range from 0 to 1000. `zMm` gives depth in millimeters. The first three lines of this FireBeetle M0 capture show 20 of 21 points with valid depth and a wrist depth of 500 mm.

```text
objectCount=1
#1 label=1 side=right box=133,105,541,650 validDepth=20/21
  point 0 wrist confidence=87% x=291 y=497 zMm=500
```

## Installation

1. Once the library is listed, search for `DFRobot_Phovion` in the Arduino IDE Library Manager and install it.
2. For manual installation, extract the archive. Copy the DFRobot_Phovion folder containing library.properties and src into the sketchbook's libraries directory and restart the IDE.
3. During development you can also select **Sketch → Include Library → Add .ZIP Library** and choose the local archive.

```cpp
#include <DFRobot_Phovion.h>
```

## Methods

```cpp
/**
 * @fn DFRobot_Phovion
 * @brief Connect to the sensor's serial port.
 * @n Use separate ports for the sensor and the Serial Monitor.
 * @param stream Serial port, such as Serial1.
 */
DFRobot_Phovion(Stream &stream);

/**
 * @fn begin
 * @brief Initialize communication and check the sensor connection.
 * @n Open the serial port at the sensor's current baud rate first.
 * @return true if the sensor responds correctly, otherwise false.
 */
bool begin(void);

/**
 * @fn getMode
 * @brief Read the current and saved recognition modes.
 * @n A saved value of 0xFF means no mode has been saved.
 * @param info Receives the current mode (active) and startup mode (saved).
 * @return true on success, false on failure.
 */
bool getMode(sPhovionModelInfo_t *info);

/**
 * @fn getBaud
 * @brief Read the current and saved baud rates.
 * @n A savedBps value of 0 means no rate has been saved.
 * @param info Receives currentBps and savedBps in bit/s.
 * @return true on success, false on failure.
 */
bool getBaud(sPhovionBaudInfo_t *info);

/**
 * @fn readPoint
 * @brief Read one point from the latest result.
 * @n Point 0 is the wrist in HAND, the nose in POSE and the box center in DETECT.
 * @n Check found before using the point. Depth is valid only when point.status is ePointValid.
 * @param objectIndex Zero-based object index in this frame, 0 to 9.
 * @param pointIndex A point such as eHandIndexTip or ePoseLeftWrist. HAND 0-20, POSE 0-16, DETECT 0-1.
 * @param result Receives the point and its frame information.
 * @return true for a valid frame, even if the point is absent. On failure, returns false and leaves result unchanged.
 */
bool readPoint(uint8_t objectIndex, uint8_t pointIndex, sPhovionPointResult_t *result);

/**
 * @fn setMode
 * @brief Switch recognition modes and save the selection for next power-on.
 * @n Check result.model after switching. The first result may still use the previous mode.
 * @param mode eModeHand (hand), eModePose (body), eModeDetect (objects) or eModeRgbd (AI off).
 * @return true if the mode was applied and saved, otherwise false.
 */
bool setMode(ePhovionModel_t mode);

/**
 * @fn setBaud
 * @brief Save the baud rate for the next power-on.
 * @n The current rate stays unchanged. Update the host port when the sensor restarts.
 * @param baud Baud rate, such as eBaud115200.
 * @return true if saved, otherwise false.
 */
bool setBaud(ePhovionBaud_t baud);

/**
 * @fn getTofMode
 * @brief Read the current ToF measurement mode.
 * @n The ToF mode is independent of the recognition mode.
 * @param mode Receives eTofPrecision or eTofAmbient.
 * @return true on success, false on failure.
 */
bool getTofMode(ePhovionTofMode_t *mode);

/**
 * @fn setTofMode
 * @brief Switch the ToF measurement mode.
 * @n Switching may take a few seconds. The setting lasts until restart.
 * @param mode eTofPrecision for indoor use or eTofAmbient for bright light.
 * @return true if the selected mode is active, otherwise false.
 */
bool setTofMode(ePhovionTofMode_t mode);

/**
 * @fn setDetectConfidence
 * @brief Set the minimum confidence for object detection.
 * @n Lower scores are filtered out. Restarting restores the default of 40%.
 * @param percent Threshold from 5 to 95, in percent.
 * @return true on success, false on failure.
 */
bool setDetectConfidence(uint8_t percent);

/**
 * @fn getDetectConfidence
 * @brief Read the current object detection threshold.
 * @n This threshold applies only to eModeDetect.
 * @param percent Receives the threshold in percent.
 * @return true on success, false on failure.
 */
bool getDetectConfidence(uint8_t *percent);

/**
 * @fn getDetectLabelName
 * @brief Read a class name from the sensor's current detection model.
 * @n Use in eModeDetect. Custom models supply their own names.
 * @param label Class index from the detection result.
 * @param name Buffer for the class name, such as char name[PHOVION_LABEL_SIZE].
 * @param size Buffer size in bytes, including the terminating null.
 * @return true on success. On failure, returns false and leaves name unchanged.
 */
bool getDetectLabelName(uint16_t label, char *name, size_t size);

/**
 * @fn getResult
 * @brief Read all objects in the latest frame.
 * @n A frame can contain up to 2 hands, 10 people or 4 detection boxes, depending on the mode.
 * @n Check objectCount and pointCount before using an index such as objects[0].points[ePoseNose] in POSE.
 * @n Use zMm only when status is ePointValid.
 * @param result Receives the objects and their keypoints. Confidence is a percentage from 0 to 100.
 * @return true for a valid frame, including one with no objects. On failure, returns false and leaves result unchanged.
 */
bool getResult(sPhovionResult_t *result);

/**
 * @fn lastError
 * @brief Get the result of the last operation.
 * @n Call immediately after a failed request.
 * @return ePhovionOk on success or an error code on failure.
 */
ePhovionError_t lastError(void);

/**
 * @fn lastDeviceStatus
 * @brief Read the status code reported by the sensor.
 * @n If a mode change times out, use getMode() to check the current mode.
 * @return Sensor status code, or 0 on success or when no details are available.
 */
int32_t lastDeviceStatus(void) const;
```

### UART and ToF settings

The sensor UART uses no hardware flow control. Match the sensor's current baud rate before querying or changing it. `setBaud()` supports 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 bit/s. The new rate takes effect at the next power-on.

Use `eTofPrecision` indoors for precision measurements or `eTofAmbient` in strong ambient light. ToF mode is independent of the AI mode. Depth updates may pause briefly during a switch. Avoid changing settings over USB while using `setTofMode`.

### Results and coordinates

The default build fits all objects in the active mode. Check `objectCount` and each object's `pointCount` before looking up a [point by name or index](#keypoint-indices).

| Mode | Maximum per frame | Points per object | Point 0 |
| --- | --- | --- | --- |
| HAND | 2 hands | 21 | Wrist |
| POSE | 10 people | 17 | Nose |
| DETECT | 4 boxes | 2 | Box center |

Use `sensor.readPoint(0, 0, &samplePoint)` to read the first point of the first object. To compare several points in the same frame, call `sensor.getResult(&result)` once. Check `generation` to see whether the result has changed since the last read.

Both calls wait up to 2200 ms and return as soon as a valid frame arrives. If the sensor does not reply, they return `false` and `lastError()` reports `ePhovionTimeout`. A valid frame without the requested point returns `true` from `readPoint()` with `found == false`.

`setMode(eModeRgbd)` turns off AI recognition and saves the setting. In this mode, `objectCount` is 0. The data UART does not carry RGB images, raw depth maps or point clouds.

| Type | Fields | Meaning |
| --- | --- | --- |
| `sPhovionResult_t` | `model`, `objectCount`, `objects[]` | Frame mode, object count and array. Zero objects is a successful read |
| | `generation`, `flags` | Equal generation means repeated inference data. Skip `PHOVION_FLAG_STALE` and frames from a previous mode |
| | `sequence`, `captureMs`, `resultMs`, `inferenceMs` | RGB frame number, capture completion time, result time and inference duration in milliseconds |
| | `tofSequence`, `tofMs`, `dtMs` | Firmware ToF counter, completion time and ToF minus RGB time. Use the difference only with `PHOVION_FLAG_TIME_MATCH` and a value other than 32767 |
| `sPhovionObject_t` | `x1,y1,x2,y2`, `label`, `confidence` | Upper-left and lower-right corners, mode-specific label and object confidence. Array indices are local to a frame |
| | `pointCount`, `points[]` | Actual number of points and their array. Check the count before indexing |
| `sPhovionPoint_t` | `x,y`, `zMm`, `confidence`, `status` | Normalized coordinates, depth along the RGB optical axis in millimeters, point confidence and depth status |
| `sPhovionPointResult_t` | `generation`, `captureMs`, `model`, `flags`, `objectCount`, `found`, `point` | A valid frame without the requested point returns true with `found=false`. Check `found` before depth status |

- **Object and point `confidence` values are integer percentages from 0 to 100.** A value of `70` means 70%.
- Box and point XY coordinates range from 0 to 1000 on the full 480×360 RGB source. Use `u = x * 480UL / 1000` and `v = y * 360UL / 1000`. Clamp array indices to 479 and 359. The USB preview may be cropped.
- Use `zMm` only when `status == ePointValid` (0). Other states set `zMm` to 0 and still provide XY coordinates. Codes 1–6 indicate a missing time pair, low confidence or invalid XY, insufficient support, depth edge, unavailable depth processing and inconsistent body-segment depth, respectively.

### Keypoint indices

`objects[i]` selects an object in the current frame and `points[j]` selects a point on that object. Both indices start at 0. Use the names below with either `points[]` or `readPoint()`. In HAND mode, `points[eHandIndexTip]` and `points[8]` both select the index fingertip.

Check `result.model`, `i < result.objectCount` and `j < result.objects[i].pointCount` before accessing a point. Object order can change between frames.

With the sensor in HAND mode, use this code in the `readPoint` example's `loop()` to read the first hand's index fingertip. Check `found` for the point and `status` for its depth.

```cpp
sPhovionPointResult_t tip;
if (sensor.readPoint(0, eHandIndexTip, &tip) && tip.model == eModeHand &&
    !(tip.flags & PHOVION_FLAG_STALE) && tip.found && tip.point.status == ePointValid) {
  Serial.println(tip.point.zMm);
}
```

#### HAND · 21 points per hand

The estimated hand side is stored in `label` (0 for left, 1 for right). Follow each finger from its base to its tip.

| Index | Point name | Meaning |
| ---: | --- | --- |
| 0 | `eHandWrist` | Wrist |
| 1 | `eHandThumbCMC` | Thumb base at the palm (CMC) |
| 2 | `eHandThumbMCP` | Thumb knuckle (MCP) |
| 3 | `eHandThumbIP` | Thumb joint near the tip (IP) |
| 4 | `eHandThumbTip` | Thumb tip |
| 5 | `eHandIndexMCP` | Index finger knuckle (MCP) |
| 6 | `eHandIndexPIP` | Index finger middle joint (PIP) |
| 7 | `eHandIndexDIP` | Index finger joint near the tip (DIP) |
| 8 | `eHandIndexTip` | Index fingertip |
| 9 | `eHandMiddleMCP` | Middle finger knuckle (MCP) |
| 10 | `eHandMiddlePIP` | Middle finger middle joint (PIP) |
| 11 | `eHandMiddleDIP` | Middle finger joint near the tip (DIP) |
| 12 | `eHandMiddleTip` | Middle fingertip |
| 13 | `eHandRingMCP` | Ring finger knuckle (MCP) |
| 14 | `eHandRingPIP` | Ring finger middle joint (PIP) |
| 15 | `eHandRingDIP` | Ring finger joint near the tip (DIP) |
| 16 | `eHandRingTip` | Ring fingertip |
| 17 | `eHandLittleMCP` | Little finger knuckle (MCP) |
| 18 | `eHandLittlePIP` | Little finger middle joint (PIP) |
| 19 | `eHandLittleDIP` | Little finger joint near the tip (DIP) |
| 20 | `eHandLittleTip` | Little fingertip |

#### POSE · 17 points per person

Left and right refer to the person's own left and right. In `readPose`, change `pointIndex` from `ePoseNose` to `ePoseLeftWrist` to follow the left wrist.

| Index | Point name | Meaning |
| ---: | --- | --- |
| 0 | `ePoseNose` | Nose |
| 1 | `ePoseLeftEye` | Left eye |
| 2 | `ePoseRightEye` | Right eye |
| 3 | `ePoseLeftEar` | Left ear |
| 4 | `ePoseRightEar` | Right ear |
| 5 | `ePoseLeftShoulder` | Left shoulder |
| 6 | `ePoseRightShoulder` | Right shoulder |
| 7 | `ePoseLeftElbow` | Left elbow |
| 8 | `ePoseRightElbow` | Right elbow |
| 9 | `ePoseLeftWrist` | Left wrist |
| 10 | `ePoseRightWrist` | Right wrist |
| 11 | `ePoseLeftHip` | Left hip |
| 12 | `ePoseRightHip` | Right hip |
| 13 | `ePoseLeftKnee` | Left knee |
| 14 | `ePoseRightKnee` | Right knee |
| 15 | `ePoseLeftAnkle` | Left ankle |
| 16 | `ePoseRightAnkle` | Right ankle |

#### DETECT · 2 points per box

| Index | Point name | Meaning |
| ---: | --- | --- |
| 0 | `eDetectCenter` | Center of the bounding box |
| 1 | `eDetectNearest` | Nearest point in the box with support from neighboring depth samples |

Read the nearest point only when `pointCount > 1` and `PHOVION_FLAG_DETECT_TWO_POINTS` is set in `flags`. Check each point's `status` separately. A hand in front of someone's chest can be the nearest point in the box. If the center depth is invalid, do not substitute the nearest point's depth.

### Detection threshold and class names

In `readDetect`, leave `detectThreshold` at 0 to keep the current threshold. Set it to `70` to call `setDetectConfidence(70)`. The sketch then reads the active threshold with `getDetectConfidence()`. Valid settings range from 5% to 95%. Restarting the sensor restores the default of 40%.

`getResult()` returns a class index in `label`. In detection mode, `getDetectLabelName()` reads its name from the model on the sensor. Changing to a custom model updates the names without editing the sketch.

In the `readDetect` loop, `object` points to the current detection. If the query fails, the class index is still available. Skip this extra UART request if you only need the index.

```cpp
char name[PHOVION_LABEL_SIZE];
if (phovion.getDetectLabelName(object->label, name, sizeof(name))) {
  Serial.println(name);
} else {
  Serial.println(object->label);
}
```

### Capacity

The defaults `PHOVION_MAX_OBJECTS=10` and `PHOVION_MAX_POINTS=21` fit a full frame from any mode. Use a hardware UART for multi-person pose.

The FireBeetle M0 builds below include one driver instance and one result variable. Allow additional RAM for the stack, serial buffers and runtime.

| Use | Objects × points per object | Driver | Result | Total |
| --- | ---: | ---: | ---: | ---: |
| Default `getResult()` | 10 × 21 | 1852 B | 1832 B | 3684 B |
| Hands only | 2 × 21 | 412 B | 392 B | 804 B |
| Body pose only | 10 × 17 | 1532 B | 1512 B | 3044 B |
| Object detection only | 4 × 2 | 164 B | 144 B | 308 B |
| Default `readPoint()` | 10 × 21 | 1852 B | 20 B | 1872 B |
| `readPoint()` only, reduced buffer | 1 × 1 | 72 B | 20 B | 92 B |

To save RAM, reduce the capacity at compile time. Apply both macros to the library and the sketch together. If a frame exceeds the configured capacity, `getResult()` returns `false`, `lastError()` reports `ePhovionOverflow` and the previous result stays unchanged.

`readPoint()` can still select any valid object and point. It validates the frame in sections and receives the same number of bytes. Run this command from the library root to build the small-buffer example.

```sh
arduino-cli compile --fqbn DFRobot:samd:mzero_bl --library . --build-property "compiler.cpp.extra_flags=-DPHOVION_MAX_OBJECTS=1 -DPHOVION_MAX_POINTS=1" examples/readPoint
```

### Troubleshooting

- For `ePhovionTimeout` or `ePhovionWriteFailed`, check baud, crossed TX/RX, shared ground and port ownership. Older firmware may lack some commands.
- `ePhovionBadArg` indicates an invalid argument. For `ePhovionCrc` or `ePhovionBadFrame`, check link quality, baud rate and response content. `ePhovionRejected` indicates a device rejection or an unavailable configuration.
- For `ePhovionSaveFailed`, verify firmware support for persistence. During a mode switch, device codes −11, −12 and −13 mean unavailable model, busy and activation timeout. Query the mode after a timeout because the sensor may already have saved it.
- Class names, detection thresholds and ToF modes require firmware with the corresponding P2 binary commands. If you can read detections but the name shows `unavailable`, check the detection mode, class index and firmware version.
- Switching the ToF mode preserves the frame rate and exposure. If a change fails, check the running mode with `getTofMode()`.
- Recognition updates may pause while a model is being deployed over USB.

## Compatibility

| MCU | Work Well | Work Wrong | Untested | Remarks |
| --- | :---: | :---: | :---: | --- |
| FireBeetle M0 | √ | | | Tested single-point reads, full-frame reads and ToF mode queries over Serial1 |
| ESP32 | | | √ | Serial1. Examples compiled for FireBeetle-ESP32. Hardware test pending |
| ESP8266 | | | √ | Examples compiled for NodeMCU 1.0. SoftwareSerial may lose long frames at 115200 bit/s |
| Arduino UNO (AVR) | | | √ | 5 V UART. The examples reject this target at compile time |
| Mega2560 | | | √ | 5 V UART. The examples reject this target at compile time |
| Leonardo | | | √ | 5 V UART. The examples reject this target at compile time |
| micro:bit | | | √ | No example pinout supplied |
| Raspberry Pi 4B | | | √ | Use a Python driver |

## History

- 2026/12/04 - V1.0.0 version

## Credits

Written by thdyyl(yuanlong.yu@dfrobot.com), 2026. (Welcome to our [website](https://www.dfrobot.com/))
