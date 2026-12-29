/**
 * @file DFRobot_Phovion.h
 * @brief Arduino library for the Phovion 3D AI sensor.
 * @details Read hand, body and object positions over a 3.3 V UART.
 * @copyright Copyright (c) 2026 DFRobot Co.Ltd (http://www.dfrobot.com)
 * @license The MIT License (MIT)
 * @author [thdyyl](yuanlong.yu@dfrobot.com)
 * @version V1.0.0
 * @date 2026-12-04
 * @url https://github.com/DFRobot/DFRobot_Phovion
 */

#ifndef DFROBOT_PHOVION_H
#define DFROBOT_PHOVION_H  ///< Include guard

#include <Arduino.h>
#include <Stream.h>

/* Debug print. Leave ENABLE_DBG undefined in a release build. */
// #define ENABLE_DBG
#ifdef ENABLE_DBG
#define DBG(...) { Serial.print("["); Serial.print(__FUNCTION__); Serial.print("(): "); Serial.print(__LINE__); Serial.print(" ] "); Serial.println(__VA_ARGS__); }
#else
#define DBG(...)
#endif

#define PHOVION_HOST_SOF            0x5Au  ///< Host frame marker
#define PHOVION_DEV_SOF             0xA5u  ///< Device frame marker
#define PHOVION_VER_BAUD            0x01u  ///< Baud-rate command version
#define PHOVION_VER_AI              0x02u  ///< AI result command version
#define PHOVION_CMD_SAVE_BAUD       0x05u  ///< Save a baud rate for the next power-on
#define PHOVION_CMD_GET_BAUD_INFO   0x06u  ///< Query current and saved baud
#define PHOVION_CMD_GET_RESULT      0x10u  ///< Read the latest AI result
#define PHOVION_CMD_SET_MODEL       0x12u  ///< Switch and save the AI model
#define PHOVION_CMD_GET_BOOT_MODEL  0x14u  ///< Query the active and saved models
#define PHOVION_CMD_GET_LABEL       0x15u  ///< Query a detection class name
#define PHOVION_CMD_GET_SCORE       0x16u  ///< Read the detection threshold
#define PHOVION_CMD_SET_SCORE       0x17u  ///< Set the detection threshold
#define PHOVION_CMD_GET_TOF_MODE    0x18u  ///< Read the ToF mode
#define PHOVION_CMD_SET_TOF_MODE    0x19u  ///< Set the ToF mode
#define PHOVION_RSP_SAVE_BAUD       0x85u  ///< Save status int32, then the saved baud uint32
#define PHOVION_RSP_BAUD_INFO       0x86u  ///< Two uint32 values, current then saved
#define PHOVION_RSP_RESULT          0x90u  ///< Latest recognition result
#define PHOVION_RSP_MODEL           0x92u  ///< Applied and saved model number, one byte
#define PHOVION_RSP_BOOT_MODEL      0x94u  ///< Active model byte, then saved model byte
#define PHOVION_RSP_LABEL           0x95u  ///< Class index followed by the name
#define PHOVION_RSP_SCORE           0x96u  ///< Current threshold in percent
#define PHOVION_RSP_SCORE_SET       0x97u  ///< Applied threshold in percent
#define PHOVION_RSP_TOF_MODE        0x98u  ///< Running ToF mode
#define PHOVION_RSP_TOF_MODE_SET    0x99u  ///< Confirmed ToF mode
#define PHOVION_LABEL_SIZE          16u    ///< Buffer size for a class name including the terminator
#define PHOVION_RSP_ERROR           0xFFu  ///< Rejection, optionally with an int32 status
#define PHOVION_META_SIZE           32u    ///< Fixed result-info size inside a 0x90 payload
#define PHOVION_OBJECT_HEAD         12u    ///< Bytes in one object header
#define PHOVION_POINT_SIZE          8u     ///< Bytes in one keypoint
#define PHOVION_PROTO_MAX_OBJECTS   10u    ///< Largest object_count the device may send
#define PHOVION_PROTO_MAX_POINTS    21u    ///< Largest point_count the device may send
#define PHOVION_PROTO_MAX_PAYLOAD   (PHOVION_META_SIZE + PHOVION_PROTO_MAX_OBJECTS * (PHOVION_OBJECT_HEAD + PHOVION_PROTO_MAX_POINTS * PHOVION_POINT_SIZE))  ///< Largest payload the protocol may send
#ifndef PHOVION_MAX_OBJECTS
#define PHOVION_MAX_OBJECTS         10u    ///< Objects stored per frame. HAND returns up to 2, POSE 10 and DETECT 4.
#endif
#ifndef PHOVION_MAX_POINTS
#define PHOVION_MAX_POINTS          21u    ///< Points stored per object by this build
#endif
#if PHOVION_MAX_OBJECTS < 1 || PHOVION_MAX_OBJECTS > PHOVION_PROTO_MAX_OBJECTS
#error "PHOVION_MAX_OBJECTS must be 1..10"
#endif
#if PHOVION_MAX_POINTS < 1 || PHOVION_MAX_POINTS > PHOVION_PROTO_MAX_POINTS
#error "PHOVION_MAX_POINTS must be 1..21"
#endif
#define PHOVION_MAX_REQUEST         8u     ///< Device drops a request payload longer than this
#define PHOVION_MAX_PAYLOAD         (PHOVION_META_SIZE + PHOVION_MAX_OBJECTS * (PHOVION_OBJECT_HEAD + PHOVION_MAX_POINTS * PHOVION_POINT_SIZE))  ///< Largest payload this build can hold
#define PHOVION_MAX_FRAME           (PHOVION_MAX_PAYLOAD + 8u)  ///< Largest full frame this build can hold
#define PHOVION_QUERY_TIMEOUT_MS    2200u  ///< Wait for a normal command reply
#define PHOVION_TOF_SWITCH_MS       8000u  ///< Allow USB drain, ToF reconfiguration and final response
#define PHOVION_CONFIG_SAVE_MS      6000u  ///< Allows a Flash bank rotation
#define PHOVION_MODEL_SWITCH_MS    8000u  ///< Allows Flash verification and model activation
#define PHOVION_BAUD_SAVE_MS        PHOVION_CONFIG_SAVE_MS  ///< Baud save timeout
#define PHOVION_XY_SCALE            1000u  ///< XY full-scale on the 480x360 source image
#define PHOVION_IMAGE_WIDTH         480u   ///< Source RGB width used by XY
#define PHOVION_IMAGE_HEIGHT        360u   ///< Source RGB height used by XY
#define PHOVION_DT_UNPAIRED         32767  ///< dt_ms placeholder when flags bit0 is clear
#define PHOVION_FLAG_TIME_MATCH     0x01u  ///< dt_ms is meaningful
#define PHOVION_FLAG_CAL_PROVISIONAL 0x02u ///< RGB geometry calibration is still provisional
#define PHOVION_FLAG_STALE          0x04u  ///< Result is older than about 500 ms
#define PHOVION_FLAG_DEPTH_PROCESSED 0x08u ///< Depth has been through ST processing
#define PHOVION_FLAG_POSE_XY        0x10u  ///< Pose XY is mapped back to the full RGB image
#define PHOVION_FLAG_POSE_Z_CHECK   0x20u  ///< Pose Z consistency check is enabled
#define PHOVION_FLAG_SAMPLING_REV2  0x40u  ///< Layered sampling revision 2
#define PHOVION_FLAG_DETECT_TWO_POINTS 0x80u ///< Detection point 0 is the box center and point 1 is the nearest supported depth

/**
 * @enum ePhovionError_t
 * @brief Why the last public call failed, or OK after success.
 */
typedef enum {
  ePhovionOk = 0,       /**< Success. A result with zero objects is still success. */
  ePhovionTimeout,      /**< No matching reply before the wait expired. */
  ePhovionCrc,          /**< A checksum failed and no later good frame completed the call. */
  ePhovionRejected,     /**< Device rejected the command. */
  ePhovionOverflow,     /**< Frame fits the protocol but is larger than this build. */
  ePhovionBadFrame,     /**< Length, reserved byte, model, or depth/status pair is illegal. */
  ePhovionBadArg,       /**< Argument rejected before a frame was sent. */
  ePhovionSaveFailed,   /**< A Flash save response reported a nonzero status. */
  ePhovionWriteFailed,  /**< The local Stream did not accept the complete request. */
} ePhovionError_t;

/**
 * @enum ePhovionModel_t
 * @brief Recognition modes for setMode().
 */
typedef enum : uint8_t {
  eModeRgbd = 0,   /**< AI off. The UART returns no objects or image data. */
  eModePose = 1,   /**< Up to 10 people with 17 points each. */
  eModeHand = 2,   /**< Up to 2 hands with 21 points each. */
  eModeDetect = 3, /**< Up to 4 detection boxes with a center and a nearest point. */
} ePhovionModel_t;

/**
 * @enum ePhovionHandPoint_t
 * @brief HAND point indices. Each finger runs from its base to its tip.
 */
typedef enum : uint8_t {
  eHandWrist = 0,           /**< Wrist. */
  eHandThumbCMC = 1,        /**< Thumb base at the palm (CMC). */
  eHandThumbMCP = 2,        /**< Thumb knuckle (MCP). */
  eHandThumbIP = 3,         /**< Thumb joint near the tip (IP). */
  eHandThumbTip = 4,        /**< Thumb tip. */
  eHandIndexMCP = 5,        /**< Index finger knuckle (MCP). */
  eHandIndexPIP = 6,        /**< Index finger middle joint (PIP). */
  eHandIndexDIP = 7,        /**< Index finger joint near the tip (DIP). */
  eHandIndexTip = 8,        /**< Index fingertip. */
  eHandMiddleMCP = 9,       /**< Middle finger knuckle (MCP). */
  eHandMiddlePIP = 10,      /**< Middle finger middle joint (PIP). */
  eHandMiddleDIP = 11,      /**< Middle finger joint near the tip (DIP). */
  eHandMiddleTip = 12,      /**< Middle fingertip. */
  eHandRingMCP = 13,        /**< Ring finger knuckle (MCP). */
  eHandRingPIP = 14,        /**< Ring finger middle joint (PIP). */
  eHandRingDIP = 15,        /**< Ring finger joint near the tip (DIP). */
  eHandRingTip = 16,        /**< Ring fingertip. */
  eHandLittleMCP = 17,      /**< Little finger knuckle (MCP). */
  eHandLittlePIP = 18,      /**< Little finger middle joint (PIP). */
  eHandLittleDIP = 19,      /**< Little finger joint near the tip (DIP). */
  eHandLittleTip = 20,      /**< Little fingertip. */
} ePhovionHandPoint_t;

/**
 * @enum ePhovionPosePoint_t
 * @brief POSE point indices. Left and right refer to the person's own left and right.
 */
typedef enum : uint8_t {
  ePoseNose = 0,            /**< Nose. */
  ePoseLeftEye = 1,         /**< Left eye. */
  ePoseRightEye = 2,        /**< Right eye. */
  ePoseLeftEar = 3,         /**< Left ear. */
  ePoseRightEar = 4,        /**< Right ear. */
  ePoseLeftShoulder = 5,    /**< Left shoulder. */
  ePoseRightShoulder = 6,   /**< Right shoulder. */
  ePoseLeftElbow = 7,       /**< Left elbow. */
  ePoseRightElbow = 8,      /**< Right elbow. */
  ePoseLeftWrist = 9,       /**< Left wrist. */
  ePoseRightWrist = 10,     /**< Right wrist. */
  ePoseLeftHip = 11,        /**< Left hip. */
  ePoseRightHip = 12,       /**< Right hip. */
  ePoseLeftKnee = 13,       /**< Left knee. */
  ePoseRightKnee = 14,      /**< Right knee. */
  ePoseLeftAnkle = 15,      /**< Left ankle. */
  ePoseRightAnkle = 16,     /**< Right ankle. */
} ePhovionPosePoint_t;

/**
 * @enum ePhovionDetectPoint_t
 * @brief DETECT point indices. Check pointCount and PHOVION_FLAG_DETECT_TWO_POINTS before reading point 1.
 */
typedef enum : uint8_t {
  eDetectCenter = 0,        /**< Center of the bounding box. */
  eDetectNearest = 1,       /**< Nearest point in the box with support from neighboring depth samples. */
} ePhovionDetectPoint_t;

/**
 * @enum ePhovionTofMode_t
 * @brief ToF measurement profile, independent of the selected AI model.
 */
typedef enum : uint8_t {
  eTofAmbient = 0,    ///< Strong ambient light
  eTofPrecision = 1   ///< Indoor precision
} ePhovionTofMode_t;

/**
 * @enum ePhovionBaud_t
 * @brief Supported UART baud rates.
 */
typedef enum {
  eBaud9600 = 9600,     /**< 9600 bit/s. */
  eBaud19200 = 19200,   /**< 19200 bit/s. */
  eBaud38400 = 38400,   /**< 38400 bit/s. */
  eBaud57600 = 57600,   /**< 57600 bit/s. */
  eBaud115200 = 115200, /**< 115200 bit/s. The examples use this rate. */
  eBaud230400 = 230400, /**< 230400 bit/s. */
  eBaud460800 = 460800, /**< 460800 bit/s. */
  eBaud921600 = 921600, /**< 921600 bit/s. */
} ePhovionBaud_t;

/**
 * @enum ePhovionPointStatus_t
 * @brief Only ePointValid indicates a usable depth.
 */
typedef enum : uint8_t {
  ePointValid = 0,          /**< zMm is a usable RGB-axis distance. */
  ePointNoTimePair = 1,     /**< No ToF frame inside the time window. */
  ePointLowConfidence = 2,  /**< Low confidence or coordinates out of range. */
  ePointNoSupport = 3,      /**< Not enough valid ToF neighbors. */
  ePointDepthEdge = 4,      /**< Depth layer or border is inconsistent. */
  ePointNoProcessing = 5,   /**< ST depth processing is unavailable. */
  ePointInconsistent = 6,   /**< Body-segment depth check failed. */
} ePhovionPointStatus_t;

/**
 * @struct sPhovionPoint_t
 * @brief Image position, confidence and depth of one point.
 * @n Check status before using zMm. The point index depends on the recognition mode.
 */
typedef struct {
  uint16_t x;                  /**< Horizontal position, 0 (left) to 1000 (right). */
  uint16_t y;                  /**< Vertical position, 0 (top) to 1000 (bottom). */
  uint16_t zMm;                /**< Depth along the RGB camera axis in mm, valid only for ePointValid. */
  uint8_t confidence;          /**< Keypoint confidence, 0 to 100%. */
  ePhovionPointStatus_t status; /**< Depth validity. */
} sPhovionPoint_t;

/**
 * @struct sPhovionBaudInfo_t
 * @brief Current and startup baud rates in bit/s.
 */
typedef struct {
  uint32_t currentBps;  ///< Active UART rate in bits per second.
  uint32_t savedBps;    ///< Zero if no baud preference is stored.
} sPhovionBaudInfo_t;

/**
 * @struct sPhovionModelInfo_t
 * @brief Current and startup recognition modes.
 */
typedef struct {
  ePhovionModel_t active;  ///< Currently active model.
  uint8_t saved;           ///< Model number 0..3, or 0xFF if unset.
} sPhovionModelInfo_t;

/**
 * @struct sPhovionPointResult_t
 * @brief Single keypoint returned by readPoint().
 */
typedef struct {
  uint32_t generation;    ///< Inference generation shared by all points in this frame.
  uint32_t captureMs;     ///< RGB capture completion time in MCU milliseconds.
  ePhovionModel_t model;  ///< Model that produced this result.
  uint8_t flags;          ///< PHOVION_FLAG_* bits, including the stale indicator.
  uint8_t objectCount;    ///< Number of objects in this frame, up to 10.
  bool found;             ///< False for an empty frame or missing index.
  sPhovionPoint_t point;  ///< Check found first, then point.status for depth.
} sPhovionPointResult_t;

/**
 * @struct sPhovionObject_t
 * @brief One hand, person or detection box in the current frame.
 * @n The object index is local to this frame. Choose the point names that match result.model.
 * @n Use ePhovionHandPoint_t for HAND, ePhovionPosePoint_t for POSE and ePhovionDetectPoint_t for DETECT.
 */
typedef struct {
  uint16_t x1;          /**< Box left, 0..1000. */
  uint16_t y1;          /**< Box top, 0..1000. */
  uint16_t x2;          /**< Box right, 0..1000. */
  uint16_t y2;          /**< Box bottom, 0..1000. */
  uint16_t label;       /**< HAND: estimated side (0 left, 1 right). DETECT: category index. */
  uint8_t confidence;   /**< Object confidence, 0..100 percent. */
  uint8_t pointCount;   /**< Number of points in this object. Check before indexing points[]. */
  sPhovionPoint_t points[PHOVION_MAX_POINTS]; /**< Use a named index such as eHandIndexTip in HAND mode. */
} sPhovionObject_t;

/**
 * @struct sPhovionResult_t
 * @brief Latest recognition result. A change in generation indicates a new result.
 */
typedef struct {
  uint32_t sequence;      /**< RGB source frame number. */
  uint32_t captureMs;     /**< RGB completion time, MCU milliseconds. */
  uint32_t resultMs;      /**< AI result time, MCU milliseconds. */
  uint32_t tofSequence;   /**< Firmware ToF counter. Not the USB ToF sequence. */
  uint32_t tofMs;         /**< Matched ToF completion time, MCU milliseconds. */
  uint32_t generation;    /**< Result generation. The same value is not a new inference. */
  uint16_t inferenceMs;   /**< Inference time in milliseconds. */
  int16_t dtMs;           /**< ToF time minus RGB time, valid with PHOVION_FLAG_TIME_MATCH and dtMs != 32767. */
  ePhovionModel_t model;  /**< Recognition mode used for this frame. */
  uint8_t objectCount;    /**< Number of stored objects, from 0 through PHOVION_MAX_OBJECTS. */
  uint8_t flags;          /**< PHOVION_FLAG_* bits. Several may be set together. */
  uint8_t reserved;       /**< Device sends 0. */
  sPhovionObject_t objects[PHOVION_MAX_OBJECTS];
} sPhovionResult_t;

/**
 * @class DFRobot_Phovion
 * @brief Phovion 3D AI sensor (SEN0770).
 * @n Use 3.3 V UART signals. Cross TX and RX and connect the grounds.
 */
class DFRobot_Phovion {
public:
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

protected:
  static uint16_t updateCrc16(uint16_t crc, uint8_t byte);
  static uint16_t crc16(const uint8_t *data, size_t length);
  static uint16_t rd16(const uint8_t *data);
  static int16_t rdI16(const uint8_t *data);
  static uint32_t rd32(const uint8_t *data);
  static bool baudAllowed(uint32_t baud);
  bool sendFrame(uint8_t version, uint8_t cmd, const uint8_t *payload, uint8_t length);
  bool requestSetting(uint8_t cmd, uint8_t response, const uint8_t *value,
                      uint32_t timeoutMs = PHOVION_QUERY_TIMEOUT_MS);
  void drainInput(void);
  bool receiveBytes(uint16_t size, uint32_t start, uint32_t timeoutMs);
  struct PointSelector;
  int streamResult(uint16_t length, uint32_t start, uint32_t timeoutMs, PointSelector *selector);
  static bool validPoint(const uint8_t *point);
  static uint8_t confidencePercent(uint8_t raw);
  static void decodePoint(const uint8_t *point, sPhovionPoint_t *out);
  void dropByte(void);
  void consume(uint16_t payloadLen);
  bool waitFrame(uint8_t version, uint8_t cmd, uint32_t timeoutMs, PointSelector *selector = nullptr);
  int checkResult(uint8_t headerCount);
  void fillResult(sPhovionResult_t *out);
  bool verifyModel(uint8_t model);

private:
  Stream &_stream;
  uint8_t _buf[PHOVION_MAX_FRAME];
  uint16_t _len;
  ePhovionError_t _error;
  int32_t _deviceStatus;
};

#endif
