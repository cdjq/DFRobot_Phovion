/**
 * @file DFRobot_Phovion.h
 * @brief Host library for the Phovion Spatial Perception P2 data UART.
 * @details The caller opens the UART. begin() only clears the receive buffer.
 * @n read() requests and returns one result. The library does not enable pushed results.
 * @copyright Copyright (c) 2026 DFRobot Co.Ltd (http://www.dfrobot.com)
 * @license The MIT License (MIT)
 * @author [thdyyl](yuanlong.yu@dfrobot.com)
 * @version V1.1.0
 * @date 2026-12-24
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
#define PHOVION_RSP_SAVE_BAUD       0x85u  ///< Save status int32, then the saved baud uint32
#define PHOVION_RSP_BAUD_INFO       0x86u  ///< Two uint32 values, current then saved
#define PHOVION_RSP_RESULT          0x90u  ///< Latest recognition result
#define PHOVION_RSP_MODEL           0x92u  ///< Applied and saved model number, one byte
#define PHOVION_RSP_BOOT_MODEL      0x94u  ///< Active model byte, then saved model byte
#define PHOVION_RSP_ERROR           0xFFu  ///< Rejection, optionally with an int32 status
#define PHOVION_META_SIZE           32u    ///< Fixed result-info size inside a 0x90 payload
#define PHOVION_OBJECT_HEAD         12u    ///< Bytes in one object header
#define PHOVION_POINT_SIZE          8u     ///< Bytes in one keypoint
#define PHOVION_PROTO_MAX_OBJECTS   10u    ///< Largest object_count the device may send
#define PHOVION_PROTO_MAX_POINTS    21u    ///< Largest point_count the device may send
#define PHOVION_PROTO_MAX_PAYLOAD   (PHOVION_META_SIZE + PHOVION_PROTO_MAX_OBJECTS * (PHOVION_OBJECT_HEAD + PHOVION_PROTO_MAX_POINTS * PHOVION_POINT_SIZE))  ///< Largest payload the protocol may send
#ifndef PHOVION_MAX_OBJECTS
#define PHOVION_MAX_OBJECTS         2u     ///< Objects stored by this build; raise for 10-person pose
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
 * @brief UART model number. This is not the firmware-internal model id.
 */
typedef enum : uint8_t {
  eModelRgbd = 0,   /**< No AI model. The result stays empty: object_count 0, 40-byte frame. RGB and ToF are not sent on this port. */
  eModelPose = 1,   /**< Body, 17 COCO points, up to 10 people. */
  eModelHand = 2,   /**< Hand, 21 points, 0 to 2 hands in one RGB frame. */
  eModelDetect = 3, /**< Detection. New firmware sends 2 points per box. */
} ePhovionModel_t;

/**
 * @enum ePhovionBaud_t
 * @brief Baud rates the device accepts. The value is the rate written by setDeviceBaud().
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
 * @brief Point status is one value, not a bit mask. Non-zero means zMm is not a distance.
 */
typedef enum : uint8_t {
  ePointValid = 0,          /**< zMm is a usable RGB-axis distance. */
  ePointNoTimePair = 1,     /**< No ToF frame inside the time window. */
  ePointLowConfidence = 2,  /**< AI confidence below 128/255 or XY out of range. */
  ePointNoSupport = 3,      /**< Not enough valid ToF neighbors. */
  ePointDepthEdge = 4,      /**< Depth layer or border is inconsistent. */
  ePointNoProcessing = 5,   /**< ST depth processing is unavailable. */
  ePointInconsistent = 6,   /**< Body-segment depth check failed. */
} ePhovionPointStatus_t;

/**
 * @struct sPhovionPoint_t
 * @brief One keypoint. The index inside the object is the point id; the wire has no id byte.
 *        HAND: 0 wrist, then thumb, index, middle, ring, little from base to tip.
 *        POSE: COCO order, 0 is the nose. DETECT with FLAG_DETECT_TWO_POINTS: 0 box center, 1 nearest supported depth.
 *        Pixel on the full image is u = x * 480 / 1000, v = y * 360 / 1000. Do not scale XY as a UVC crop.
 */
typedef struct {
  uint16_t x;          /**< 0..1000 across the 480-wide source image. */
  uint16_t y;          /**< 0..1000 across the 360-high source image. */
  uint16_t zMm;        /**< RGB optical-axis depth in millimeters. Ignore it unless status is ePointValid. */
  uint8_t confidence;           /**< AI confidence, 0..255. Percent is value * 100 / 255. */
  ePhovionPointStatus_t status; /**< Point state. zMm is a distance only when this is ePointValid. */
} sPhovionPoint_t;

/** Binary P2 v1 response to 0x06. Rates are in bits per second. */
typedef struct {
  uint32_t currentBps;
  uint32_t savedBps;  ///< Zero if no baud preference is stored.
} sPhovionBaudInfo_t;

/** Binary P2 v2 response to 0x14. */
typedef struct {
  ePhovionModel_t active;
  uint8_t saved;  ///< Model number 0..3, or 0xFF if unset.
} sPhovionModelInfo_t;

/** One selected point from a validated result. No object array is allocated. */
typedef struct {
  uint32_t generation;
  uint32_t captureMs;
  ePhovionModel_t model;
  uint8_t flags;
  uint8_t objectCount;
  bool found;             ///< False for an empty frame or missing index.
  sPhovionPoint_t point;  ///< Check found first, then point.status for depth.
} sPhovionPointResult_t;

/**
 * @struct sPhovionObject_t
 * @brief One person, one hand, or one detection box. The list index is not a track id.
 */
typedef struct {
  uint16_t x1;          /**< Box left, 0..1000. */
  uint16_t y1;          /**< Box top, 0..1000. */
  uint16_t x2;          /**< Box right, 0..1000. */
  uint16_t y2;          /**< Box bottom, 0..1000. */
  uint16_t label;       /**< HAND: 0 left, 1 right, and it may be wrong. DETECT: class index. */
  uint8_t confidence;   /**< Object confidence, 0..255. */
  uint8_t pointCount;   /**< Following points. Do not assume 21. */
  sPhovionPoint_t points[PHOVION_MAX_POINTS];
} sPhovionObject_t;

/**
 * @struct sPhovionResult_t
 * @brief One 0x90 result. Compare generation to see a new inference. dtMs is valid only when flags bit0 is set and the value is not 32767.
 */
typedef struct {
  uint32_t sequence;      /**< RGB source frame number. */
  uint32_t captureMs;     /**< RGB completion time, MCU milliseconds. */
  uint32_t resultMs;      /**< AI result time, MCU milliseconds. */
  uint32_t tofSequence;   /**< Firmware ToF counter. Not the USB ToF sequence. */
  uint32_t tofMs;         /**< Matched ToF completion time, MCU milliseconds. */
  uint32_t generation;    /**< Result generation. The same value is not a new inference. */
  uint16_t inferenceMs;   /**< Inference time in milliseconds. */
  int16_t dtMs;           /**< ToF completion minus RGB completion. Signed. */
  ePhovionModel_t model;  /**< Model of this result, which can lag a setModel request. */
  uint8_t objectCount;    /**< Number of stored objects, from 0 through PHOVION_MAX_OBJECTS. */
  uint8_t flags;          /**< PHOVION_FLAG_* bits. Several may be set together. */
  uint8_t reserved;       /**< Device sends 0. */
  sPhovionObject_t objects[PHOVION_MAX_OBJECTS];
} sPhovionResult_t;

/**
 * @class DFRobot_Phovion
 * @brief Master of the Phovion Spatial Perception P2 data UART (SKU SEN0770). Open the Stream at the device baud before begin().
 *        The port is 8N1, no flow control. Example baud is fixed at 115200.
 *        Connect module P2 TX to host RX and module P2 RX to host TX. Use 3.3 V TTL and share ground.
 */
class DFRobot_Phovion {
public:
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

  /** Read the active and saved model without changing either one. */
  bool getModel(sPhovionModelInfo_t *info);

  /** Read both P2 rates over an already synchronized UART. */
  bool getDeviceBaud(sPhovionBaudInfo_t *info);

  /**
   * Request a binary AI result and keep just one zero-based object/point pair.
   * Works up to the wire limits even in a reduced-capacity build.
   * A valid frame with no matching point returns true with found=false.
   * A failed request leaves result unchanged.
   */
  bool readPoint(uint8_t objectIndex, uint8_t pointIndex, sPhovionPointResult_t *result,
                 uint32_t timeoutMs = PHOVION_QUERY_TIMEOUT_MS);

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
   * @return true when the requested model is active and saved. Requires compatible firmware.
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
   * @param timeoutMs Positive wait for the result. Default 2200 ms.
   * @return true when one legal 0x90 is stored in result.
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

private:
  Stream &_stream;
  uint8_t _buf[PHOVION_MAX_FRAME];
  uint16_t _len;
  ePhovionError_t _error;
  int32_t _deviceStatus;

  static uint16_t updateCrc16(uint16_t crc, uint8_t byte);
  static uint16_t crc16(const uint8_t *data, size_t length);
  static uint16_t rd16(const uint8_t *data);
  static int16_t rdI16(const uint8_t *data);
  static uint32_t rd32(const uint8_t *data);
  static bool baudAllowed(uint32_t baud);
  bool sendFrame(uint8_t version, uint8_t cmd, const uint8_t *payload, uint8_t length);
  void drainInput(void);
  bool receiveBytes(uint16_t size, uint32_t start, uint32_t timeoutMs);
  struct PointSelector;
  int streamResult(uint16_t length, uint32_t start, uint32_t timeoutMs, PointSelector *selector);
  static bool validPoint(const uint8_t *point);
  static void decodePoint(const uint8_t *point, sPhovionPoint_t *out);
  void dropByte(void);
  void consume(uint16_t payloadLen);
  bool waitFrame(uint8_t version, uint8_t cmd, uint32_t timeoutMs, PointSelector *selector = nullptr);
  int checkResult(uint8_t headerCount);
  void fillResult(sPhovionResult_t *out);
  bool verifyModel(uint8_t model);
};

#endif
