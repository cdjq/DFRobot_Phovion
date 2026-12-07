/**
 * @file DFRobot_Phovion.h
 * @brief Host library for the Phovion Spatial Perception P2 data UART.
 * @copyright Copyright (c) 2026 DFRobot Co.Ltd
 * @author [thdyyl](yuanlong.yu@dfrobot.com)
 * @date 2026-12-04
 */

#ifndef __DFROBOT_PHOVION_H
#define __DFROBOT_PHOVION_H  ///< Include guard

#include <Arduino.h>
#include <Stream.h>

#define PHOVION_HOST_SOF            0x5Au  ///< Host frame marker
#define PHOVION_DEV_SOF             0xA5u  ///< Device frame marker
#define PHOVION_VER_BAUD            0x01u  ///< Baud-rate command version
#define PHOVION_VER_AI              0x02u  ///< AI result command version
#define PHOVION_CMD_GET_BAUD        0x02u  ///< Query the baud rate the device is using
#define PHOVION_CMD_SET_BAUD        0x03u  ///< Ask the device to switch baud rate
#define PHOVION_CMD_CONFIRM_BAUD    0x04u  ///< Confirm the new baud rate after the host switches
#define PHOVION_CMD_GET_RESULT      0x10u  ///< Read the latest AI result
#define PHOVION_CMD_SET_INTERVAL    0x11u  ///< Set the minimum interval of pushed results
#define PHOVION_CMD_SET_MODEL       0x12u  ///< Request an AI model switch
#define PHOVION_RSP_BAUD            0x82u  ///< Current baud rate, uint32 little-endian
#define PHOVION_RSP_BAUD_SWITCH     0x83u  ///< Old baud then new baud, two uint32 values
#define PHOVION_RSP_RESULT          0x90u  ///< Latest recognition result
#define PHOVION_RSP_INTERVAL        0x91u  ///< Accepted report interval, uint16 little-endian
#define PHOVION_RSP_MODEL           0x92u  ///< Accepted model number, one byte
#define PHOVION_RSP_ERROR           0xFFu  ///< Command or argument rejected, empty payload
#define PHOVION_META_SIZE           32u    ///< Fixed result-info size inside a 0x90 payload
#define PHOVION_OBJECT_HEAD         12u    ///< Bytes in one object header
#define PHOVION_POINT_SIZE          8u     ///< Bytes in one keypoint
#define PHOVION_PROTO_MAX_OBJECTS   10u    ///< Largest object_count the device may send
#define PHOVION_PROTO_MAX_POINTS    21u    ///< Largest point_count the device may send
#define PHOVION_MAX_OBJECTS         2u     ///< Objects stored by this build; raise for 10-person pose
#define PHOVION_MAX_POINTS          21u    ///< Points stored per object by this build
#define PHOVION_MAX_REQUEST         8u     ///< Device drops a request payload longer than this
#define PHOVION_MAX_PAYLOAD         (PHOVION_META_SIZE + PHOVION_MAX_OBJECTS * (PHOVION_OBJECT_HEAD + PHOVION_MAX_POINTS * PHOVION_POINT_SIZE))  ///< Largest payload this build can hold
#define PHOVION_MAX_FRAME           (PHOVION_MAX_PAYLOAD + 8u)  ///< Largest full frame this build can hold
#define PHOVION_QUERY_TIMEOUT_MS    2200u  ///< Wait for a normal command reply
#define PHOVION_BAUD_CONFIRM_MS     300u   ///< Device rolls back if confirm is later than this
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
  ePhovionRejected,     /**< Device returned 0xFF. The payload has no detailed reason. */
  ePhovionOverflow,     /**< Frame is legal but larger than PHOVION_MAX_OBJECTS or PHOVION_MAX_POINTS. */
  ePhovionBadFrame,     /**< Length, reserved byte, model, or depth/status pair is illegal. */
  ePhovionBadArg,       /**< Argument rejected before a frame was sent. */
} ePhovionError_t;

/**
 * @enum ePhovionModel_t
 * @brief UART model number. This is not the firmware-internal model id.
 */
typedef enum {
  eModelRgbd = 0,   /**< RGB and ToF only. object_count stays 0. */
  eModelPose = 1,   /**< Body, 17 COCO points, up to 10 people. */
  eModelHand = 2,   /**< Hand, 21 points, 0 to 2 hands in one RGB frame. */
  eModelDetect = 3, /**< Detection. New firmware sends 2 points per box. */
} ePhovionModel_t;

/**
 * @enum ePhovionPointStatus_t
 * @brief Point status is one value, not a bit mask. Non-zero means zMm is not a distance.
 */
typedef enum {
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
  uint8_t confidence;  /**< AI confidence, 0..255. Percent is value * 100 / 255. */
  uint8_t status;      /**< ePhovionPointStatus_t. */
} sPhovionPoint_t;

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
  uint8_t model;          /**< ePhovionModel_t of this result, which can lag a setModel request. */
  uint8_t objectCount;    /**< 0..10, also copied into the stored objects that fit. */
  uint8_t flags;          /**< PHOVION_FLAG_* bits. Several may be set together. */
  uint8_t reserved;       /**< Device sends 0. */
  sPhovionObject_t objects[PHOVION_MAX_OBJECTS];
} sPhovionResult_t;

/**
 * @class DFRobot_Phovion
 * @brief Master of the Phovion Spatial Perception P2 data UART (SKU SEN0770). Open the Stream at the device baud before begin().
 *        The port is 8N1, no flow control. Example baud is fixed at 115200.
 *        Module TX is P2 PD15 and module RX is P2 PD14. VCC is 3.3 V only. Share ground.
 */
class DFRobot_Phovion {
public:
  /**
   * @n Does not open the serial port and does not change the baud rate.
   * @param stream UART already begun at the baud rate the camera is using.
   */
  DFRobot_Phovion(Stream &stream);

  /**
   * @n Clears the receive buffer only. It does not probe the camera and does not change either baud rate.
   * @return true. The port must already be open.
   */
  bool begin(void);

  /**
   * @n The 0x92 echo only means the switch request was accepted. Keep reading 0x90 until result.model matches.
   *    Frames in between may still belong to the previous model. A HAND label is an estimated left or right hand, not a track id.
   * @param model eModelRgbd, eModelPose, eModelHand, or eModelDetect.
   * @return true when the device echoes the same model byte.
   */
  bool setModel(uint8_t model);

  /**
   * @n intervalMs is the minimum gap between pushed 0x90 frames, not a guaranteed frame rate.
   *    Model time and the UART bandwidth still limit the rate. 0 stops the push. 20 to 65535 starts it. 1 to 19 is rejected locally.
   *    After a stop, one 0x90 already on the wire may arrive before 0x91.
   * @param intervalMs 0 or 20..65535.
   * @return true when the device echoes the same interval.
   */
  bool setReportInterval(uint16_t intervalMs);

  /**
   * @n Echoes the baud this port is already using. A reply can be parsed only when the host UART is at that same rate, so this does not discover an unknown rate. Change the rate with requestDeviceBaud().
   * @param baud Receives the uint32 rate from the 0x82 reply.
   * @return true when a 4-byte 0x82 reply arrives.
   */
  bool getDeviceBaud(uint32_t *baud);

  /**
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
   * @n Send this only after the host UART is already at the new rate. The wait is 300 ms, not the normal 2200 ms query timeout.
   * @param baud Receives the rate echoed by 0x82. May be null.
   * @return true when the device confirms the new rate.
   */
  bool confirmDeviceBaud(uint32_t *baud);

  /**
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
   * @n Does not transmit. Returns one 0x90 that is already in the buffer, or the latest 0x90 cached while a control command was waiting.
   *    Call it often while streaming. The receive buffer holds one frame of this build, not a queue of large pose frames.
   * @param result Filled when a new legal result is ready.
   * @return true when result was written.
   */
  bool poll(sPhovionResult_t *result);

  /**
   * @n OK after a successful call. TIMEOUT means no reply. CRC means a checksum failed first. REJECTED is an 0xFF ack with no detail code.
   *    OVERFLOW means the frame is legal on the wire but larger than this build. BAD_FRAME is a broken length or depth/status pair. BAD_ARG was rejected locally.
   * @return The most recent completed status.
   */
  ePhovionError_t lastError(void);

private:
  Stream &_stream;
  uint8_t _buf[PHOVION_MAX_FRAME];
  uint16_t _len;
  uint16_t _skip;
  ePhovionError_t _error;
  bool _sawCrc;
  bool _heldValid;
  sPhovionResult_t _held;

  static uint16_t crc16(const uint8_t *data, size_t length);
  static uint16_t rd16(const uint8_t *data);
  static int16_t rdI16(const uint8_t *data);
  static uint32_t rd32(const uint8_t *data);
  static bool baudAllowed(uint32_t baud);
  bool sendFrame(uint8_t version, uint8_t cmd, const uint8_t *payload, uint8_t length);
  void ingest(void);
  void dropByte(void);
  void consume(uint16_t payloadLen);
  int nextFrame(uint8_t *version, uint8_t *cmd, uint8_t *count, uint16_t *length);
  int checkResult(uint8_t headerCount);
  void fillResult(sPhovionResult_t *out);
  bool waitCommand(uint8_t version, uint8_t expectCmd, uint8_t *payload, uint8_t *payloadLen, uint8_t payloadMax, uint32_t timeoutMs);
  bool waitBaudReply(uint32_t timeoutMs, uint8_t *cmd, uint8_t *payload, uint8_t *payloadLen);
};

#endif
