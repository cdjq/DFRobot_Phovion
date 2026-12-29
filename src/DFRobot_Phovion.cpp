/**
 * @file DFRobot_Phovion.cpp
 * @brief UART communication with the Phovion 3D AI sensor.
 * @details Handles sensor settings and reads recognition results.
 * @copyright Copyright (c) 2026 DFRobot Co.Ltd (http://www.dfrobot.com)
 * @license The MIT License (MIT)
 * @author [thdyyl](yuanlong.yu@dfrobot.com)
 * @version V1.0.0
 * @date 2026-12-04
 * @url https://github.com/DFRobot/DFRobot_Phovion
 */

#include "DFRobot_Phovion.h"
#include <string.h>

DFRobot_Phovion::DFRobot_Phovion(Stream &stream)
  : _stream(stream), _len(0), _error(ePhovionOk), _deviceStatus(0) {
}

bool DFRobot_Phovion::begin(void) {
  sPhovionModelInfo_t info;
  return getMode(&info);
}

bool DFRobot_Phovion::setMode(ePhovionModel_t mode) {
  _deviceStatus = 0;
  const uint8_t code = (uint8_t)mode;
  if (code > eModeDetect) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_SET_MODEL, &code, 1) ||
      !waitFrame(PHOVION_VER_AI, PHOVION_RSP_MODEL, PHOVION_MODEL_SWITCH_MS)) {
    return false;
  }
  if (rd16(_buf + 4) != 1 || _buf[6] != code) {
    _error = ePhovionBadFrame;
    return false;
  }
  // Earlier firmware echoed 0x92 before switching and did not save the model.
  return verifyModel(code);
}

bool DFRobot_Phovion::getMode(sPhovionModelInfo_t *info) {
  _deviceStatus = 0;
  if (!info) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_GET_BOOT_MODEL, nullptr, 0) ||
      !waitFrame(PHOVION_VER_AI, PHOVION_RSP_BOOT_MODEL, PHOVION_QUERY_TIMEOUT_MS)) {
    return false;
  }
  if (rd16(_buf + 4) != 2 || _buf[6] > eModeDetect ||
      (_buf[7] > eModeDetect && _buf[7] != 0xFFu)) {
    _error = ePhovionBadFrame;
    return false;
  }
  info->active = (ePhovionModel_t)_buf[6];
  info->saved = _buf[7];
  return true;
}

bool DFRobot_Phovion::verifyModel(uint8_t model) {
  sPhovionModelInfo_t info;
  if (!getMode(&info)) return false;
  if (info.active != model || info.saved != model) {
    _error = ePhovionSaveFailed;
    return false;
  }
  return true;
}

bool DFRobot_Phovion::getBaud(sPhovionBaudInfo_t *info) {
  _deviceStatus = 0;
  if (!info) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!sendFrame(PHOVION_VER_BAUD, PHOVION_CMD_GET_BAUD_INFO, nullptr, 0) ||
      !waitFrame(PHOVION_VER_BAUD, PHOVION_RSP_BAUD_INFO, PHOVION_QUERY_TIMEOUT_MS)) {
    return false;
  }
  if (rd16(_buf + 4) != 8) {
    _error = ePhovionBadFrame;
    return false;
  }
  const uint32_t current = rd32(_buf + 6);
  const uint32_t saved = rd32(_buf + 10);
  if (!baudAllowed(current) || (saved && !baudAllowed(saved))) {
    _error = ePhovionBadFrame;
    return false;
  }
  info->currentBps = current;
  info->savedBps = saved;
  return true;
}

bool DFRobot_Phovion::getDetectLabelName(uint16_t label, char *name, size_t size) {
  _deviceStatus = 0;
  if (!name || size < 2u) {
    _error = ePhovionBadArg;
    return false;
  }
  const uint8_t request[] = {(uint8_t)label, (uint8_t)(label >> 8)};
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_GET_LABEL, request, sizeof(request)) ||
      !waitFrame(PHOVION_VER_AI, PHOVION_RSP_LABEL, PHOVION_QUERY_TIMEOUT_MS)) {
    return false;
  }
  const uint16_t length = rd16(_buf + 4);
  if (length < 3u || length > 2u + PHOVION_LABEL_SIZE - 1u || rd16(_buf + 6) != label) {
    _error = ePhovionBadFrame;
    return false;
  }
  const size_t chars = length - 2u;
  for (size_t i = 0; i < chars; ++i) {
    const uint8_t c = _buf[8 + i];
    if (!(('a' <= c && c <= 'z') || ('A' <= c && c <= 'Z') ||
          ('0' <= c && c <= '9') || c == ' ' || c == '_' || c == '-')) {
      _error = ePhovionBadFrame;
      return false;
    }
  }
  if (chars >= size) {
    _error = ePhovionOverflow;
    return false;
  }
  memcpy(name, _buf + 8, chars);
  name[chars] = '\0';
  return true;
}

bool DFRobot_Phovion::requestSetting(uint8_t cmd, uint8_t response, const uint8_t *value,
                                      uint32_t timeoutMs) {
  if (!sendFrame(PHOVION_VER_AI, cmd, value, value ? 1u : 0u) ||
      !waitFrame(PHOVION_VER_AI, response, timeoutMs)) {
    return false;
  }
  if (rd16(_buf + 4) != 1u || (value && _buf[6] != *value)) {
    _error = ePhovionBadFrame;
    return false;
  }
  return true;
}

bool DFRobot_Phovion::setDetectConfidence(uint8_t percent) {
  _deviceStatus = 0;
  if (percent < 5 || percent > 95) {
    _error = ePhovionBadArg;
    return false;
  }
  return requestSetting(PHOVION_CMD_SET_SCORE, PHOVION_RSP_SCORE_SET, &percent);
}

bool DFRobot_Phovion::getDetectConfidence(uint8_t *percent) {
  _deviceStatus = 0;
  if (!percent) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!requestSetting(PHOVION_CMD_GET_SCORE, PHOVION_RSP_SCORE, nullptr)) return false;
  if (_buf[6] < 5 || _buf[6] > 95) {
    _error = ePhovionBadFrame;
    return false;
  }
  *percent = _buf[6];
  return true;
}

bool DFRobot_Phovion::getTofMode(ePhovionTofMode_t *mode) {
  _deviceStatus = 0;
  if (!mode) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!requestSetting(PHOVION_CMD_GET_TOF_MODE, PHOVION_RSP_TOF_MODE, nullptr)) return false;
  if (_buf[6] != eTofPrecision && _buf[6] != eTofAmbient) {
    _error = ePhovionBadFrame;
    return false;
  }
  *mode = (ePhovionTofMode_t)_buf[6];
  return true;
}

bool DFRobot_Phovion::setTofMode(ePhovionTofMode_t mode) {
  _deviceStatus = 0;
  if (mode != eTofPrecision && mode != eTofAmbient) {
    _error = ePhovionBadArg;
    return false;
  }
  const uint8_t value = (uint8_t)mode;
  return requestSetting(PHOVION_CMD_SET_TOF_MODE, PHOVION_RSP_TOF_MODE_SET, &value, PHOVION_TOF_SWITCH_MS);
}

bool DFRobot_Phovion::setBaud(ePhovionBaud_t baud) {
  _deviceStatus = 0;
  const uint32_t rate = (uint32_t)baud;
  if (!baudAllowed(rate)) {
    _error = ePhovionBadArg;
    return false;
  }
  const uint8_t request[] = {
    (uint8_t)rate, (uint8_t)(rate >> 8), (uint8_t)(rate >> 16), (uint8_t)(rate >> 24)
  };
  if (!sendFrame(PHOVION_VER_BAUD, PHOVION_CMD_SAVE_BAUD, request, sizeof(request)) ||
      !waitFrame(PHOVION_VER_BAUD, PHOVION_RSP_SAVE_BAUD, PHOVION_BAUD_SAVE_MS)) {
    return false;
  }
  if (rd16(_buf + 4) != 8 || rd32(_buf + 10) != rate) {
    _error = ePhovionBadFrame;
    return false;
  }
  _deviceStatus = (int32_t)rd32(_buf + 6);
  if (_deviceStatus != 0) {
    _error = ePhovionSaveFailed;
    return false;
  }
  return true;
}

bool DFRobot_Phovion::getResult(sPhovionResult_t *result) {
  _deviceStatus = 0;
  if (result == nullptr) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_GET_RESULT, nullptr, 0) ||
      !waitFrame(PHOVION_VER_AI, PHOVION_RSP_RESULT, PHOVION_QUERY_TIMEOUT_MS)) {
    return false;
  }
  const int checked = checkResult(_buf[3]);
  if (checked <= 0) {
    _error = checked < 0 ? ePhovionOverflow : ePhovionBadFrame;
    return false;
  }
  fillResult(result);
  return true;
}

ePhovionError_t DFRobot_Phovion::lastError(void) {
  return _error;
}

int32_t DFRobot_Phovion::lastDeviceStatus(void) const {
  return _deviceStatus;
}

uint16_t DFRobot_Phovion::updateCrc16(uint16_t crc, uint8_t byte) {
  crc ^= (uint16_t)byte << 8;
  for (uint8_t bit = 0; bit < 8; ++bit) {
    crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
  }
  return crc;
}

uint16_t DFRobot_Phovion::crc16(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < length; ++i) {
    crc = updateCrc16(crc, data[i]);
  }
  return crc;
}

uint16_t DFRobot_Phovion::rd16(const uint8_t *data) {
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

int16_t DFRobot_Phovion::rdI16(const uint8_t *data) {
  return (int16_t)rd16(data);
}

uint32_t DFRobot_Phovion::rd32(const uint8_t *data) {
  return (uint32_t)data[0]
    | ((uint32_t)data[1] << 8)
    | ((uint32_t)data[2] << 16)
    | ((uint32_t)data[3] << 24);
}

bool DFRobot_Phovion::baudAllowed(uint32_t baud) {
  switch (baud) {
    case 9600:
    case 19200:
    case 38400:
    case 57600:
    case 115200:
    case 230400:
    case 460800:
    case 921600:
      return true;
    default:
      return false;
  }
}

bool DFRobot_Phovion::sendFrame(uint8_t version, uint8_t cmd, const uint8_t *payload, uint8_t length) {
  if (length > PHOVION_MAX_REQUEST) {
    _error = ePhovionBadArg;
    return false;
  }
  uint8_t frame[8 + PHOVION_MAX_REQUEST] = {PHOVION_HOST_SOF, version, cmd, 0, length, 0};
  if (length != 0) {
    memcpy(frame + 6, payload, length);
  }
  const uint16_t crc = crc16(frame, 6u + length);
  frame[6u + length] = (uint8_t)crc;
  frame[7u + length] = (uint8_t)(crc >> 8);

  // UART replies carry no request ID. Discard bytes already waiting before the new request.
  drainInput();
  if (_stream.write(frame, 8u + length) != 8u + length) {
    _error = ePhovionWriteFailed;
    return false;
  }
  return true;
}

void DFRobot_Phovion::drainInput(void) {
  _len = 0;
  const int pending = _stream.available();
  for (int i = 0; i < pending; ++i) {
    if (_stream.read() < 0) {
      break;
    }
  }
}

bool DFRobot_Phovion::receiveBytes(uint16_t size, uint32_t start, uint32_t timeoutMs) {
  while (_len < size && (uint32_t)(millis() - start) < timeoutMs) {
    const int byte = _stream.read();
    if (byte < 0) {
      delay(1);
      continue;
    }
    _buf[_len++] = (uint8_t)byte;
  }
  return _len >= size;
}

// Retain only the current field. Even a 10-person frame needs at most 32
// bytes of scratch here. The caller receives the result only after the CRC.
struct DFRobot_Phovion::PointSelector {
  const uint8_t wantedObject, wantedPoint;
  sPhovionPointResult_t result;
  uint8_t field[PHOVION_META_SIZE];
  uint8_t used, object, point, pointCount;
  bool malformed;
  enum Phase : uint8_t { Meta, Object, Point, Done } phase;

  PointSelector(uint8_t i, uint8_t j)
    : wantedObject(i), wantedPoint(j) { reset(); }

  void reset() {
    result = sPhovionPointResult_t();
    used = object = point = pointCount = 0;
    malformed = false;
    phase = Meta;
  }

  void nextObject() {
    phase = ++object == result.objectCount ? Done : Object;
  }

  void feed(uint8_t byte, uint8_t headerCount) {
    if (malformed || phase == Done) {
      malformed = true;
      return;
    }
    field[used++] = byte;
    if (phase == Meta) {
      if (used < PHOVION_META_SIZE) return;
      result.objectCount = field[29];
      malformed = field[28] > eModeDetect || field[31] != 0 ||
                  result.objectCount != headerCount || headerCount > PHOVION_PROTO_MAX_OBJECTS;
      result.model = (ePhovionModel_t)field[28];
      result.generation = rd32(field + 20);
      result.captureMs = rd32(field + 4);
      result.flags = field[30];
      phase = headerCount ? Object : Done;
    } else if (phase == Object) {
      if (used < PHOVION_OBJECT_HEAD) return;
      pointCount = field[11];
      point = 0;
      malformed = pointCount > PHOVION_PROTO_MAX_POINTS;
      if (pointCount) phase = Point;
      else nextObject();
    } else {
      if (used < PHOVION_POINT_SIZE) return;
      malformed = !validPoint(field);
      if (object == wantedObject && point == wantedPoint) {
        decodePoint(field, &result.point);
        result.found = true;
      }
      if (++point == pointCount) nextObject();
    }
    used = 0;
  }
};

bool DFRobot_Phovion::readPoint(uint8_t objectIndex, uint8_t pointIndex,
                                sPhovionPointResult_t *result) {
  _deviceStatus = 0;
  if (result == nullptr || objectIndex >= PHOVION_PROTO_MAX_OBJECTS ||
      pointIndex >= PHOVION_PROTO_MAX_POINTS) {
    _error = ePhovionBadArg;
    return false;
  }
  PointSelector selection(objectIndex, pointIndex);
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_GET_RESULT, nullptr, 0) ||
      !waitFrame(PHOVION_VER_AI, PHOVION_RSP_RESULT, PHOVION_QUERY_TIMEOUT_MS, &selection)) {
    return false;
  }
  *result = selection.result;
  return true;
}

bool DFRobot_Phovion::validPoint(const uint8_t *point) {
  return point[7] <= ePointInconsistent && ((point[7] == ePointValid) == (rd16(point + 4) != 0));
}

uint8_t DFRobot_Phovion::confidencePercent(uint8_t raw) {
  return (uint8_t)(((uint16_t)raw * 100u) / 255u);
}

void DFRobot_Phovion::decodePoint(const uint8_t *point, sPhovionPoint_t *out) {
  out->x = rd16(point);
  out->y = rd16(point + 2);
  out->zMm = rd16(point + 4);
  out->confidence = confidencePercent(point[6]);
  out->status = (ePhovionPointStatus_t)point[7];
}

int DFRobot_Phovion::streamResult(uint16_t length, uint32_t start, uint32_t timeoutMs,
                                  PointSelector *selector) {
  const uint16_t bodySize = length + 6u;
  uint16_t crc = 0xFFFFu;
  uint16_t receivedCrc = 0;
  // Feed the same CRC as a normal frame without allocating a second receive buffer.
  for (uint16_t i = 0; i < bodySize + 2u;) {
    if ((uint32_t)(millis() - start) >= timeoutMs) {
      return 0;
    }
    const int byte = (i < _len) ? _buf[i] : _stream.read();
    if (byte < 0) {
      delay(1);
      continue;
    }
    if (i < bodySize) {
      crc = updateCrc16(crc, (uint8_t)byte);
      if (selector && i >= 6u) selector->feed((uint8_t)byte, _buf[3]);
    } else {
      receivedCrc |= (uint16_t)byte << ((i - bodySize) * 8u);
    }
    ++i;
  }
  _len = 0;
  return crc == receivedCrc ? 1 : -1;
}

void DFRobot_Phovion::dropByte(void) {
  --_len;
  memmove(_buf, _buf + 1, _len);
}

void DFRobot_Phovion::consume(uint16_t payloadLen) {
  const uint16_t frameSize = payloadLen + 8u;
  _len -= frameSize;
  memmove(_buf, _buf + frameSize, _len);
}

bool DFRobot_Phovion::waitFrame(uint8_t version, uint8_t cmd, uint32_t timeoutMs,
                               PointSelector *selector) {
  const uint32_t start = millis();
  bool sawCrcError = false;
  while ((uint32_t)(millis() - start) < timeoutMs && receiveBytes(6, start, timeoutMs)) {
    const uint8_t gotVersion = _buf[1];
    const uint8_t gotCmd = _buf[2];
    const uint16_t length = rd16(_buf + 4);
    const bool resultFrame = gotVersion == PHOVION_VER_AI && gotCmd == PHOVION_RSP_RESULT;
    const bool labelFrame = gotVersion == PHOVION_VER_AI && gotCmd == PHOVION_RSP_LABEL;
    const uint16_t controlLimit = labelFrame ? 2u + PHOVION_LABEL_SIZE - 1u : PHOVION_MAX_REQUEST;
    if (_buf[0] != PHOVION_DEV_SOF ||
        (gotVersion != PHOVION_VER_BAUD && gotVersion != PHOVION_VER_AI) ||
        length > PHOVION_PROTO_MAX_PAYLOAD ||
        (!resultFrame && length > controlLimit)) {
      dropByte();
      continue;
    }

    if (length > PHOVION_MAX_PAYLOAD || (selector && resultFrame)) {
      const int status = streamResult(length, start, timeoutMs, selector);
      if (status == 0) break;
      if (status < 0) {
        sawCrcError = true;
        if (selector) selector->reset();
      } else if (gotVersion == version && gotCmd == cmd) {
        if (!selector) {
          _error = ePhovionOverflow;
          return false;
        }
        if (selector->malformed || selector->phase != PointSelector::Done) {
          _error = ePhovionBadFrame;
          return false;
        }
        _error = ePhovionOk;
        return true;
      }
      continue;
    }

    if (!receiveBytes(length + 8u, start, timeoutMs)) {
      break;
    }
    if (crc16(_buf, length + 6u) != rd16(_buf + 6u + length)) {
      sawCrcError = true;
      dropByte();
      continue;
    }

    if (gotVersion == version && gotCmd == PHOVION_RSP_ERROR) {
      if (_buf[3] != 0 || (length != 0 && length != 4)) {
        _error = ePhovionBadFrame;
        return false;
      }
      _deviceStatus = length == 4 ? (int32_t)rd32(_buf + 6) : 0;
      _error = ePhovionRejected;
      if (cmd == PHOVION_RSP_MODEL) {
        if (_deviceStatus >= -10 && _deviceStatus <= -2) {
          _error = ePhovionSaveFailed;
        } else if (_deviceStatus == -13) {
          _error = ePhovionTimeout;
        }
      }
      return false;
    }
    if (gotVersion == version && gotCmd == cmd) {
      if (!resultFrame && _buf[3] != 0) {
        _error = ePhovionBadFrame;
        return false;
      }
      _error = ePhovionOk;
      return true;
    }
    consume(length);
  }
  _error = sawCrcError ? ePhovionCrc : ePhovionTimeout;
  return false;
}

int DFRobot_Phovion::checkResult(uint8_t headerCount) {
  const uint8_t *payload = _buf + 6;
  uint16_t n = rd16(_buf + 4);
  if (n < PHOVION_META_SIZE) {
    return 0;
  }
  uint8_t model = payload[28];
  uint8_t objectCount = payload[29];
  uint8_t reserved = payload[31];
  if (model > eModeDetect || objectCount > PHOVION_PROTO_MAX_OBJECTS || objectCount != headerCount || reserved != 0) {
    return 0;
  }
  bool fits = objectCount <= PHOVION_MAX_OBJECTS;
  uint16_t offset = PHOVION_META_SIZE;
  for (uint8_t i = 0; i < objectCount; ++i) {
    if ((uint16_t)(offset + PHOVION_OBJECT_HEAD) > n) {
      return 0;
    }
    uint8_t points = payload[offset + 11];
    if (points > PHOVION_PROTO_MAX_POINTS) {
      return 0;
    }
    fits = fits && points <= PHOVION_MAX_POINTS;
    uint16_t bytes = (uint16_t)(PHOVION_OBJECT_HEAD + (uint16_t)points * PHOVION_POINT_SIZE);
    if ((uint16_t)(offset + bytes) > n) {
      return 0;
    }
    for (uint8_t k = 0; k < points; ++k) {
      const uint8_t *point = payload + offset + PHOVION_OBJECT_HEAD + (uint16_t)k * PHOVION_POINT_SIZE;
      if (!validPoint(point)) return 0;
    }
    offset = (uint16_t)(offset + bytes);
  }
  if (offset != n) {
    return 0;
  }
  return fits ? 1 : -1;
}

void DFRobot_Phovion::fillResult(sPhovionResult_t *out) {
  const uint8_t *payload = _buf + 6;
  memset(out, 0, sizeof(*out));
  out->sequence = rd32(payload);
  out->captureMs = rd32(payload + 4);
  out->resultMs = rd32(payload + 8);
  out->tofSequence = rd32(payload + 12);
  out->tofMs = rd32(payload + 16);
  out->generation = rd32(payload + 20);
  out->inferenceMs = rd16(payload + 24);
  out->dtMs = rdI16(payload + 26);
  out->model = (ePhovionModel_t)payload[28];
  out->objectCount = payload[29];
  out->flags = payload[30];
  out->reserved = payload[31];
  uint16_t offset = PHOVION_META_SIZE;
  for (uint8_t i = 0; i < out->objectCount; ++i) {
    sPhovionObject_t *object = &out->objects[i];
    object->x1 = rd16(payload + offset);
    object->y1 = rd16(payload + offset + 2);
    object->x2 = rd16(payload + offset + 4);
    object->y2 = rd16(payload + offset + 6);
    object->label = rd16(payload + offset + 8);
    object->confidence = confidencePercent(payload[offset + 10]);
    object->pointCount = payload[offset + 11];
    for (uint8_t k = 0; k < object->pointCount; ++k) {
      const uint8_t *point = payload + offset + PHOVION_OBJECT_HEAD + (uint16_t)k * PHOVION_POINT_SIZE;
      decodePoint(point, &object->points[k]);
    }
    offset = (uint16_t)(offset + PHOVION_OBJECT_HEAD + (uint16_t)object->pointCount * PHOVION_POINT_SIZE);
  }
}
