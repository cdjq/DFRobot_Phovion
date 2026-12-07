/**
 * @file DFRobot_Phovion.cpp
 * @brief Phovion P2 UART master. Frames are parsed field by field, never cast onto a struct.
 * @copyright Copyright (c) 2026 DFRobot Co.Ltd
 * @author [thdyyl](yuanlong.yu@dfrobot.com)
 * @date 2026-12-04
 */

#include "DFRobot_Phovion.h"
#include <string.h>

DFRobot_Phovion::DFRobot_Phovion(Stream &stream)
  : _stream(stream),
    _len(0),
    _skip(0),
    _error(ePhovionOk),
    _sawCrc(false),
    _heldValid(false) {
  memset(_buf, 0, sizeof(_buf));
  memset(&_held, 0, sizeof(_held));
}

bool DFRobot_Phovion::begin(void) {
  _len = 0;
  _skip = 0;
  _heldValid = false;
  _sawCrc = false;
  while (_stream.available() > 0) {
    (void)_stream.read();
  }
  _error = ePhovionOk;
  return true;
}

bool DFRobot_Phovion::setModel(uint8_t model) {
  if (model > eModelDetect) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_SET_MODEL, &model, 1)) {
    return false;
  }
  uint8_t payload[PHOVION_MAX_REQUEST];
  uint8_t length = 0;
  if (!waitCommand(PHOVION_VER_AI, PHOVION_RSP_MODEL, payload, &length, sizeof(payload), PHOVION_QUERY_TIMEOUT_MS)) {
    return false;
  }
  if (length != 1 || payload[0] != model) {
    _error = ePhovionBadFrame;
    return false;
  }
  _error = ePhovionOk;
  return true;
}

bool DFRobot_Phovion::setReportInterval(uint16_t intervalMs) {
  if (intervalMs != 0 && intervalMs < 20) {
    _error = ePhovionBadArg;
    return false;
  }
  uint8_t payloadIn[2];
  payloadIn[0] = (uint8_t)intervalMs;
  payloadIn[1] = (uint8_t)(intervalMs >> 8);
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_SET_INTERVAL, payloadIn, sizeof(payloadIn))) {
    return false;
  }
  uint8_t payload[PHOVION_MAX_REQUEST];
  uint8_t length = 0;
  if (!waitCommand(PHOVION_VER_AI, PHOVION_RSP_INTERVAL, payload, &length, sizeof(payload), PHOVION_QUERY_TIMEOUT_MS)) {
    return false;
  }
  if (length != 2 || payload[0] != payloadIn[0] || payload[1] != payloadIn[1]) {
    _error = ePhovionBadFrame;
    return false;
  }
  _error = ePhovionOk;
  return true;
}

bool DFRobot_Phovion::getDeviceBaud(uint32_t *baud) {
  if (baud == nullptr) {
    _error = ePhovionBadArg;
    return false;
  }
  if (!sendFrame(PHOVION_VER_BAUD, PHOVION_CMD_GET_BAUD, nullptr, 0)) {
    return false;
  }
  uint8_t payload[PHOVION_MAX_REQUEST];
  uint8_t length = 0;
  if (!waitCommand(PHOVION_VER_BAUD, PHOVION_RSP_BAUD, payload, &length, sizeof(payload), PHOVION_QUERY_TIMEOUT_MS)) {
    return false;
  }
  if (length != 4) {
    _error = ePhovionBadFrame;
    return false;
  }
  *baud = rd32(payload);
  _error = ePhovionOk;
  return true;
}

bool DFRobot_Phovion::requestDeviceBaud(uint32_t baud, uint32_t *previousBaud) {
  if (!baudAllowed(baud)) {
    _error = ePhovionBadArg;
    return false;
  }
  uint8_t payloadIn[4];
  payloadIn[0] = (uint8_t)baud;
  payloadIn[1] = (uint8_t)(baud >> 8);
  payloadIn[2] = (uint8_t)(baud >> 16);
  payloadIn[3] = (uint8_t)(baud >> 24);
  if (!sendFrame(PHOVION_VER_BAUD, PHOVION_CMD_SET_BAUD, payloadIn, sizeof(payloadIn))) {
    return false;
  }
  _stream.flush();
  uint8_t cmd = 0;
  uint8_t payload[PHOVION_MAX_REQUEST];
  uint8_t length = 0;
  if (!waitBaudReply(PHOVION_QUERY_TIMEOUT_MS, &cmd, payload, &length)) {
    return false;
  }
  if (cmd == PHOVION_RSP_BAUD) {
    if (length != 4) {
      _error = ePhovionBadFrame;
      return false;
    }
    if (previousBaud != nullptr) {
      *previousBaud = rd32(payload);
    }
    _error = ePhovionOk;
    return true;
  }
  if (cmd == PHOVION_RSP_BAUD_SWITCH) {
    if (length != 8 || rd32(payload + 4) != baud) {
      _error = ePhovionBadFrame;
      return false;
    }
    if (previousBaud != nullptr) {
      *previousBaud = rd32(payload);
    }
    _error = ePhovionOk;
    return true;
  }
  _error = ePhovionBadFrame;
  return false;
}

bool DFRobot_Phovion::confirmDeviceBaud(uint32_t *baud) {
  if (!sendFrame(PHOVION_VER_BAUD, PHOVION_CMD_CONFIRM_BAUD, nullptr, 0)) {
    return false;
  }
  uint8_t payload[PHOVION_MAX_REQUEST];
  uint8_t length = 0;
  if (!waitCommand(PHOVION_VER_BAUD, PHOVION_RSP_BAUD, payload, &length, sizeof(payload), PHOVION_BAUD_CONFIRM_MS)) {
    return false;
  }
  if (length != 4) {
    _error = ePhovionBadFrame;
    return false;
  }
  if (baud != nullptr) {
    *baud = rd32(payload);
  }
  _error = ePhovionOk;
  return true;
}

bool DFRobot_Phovion::read(sPhovionResult_t *result, uint32_t timeoutMs) {
  if (result == nullptr) {
    _error = ePhovionBadArg;
    return false;
  }
  _heldValid = false;
  if (!sendFrame(PHOVION_VER_AI, PHOVION_CMD_GET_RESULT, nullptr, 0)) {
    return false;
  }
  uint32_t start = millis();
  _sawCrc = false;
  while ((uint32_t)(millis() - start) < timeoutMs) {
    ingest();
    uint8_t version = 0;
    uint8_t cmd = 0;
    uint8_t count = 0;
    uint16_t length = 0;
    int got = nextFrame(&version, &cmd, &count, &length);
    if (got == 0) {
      delay(1);
      continue;
    }
    if (got < 0) {
      _error = ePhovionOverflow;
      return false;
    }
    if (version == PHOVION_VER_AI && cmd == PHOVION_RSP_ERROR) {
      consume(length);
      _error = ePhovionRejected;
      return false;
    }
    if (version == PHOVION_VER_AI && cmd == PHOVION_RSP_RESULT) {
      int checked = checkResult(count);
      if (checked > 0) {
        fillResult(result);
        consume(length);
        _error = ePhovionOk;
        return true;
      }
      consume(length);
      _error = checked < 0 ? ePhovionOverflow : ePhovionBadFrame;
      return false;
    }
    consume(length);
  }
  _error = _sawCrc ? ePhovionCrc : ePhovionTimeout;
  return false;
}

bool DFRobot_Phovion::poll(sPhovionResult_t *result) {
  if (result == nullptr) {
    _error = ePhovionBadArg;
    return false;
  }
  if (_heldValid) {
    *result = _held;
    _heldValid = false;
    _error = ePhovionOk;
    return true;
  }
  ingest();
  bool overflowed = false;
  while (true) {
    uint8_t version = 0;
    uint8_t cmd = 0;
    uint8_t count = 0;
    uint16_t length = 0;
    int got = nextFrame(&version, &cmd, &count, &length);
    if (got == 0) {
      break;
    }
    if (got < 0) {
      overflowed = true;
      continue;
    }
    if (version == PHOVION_VER_AI && cmd == PHOVION_RSP_RESULT) {
      int checked = checkResult(count);
      if (checked > 0) {
        fillResult(result);
        consume(length);
        _error = ePhovionOk;
        return true;
      }
      consume(length);
      _error = checked < 0 ? ePhovionOverflow : ePhovionBadFrame;
      return false;
    }
    consume(length);
  }
  if (overflowed) {
    _error = ePhovionOverflow;
  }
  return false;
}

ePhovionError_t DFRobot_Phovion::lastError(void) {
  return _error;
}

uint16_t DFRobot_Phovion::crc16(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < length; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000u) != 0) {
        crc = (uint16_t)((crc << 1) ^ 0x1021u);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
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
  uint8_t body[6 + PHOVION_MAX_REQUEST];
  body[0] = PHOVION_HOST_SOF;
  body[1] = version;
  body[2] = cmd;
  body[3] = 0;
  body[4] = length;
  body[5] = 0;
  for (uint8_t i = 0; i < length; ++i) {
    body[6 + i] = payload[i];
  }
  uint16_t crc = crc16(body, (size_t)(6 + length));
  (void)_stream.write(body, (size_t)(6 + length));
  uint8_t tail[2];
  tail[0] = (uint8_t)crc;
  tail[1] = (uint8_t)(crc >> 8);
  (void)_stream.write(tail, sizeof(tail));
  return true;
}

void DFRobot_Phovion::ingest(void) {
  while (_stream.available() > 0) {
    int value = _stream.read();
    if (value < 0) {
      return;
    }
    if (_skip > 0) {
      _skip--;
      continue;
    }
    if (_len >= PHOVION_MAX_FRAME) {
      dropByte();
    }
    _buf[_len++] = (uint8_t)value;
  }
}

void DFRobot_Phovion::dropByte(void) {
  if (_len == 0) {
    return;
  }
  memmove(_buf, _buf + 1, _len - 1);
  _len--;
}

void DFRobot_Phovion::consume(uint16_t payloadLen) {
  uint16_t frame = (uint16_t)(payloadLen + 8u);
  if (frame > _len) {
    _len = 0;
    return;
  }
  uint16_t rest = (uint16_t)(_len - frame);
  if (rest > 0) {
    memmove(_buf, _buf + frame, rest);
  }
  _len = rest;
}

int DFRobot_Phovion::nextFrame(uint8_t *version, uint8_t *cmd, uint8_t *count, uint16_t *length) {
  while (_len >= 6) {
    if (_buf[0] != PHOVION_DEV_SOF || (_buf[1] != PHOVION_VER_BAUD && _buf[1] != PHOVION_VER_AI)) {
      dropByte();
      continue;
    }
    uint16_t n = rd16(_buf + 4);
    if (n > 2040) {
      dropByte();
      continue;
    }
    if (n > PHOVION_MAX_PAYLOAD) {
      dropByte();
      continue;
    }
    if (_len < (uint16_t)(n + 8u)) {
      return 0;
    }
    if (crc16(_buf, (size_t)(n + 6u)) != rd16(_buf + 6 + n)) {
      _sawCrc = true;
      dropByte();
      continue;
    }
    *version = _buf[1];
    *cmd = _buf[2];
    *count = _buf[3];
    *length = n;
    return 1;
  }
  return 0;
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
  if (model > eModelDetect || objectCount > PHOVION_PROTO_MAX_OBJECTS || objectCount != headerCount || reserved != 0) {
    return 0;
  }
  if (objectCount > PHOVION_MAX_OBJECTS) {
    return -1;
  }
  uint16_t offset = PHOVION_META_SIZE;
  for (uint8_t i = 0; i < objectCount; ++i) {
    if ((uint16_t)(offset + PHOVION_OBJECT_HEAD) > n) {
      return 0;
    }
    uint8_t points = payload[offset + 11];
    if (points > PHOVION_PROTO_MAX_POINTS) {
      return 0;
    }
    if (points > PHOVION_MAX_POINTS) {
      return -1;
    }
    uint16_t bytes = (uint16_t)(PHOVION_OBJECT_HEAD + (uint16_t)points * PHOVION_POINT_SIZE);
    if ((uint16_t)(offset + bytes) > n) {
      return 0;
    }
    for (uint8_t k = 0; k < points; ++k) {
      const uint8_t *point = payload + offset + PHOVION_OBJECT_HEAD + (uint16_t)k * PHOVION_POINT_SIZE;
      uint16_t zMm = rd16(point + 4);
      uint8_t status = point[7];
      if (status > ePointInconsistent) {
        return 0;
      }
      if ((status == ePointValid && zMm == 0) || (status != ePointValid && zMm != 0)) {
        return 0;
      }
    }
    offset = (uint16_t)(offset + bytes);
  }
  if (offset != n) {
    return 0;
  }
  return 1;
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
  out->model = payload[28];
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
    object->confidence = payload[offset + 10];
    object->pointCount = payload[offset + 11];
    for (uint8_t k = 0; k < object->pointCount; ++k) {
      const uint8_t *point = payload + offset + PHOVION_OBJECT_HEAD + (uint16_t)k * PHOVION_POINT_SIZE;
      object->points[k].x = rd16(point);
      object->points[k].y = rd16(point + 2);
      object->points[k].zMm = rd16(point + 4);
      object->points[k].confidence = point[6];
      object->points[k].status = point[7];
    }
    offset = (uint16_t)(offset + PHOVION_OBJECT_HEAD + (uint16_t)object->pointCount * PHOVION_POINT_SIZE);
  }
}

bool DFRobot_Phovion::waitCommand(uint8_t version, uint8_t expectCmd, uint8_t *payload, uint8_t *payloadLen, uint8_t payloadMax, uint32_t timeoutMs) {
  uint32_t start = millis();
  _sawCrc = false;
  while ((uint32_t)(millis() - start) < timeoutMs) {
    ingest();
    uint8_t gotVersion = 0;
    uint8_t cmd = 0;
    uint8_t count = 0;
    uint16_t length = 0;
    int got = nextFrame(&gotVersion, &cmd, &count, &length);
    if (got == 0) {
      delay(1);
      continue;
    }
    if (got < 0) {
      continue;
    }
    if (gotVersion == PHOVION_VER_AI && cmd == PHOVION_RSP_RESULT) {
      if (checkResult(count) > 0) {
        fillResult(&_held);
        _heldValid = true;
      }
      consume(length);
      continue;
    }
    if (gotVersion == version && cmd == PHOVION_RSP_ERROR) {
      consume(length);
      _error = ePhovionRejected;
      return false;
    }
    if (gotVersion == version && cmd == expectCmd) {
      if (length > payloadMax) {
        consume(length);
        _error = ePhovionBadFrame;
        return false;
      }
      if (payload != nullptr && payloadLen != nullptr) {
        memcpy(payload, _buf + 6, length);
        *payloadLen = (uint8_t)length;
      }
      consume(length);
      return true;
    }
    consume(length);
  }
  _error = _sawCrc ? ePhovionCrc : ePhovionTimeout;
  return false;
}

bool DFRobot_Phovion::waitBaudReply(uint32_t timeoutMs, uint8_t *cmd, uint8_t *payload, uint8_t *payloadLen) {
  uint32_t start = millis();
  _sawCrc = false;
  while ((uint32_t)(millis() - start) < timeoutMs) {
    ingest();
    uint8_t version = 0;
    uint8_t gotCmd = 0;
    uint8_t count = 0;
    uint16_t length = 0;
    int got = nextFrame(&version, &gotCmd, &count, &length);
    if (got == 0) {
      delay(1);
      continue;
    }
    if (got < 0) {
      continue;
    }
    if (version == PHOVION_VER_AI && gotCmd == PHOVION_RSP_RESULT) {
      if (checkResult(count) > 0) {
        fillResult(&_held);
        _heldValid = true;
      }
      consume(length);
      continue;
    }
    if (version == PHOVION_VER_BAUD && gotCmd == PHOVION_RSP_ERROR) {
      consume(length);
      _error = ePhovionRejected;
      return false;
    }
    if (version == PHOVION_VER_BAUD && (gotCmd == PHOVION_RSP_BAUD || gotCmd == PHOVION_RSP_BAUD_SWITCH)) {
      if (length > PHOVION_MAX_REQUEST) {
        consume(length);
        _error = ePhovionBadFrame;
        return false;
      }
      memcpy(payload, _buf + 6, length);
      *payloadLen = (uint8_t)length;
      *cmd = gotCmd;
      consume(length);
      return true;
    }
    consume(length);
  }
  _error = _sawCrc ? ePhovionCrc : ePhovionTimeout;
  return false;
}
