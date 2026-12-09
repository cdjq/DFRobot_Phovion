#include "DFRobot_Phovion.h"
#include <cassert>
#include <deque>
#include <iostream>
#include <vector>

using Bytes = std::vector<uint8_t>;

static uint32_t tick;
uint32_t millis() { return tick; }
void delay(unsigned long ms) { tick += ms; }

static uint16_t wireCrc(const Bytes &data) {
  uint16_t crc = 0xffff;
  for (const auto byte : data) {
    crc ^= static_cast<uint16_t>(byte) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
  }
  return crc;
}

static Bytes reply(uint8_t command, const Bytes &payload, uint8_t count = 0,
                   uint8_t version = PHOVION_VER_AI) {
  Bytes frame = {PHOVION_DEV_SOF, version, command, count,
                 static_cast<uint8_t>(payload.size()), static_cast<uint8_t>(payload.size() >> 8)};
  frame.insert(frame.end(), payload.begin(), payload.end());
  const uint16_t crc = wireCrc(frame);
  frame.push_back(static_cast<uint8_t>(crc));
  frame.push_back(static_cast<uint8_t>(crc >> 8));
  return frame;
}

static Bytes result(uint8_t sequence, uint8_t count, uint8_t points) {
  Bytes payload(PHOVION_META_SIZE, 0);
  payload[0] = sequence;
  payload[28] = (count > 2) ? eModelPose : eModelHand;
  payload[29] = count;
  for (uint8_t i = 0; i < count; ++i) {
    Bytes object(PHOVION_OBJECT_HEAD + points * PHOVION_POINT_SIZE, 0);
    object[11] = points;
    for (uint8_t k = 0; k < points; ++k) {
      object[PHOVION_OBJECT_HEAD + k * PHOVION_POINT_SIZE + 4] = 1;
    }
    payload.insert(payload.end(), object.begin(), object.end());
  }
  return reply(PHOVION_RSP_RESULT, payload, count);
}

class FakeStream final : public Stream {
public:
  std::deque<Bytes> responses;
  std::deque<uint8_t> incoming;
  std::vector<Bytes> requests;
  bool shortWrite = false;
  bool continuousInput = false;
  unsigned readCount = 0;

  int available() override { return continuousInput ? 6 : static_cast<int>(incoming.size()); }

  int read() override {
    ++readCount;
    if (continuousInput) return 0x41;
    if (incoming.empty()) return -1;
    const int byte = incoming.front();
    incoming.pop_front();
    return byte;
  }

  size_t write(const uint8_t *data, size_t size) override {
    requests.emplace_back(data, data + size);
    if (shortWrite) return size - 1;
    const Bytes body(data, data + size - 2);
    assert(data[0] == PHOVION_HOST_SOF);
    assert(wireCrc(body) == (data[size - 2] | (static_cast<uint16_t>(data[size - 1]) << 8)));
    if (!responses.empty()) {
      incoming.insert(incoming.end(), responses.front().begin(), responses.front().end());
      responses.pop_front();
    }
    return size;
  }
};

static void readBackloggedFrames() {
  FakeStream stream;
  DFRobot_Phovion library(stream);
  auto bytes = result(10, 2, 21);
  const auto next = result(11, 2, 21);
  bytes.insert(bytes.end(), next.begin(), next.end());
  stream.responses.push_back(bytes);
  sPhovionResult_t frame{};
  assert(library.read(&frame, 10));
  assert(frame.sequence == 10 && frame.objectCount == 2);
  assert(frame.objects[1].points[20].zMm == 1);
  stream.responses.push_back(result(12, 0, 0));
  assert(library.read(&frame, 10) && frame.sequence == 12 && frame.objectCount == 0);
}

static void recoverFromOversizedFrames() {
  FakeStream stream;
  DFRobot_Phovion library(stream);
  auto oversized = result(20, 10, 21);
  sPhovionResult_t frame{};
  frame.sequence = 123;
  stream.responses.push_back(oversized);
  assert(!library.read(&frame, 10) && library.lastError() == ePhovionOverflow);
  assert(frame.sequence == 123);
  oversized.back() ^= 1;
  const auto good = result(21, 1, 1);
  oversized.insert(oversized.end(), good.begin(), good.end());
  stream.responses.push_back(oversized);
  assert(library.read(&frame, 10) && frame.sequence == 21);
  oversized.resize(55);
  stream.responses.push_back(oversized);
  assert(!library.read(&frame, 10) && library.lastError() == ePhovionTimeout);
  stream.responses.push_back(good);
  assert(library.read(&frame, 10));
}

static void classifyFramesAndWriteFailures() {
  FakeStream stream;
  DFRobot_Phovion library(stream);
  sPhovionResult_t frame{};
  stream.responses.push_back(result(1, 3, 2));
  assert(!library.read(&frame, 10) && library.lastError() == ePhovionOverflow);
  Bytes missingObjects(PHOVION_META_SIZE, 0);
  missingObjects[29] = 3;
  stream.responses.push_back(reply(PHOVION_RSP_RESULT, missingObjects, 3));
  assert(!library.read(&frame, 10) && library.lastError() == ePhovionBadFrame);
  auto invalid = result(2, 1, 2);
  invalid.back() ^= 1;
  stream.responses.push_back(invalid);
  assert(!library.read(&frame, 10) && library.lastError() == ePhovionCrc);
  stream.shortWrite = true;
  assert(!library.read(&frame, 10) && library.lastError() == ePhovionWriteFailed);
  assert(!library.read(&frame, 0) && library.lastError() == ePhovionBadArg);
}

static void verifyConfigurationAndStatus() {
  FakeStream stream;
  DFRobot_Phovion library(stream);
  auto data = result(3, 10, 21);
  auto ack = reply(PHOVION_RSP_MODEL, {eModelHand});
  data.insert(data.end(), ack.begin(), ack.end());
  stream.responses.push_back(data);
  stream.responses.push_back(reply(PHOVION_RSP_BOOT_MODEL, {eModelHand, eModelHand}));
  assert(library.setModel(eModelHand));
  assert(stream.requests.size() == 2);
  assert(stream.requests[0][2] == PHOVION_CMD_SET_MODEL && stream.requests[1][2] == PHOVION_CMD_GET_BOOT_MODEL);

  stream.responses.push_back(ack);
  stream.responses.push_back(reply(PHOVION_RSP_BOOT_MODEL, {eModelHand, 0xff}));
  assert(!library.setModel(eModelHand) && library.lastError() == ePhovionSaveFailed);

  stream.responses.push_back(reply(PHOVION_RSP_ERROR, {0xf4, 0xff, 0xff, 0xff}));
  assert(!library.setModel(eModelHand) && library.lastError() == ePhovionRejected);
  assert(library.lastDeviceStatus() == -12);
  stream.responses.push_back(reply(PHOVION_RSP_ERROR, {0xf3, 0xff, 0xff, 0xff}));
  assert(!library.setModel(eModelHand) && library.lastError() == ePhovionTimeout);
  assert(library.lastDeviceStatus() == -13);

  stream.responses.push_back(reply(PHOVION_RSP_SAVE_BAUD, {0xfa, 0xff, 0xff, 0xff, 0, 0x84, 3, 0},
                                   0, PHOVION_VER_BAUD));
  assert(!library.setDeviceBaud(eBaud230400) && library.lastError() == ePhovionSaveFailed);
  assert(library.lastDeviceStatus() == -6);
  stream.responses.push_back(reply(PHOVION_RSP_SAVE_BAUD, {0, 0, 0, 0, 0, 0x84, 3, 0},
                                   0, PHOVION_VER_BAUD));
  assert(library.setDeviceBaud(eBaud230400) && library.lastDeviceStatus() == 0);
}

static void boundStartupDrainAndTimeout() {
  FakeStream stream;
  DFRobot_Phovion library(stream);
  stream.continuousInput = true;
  assert(library.begin() && stream.readCount == 6 && stream.requests.empty());
  stream.continuousInput = false;
  tick = UINT32_MAX - 3;
  sPhovionResult_t frame{};
  assert(!library.read(&frame, 10) && library.lastError() == ePhovionTimeout);
  assert(tick == 6);
}

static void readTenPersonFrame() {
  FakeStream stream;
  DFRobot_Phovion library(stream);
  stream.responses.push_back(result(55, 10, 17));
  sPhovionResult_t frame{};
  assert(library.read(&frame, 10));
  assert(frame.sequence == 55 && frame.objectCount == 10 && frame.model == eModelPose);
  assert(frame.objects[9].points[16].zMm == 1);
}

int main() {
  readBackloggedFrames();
  if (PHOVION_MAX_OBJECTS == 2) {
    recoverFromOversizedFrames();
    classifyFramesAndWriteFailures();
  }
  if (PHOVION_MAX_OBJECTS == 10) {
    readTenPersonFrame();
  }
  verifyConfigurationAndStatus();
  boundStartupDrainAndTimeout();
  std::cout << "Phovion transport regressions passed\n";
}
