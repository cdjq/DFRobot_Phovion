# DFRobot_Phovion

[English](./README.md)

Phovion Spatial Perception（SKU SEN0770）**P2 数据串口** 的 Arduino 主机库。用来选择手部、人体姿态或目标检测，并读取关键点的 RGB 轴向深度。不打开 USB CDC、日志串口和视频流。示例波特率固定 115200，不能在示例里修改。

接口是 8N1、无流控。模块 TX 是 P2 的 PD15，模块 RX 是 P2 的 PD14。VCC 只支持 3.3 V。UNO、Mega2560、Leonardo 不能使用。必须共地。

| 板型 | MCU TX 接模块 RX | MCU RX 接模块 TX |
|------|------------------|------------------|
| ESP8266 | 5/D6 | 4/D7（`SoftwareSerial`） |
| ESP32 | 26/D3 | 25/D2（`Serial1`） |
| FireBeetle M0 | `Serial1` TX | `Serial1` RX |

XY 是完整 480×360 源图上的 0～1000。`zMm` 是 RGB 光轴距离，单位毫米。`status` 不是 0 时，不能把 `zMm` 显示成 0 mm。`setModel()` 收到 `0x92` 只表示请求被接受，要等后续结果里的 model 变成目标模型。默认编译只保存 2 个目标和每目标 21 个点。十人姿态要把 `PHOVION_MAX_OBJECTS` 改成 10，并且用 RAM 足够的板。

## 方法

```cpp
  /**
   * @brief 不打开串口，也不修改波特率。
   * @n 不打开串口，也不修改波特率。
   * @param stream 已经按相机当前波特率打开的 UART。
   */
  DFRobot_Phovion(Stream &stream);

  /**
   * @brief 只清空接收缓冲。不探测相机，也不改任何一边的波特率。
   * @n 只清空接收缓冲。不探测相机，也不改任何一边的波特率。
   * @return 返回 true。调用前串口必须已经打开。
   */
  bool begin(void);

  /**
   * @brief 请求切换 AI 模型。回包只表示请求被接受。
   * @n 0x92 回包只表示切换请求被接受。要继续读 0x90，直到 result.model 变成目标模型。
   *    中间的帧可能仍属于上一个模型。HAND 的左右手标签只是估计，不是跟踪编号。
   * @param model eModelRgbd、eModelPose、eModelHand 或 eModelDetect。
   * @return 设备回显同一个模型字节时返回 true。
   */
  bool setModel(uint8_t model);

  /**
   * @brief 设置结果推送的最小间隔。
   * @n intervalMs 是两次推送 0x90 之间的最小间隔，不是保证帧率。
   *    实际速率还受模型耗时和串口带宽限制。0 停止推送。20 到 65535 开始推送。1 到 19 在本地拒绝。
   *    停止之后，线上已经发出的一帧 0x90 仍可能先于 0x91 到达。
   * @param intervalMs 0，或 20 到 65535。
   * @return 设备回显同一个间隔时返回 true。
   */
  bool setReportInterval(uint16_t intervalMs);

  /**
   * @brief 读取设备当前正在使用的波特率。
   * @n 回包只是重复主机串口已经在用的波特率。主机必须已经开在这个速率上才能解析回包，所以它不能用来发现未知速率。改速率用 requestDeviceBaud()。
   * @param baud 接收 0x82 回包里的 uint32 速率。
   * @return 收到 4 字节的 0x82 回包时返回 true。
   */
  bool getDeviceBaud(uint32_t *baud);

  /**
   * @brief 请求设备切换波特率。这里不改主机串口。
   * @n 收到 0x83 后，设备发完该帧就切换，并等待约 300 ms。
   *    请把主机串口改到新速率，并在这个窗口内调用 confirmDeviceBaud()。
   *    只改主机波特率不会改变设备。若回的是 0x82，说明设备本来就是这个速率，不必再确认。
   *    新速率保存在备份寄存器里，该电源域掉电后可能回到 115200。
   * @param baud 9600、19200、38400、57600、115200、230400、460800、921600 之一。
   * @param previousBaud 接收切换前的速率。可以为空。
   * @return 设备接受请求时返回 true。此时主机波特率仍未改变。
   */
  bool requestDeviceBaud(uint32_t baud, uint32_t *previousBaud);

  /**
   * @brief 确认波特率已经切换。只能在主机串口已经开到新速率之后调用。
   * @n 只有主机串口已经开到新速率之后才能发送。等待时间是 300 ms，不是平时查询用的 2200 ms。
   * @param baud 接收 0x82 回显的速率。可以为空。
   * @return 设备确认新速率时返回 true。
   */
  bool confirmDeviceBaud(uint32_t *baud);

  /**
   * @brief 发送 0x10，等待下一帧结果。
   * @n 发送 0x10 并等待下一帧 0x90。这一帧是最新结果，不是一次新的拍摄。
   *    objectCount 为 0、整帧 40 字节，也是一次成功读取，不是链路失败。
   *    status 不是 0 的点，zMm 为 0，不能显示成 0 mm 的距离。
   *    x 和 y 是完整 480×360 源图上的 0 到 1000。
   * @param result 只有合法帧能放进本次编译容量时才会写入。
   * @param timeoutMs 等待结果的时间。默认 2200 ms。
   * @return 一帧合法的 0x90 写入 result 时返回 true。
   */
  bool read(sPhovionResult_t *result, uint32_t timeoutMs = PHOVION_QUERY_TIMEOUT_MS);

  /**
   * @brief 取一帧已经到达的结果。这个调用不发送数据。
   * @n 不发送。返回缓冲里已有的一帧 0x90，或等待控制命令期间缓存的最新一帧 0x90。
   *    连续推送时要经常调用。接收缓冲只留这一次编译容量的一帧，不是大姿态帧的队列。
   * @param result 有一帧新的合法结果时写入。
   * @return result 被写入时返回 true。
   */
  bool poll(sPhovionResult_t *result);

  /**
   * @brief 上一次已经完成的公开调用的状态。
   * @n 成功后为 OK。TIMEOUT 表示没有回包。CRC 表示先出现校验失败。REJECTED 是没有详细原因的 0xFF 应答。
   *    OVERFLOW 表示线上帧合法，但大于这次编译的容量。BAD_FRAME 是长度或深度与状态不配对。BAD_ARG 是本地就拒绝了参数。
   * @return 最近一次已完成调用的状态。
   */
  ePhovionError_t lastError(void);
```

## 兼容性

| 板型 | 支持 | 说明 |
|------|------|------|
| Arduino UNO / Mega2560 / Leonardo | 不支持 | 5 V 串口，本产品只支持 3.3 V |
| ESP8266 | 支持 | `SoftwareSerial`，RX 4/D7，TX 5/D6 |
| ESP32 | 支持 | `Serial1`，RX 25/D2，TX 26/D3 |
| FireBeetle M0 | 支持 | `Serial1` |
| micro:bit | 支持 | 接脚表里串口列为 X，示例未指定引脚 |
| Raspberry Pi 4B | 支持 | Python 驱动，不是这个 Arduino 库 |

## 历史

- 2026/12/04 - V1.0.0 首次发布

## 致谢

DFRobot，2026。协议来源：Phovion P2 UART 手册，修订 R2，2026-11-19。SKU 为 SEN0770。
