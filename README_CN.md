# DFRobot_Phovion

* [English Version](./README.md)

这款空间感知传感器（SKU：SEN0770）在设备端完成手部识别、人体姿态、目标检测和深度处理，主机通过 **UART 接口（P2）**读取结果。模组由 RGB 传感器、ToF 传感器和 NPU 组成：它负责选择模型、执行推理、为每个关键点配对沿 RGB 光轴的 ToF 深度，并把所选模型和串口速率保存在 Flash 中。主控端不执行推理，也不自行换算深度，而是读取目标框、关键点、置信度、点状态和毫米深度。本库用于在 Arduino 等主控上驱动该传感器：在 HAND、POSE、DETECT 和纯 RGBD 之间切换模型，把模型保存供下次上电使用，保存开机波特率，并读取最新结果。示例 `readHand`、`readPose`、`readDetect` 分别演示一种模型。

## 产品链接 ([https://www.dfrobot.com.cn](https://www.dfrobot.com.cn))

SKU：SEN0770

## 目录

* [产品链接](#产品链接-httpswwwdfrobotcomcn)
* [概述](#概述)
* [库安装](#库安装)
* [方法](#方法)
* [兼容性](#兼容性)
* [历史](#历史)
* [创作者](#创作者)

## 概述

本库是 UART 接口（P2）的主机侧接口。它在手部识别、人体姿态、目标检测和纯 RGBD 之间切换传感器模型，并读取最新结果：归一化 XY 坐标加上沿 RGB 光轴的深度，单位毫米。

传感器的 UART 接口为 3.3 V TTL、8N1、无硬件流控。TX 与 RX 交叉连接，并共地。草图按传感器当前使用的速率打开串口，库不会改动这个速率。

两项设置在断电后保留，均由库自己写入：

* `setModel()` 切换模型并保存。传感器下次上电就进入该模型。
* `setDeviceBaud()` 保存开机速率。当前连接保持原速率，直到传感器断电再上电。

两者都要求传感器固件支持配置持久化。固件不支持时 `setModel()` 会报告保存失败，不会假装成功。

库通过 P2 二进制协议主动拉取结果，不会自动开启推送。整帧读取用 `read()`，只看一个点用 `readPoint()`。两者都发送命令 `0x10`。

## 库安装

1. 从 GitHub 下载库文件
2. 解压 zip 文件
3. 将解压后的 `DFRobot_Phovion` 文件夹移动到您的 Arduino 库目录
4. 重启 Arduino IDE
5. 在您的 ino 文件中包含库：`#include <DFRobot_Phovion.h>`

或者，您也可以通过 Arduino 库管理器搜索 "DFRobot_Phovion" 来安装此库。

示例假定传感器工作在 115200 bit/s。如果传感器已经保存了其它速率，请在上传前把草图里的 `deviceBaud` 改成一致的值。若首次 `setModel()` 或 `read()` 超时，先核对设备当前实际速率是否与 `deviceBaud` 一致，并检查 TX 与 RX 交叉连接、已共地；示例默认仍是 115200。

## 方法

### 二进制查询与单点读取（1.1.0）

使用 [readPoint 示例](examples/readPoint/readPoint.ino) 可在不切换模型、不写 Flash 的情况下读取结果。先按设备当前速率打开主控串口。若传感器当前为 230400 bps，请将示例的 `deviceBaud` 设为 230400。查询速率本身也需要双方已按相同速率通信。

| 调用 | P2 请求和应答 | 输出 |
| --- | --- | --- |
| `getDeviceBaud(&rates)` | v1 0x06 → 0x86 | `sPhovionBaudInfo_t` 的 currentBps、savedBps。保存值 0 表示未设置 |
| `getModel(&models)` | v2 0x14 → 0x94 | `sPhovionModelInfo_t` 的 active、saved。保存值 0xFF 表示未设置 |
| `readPoint(0, 0, &sample)` | v2 0x10 → 0x90 | `sPhovionPointResult_t` 的 generation、captureMs、model、flags、objectCount、found 和 point |

三个方法均返回 bool，失败时保留调用前的输出，用 `lastError()` 检查原因。旧固件若不支持对应请求，可能拒绝或超时。二进制请求会让当前 P2 退出 AT 模式并停止该口 AT 推送。不要在同一个串口并发发送 AT 和二进制请求。

```cpp
sPhovionPointResult_t sample;
if (camera.readPoint(0, 0, &sample) && sample.found &&
    !(sample.flags & PHOVION_FLAG_STALE) && sample.point.status == ePointValid) {
  Serial.println(sample.point.zMm);
}
```

目标和点均从 0 编号，索引上限分别为 9 和 20。有效帧没有该点时，调用返回 true，found 为 false。有点但深度无效时仍可读取 XY。每次调用独立采样，读取同一帧中的多个点请使用 `read()`。

`readPoint()` 逐段解析并校验整帧 CRC，不分配完整目标数组，也不使用堆、String 或 JSON。P2 仍传输整帧。FireBeetle M0 的构建结果如下，只统计全局驱动实例和一个结果变量，另需栈、串口与运行库内存。

| 配置 | 驱动实例 | 结果变量 | 合计 |
| --- | ---: | ---: | ---: |
| 默认容量，read | 412 B | 392 B | 804 B |
| 默认容量，readPoint | 412 B | 20 B | 432 B |
| 小容量，readPoint | 72 B | 20 B | 92 B |

只需要单点时，可按下方命令缩小接收缓冲。两个宏要对库与草图同时生效。小容量下 `readPoint()` 仍能选取协议范围内的任意点，`read()` 遇到超出编译容量的结果会返回 ePhovionOverflow。

```sh
arduino-cli compile --fqbn DFRobot:samd:mzero_bl --library . --build-property "compiler.cpp.extra_flags=-DPHOVION_MAX_OBJECTS=1 -DPHOVION_MAX_POINTS=1" examples/readPoint
```

```cpp
/**
 * @fn DFRobot_Phovion
 * @brief 不打开串口，也不修改波特率。
 * @n 首次调用前，请按传感器当前使用的速率打开串口。
 *    库不会对 Stream 调用 begin()，也不会切换它的速率，所以主机速率写错时表现为
 *    lastError() == ePhovionTimeout，而不是编译错误。
 * @param stream 已按传感器当前速率打开的串口。
 */
DFRobot_Phovion(Stream &stream);

/**
 * @fn begin
 * @brief 只清空接收缓存。不探测传感器，不修改任何一侧的波特率。
 * @n 草图启动前已在队列里的字节会被丢弃，避免上一次上电残留的应答被当成第一次请求的回答。
 *    打开 Stream 之后调用一次。通信是否正常由下一个需要应答的调用给出，通常是 setModel() 或 read()。
 * @return 返回 true。串口必须已经打开。
 */
bool begin(void);

/**
 * @fn setModel
 * @brief 切换 AI 模型并保存，供下次上电使用。
 * @n 在途的帧可能仍属于上一个模型。
 *    HAND 的 label 是估计的左右手，不是跨帧身份。
 *    eModelRgbd：停止 AI 推理。每次 read() 返回 40 字节空帧，object_count 为 0，model 字段为 0。RGB 图像和原始 ToF 数据不从本口输出。
 *    eModelPose：人体，17 个 COCO 点，最多 10 人。
 *    eModelHand：手部，21 点，单帧 0 到 2 只手。
 *    eModelDetect：目标检测，新固件每个框 2 点。
 * @param model eModelRgbd、eModelPose、eModelHand 或 eModelDetect。
 * @retval true 请求的模型已生效且已保存，下次上电继续使用。
 * @retval false 被拒绝、超时，或保存后读回不一致。请查看 lastError() 和 lastDeviceStatus()。
 */
bool setModel(ePhovionModel_t model);

/**
 * @fn setDeviceBaud
 * @brief 保存一个下次上电后使用的波特率。
 * @n 发送 0x05 并等待 0x85。当前在用的串口速率不变，所以主机侧不需要跟着改。
 *    只有在断电并重新上电之后，才需要把主机串口开到保存的速率。
 *    保存的速率与已存储的值相同时返回成功，且不占用新记录。
 *    eBaud9600、eBaud19200、eBaud38400、eBaud57600、eBaud115200、eBaud230400、eBaud460800、eBaud921600：
 *    每个枚举值就是请求里发送的比特率，不在这个集合里的速率会在本地被拒绝。
 * @param baud eBaud9600 到 eBaud921600。枚举值就是比特率。
 * @retval true 0x85 状态为 0 且回显速率相同。
 * @retval false 状态非 0 或应答超时。状态非 0 时 lastError() 为 ePhovionSaveFailed。
 */
bool setDeviceBaud(ePhovionBaud_t baud);

/**
 * @fn read
 * @brief 发送 0x10 并等待下一帧结果。
 * @n 发送 0x10 后等待下一帧 0x90。取到的是当前最新结果，不是重新拍摄。
 *    objectCount 为 0、帧长 40 字节，是成功读取，不是链路故障。
 *    status 不为 0 的点 zMm 为 0，不能显示成 0 mm 的距离。
 *    x、y 是完整 480x360 源图上的 0..1000 坐标。
 * @param result 只有在合法帧能装进本次编译容量时才写入。
 * @param timeoutMs 等待结果的时长，默认 2200 ms。
 * @retval true 有一帧合法 0x90 写入 result。它仍可能携带上一个模型的结果。
 * @retval false 没有收到合法帧。请按 lastError() 区分超时、CRC、溢出和非法帧。
 */
bool read(sPhovionResult_t *result, uint32_t timeoutMs = PHOVION_QUERY_TIMEOUT_MS);

/**
 * @fn lastError
 * @brief 最近一次公开调用的状态。
 * @n 需要设备返回的模型或波特率保存细节时，用 lastDeviceStatus()。
 * @return 最近一次完成的状态。
 */
ePhovionError_t lastError(void);

/**
 * @fn lastDeviceStatus
 * @brief 上一次操作中设备返回的有符号错误状态。
 * @n 一次成功调用即可清零；每次请求发出前都会重置。
 *    模型切换时，-11 表示模型不可用，-12 表示设备忙，-13 表示切换超时。
 *    -13 时设备可能已经保存了模型，应通过后续 read() 的 result.model 确认，不要重复下发请求。
 *    拒绝应答没有细节码时该值为 0，此时由 lastError() 报告 ePhovionRejected。
 * @return 设备发送的状态；应答没有细节或操作成功时返回 0。
 */
int32_t lastDeviceStatus(void) const;
```

### 结果与坐标

`objectCount` 是保存的目标数，`pointCount` 是单个目标内的关键点数。用 `generation` 区分新推理与重复结果，值相同不算新结果。`flags & PHOVION_FLAG_STALE` 置位时跳过该结果。

`x`、`y` 是完整 480x360 RGB 源图上的 0..1000，像素为 `u = x * 480 / 1000`、`v = y * 360 / 1000`，不能当成 UVC 裁剪坐标。只有点状态为 `ePointValid` 时，`zMm` 才是距离。

| 值 | 模型 | 含义 |
| --- | --- | --- |
| `0` | `eModelRgbd` | 无 AI 模型。读取返回 `objectCount` 为 0 的 40 字节空帧。RGB 图像和原始 ToF 数据不从本口输出 |
| `1` | `eModelPose` | 人体，17 个 COCO 点，最多 10 人 |
| `2` | `eModelHand` | 手部，21 点，单帧 0 到 2 只手 |
| `3` | `eModelDetect` | 目标检测，当前固件每个框 2 点 |

### 容量

默认一次编译保存 2 个目标、每目标最多 21 点。传感器返回的目标数超过本编译容量时，`read()` 报告 `ePhovionOverflow` 并保留上一次结果。10 人姿态需要把 `PHOVION_MAX_OBJECTS` 提高到 10，只适合 RAM 足够且有硬件串口的主控。草图与库必须用同一个值编译，否则两侧对结果结构体大小的理解不一致。

```sh
arduino-cli compile --fqbn esp32:esp32:firebeetle32 --library . --build-property "compiler.cpp.extra_flags=-DPHOVION_MAX_OBJECTS=10" examples/readPose
```

## 兼容性

| MCU                | 通过 | 未通过 | 未测试 | 备注 |
| ------------------ |:----:|:------:|:------:| ---- |
| FireBeetle M0      |  √   |        |        | 已用 `Serial1` 实机验证 |
| ESP32              |      |        |   √    | 编译通过。硬件串口，10 人姿态需提高容量 |
| ESP8266            |      |        |   √    | 编译通过。`SoftwareSerial` 在 115200 下可能丢长帧 |
| Arduino uno        |      |        |   √    | 5 V 串口，编译期直接拒绝 |
| Mega2560           |      |        |   √    | 5 V 串口，编译期直接拒绝 |
| Leonardo           |      |        |   √    | 5 V 串口，编译期直接拒绝 |
| micro:bit          |      |        |   √    | 本库没有对应接线示例 |
| Raspberry Pi 4B    |      |        |   √    | 请改用 Python 驱动 |

## 历史

- 2026/12/24 - V1.1.0 新增二进制模型和速率查询、低内存单点读取。
- 2026/12/04 - V1.0.0 版本

## 创作者

Written by thdyyl(yuanlong.yu@dfrobot.com), 2026. (Welcome to our [website](https://www.dfrobot.com/))
