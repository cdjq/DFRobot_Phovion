# DFRobot_Phovion

[English](./README.md)

Phovion Spatial Perception（SKU SEN0770）**P2 数据串口** 的 Arduino 主机库。相机在自身 MCU 上完成 RGB 采集、ToF 测距和 AI 推理，主机通过一条 UART 读取结果。本库用来选择手部、人体姿态或目标检测，并读取带 RGB 轴向深度的关键点，单位毫米。库不打开 USB CDC、日志串口和视频流，也不自己算深度：设备已经把每个关键点和一帧 ToF 配好对。

接口是 8N1、无流控、3.3 V TTL，必须共地。模块 TX 是 P2 的 PD15，模块 RX 是 P2 的 PD14。示例波特率固定 115200。设备还接受 9600、19200、38400、57600、230400、460800、921600，用 `setDeviceBaud()` 可以存一个留给下次上电使用。

| 板型 | MCU TX 接模块 RX | MCU RX 接模块 TX |
|------|------------------|------------------|
| ESP8266 | 5/D6 | 4/D7（`SoftwareSerial`） |
| ESP32 | 26/D3 | 25/D2（`Serial1`） |
| FireBeetle M0 | `Serial1` TX | `Serial1` RX |

UNO、Mega2560、Leonardo 是 5 V 板，不支持。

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

库不打开任何端口。示例先在相机当前速率上打开 UART，再调用 `begin()`，然后用 `setModel()` 选模式。每次 `read()` 发送命令 `0x10`，解析下一帧 `0x90` 结果：32 字节结果头，之后每个目标 12 字节头、每个点 8 字节。

```cpp
  Serial1.begin(115200, SERIAL_8N1, 25, 26);
  phovion.begin();
  phovion.setModel(eModelHand);
```

调用一次 `phovion.setModel(eModelHand)` 即切换到 HAND 并写入 Flash。返回 true 表示新模型已生效、保存已通过校验，下次上电继续使用 HAND。应用若要沿用设备的开机模型，可省略 `setup()` 里的 `setModel()`。串口在途的旧结果仍可通过 `result.model` 识别。需搭配支持模型持久化的固件。

XY 是完整 480×360 源图上的 0～1000，不是 UVC 裁剪坐标。换算用 `u = x * 480 / 1000`、`v = y * 360 / 1000`。`zMm` 是沿 RGB 光轴的距离，毫米，不是径向距离。

点只有在状态为 `ePointValid` 时才是真实距离。其它状态表示设备没能给这个点配上深度，此时 `zMm` 为 0。

`objectCount` 为 0、整帧 40 字节，也是一次成功读取，不是链路失败。

默认编译保存 2 个目标、每目标 21 个点，接收缓冲可容纳最大 400 字节的帧。十人姿态一帧约 1520 字节。RAM 足够的板可以把 `PHOVION_MAX_OBJECTS` 提到 10，缓冲会随之变大。

`result.model` 的取值：

| 值 | 枚举 | 含义 |
| --- | --- | --- |
| `0` | `eModelRgbd` | 不跑 AI 模型。读取返回 40 字节空帧，`objectCount` 为 0。RGB 图像和 ToF 原始数据都不从这个口输出 |
| `1` | `eModelPose` | 人体姿态，17 个 COCO 点，最多 10 人 |
| `2` | `eModelHand` | 手部，21 点，一帧内 0 到 2 只手 |
| `3` | `eModelDetect` | 目标检测，当前固件每个框 2 点 |

点的状态取值：

| 值 | 枚举 | 含义 |
| --- | --- | --- |
| `0` | `ePointValid` | `zMm` 可用 |
| `1` | `ePointNoTimePair` | 配对窗口内没有 ToF 帧 |
| `2` | `ePointLowConfidence` | AI 置信度低于 128/255，或 XY 越界 |
| `3` | `ePointNoSupport` | 邻域有效 ToF 不足 |
| `4` | `ePointDepthEdge` | 深度层或边界不一致 |
| `5` | `ePointNoProcessing` | 深度处理不可用 |
| `6` | `ePointInconsistent` | 骨段 Z 一致性检查未通过 |

`result.flags` 的位：

| 位 | 宏 | 含义 |
| --- | --- | --- |
| `0x01` | `PHOVION_FLAG_TIME_MATCH` | `dtMs` 有意义 |
| `0x02` | `PHOVION_FLAG_CAL_PROVISIONAL` | RGB 几何标定仍为暂定 |
| `0x04` | `PHOVION_FLAG_STALE` | 结果约超过 500 ms |
| `0x08` | `PHOVION_FLAG_DEPTH_PROCESSED` | 深度已经过 ST 处理 |
| `0x10` | `PHOVION_FLAG_POSE_XY` | 姿态 XY 已映射回完整 RGB 源图 |
| `0x20` | `PHOVION_FLAG_POSE_Z_CHECK` | 已启用 Z 一致性检查 |
| `0x40` | `PHOVION_FLAG_SAMPLING_REV2` | 分层取样 revision 2 |
| `0x80` | `PHOVION_FLAG_DETECT_TWO_POINTS` | 点 0 是框中心，点 1 是框内最近支持深度 |

只有在 `PHOVION_FLAG_TIME_MATCH` 置位、且值不是 `PHOVION_DT_UNPAIRED` 时才解释 `dtMs`。

## 库安装

这里有 2 种安装方法：

1. 在 Arduino 库管理器中搜索并安装 DFRobot_Phovion。
2. 下载库文件，解压到 Arduino 的 `libraries` 目录，然后打开 `examples` 目录运行示例。

本库只依赖 Arduino 核心和 `Stream`，不使用 `DFRobot_RTU`。

示例：`readHand` 读手部，`readPose` 读人体姿态，`readDetect` 读检测框。三份都固定在 115200，都不修改设备波特率。

## 方法

库只有一条取数路径：`read()` 发送 `0x10` 并返回最新结果。库不打开连续输出，因此没有 `poll()`，也没有设置推送间隔的方法。

同一时刻只等一个命令的应答。等待控制应答期间若收到 `0x90`，校验后丢弃，不会把它当成控制应答。

波特率在下次上电时生效。`setDeviceBaud()` 把速率写入设备 NOR 后立即返回，正在使用的 UART 保持当前速率。返回值已经说明写入是否成功，不需要另外查询。

```cpp
  /**
   * @fn DFRobot_Phovion
   * @brief 不打开串口，也不修改波特率。
   * @param stream 已经按相机当前波特率打开的 UART。
   */
  DFRobot_Phovion(Stream &stream);

  /**
   * @fn begin
   * @brief 只清空接收缓冲。
   * @n 不探测相机，也不改任何一边的波特率。
   * @return 返回 true。调用前串口必须已经打开。
   */
  bool begin(void);

  /**
   * @brief 切换识别模型并写入 Flash。
   * @param model RGBD、POSE、HAND 或 DETECT。
   * @return 模型已生效且保存通过校验时返回 true。
   */
  bool setModel(ePhovionModel_t model);

  /**
   * @fn setDeviceBaud
   * @brief 保存一个下次上电后使用的波特率。
   * @n 发送 0x05 并等待 0x85。正在使用的串口速率不变，主机串口也不改。
   *    断电再上电之后，再把主机串口开到保存的速率。
   *    保存的速率和已经存下的相同时返回成功，不占用新记录。
   * @param baud eBaud9600 到 eBaud921600。枚举值就是比特率。
   * @return 0x85 的状态为 0 且回显同一个速率时返回 true。状态不是 0 时 lastError() 为 ePhovionSaveFailed。
   */
  bool setDeviceBaud(ePhovionBaud_t baud);

  /**
   * @fn read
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
   * @fn lastError
   * @brief 上一次已经完成的公开调用的状态。
   * @n 成功后为 OK。TIMEOUT 表示没有回包。CRC 表示先出现校验失败。REJECTED 是没有详细原因的 0xFF 应答。
   *    OVERFLOW 表示帧符合协议，但大于这次编译的容量。SAVE_FAILED 表示设备返回 Flash 保存失败。
   *    BAD_FRAME 是长度或深度与状态不配对。BAD_ARG 是本地就拒绝了参数。
   * @return 最近一次已完成调用的状态。
   */
  ePhovionError_t lastError(void);
```

`lastError()` 的取值：

| 值 | 含义 |
| --- | --- |
| `ePhovionOk` | 上一次调用成功 |
| `ePhovionTimeout` | 等待超时，没有匹配的回包 |
| `ePhovionCrc` | 出现过校验失败，且之后没有好帧完成这次调用 |
| `ePhovionRejected` | 设备回 `0xFF`，没有详细错误码 |
| `ePhovionOverflow` | 帧符合协议，但大于本次编译容量 |
| `ePhovionBadFrame` | 长度、保留字节、模型或深度与状态不合法 |
| `ePhovionBadArg` | 参数在发帧之前就被本地拒绝 |
| `ePhovionSaveFailed` | `0x85` 的状态不是 0，正在使用的速率不变 |

## 兼容性

| 主控 | 通过 | 未通过 | 未测试 | 备注 |
| ------------------ |:----:|:----:|:------:| ---- |
| Arduino uno | | √ | | 5 V 串口，本产品只支持 3.3 V |
| Mega2560 | | √ | | 5 V 串口，本产品只支持 3.3 V |
| Leonardo | | √ | | 5 V 串口，本产品只支持 3.3 V |
| ESP32 | √ | | | `Serial1`，RX 25/D2，TX 26/D3 |
| ESP8266 | √ | | | `SoftwareSerial`，RX 4/D7，TX 5/D6。115200 下长帧可能丢字节，十人姿态要用硬件串口 |
| FireBeetle M0 | √ | | | `Serial1` |
| micro:bit | | | √ | 接脚表串口列为 X，示例不指定引脚 |
| Raspberry Pi 4B | | | | Python 驱动，不属于这个 Arduino 库 |

## 历史

- 2026/12/04 - V1.0.0 版本

## 创作者

thdyyl（yuanlong.yu@dfrobot.com），2026。协议来源：Phovion P2 UART 手册，修订 R2，2026-11-19。SKU 为 SEN0770。(Welcome to our [website](https://www.dfrobot.com/))
