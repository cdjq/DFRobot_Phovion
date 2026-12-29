# DFRobot_Phovion

* [English Version](./README.md)

Phovion 3D AI 空间感知传感器集成 STM32N6、VL53L9CX 矩阵 dToF 和 RGB 图像传感器，RGB 与深度数据的采集帧率可接近 30 FPS。实际 AI 推理速度随识别模式和场景变化，UART 读取速度还受波特率和目标数量影响。

传感器利用内置 NPU 完成人体姿态识别、手部关键点检测或目标检测，并为识别结果匹配深度。Arduino 通过 UART 读取目标框、类别、关键点、百分比置信度和有效的毫米深度，无需在主控端运行模型或处理原始图像。

本库支持选择识别模式、设置开机波特率、调节目标检测阈值和切换 ToF 测量模式。**识别模式和开机波特率掉电保存**。检测阈值和 ToF 测量模式仅在本次运行期间生效。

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

### 接线

**P2 的 TX 和 RX 仅支持 3.3 V 通信电平**，请勿直接接入 5 V 串口。VCC 按传感器的供电规格连接。

| 传感器引脚 | FireBeetle M0 | ESP32 示例 | ESP8266 示例 |
| --- | --- | --- | --- |
| TX | Serial1 RX | GPIO25（RX） | GPIO4（RX） |
| RX | Serial1 TX | GPIO26（TX） | GPIO5（TX） |
| GND | GND | GND | GND |

### 运行示例

在 Arduino IDE 的「文件 → 示例 → DFRobot_Phovion」中选择示例。传感器串口默认使用 115200 bit/s、8N1。若传感器已更改波特率，请先修改草图中的 `deviceBaud`。上传后，打开串口监视器并选择 115200 bit/s。

运行 `readPoint` 检查连接。看到 `Phovion connected.` 表示连接成功。`No matching point` 表示未找到指定点，`depth=none` 表示找到了点，但深度不可用。

| 示例 | 串口输出 | 对设备的影响 |
| --- | --- | --- |
| [readHand](examples/readHand/readHand.ino)（主示例） | 手的数量、左右手估计、检测框和深度有效的关键点 | 切换并保存 HAND |
| [readPose](examples/readPose/readPose.ino) | 人数和每个人的指定关键点，默认显示鼻点 | 切换并保存 POSE |
| [readDetect](examples/readDetect/readDetect.ino) | 检测阈值、类别、置信度、检测框、中心点和最近点的深度 | 切换并保存 DETECT |
| [readPoint](examples/readPoint/readPoint.ino) | 波特率、当前和开机模式、第一个目标的点 0 | 仅读取 |
| [setTofMode](examples/setTofMode/setTofMode.ino) | ToF 测量模式。发送 `?` 查询、`p` 选择高精度、`a` 选择环境光模式 | 启动时只查询，切换不写入 Flash |

`readHand`、`readPose` 和 `readDetect` 默认保留传感器当前的 ToF 模式。要在草图启动时设置模式，请将 `configureTof` 改为 `true`，并将 `tofMode` 设为 `eTofPrecision`（室内高精度）或 `eTofAmbient`（强光环境）。设置仅持续到传感器重启。若设置失败，草图会打印错误并继续读取识别结果。

运行 `readHand`，向镜头摊开手掌。`x` 和 `y` 是 0～1000 的归一化坐标，`zMm` 表示深度，单位为毫米。以下是 M0 实测一帧的前三行。21 个点中有 20 个深度有效，手腕深度为 500 mm。

```text
objectCount=1
#1 label=1 side=right box=133,105,541,650 validDepth=20/21
  point 0 wrist confidence=87% x=291 y=497 zMm=500
```

## 库安装

1. 库上架后，可在 Arduino IDE 的库管理器中搜索 `DFRobot_Phovion` 并安装。
2. 手动安装时，解压库压缩包，将含有 library.properties 和 src 的 DFRobot_Phovion 文件夹放入草图本的 libraries 目录，再重启 IDE。
3. 开发阶段也可以选择「项目 → 加载库 → 添加 .ZIP 库」，直接选择本地压缩包。

```cpp
#include <DFRobot_Phovion.h>
```

## 方法

```cpp
/**
 * @fn DFRobot_Phovion
 * @brief 指定传感器连接的串口。
 * @n 传感器和串口监视器请使用不同的串口。
 * @param stream 串口对象，如 Serial1。
 */
DFRobot_Phovion(Stream &stream);

/**
 * @fn begin
 * @brief 初始化传感器通信，检查连接是否正常。
 * @n 请先按传感器当前的波特率打开串口。
 * @return 收到传感器的有效应答返回 true，否则返回 false。
 */
bool begin(void);

/**
 * @fn getMode
 * @brief 查询当前识别模式和开机模式。
 * @n saved 为 0xFF 时，表示尚未保存开机模式。
 * @param info 接收当前模式 active 和开机模式 saved。
 * @return 成功返回 true，失败返回 false。
 */
bool getMode(sPhovionModelInfo_t *info);

/**
 * @fn getBaud
 * @brief 查询当前波特率和开机波特率。
 * @n savedBps 为 0 时，表示尚未保存开机波特率。
 * @param info 接收当前速率 currentBps 和开机速率 savedBps，单位为 bit/s。
 * @return 成功返回 true，失败返回 false。
 */
bool getBaud(sPhovionBaudInfo_t *info);

/**
 * @fn readPoint
 * @brief 从最新一帧中读取指定目标的一个点。
 * @n 第 0 点在 HAND 模式下是手腕，在 POSE 模式下是鼻子，在 DETECT 模式下是检测框中心。
 * @n 先用 found 判断是否找到该点。仅当 point.status 为 ePointValid 时读取深度。
 * @param objectIndex 本帧的目标序号，从 0 开始，范围为 0～9。
 * @param pointIndex 点位名称或编号，如 eHandIndexTip 或 ePoseLeftWrist。HAND 为 0～20，POSE 为 0～16，DETECT 为 0～1。
 * @param result 接收该点和所在帧的信息。
 * @return 读到有效帧返回 true，即使该点不存在。失败返回 false，保留原结果。
 */
bool readPoint(uint8_t objectIndex, uint8_t pointIndex, sPhovionPointResult_t *result);

/**
 * @fn setMode
 * @brief 切换识别模式并保存为开机模式。
 * @n 切换后可通过 result.model 确认结果所属的模式。
 * @param mode eModeHand 手部、eModePose 人体姿态、eModeDetect 目标检测或 eModeRgbd 关闭 AI 识别。
 * @return 切换并保存成功返回 true，否则返回 false。
 */
bool setMode(ePhovionModel_t mode);

/**
 * @fn setBaud
 * @brief 设置下次上电使用的波特率。
 * @n 当前波特率保持不变。传感器重新上电后，主控串口也要改用新速率。
 * @param baud 波特率，如 eBaud115200。
 * @return 保存成功返回 true，失败返回 false。
 */
bool setBaud(ePhovionBaud_t baud);

/**
 * @fn getTofMode
 * @brief 查询当前 ToF 测量模式。
 * @n ToF 测量模式与识别模式相互独立。
 * @param mode 接收 eTofPrecision 或 eTofAmbient。
 * @return 成功返回 true，失败返回 false。
 */
bool getTofMode(ePhovionTofMode_t *mode);

/**
 * @fn setTofMode
 * @brief 切换 ToF 测量模式。
 * @n 切换可能需要几秒钟，设置在重启后失效。
 * @param mode 室内高精度测量用 eTofPrecision，强光环境用 eTofAmbient。
 * @return 所选模式已生效返回 true，否则返回 false。
 */
bool setTofMode(ePhovionTofMode_t mode);

/**
 * @fn setDetectConfidence
 * @brief 设置目标检测的最低置信度。
 * @n 低于阈值的目标会被过滤。重启后恢复默认值 40%。
 * @param percent 阈值，范围为 5～95，单位为 %。
 * @return 成功返回 true，失败返回 false。
 */
bool setDetectConfidence(uint8_t percent);

/**
 * @fn getDetectConfidence
 * @brief 查询当前目标检测的置信度阈值。
 * @n 此阈值仅用于 eModeDetect 模式。
 * @param percent 接收阈值，单位为 %。
 * @return 成功返回 true，失败返回 false。
 */
bool getDetectConfidence(uint8_t *percent);

/**
 * @fn getDetectLabelName
 * @brief 从传感器读取当前目标检测模型的类别名称。
 * @n 在 eModeDetect 模式下使用，自定义模型的名称随模型一起读取。
 * @param label 检测结果中的类别编号。
 * @param name 保存名称的字符数组，如 char name[PHOVION_LABEL_SIZE]。
 * @param size 数组的字节数，包含字符串结束符。
 * @return 成功返回 true，失败返回 false 并保留 name 原值。
 */
bool getDetectLabelName(uint16_t label, char *name, size_t size);

/**
 * @fn getResult
 * @brief 读取最新一帧中的全部目标。
 * @n 根据当前模式，每帧最多可读取 2 只手、10 个人或 4 个检测框。
 * @n 先检查 objectCount 和 pointCount。例如，POSE 模式下可用 objects[0].points[ePoseNose] 读取第一个人的鼻子。
 * @n 仅当 status 为 ePointValid 时使用深度 zMm。
 * @param result 接收目标和关键点，置信度为 0～100 的整数百分比。
 * @return 读到有效帧返回 true，包括没有目标的帧。失败返回 false，保留原结果。
 */
bool getResult(sPhovionResult_t *result);

/**
 * @fn lastError
 * @brief 查询上一次操作的错误码。
 * @n 请在操作失败后、下次请求前读取。
 * @return 成功返回 ePhovionOk，失败返回对应的错误码。
 */
ePhovionError_t lastError(void);

/**
 * @fn lastDeviceStatus
 * @brief 查询传感器返回的状态码。
 * @n 切换模式超时后，可用 getMode() 确认当前模式。
 * @return 返回设备状态码。操作成功或设备未提供详细信息时返回 0。
 */
int32_t lastDeviceStatus(void) const;
```

### 串口与 ToF 设置

传感器串口不使用硬件流控。查询或设置波特率前，主控串口必须与传感器当前的波特率一致。`setBaud()` 支持的波特率为 9600、19200、38400、57600、115200、230400、460800、921600 bit/s，重新上电后生效。

`eTofPrecision` 适用于室内高精度测量，`eTofAmbient` 适用于环境光较强的场景。ToF 模式与 AI 识别模式相互独立。切换期间深度可能短暂停止更新。运行 `setTofMode` 时，请避免同时从 USB 更改配置。

### 结果与坐标

默认一次可以读完当前模式的全部目标。先看 `objectCount`，再按每个目标的 `pointCount` 读取[对应的点](#关键点编号)。

| 模式 | 每帧最多 | 每个目标的点 | 点 0 |
| --- | --- | --- | --- |
| HAND 手部 | 2 只手 | 21 个 | 手腕 |
| POSE 人体姿态 | 10 人 | 17 个 | 鼻子 |
| DETECT 目标检测 | 4 个框 | 2 个 | 检测框中心 |

用 `sensor.readPoint(0, 0, &samplePoint)` 读取第一个目标的第一个点。比较同一帧内的多个点时，用 `sensor.getResult(&result)` 一次读取。连续读取可能得到相同的结果，可用 `generation` 判断是否有更新。

两种读取方式最多等待 2200 ms，收到有效帧即返回。传感器未应答时，函数返回 `false`，`lastError()` 为 `ePhovionTimeout`。如果收到有效帧，但其中没有指定的点，`readPoint()` 会返回 `true`，此时 `found == false`。

`setMode(eModeRgbd)` 可关闭 AI 识别并保存该设置。此时 `objectCount` 为 0。数据串口不输出 RGB 图像、原始深度矩阵或点云。

| 结构体 | 字段 | 含义 |
| --- | --- | --- |
| `sPhovionResult_t` | `model`, `objectCount`, `objects[]` | 本帧模式、目标数、目标数组。0 个目标也表示成功读取 |
| | `generation`, `flags` | generation 不变表示结果未更新。跳过 `PHOVION_FLAG_STALE` 及切换时残留的旧模式帧 |
| | `sequence`, `captureMs`, `resultMs`, `inferenceMs` | RGB 帧序号、采集完成时刻、结果时刻、推理耗时，时间单位为毫秒 |
| | `tofSequence`, `tofMs`, `dtMs` | 固件 ToF 序号、完成时刻、ToF 减 RGB 的时间差。仅当 `PHOVION_FLAG_TIME_MATCH` 置位且差值不为 32767 时使用 |
| `sPhovionObject_t` | `x1,y1,x2,y2`, `label`, `confidence` | 框左上角、右下角、模式相关标签、目标置信度。数组下标仅在当前帧有效 |
| | `pointCount`, `points[]` | 实际点数和点数组。读取前检查点数 |
| `sPhovionPoint_t` | `x,y`, `zMm`, `confidence`, `status` | 归一化坐标、沿 RGB 光轴的毫米深度、点置信度、深度状态 |
| `sPhovionPointResult_t` | `generation`, `captureMs`, `model`, `flags`, `objectCount`, `found`, `point` | 有效帧中缺少指定点时返回 true 且 `found=false`。先检查 `found`，再检查深度状态 |

- 目标和关键点的 **`confidence` 均直接返回 0～100 的整数百分比**。例如 `70` 表示 70%。
- 框和点的 XY 范围是 0～1000，对应完整 480×360 RGB 源图。换算为像素位置可用 `u = x * 480UL / 1000`、`v = y * 360UL / 1000`。用作数组下标时应限制在 479、359 以内。USB 预览可能裁剪画面。
- 仅 `status == ePointValid`（0）时使用 `zMm`。其余状态的 0 表示缺少有效深度，XY 仍可读取。状态 1～6 依次表示时间未配对、低置信度或坐标越界、邻域支持不足、深度边缘、深度处理不可用、人体骨段深度不一致。

### 关键点编号

`objects[i]` 表示本帧第 `i` 个目标，`points[j]` 表示该目标的第 `j` 个点。编号从 0 开始。`points[]` 和 `readPoint()` 都可以直接使用下表中的名称。例如，HAND 模式的 `points[eHandIndexTip]` 和 `points[8]` 都表示食指尖。

先确认 `result.model`，再检查 `i < result.objectCount` 和 `j < result.objects[i].pointCount`。目标顺序可能随帧变化。

传感器已处于 HAND 模式时，在 `readPoint` 示例的 `loop()` 中使用下面的代码即可读取第一只手的食指尖。`found` 表示找到了这个点，`status` 表示深度是否有效。

```cpp
sPhovionPointResult_t tip;
if (sensor.readPoint(0, eHandIndexTip, &tip) && tip.model == eModeHand &&
    !(tip.flags & PHOVION_FLAG_STALE) && tip.found && tip.point.status == ePointValid) {
  Serial.println(tip.point.zMm);
}
```

#### HAND 手部（每只手 21 点）

`label` 表示估计的左右手，0 为左手，1 为右手。每根手指按从指根到指尖的顺序排列。

| 编号 | 点位名称 | 含义 |
| ---: | --- | --- |
| 0 | `eHandWrist` | 手腕 |
| 1 | `eHandThumbCMC` | 拇指根部，靠近手腕（CMC） |
| 2 | `eHandThumbMCP` | 拇指掌指关节（MCP） |
| 3 | `eHandThumbIP` | 拇指指间关节（IP） |
| 4 | `eHandThumbTip` | 拇指尖 |
| 5 | `eHandIndexMCP` | 食指指根关节（MCP） |
| 6 | `eHandIndexPIP` | 食指中间关节（PIP） |
| 7 | `eHandIndexDIP` | 食指靠近指尖的关节（DIP） |
| 8 | `eHandIndexTip` | 食指尖 |
| 9 | `eHandMiddleMCP` | 中指指根关节（MCP） |
| 10 | `eHandMiddlePIP` | 中指中间关节（PIP） |
| 11 | `eHandMiddleDIP` | 中指靠近指尖的关节（DIP） |
| 12 | `eHandMiddleTip` | 中指尖 |
| 13 | `eHandRingMCP` | 无名指指根关节（MCP） |
| 14 | `eHandRingPIP` | 无名指中间关节（PIP） |
| 15 | `eHandRingDIP` | 无名指靠近指尖的关节（DIP） |
| 16 | `eHandRingTip` | 无名指尖 |
| 17 | `eHandLittleMCP` | 小指指根关节（MCP） |
| 18 | `eHandLittlePIP` | 小指中间关节（PIP） |
| 19 | `eHandLittleDIP` | 小指靠近指尖的关节（DIP） |
| 20 | `eHandLittleTip` | 小指尖 |

#### POSE 人体姿态（每人 17 点）

左右以被识别者自身为准。将 `readPose` 中的 `pointIndex` 从 `ePoseNose` 改成 `ePoseLeftWrist`，即可查看每个人的左手腕。

| 编号 | 点位名称 | 含义 |
| ---: | --- | --- |
| 0 | `ePoseNose` | 鼻子 |
| 1 | `ePoseLeftEye` | 左眼 |
| 2 | `ePoseRightEye` | 右眼 |
| 3 | `ePoseLeftEar` | 左耳 |
| 4 | `ePoseRightEar` | 右耳 |
| 5 | `ePoseLeftShoulder` | 左肩 |
| 6 | `ePoseRightShoulder` | 右肩 |
| 7 | `ePoseLeftElbow` | 左肘 |
| 8 | `ePoseRightElbow` | 右肘 |
| 9 | `ePoseLeftWrist` | 左手腕 |
| 10 | `ePoseRightWrist` | 右手腕 |
| 11 | `ePoseLeftHip` | 左髋 |
| 12 | `ePoseRightHip` | 右髋 |
| 13 | `ePoseLeftKnee` | 左膝 |
| 14 | `ePoseRightKnee` | 右膝 |
| 15 | `ePoseLeftAnkle` | 左脚踝 |
| 16 | `ePoseRightAnkle` | 右脚踝 |

#### DETECT 目标检测（每个框 2 点）

| 编号 | 点位名称 | 含义 |
| ---: | --- | --- |
| 0 | `eDetectCenter` | 检测框中心 |
| 1 | `eDetectNearest` | 框内有邻近深度数据支持的最近点 |

读取最近点前，确认 `pointCount > 1` 且 `flags` 中的 `PHOVION_FLAG_DETECT_TWO_POINTS` 已置位。两个点的 `status` 需要分别检查。例如，手掌遮住胸口时，最近点可能落在手掌上。中心点深度无效时，不能用最近点的深度代替。

### 目标检测阈值和类别名称

`readDetect` 中的 `detectThreshold` 默认为 0，表示保留当前阈值。改成 `70` 后，示例会调用 `setDetectConfidence(70)`，再用 `getDetectConfidence()` 读取实际阈值。可设置范围为 5%～95%，重启传感器后恢复默认值 40%。

`getResult()` 返回类别编号 `label`。在目标检测模式下，`getDetectLabelName()` 会从传感器读取该编号对应的名称。更换自定义模型后，名称随模型更新，草图无需维护类别表。

在 `readDetect` 的目标循环中，`object` 指向当前目标。查询失败时仍可用编号识别类别。只需要编号时可以省去这次串口查询。

```cpp
char name[PHOVION_LABEL_SIZE];
if (phovion.getDetectLabelName(object->label, name, sizeof(name))) {
  Serial.println(name);
} else {
  Serial.println(object->label);
}
```

### 容量

默认配置 `PHOVION_MAX_OBJECTS=10`、`PHOVION_MAX_POINTS=21` 可以容纳任一识别模式的完整结果。多人姿态建议使用硬件串口。

下表为 FireBeetle M0 的编译结果，只统计一个驱动实例和一个结果变量。还需为栈、串口和运行库留出空间。

| 用法 | 目标容量 × 每目标点数 | 驱动实例 | 结果变量 | 合计 |
| --- | ---: | ---: | ---: | ---: |
| 默认整帧 `getResult()` | 10 × 21 | 1852 B | 1832 B | 3684 B |
| 仅手部 | 2 × 21 | 412 B | 392 B | 804 B |
| 仅人体姿态 | 10 × 17 | 1532 B | 1512 B | 3044 B |
| 仅目标检测 | 4 × 2 | 164 B | 144 B | 308 B |
| 默认单点 `readPoint()` | 10 × 21 | 1852 B | 20 B | 1872 B |
| 仅单点 `readPoint()`，缩小缓冲 | 1 × 1 | 72 B | 20 B | 92 B |

若内存有限，可在编译时调小容量。两个宏要同时作用于库和草图。若整帧超出配置容量，`getResult()` 返回 `false`，`lastError()` 为 `ePhovionOverflow`，原结果保持不变。

只读单点时，`readPoint()` 仍能选择任意有效目标和点。它逐段校验整帧，传输字节数不变。在库根目录执行以下命令可编译小缓冲示例。

```sh
arduino-cli compile --fqbn DFRobot:samd:mzero_bl --library . --build-property "compiler.cpp.extra_flags=-DPHOVION_MAX_OBJECTS=1 -DPHOVION_MAX_POINTS=1" examples/readPoint
```

### 故障排查

- `ePhovionTimeout` 或 `ePhovionWriteFailed` 时检查波特率、TX/RX、共地和串口占用。旧固件可能不支持部分命令。
- `ePhovionBadArg` 表示参数无效。`ePhovionCrc` 或 `ePhovionBadFrame` 时检查串口可靠性、波特率和应答内容。`ePhovionRejected` 表示设备拒绝请求或配置尚不可用。
- `ePhovionSaveFailed` 时检查固件是否支持持久化。切换模型返回设备状态 −11、−12、−13 分别代表模型不可用、设备忙、切换超时。超时后先查询模式，设备可能已完成保存。
- 类别名称、检测阈值和 ToF 模式需要支持相应 P2 二进制命令的固件。若能读取目标但名称显示 `unavailable`，请确认传感器处于目标检测模式、类别编号有效且固件已更新。
- ToF 切换时保留帧率和曝光时间。切换失败后，用 `getTofMode()` 确认当前模式。
- 通过 USB 部署模型时，串口识别结果可能暂时停止更新。

## 兼容性

| 主板 | 通过 | 未通过 | 未测试 | 备注 |
| --- | :---: | :---: | :---: | --- |
| FireBeetle M0 | √ | | | Serial1，已实测单点读取、整帧读取和 ToF 模式查询 |
| ESP32 | | | √ | Serial1，FireBeetle-ESP32 示例编译通过，本版待实测 |
| ESP8266 | | | √ | NodeMCU 1.0 示例编译通过。SoftwareSerial 在 115200 bit/s 下可能丢长帧 |
| Arduino UNO（AVR） | | | √ | 5 V 串口，示例编译时拒绝 |
| Mega2560 | | | √ | 5 V 串口，示例编译时拒绝 |
| Leonardo | | | √ | 5 V 串口，示例编译时拒绝 |
| micro:bit | | | √ | 暂无配套接线示例 |
| Raspberry Pi 4B | | | √ | 可使用 Python 驱动 |

## 历史

- 2026/12/04 - V1.0.0 版本

## 创作者

Written by thdyyl(yuanlong.yu@dfrobot.com), 2026. (Welcome to our [website](https://www.dfrobot.com/))
