# ATK153-edgeOS

面向 ATK-DLT153S（全志 T153）的视觉检测 + RS485 传感器/继电器 SDK，包含两个可独立链接的静态库、一个业务入口和测试程序。

| 模块 | 库 | 依赖 | 职责 |
|---|---|---|---|
| YOLO 检测 | `libyolo.a` | OpenCV（core/imgproc/imgcodecs）+ ncnn / MNN | YOLOv8 / YOLO11 / YOLO26，统一前处理、推理、后处理与绘制 |
| RS485 传感器 / 继电器 | `libdevice.a` | 无第三方依赖（POSIX termios / Windows COM） | 温湿度 TAS-WS、光照 TAS-GZ、土壤多参数传感器 + Modbus 继电器模块的读写与配置 |

对外只暴露两个头文件：`include/yolo/yolo.hpp`、`include/device/device.hpp`。

## 工程结构

```
ATK153-edgeOS/
├── main.cpp                       # 业务入口 edge_app（资源初始化 + 主循环骨架，业务逻辑写在 step()）
├── include/
│   ├── yolo/yolo.hpp              # YOLO 公共 API
│   └── device/device.hpp          # 传感器公共 API
├── src/
│   ├── yolo.cpp / yolo_ops.cpp / yolo_draw.cpp / yolo_internal.hpp
│   ├── yolo_ncnn.cpp / yolo_mnn.cpp / yolo_dnn.cpp        # 各框架纯推理后端
│   ├── serial_port.hpp / serial_port.cpp                  # 串口封装
│   ├── modbus_rtu.cpp                                     # Modbus-RTU 主站（01/02/03/04/05/06/0F/10、广播、CRC）
│   ├── device_ws.cpp / device_gz.cpp / device_soil.cpp    # 三款传感器驱动
│   ├── relay_module.cpp                                   # Modbus 继电器驱动（8 路继电器 + 8 路光耦）
├── test/
│   ├── yolo_test.cpp              # YOLO 全矩阵测试：YOLOv8n/YOLO11n/YOLO26n × ncnn/mnn/dnn（9 组）
│   ├── device_test.cpp            # 三路 RS485 传感器测试（采集、参数、校准、版本号）
│   └── relay_test.cpp             # 继电器模块测试（状态、开关、闪闭/闪断、地址/波特率）
├── scripts/
│   ├── build_arm.sh               # 一键 ARM 交叉编译
│   └── build_device.sh            # 主机端只编译传感器/继电器库与 device_test / relay_test
├── cmake/arm-linux-gnueabihf.cmake
└── CMakeLists.txt
```

## 编译

```sh
# 一键 ARM 交叉编译，依赖默认在 $HOME/project
./scripts/build_arm.sh

# 指定依赖目录 / 工具链
DEPS_ROOT=/opt/edge_deps ARM_TOOLCHAIN_DIR=/opt/toolchain/bin ./scripts/build_arm.sh

# 主机端只编译传感器/继电器库与 device_test、relay_test（无需 OpenCV）
./scripts/build_device.sh
```

手动 cmake（等价于脚本）：

```sh
cmake -B build-arm -S . -DCMAKE_TOOLCHAIN_FILE=cmake/arm-linux-gnueabihf.cmake \
  -DYOLO_NCNN_ROOT=$HOME/project/ncnn \
  -DYOLO_MNN_ROOT=$HOME/project/MNN \
  -DYOLO_OPENCV_DIR=$HOME/project/opencv_build/opencv-4.7.0/build
cmake --build build-arm -j8
```

`build-arm/` 产物：`libyolo.a`、`libdevice.a`、`edge_app`、`yolo_test`、`device_test`、`relay_test`。

开关：`EDGE_ENABLE_YOLO`、`EDGE_ENABLE_DEVICE`、`EDGE_BUILD_TESTS`、`EDGE_BUILD_APP`；
后端可单独关闭：`YOLO_ENABLE_NCNN=OFF`、`YOLO_ENABLE_MNN=OFF`、`YOLO_ENABLE_DNN=OFF`。

### 第三方依赖（交叉编译产物，不随仓库提交）

默认放在 `$HOME/project/`（可用 `DEPS_ROOT` 覆盖）：

| 依赖 | 来源 / 版本 | 期望路径 | 需要的产物 |
|---|---|---|---|
| 交叉工具链 | ATK-DLT153S SDK 自带 `gcc-linaro-11.3.1-2022.06-x86_64_arm-linux-gnueabihf` | `$HOME/ATK-DLT153S-SDK/out/toolchain/.../bin`（`ARM_TOOLCHAIN_DIR` 可覆盖） | `arm-linux-gnueabihf-gcc/g++` |
| ncnn | https://github.com/Tencent/ncnn | `ncnn/` | `src/net.h` + `build-arm/src/libncnn.a` |
| MNN | https://github.com/alibaba/MNN | `MNN/` | `include/MNN` + `build-arm/libMNN.a` |
| OpenCV 4.7.0 | https://github.com/opencv/opencv/releases/tag/4.7.0 | `opencv_build/opencv-4.7.0/build/` | `OpenCVConfig.cmake`（core/imgproc/imgcodecs/dnn） |

编译选项：`-march=armv7-a -mfloat-abi=hard -mfpu=neon`；
ncnn：`-DNCNN_VULKAN=OFF -DNCNN_OPENMP=ON -DNCNN_BUILD_TOOLS=OFF -DNCNN_BUILD_EXAMPLES=OFF`；
MNN：`-DMNN_BUILD_SHARED_LIBS=OFF -DMNN_OPENCL=OFF -DMNN_VULKAN=OFF -DMNN_ARM82=OFF -DMNN_BUILD_TOOLS=OFF`；
OpenCV：`-DBUILD_LIST=core,imgproc,dnn,videoio,highgui -DBUILD_SHARED_LIBS=OFF`。

## 业务入口 `edge_app`

`main.cpp` 已完成参数解析、RS485 总线/传感器对象与 YOLO 检测器初始化、主循环和退出清理，
业务逻辑填在 `EdgeApp::step()` 中即可：

```sh
# 板端默认打开 /dev/ttyAS5 与 /opt/yolo/ncnn/yolov8n.ncnn.param
/mnt/UDISK/edge_app

# 自定义参数
/mnt/UDISK/edge_app --port /dev/ttyAS5 \
    --model /opt/yolo/mnn/yolo11n.mnn --input 640 --conf 0.25 --nms 0.45 --threads 4 --interval 1000
```

参数：`--port --model --input --conf --nms --threads --interval --help`。

## 测试程序 `test/`

### 1. YOLO 全矩阵测试 `yolo_test`

依次跑完 **YOLOv8n / YOLO11n / YOLO26n × ncnn / mnn / dnn = 9 组**，任一组失败继续执行其余组，
最后输出汇总表，全部通过返回 0。

模型目录（默认 `/mnt/UDISK/test_models`，不入库）中文件命名：

```
yolov8n.ncnn.param / yolov8n.ncnn.bin      yolo11n.ncnn.param / yolo11n.ncnn.bin      yolo26n.ncnn.param / yolo26n.ncnn.bin
yolov8n.mnn        / yolo11n.mnn           / yolo26n.mnn
yolov8n.onnx       / yolo11n.onnx          / yolo26n.onnx
```

> ONNX 必须按 `opset=12, simplify=False` 导出：当前 ultralytics 简化后会把 opset 升到 18，OpenCV 4.7 DNN 解析 YOLO11/YOLO26 的 `Split` 节点会失败。

```sh
adb push test_models /mnt/UDISK/test_models
adb push build-arm/yolo_test /mnt/UDISK/yolo_test
adb shell "chmod 755 /mnt/UDISK/yolo_test"
adb shell "/mnt/UDISK/yolo_test --models-dir /mnt/UDISK/test_models --image /opt/yolo/bus.jpg"
adb shell "/mnt/UDISK/yolo_test --out-dir /mnt/UDISK/test_out"      # 保存 9 张标注图
```

参数：`--models-dir --image --out-dir --conf --nms --threads --input --bench`。

### 2. 传感器测试 `device_test`

```sh
/mnt/UDISK/device_test --port /dev/ttyAS5                  # 采集三路传感器
/mnt/UDISK/device_test --port /dev/ttyAS5 --info           # 校准值 / 土壤设备参数 / 模拟量量程
/mnt/UDISK/device_test --port /dev/ttyAS5 --loop 0 --interval 2000
/mnt/UDISK/device_test --port /dev/ttyAS5 --version        # 版本号（总线上只留一台设备）
/mnt/UDISK/device_test --port /dev/ttyAS5 --set-ws-calib 0 0
/mnt/UDISK/device_test --port /dev/ttyAS5 --set-soil-range -40 60 0 100
/mnt/UDISK/device_test --port /dev/ttyAS5 --set-soil-addr 3
/mnt/UDISK/device_test --port /dev/ttyAS5 --set-soil-serial 9600 none 8 1 --broadcast
```

参数：`--port --baud --timeout --retries --frame-delay --ws-addr --gz-addr --soil-addr --loop --interval --info --version --broadcast --set-ws-calib --set-soil-range --set-soil-addr --set-soil-serial`。

### 3. 继电器模块测试 `relay_test`

Modbus 继电器模块（8 路继电器 + 8 路光耦输入，手册《Modbus继电器模块详细说明》）。
本项目模块地址已改为 `0x04`（出厂 `0xFF`），**只有前 4 路继电器可用**；
`--channels` 可配置可用路数（默认 4，最大 8），通道号从 1 开始。

```sh
/mnt/UDISK/relay_test --port /dev/ttyAS5 --status              # 读继电器 + 光耦状态
/mnt/UDISK/relay_test --port /dev/ttyAS5 --on 1                # 手动模式闭合 #1
/mnt/UDISK/relay_test --port /dev/ttyAS5 --off 1               # 手动模式断开 #1
/mnt/UDISK/relay_test --port /dev/ttyAS5 --all-on              # 前 4 路全开（FC0F）
/mnt/UDISK/relay_test --port /dev/ttyAS5 --all-off             # 前 4 路全关
/mnt/UDISK/relay_test --port /dev/ttyAS5 --flash-close 1 2000  # 闪闭: #1 闭合 2s 后自动断开
/mnt/UDISK/relay_test --port /dev/ttyAS5 --flash-open 1 3000   # 闪断: #1 断开 3s 后自动闭合
/mnt/UDISK/relay_test --port /dev/ttyAS5 --info                # 读设备地址与波特率
/mnt/UDISK/relay_test --port /dev/ttyAS5 --read-addr           # 读设备地址
/mnt/UDISK/relay_test --port /dev/ttyAS5 --set-addr 4          # 改设备地址
/mnt/UDISK/relay_test --port /dev/ttyAS5 --read-baud           # 读波特率
/mnt/UDISK/relay_test --port /dev/ttyAS5 --set-baud 9600       # 改波特率（需断电重启）
/mnt/UDISK/relay_test --port /dev/ttyAS5 --all-off --on 1 --status   # 多动作按顺序执行
```

参数：`--port --baud --timeout --retries --frame-delay --addr --channels --loop --interval`；
动作：`--status --on --off --all-on --all-off --flash-close --flash-open --info --read-addr --set-addr --read-baud --set-baud`。

## API 速查

### YOLO（`#include <yolo/yolo.hpp>`）

- 模型类别必须全称：`YOLOv8` / `YOLO11` / `YOLO26`；框架名统一小写：`ncnn` / `mnn` / `dnn`
- `yolo::Config`：`from_model` / `from_ncnn` / `from_mnn` / `from_onnx`；
  字段 `backend`、`model_type`、`model_path`、`weights_path`、`input_size`、`num_classes`、
  `labels`、`conf_threshold`、`nms_threshold`、`num_threads`
- `yolo::Detector::create(cfg)`（失败抛 `yolo::Error`）
- `detector->predict(image)` → `Result{detections, timing{preprocess_ms, infer_ms, postprocess_ms}}`
- `detector->benchmark(image, runs, warmup)` → `Benchmark{result, avg_infer_ms, min_infer_ms, ...}`
- 工具：`yolo::to_string(...)`、`yolo::coco_name(id)`、`yolo::annotate(image, result, banner)`

```cpp
#include <yolo/yolo.hpp>
#include <opencv2/imgcodecs.hpp>

yolo::Config cfg = yolo::Config::from_ncnn(
    "/opt/yolo/ncnn/yolov8n.ncnn.param", "/opt/yolo/ncnn/yolov8n.ncnn.bin",
    yolo::ModelType::YOLOv8);
auto det = yolo::Detector::create(cfg);
cv::Mat img = cv::imread("/opt/yolo/bus.jpg");
yolo::Result r = det->predict(img);
cv::imwrite("result.jpg", yolo::annotate(img, r, "ncnn"));
```

### 传感器与继电器（`#include <device/device.hpp>`）

默认串口参数 9600, 8, N, 1；本项目地址约定：温湿度 `0x01`、光照 `0x02`、土壤 `0x03`。

```cpp
#include <device/device.hpp>

device::Config cfg;
cfg.port = "/dev/ttyAS5";            // Windows: "COM3"
cfg.timeout_ms = 500;
cfg.retries = 2;
cfg.inter_frame_delay_ms = 10;

device::Bus bus(cfg);                // 失败抛 device::Error
device::TemperatureHumiditySensor ws(bus, 0x01);
device::LightSensor               light(bus, 0x02);
device::SoilSensor                soil(bus, 0x03);

device::TemperatureHumidity th = ws.read();      // temperature_c / humidity_pct
device::Light l = light.read();                  // lux
device::Soil s = soil.read();                    // 温度/湿度/EC/盐分/N/P/K/pH
```

- `Bus`：`read_holding_registers`（03）、`read_input_registers`（04）、
  `read_coils`（01）、`read_discrete_inputs`（02）、`write_coil`（05）、
  `write_holding_register`（06）、`write_holding_registers`（10，地址 0 为广播）、
  `write_coils`（0F）、`transact_raw(request, timeout_ms)`、`reopen(cfg)`
- `TemperatureHumiditySensor`：`read`、`read_humidity`、`read_temperature`、
  `read_calibration` / `set_calibration` / `set_humidity_calibration` / `set_temperature_calibration`、
  `read_version`
- `LightSensor`：`read`、`read_version`
- `SoilSensor`：`read`、`read_analog_range` / `set_analog_range`、`read_device_config`、
  `set_address` / `set_baudrate` / `set_parity` / `set_data_bits` / `set_stop_bits` /
  `set_serial_config`（均支持 broadcast）
- 工具：`device::modbus_crc16`、`device::to_hex`、`device::query_firmware_version(bus)`

```cpp
// 继电器模块（默认地址 0x04，硬件仅前 4 路可用；地址与可用路数均可配置）
device::RelayModule relay(bus);                 // RelayModule(bus, 0x04, 4)
std::vector<bool> states = relay.read_relays(); // 读前 4 路状态
relay.relay_on(1);                              // 手动闭合 #1（通道 1..channel_count）
relay.relay_off(1);
relay.relay_all_on();                           // 前 4 路全开（FC0F 按手册固定 8 路帧、数据 0xFF）
relay.relay_all_off();
relay.flash_close(1, 2000);                     // 闪闭: 闭合 2s 后自动断开
relay.flash_open(1, 3000);                      // 闪断: 断开 3s 后自动闭合
device::RelayModule::Optocouplers op = relay.read_optocouplers(); // 8 路光耦
relay.read_address();                           // 0x04（固定用从机地址 0x00 读取）
relay.set_address(4);                           // 改地址后对象 address() 同步更新
relay.read_baudrate();                          // 4800 / 9600 / 19200
relay.set_baudrate(9600);                       // 改后需断电重启并按新波特率重连
```

- 模块固件按 8 路设计：FC01/FC0F 总线下发和应答固定 8 路线圈（只发 4 路会被忽略），驱动只暴露前 channel_count 路（默认 4）；FC0F 全开按手册发 8 路全 1(0xFF)、全关全 0(0x00)。
- `RelayModule`：`read_relays`、`read_relay`、`set_relay` / `relay_on` / `relay_off`、
  `relay_all_on` / `relay_all_off`、`read_optocouplers`、`flash_close` / `flash_open`、
  `read_address` / `set_address`、`read_baudrate` / `set_baudrate`
- 通道号从 1 开始；默认 `channel_count = 4`（仅前 4 路可用），构造参数可配置为 1..8
- 寄存器要点：线圈 `0x0000~0x0007` 对应 #1~#8，离散输入 `0x0000~0x0007` 对应 #1~#8 光耦（原始位 0=高电平, 1=低电平）；
  闪闭/闪断寄存器 `0x0003 + (channel-1)*5`（模式 `0x0004`=闪闭 / `0x0002`=闪断，延时单位 0.1s）
- 手册写波特率用寄存器 `0x03E9`、读示例用 `0x03E8`，`read_baudrate()` 两个地址都会尝试

寄存器与手册细节见头文件注释；要点：
- 土壤波特率寄存器 `0x0081` 为类 BCD 编码（9600 → `0x9600`），改串口参数后调用 `bus.reopen(new_cfg)`
- 温湿度校准写 FLASH 使用两次 FC06（FC10 会返回异常码 0x02）
- 版本号查询为无地址特殊帧，总线上只留一台设备时使用

## 板端说明

- RS485 节点为 `/dev/ttyAS5`（不是 `/dev/ttyS5`）；rootfs 只读，可执行文件放 `/mnt/UDISK` 运行
- 镜像 `/opt/yolo/` 已内置 `bus.jpg` 与三套示例模型（`ncnn/yolov8n.*`、`mnn/yolo11n.mnn`、`opencv_dnn/yolo26n.onnx`）
- 继电器模块地址 `0x04`，与三个传感器同挂 `/dev/ttyAS5`；本项目只有前 4 路继电器可用（`--channels 4`）
- 建议各模块电源地与板子 GND 共地，总线两端加 120Ω 终端电阻
