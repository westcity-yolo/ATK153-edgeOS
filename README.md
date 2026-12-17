# ATK153-edgeOS

面向 ATK-DLT153S（全志 T153）的视觉检测 + RS485 传感器采集 SDK，包含两个可独立链接的静态库、一个业务入口和测试程序。

| 模块 | 库 | 依赖 | 职责 |
|---|---|---|---|
| YOLO 检测 | `libyolo.a` | OpenCV（core/imgproc/imgcodecs）+ ncnn / MNN | YOLOv8 / YOLO11 / YOLO26，统一前处理、推理、后处理与绘制 |
| RS485 传感器 | `libsensor.a` | 无第三方依赖（POSIX termios / Windows COM） | 温湿度 TAS-WS、光照 TAS-GZ、土壤多参数的多功能 Modbus-RTU 读写与配置 |

对外只暴露两个头文件：`include/yolo/yolo.hpp`、`include/sensor/sensor.hpp`。

## 工程结构

```
ATK153-edgeOS/
├── main.cpp                       # 业务入口 edge_app（资源初始化 + 主循环骨架，业务逻辑写在 step()）
├── include/
│   ├── yolo/yolo.hpp              # YOLO 公共 API
│   └── sensor/sensor.hpp          # 传感器公共 API
├── src/
│   ├── yolo.cpp / yolo_ops.cpp / yolo_draw.cpp / yolo_internal.hpp
│   ├── yolo_ncnn.cpp / yolo_mnn.cpp / yolo_dnn.cpp        # 各框架纯推理后端
│   ├── serial_port.hpp / serial_port.cpp                  # 串口封装
│   ├── modbus_rtu.cpp                                     # Modbus-RTU 主站（03/04/06/10、广播、CRC）
│   ├── sensor_ws.cpp / sensor_gz.cpp / sensor_soil.cpp    # 三款传感器驱动
├── test/
│   ├── yolo_test.cpp              # YOLO 全矩阵测试：YOLOv8n/YOLO11n/YOLO26n × ncnn/mnn/dnn（9 组）
│   └── sensor_test.cpp            # 三路 RS485 传感器测试（采集、参数、校准、版本号）
├── scripts/
│   ├── build_arm.sh               # 一键 ARM 交叉编译
│   └── build_sensor.sh            # 主机端只编译传感器库与 sensor_test
├── cmake/arm-linux-gnueabihf.cmake
└── CMakeLists.txt
```

## 编译

```sh
# 一键 ARM 交叉编译，依赖默认在 $HOME/project
./scripts/build_arm.sh

# 指定依赖目录 / 工具链
DEPS_ROOT=/opt/edge_deps ARM_TOOLCHAIN_DIR=/opt/toolchain/bin ./scripts/build_arm.sh

# 主机端只编译传感器库与 sensor_test（无需 OpenCV）
./scripts/build_sensor.sh
```

手动 cmake（等价于脚本）：

```sh
cmake -B build-arm -S . -DCMAKE_TOOLCHAIN_FILE=cmake/arm-linux-gnueabihf.cmake \
  -DYOLO_NCNN_ROOT=$HOME/project/ncnn \
  -DYOLO_MNN_ROOT=$HOME/project/MNN \
  -DYOLO_OPENCV_DIR=$HOME/project/opencv_build/opencv-4.7.0/build
cmake --build build-arm -j8
```

`build-arm/` 产物：`libyolo.a`、`libsensor.a`、`edge_app`、`yolo_test`、`sensor_test`。

开关：`EDGE_ENABLE_YOLO`、`EDGE_ENABLE_SENSOR`、`EDGE_BUILD_TESTS`、`EDGE_BUILD_APP`；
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

### 2. 传感器测试 `sensor_test`

```sh
/mnt/UDISK/sensor_test --port /dev/ttyAS5                  # 采集三路传感器
/mnt/UDISK/sensor_test --port /dev/ttyAS5 --info           # 校准值 / 土壤设备参数 / 模拟量量程
/mnt/UDISK/sensor_test --port /dev/ttyAS5 --loop 0 --interval 2000
/mnt/UDISK/sensor_test --port /dev/ttyAS5 --version        # 版本号（总线上只留一台设备）
/mnt/UDISK/sensor_test --port /dev/ttyAS5 --set-ws-calib 0 0
/mnt/UDISK/sensor_test --port /dev/ttyAS5 --set-soil-range -40 60 0 100
/mnt/UDISK/sensor_test --port /dev/ttyAS5 --set-soil-addr 3
/mnt/UDISK/sensor_test --port /dev/ttyAS5 --set-soil-serial 9600 none 8 1 --broadcast
```

参数：`--port --baud --timeout --retries --frame-delay --ws-addr --gz-addr --soil-addr --loop --interval --info --version --broadcast --set-ws-calib --set-soil-range --set-soil-addr --set-soil-serial`。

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

### 传感器（`#include <sensor/sensor.hpp>`）

默认串口参数 9600, 8, N, 1；本项目地址约定：温湿度 `0x01`、光照 `0x02`、土壤 `0x03`。

```cpp
#include <sensor/sensor.hpp>

sensor::Config cfg;
cfg.port = "/dev/ttyAS5";            // Windows: "COM3"
cfg.timeout_ms = 500;
cfg.retries = 2;
cfg.inter_frame_delay_ms = 10;

sensor::Bus bus(cfg);                // 失败抛 sensor::Error
sensor::TemperatureHumiditySensor ws(bus, 0x01);
sensor::LightSensor               light(bus, 0x02);
sensor::SoilSensor                soil(bus, 0x03);

sensor::TemperatureHumidity th = ws.read();      // temperature_c / humidity_pct
sensor::Light l = light.read();                  // lux
sensor::Soil s = soil.read();                    // 温度/湿度/EC/盐分/N/P/K/pH
```

- `Bus`：`read_holding_registers`（03）、`read_input_registers`（04）、
  `write_holding_register`（06）、`write_holding_registers`（10，地址 0 为广播）、
  `transact_raw(request, timeout_ms)`、`reopen(cfg)`
- `TemperatureHumiditySensor`：`read`、`read_humidity`、`read_temperature`、
  `read_calibration` / `set_calibration` / `set_humidity_calibration` / `set_temperature_calibration`、
  `read_version`
- `LightSensor`：`read`、`read_version`
- `SoilSensor`：`read`、`read_analog_range` / `set_analog_range`、`read_device_config`、
  `set_address` / `set_baudrate` / `set_parity` / `set_data_bits` / `set_stop_bits` /
  `set_serial_config`（均支持 broadcast）
- 工具：`sensor::modbus_crc16`、`sensor::to_hex`、`sensor::query_firmware_version(bus)`

寄存器与手册细节见头文件注释；要点：
- 土壤波特率寄存器 `0x0081` 为类 BCD 编码（9600 → `0x9600`），改串口参数后调用 `bus.reopen(new_cfg)`
- 温湿度校准写 FLASH 使用两次 FC06（FC10 会返回异常码 0x02）
- 版本号查询为无地址特殊帧，总线上只留一台设备时使用

## 板端说明

- RS485 节点为 `/dev/ttyAS5`（不是 `/dev/ttyS5`）；rootfs 只读，可执行文件放 `/mnt/UDISK` 运行
- 镜像 `/opt/yolo/` 已内置 `bus.jpg` 与三套示例模型（`ncnn/yolov8n.*`、`mnn/yolo11n.mnn`、`opencv_dnn/yolo26n.onnx`）
- 建议传感器电源地与板子 GND 共地，总线两端加 120Ω 终端电阻
