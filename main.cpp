// main.cpp - ATK153-edgeOS 业务程序入口（毕业设计业务逻辑从这里开始写）
//
// SDK 为 C++ 接口（libdevice.a / libyolo.a），入口文件使用 main.cpp。
// 当前入口只负责两件事：
//   1. 解析命令行参数，按参数打开 RS485 总线并加载 YOLO 模型（资源初始化）
//   2. 进入主循环，预留业务步骤 step()，退出时由 RAII 自动释放资源
//
// 编译产物: build-arm/edge_app
// 板端运行:
//   /mnt/UDISK/edge_app --port /dev/ttyAS5 \
//       --model /opt/yolo/ncnn/yolov8n.ncnn.param
//
// 参数:
//   --port DEV       RS485 串口设备（默认 /dev/ttyAS5）
//   --model FILE     YOLO 模型文件 .param / .mnn / .onnx（默认 /opt/yolo/ncnn/yolov8n.ncnn.param）
//   --input N        网络输入边长（默认 640）
//   --conf F         置信度阈值（默认 0.25）
//   --nms F          NMS 阈值（默认 0.45）
//   --threads N      推理线程数（默认 4）
//   --interval MS    主循环间隔毫秒（默认 1000）
//   -h, --help       显示帮助

#include <device/device.hpp>
#include <yolo/yolo.hpp>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

namespace {

volatile std::sig_atomic_t g_running = 1;

void handle_signal(int) { g_running = 0; }

struct Options {
#ifdef _WIN32
    std::string port = "COM3";
#else
    std::string port = "/dev/ttyAS5";
#endif
    std::string model = "/opt/yolo/ncnn/yolov8n.ncnn.param";
    int input_size = 640;
    float conf = 0.25f;
    float nms = 0.45f;
    int threads = 4;
    int interval_ms = 1000;
};

void print_usage(const char* program) {
    std::printf(
        "Usage: %s [options]\n"
        "  --port DEV       RS485 串口（默认 /dev/ttyAS5）\n"
        "  --model FILE     YOLO 模型 .param/.mnn/.onnx（默认 /opt/yolo/ncnn/yolov8n.ncnn.param）\n"
        "  --input N        网络输入边长（默认 640）\n"
        "  --conf F         置信度阈值（默认 0.25）\n"
        "  --nms F          NMS 阈值（默认 0.45）\n"
        "  --threads N      推理线程数（默认 4）\n"
        "  --interval MS    主循环间隔毫秒（默认 1000）\n"
        "  -h, --help       显示帮助\n",
        program);
}

bool parse_float(const char* text, float& out) {
    char* end = nullptr;
    out = std::strtof(text, &end);
    return end != text && *end == '\0';
}

bool parse_int(const char* text, int& out) {
    char* end = nullptr;
    long value = std::strtol(text, &end, 10);
    if (end == text || *end != '\0') return false;
    out = (int)value;
    return true;
}

bool parse_args(int argc, char** argv, Options& opt) {
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            std::exit(0);
        }
        const bool has_value = (i + 1 < argc);
        if (arg == "--port" && has_value) {
            opt.port = argv[++i];
        } else if (arg == "--model" && has_value) {
            opt.model = argv[++i];
        } else if (arg == "--input" && has_value) {
            if (!parse_int(argv[++i], opt.input_size)) return false;
        } else if (arg == "--conf" && has_value) {
            if (!parse_float(argv[++i], opt.conf)) return false;
        } else if (arg == "--nms" && has_value) {
            if (!parse_float(argv[++i], opt.nms)) return false;
        } else if (arg == "--threads" && has_value) {
            if (!parse_int(argv[++i], opt.threads)) return false;
        } else if (arg == "--interval" && has_value) {
            if (!parse_int(argv[++i], opt.interval_ms)) return false;
        } else {
            return false;
        }
    }
    return true;
}

// 业务程序上下文：持有串口总线、三路传感器对象和 YOLO 检测器
class EdgeApp {
public:
    explicit EdgeApp(const Options& opt) : opt_(opt) {}

    // 打开 RS485 总线并加载模型，失败抛 device::Error / yolo::Error
    void init() {
        device::Config scfg;
        scfg.port = opt_.port;
        bus_.reset(new device::Bus(scfg));

        ws_.reset(new device::TemperatureHumiditySensor(*bus_));
        light_.reset(new device::LightSensor(*bus_));
        soil_.reset(new device::SoilSensor(*bus_));

        yolo::Config ycfg = yolo::Config::from_model(opt_.model, yolo::ModelType::Auto);
        ycfg.input_size = opt_.input_size;
        ycfg.conf_threshold = opt_.conf;
        ycfg.nms_threshold = opt_.nms;
        ycfg.num_threads = opt_.threads;
        detector_ = yolo::Detector::create(ycfg);

        const yolo::Config& active = detector_->config();
        std::fprintf(stderr,
                     "[edge_app] 初始化完成: 串口=%s  模型=%s  框架=%s  "
                     "input=%d threads=%d\n",
                     opt_.port.c_str(), active.model_path.c_str(),
                     yolo::to_string(active.backend), active.input_size,
                     active.num_threads);
    }

    void run() {
        std::fprintf(stderr, "[edge_app] 进入主循环 (interval=%d ms)\n",
                     opt_.interval_ms);
        while (g_running) {
            step();
            sleep_interruptible(opt_.interval_ms);
        }
        std::fprintf(stderr, "[edge_app] 退出\n");
    }

private:
    // ------------------------------------------------------------------
    // TODO(业务): 毕业设计业务逻辑写在这里（每 interval_ms 执行一次）
    //
    // 可直接使用的对象：
    //   ws_->read()            温湿度 (temperature_c / humidity_pct)
    //   light_->read()         光照   (lux)
    //   soil_->read()          土壤   (temperature_c / moisture_pct / ...)
    //   detector_->predict(img) YOLO 检测 (detections / timing)
    // ------------------------------------------------------------------
    void step() {
        // 占位：业务逻辑尚未接入
    }

    void sleep_interruptible(int ms) {
        const int slice = 100;
        int remain = ms;
        while (remain > 0 && g_running) {
            const int wait_ms = remain > slice ? slice : remain;
            std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
            remain -= wait_ms;
        }
    }

    Options opt_;
    std::unique_ptr<device::Bus> bus_;
    std::unique_ptr<device::TemperatureHumiditySensor> ws_;
    std::unique_ptr<device::LightSensor> light_;
    std::unique_ptr<device::SoilSensor> soil_;
    std::unique_ptr<yolo::Detector> detector_;
};

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    if (!parse_args(argc, argv, opt)) {
        print_usage(argv[0]);
        return 2;
    }
    if (opt.input_size < 32 || opt.threads < 1 || opt.interval_ms < 0) {
        std::fprintf(stderr, "edge_app: 参数取值非法\n");
        return 2;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    try {
        EdgeApp app(opt);
        app.init();
        app.run();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[edge_app] 错误: %s\n", e.what());
        return 1;
    }
    return 0;
}
