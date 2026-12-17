// ============================================================================
// sensor_test.cpp - 三个 RS485 传感器完整示例
//
// 同一份代码用 sensor::Bus 打开一条 RS485 总线，再挂三个传感器:
//   - 温湿度传感器  TAS-WS  地址 0x01（数据 0x0000 起 2 个、校准 0x0050/0x0051）
//   - 光照传感器    TAS-GZ  地址 0x02（数据 0x0007）
//   - 土壤多参数    传感器  地址 0x03（数据 0x0000 起 8 个、参数 0x0080~0x0084、
//                                    模拟量量程 0x00BF~0x00C2）
//
// 编译: cmake -B build && cmake --build build
// 运行:
//   Linux:   ./build/sensor_test --port /dev/ttyUSB0
//     板端:  ./build/sensor_test --port /dev/ttyAS5
//   Windows: sensor_test.exe --port COM3
//   ./build/sensor_test --port /dev/ttyUSB0 --loop 0 --interval 2000   # 持续采集
//   ./build/sensor_test --port /dev/ttyAS5 --info                      # 附带参数信息
//   ./build/sensor_test --port /dev/ttyAS5 --info --version            # 查询版本号
//   ./build/sensor_test --port /dev/ttyAS5 --set-ws-calib 0 0          # 写温湿度校准
//   ./build/sensor_test --port /dev/ttyAS5 --set-soil-range -40 60 0 100
//   ./build/sensor_test --port /dev/ttyAS5 --set-soil-addr 3
//   ./build/sensor_test --port /dev/ttyAS5 --set-soil-serial 9600 none 8 1 --broadcast
// ============================================================================

#include <sensor/sensor.hpp>

#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

namespace {

struct Options {
#ifdef _WIN32
    std::string port = "COM3";
#else
    std::string port = "/dev/ttyUSB0";
#endif
    int baudrate = 9600;
    int timeout_ms = 300;
    int retries = 2;
    int frame_delay_ms = 5;
    uint8_t ws_address = sensor::kDefaultTemperatureHumidityAddress;  // 0x01
    uint8_t gz_address = sensor::kDefaultLightAddress;                // 0x02
    uint8_t soil_address = sensor::kDefaultSoilAddress;               // 0x03
    int loops = 1;          // 0 = 无限循环
    int interval_ms = 1000; // 每轮间隔（loop > 1 或无限循环时生效）

    // 扩展功能（默认只采集）
    bool show_info = false;
    bool show_version = false;
    bool broadcast = false;

    bool set_ws_calib = false;
    uint16_t ws_calib_humidity = 0;
    uint16_t ws_calib_temperature = 0;

    bool set_soil_range = false;
    float soil_temp_low = 0.0f;
    float soil_temp_high = 0.0f;
    float soil_hum_low = 0.0f;
    float soil_hum_high = 0.0f;

    bool set_soil_addr = false;
    int new_soil_addr = 3;

    bool set_soil_serial = false;
    int soil_baud = 9600;
    sensor::Parity soil_parity = sensor::Parity::None;
    int soil_data_bits = 8;
    int soil_stop_bits = 1;
};

void print_usage(const char* program) {
    std::printf(
        "Usage: %s [options]\n"
        "  --port <path>      串口设备，默认 /dev/ttyUSB0（板载 T153: /dev/ttyAS5 或 /dev/ttyAS7；Windows 如 COM3）\n"
        "  --baud <n>         波特率，默认 9600\n"
        "  --timeout <ms>     单次应答超时，默认 300\n"
        "  --retries <n>      失败重试次数，默认 2\n"
        "  --frame-delay <ms> 帧间空闲延时，默认 5（总线干扰大时可加大到 20~50）\n"
        "  --ws-addr <n>      温湿度传感器地址，默认 0x01（支持 1 或 0x01）\n"
        "  --gz-addr <n>      光照传感器地址，默认 0x02\n"
        "  --soil-addr <n>    土壤传感器地址，默认 0x03\n"
        "  --loop <n>         采集轮数，默认 1；0 = 无限循环\n"
        "  --interval <ms>    每轮间隔毫秒，默认 1000\n"
        "  --info             采集前打印：温湿度校准值、土壤参数、土壤模拟量量程\n"
        "  --version          查询软件版本号（特殊指令无地址，总线只留一台设备时可靠）\n"
        "  --broadcast        写配置时使用广播地址 0x00（无应答，总线上只接一台设备）\n"
        "  --set-ws-calib <h> <t>          写温湿度校准寄存器 0x0050/0x0051（原始值）\n"
        "  --set-soil-range <tl> <th> <hl> <hh>  写土壤模拟量量程（℃ / %%）\n"
        "  --set-soil-addr <n>             修改土壤传感器地址 0x0080\n"
        "  --set-soil-serial <baud> <none|odd|even> <databits> <stopbits>\n"
        "                                  修改土壤 0x0081~0x0084，写后需按新参数重连\n"
        "  -h, --help         显示帮助\n",
        program);
}

long parse_number(const std::string& option, const char* text, long min_value,
                  long max_value) {
    char* end = nullptr;
    const long value = std::strtol(text, &end, 0);  // 自动识别十进制 / 0x 十六进制
    if (end == text || *end != '\0' || value < min_value || value > max_value)
        throw sensor::Error("invalid value for " + option + ": " + text +
                            " (expect " + std::to_string(min_value) + ".." +
                            std::to_string(max_value) + ")");
    return value;
}

float parse_float(const std::string& option, const char* text, float min_value,
                  float max_value) {
    char* end = nullptr;
    const float value = std::strtof(text, &end);
    if (end == text || *end != '\0' || !std::isfinite(value) ||
        value < min_value || value > max_value)
        throw sensor::Error("invalid value for " + option + ": " + text);
    return value;
}

std::string to_lower(std::string s) {
    for (size_t i = 0; i < s.size(); ++i)
        s[i] = (char)std::tolower((unsigned char)s[i]);
    return s;
}

sensor::Parity parse_parity(const std::string& option, const char* text) {
    const std::string p = to_lower(text);
    if (p == "none" || p == "n") return sensor::Parity::None;
    if (p == "odd" || p == "o") return sensor::Parity::Odd;
    if (p == "even" || p == "e") return sensor::Parity::Even;
    throw sensor::Error("invalid parity for " + option + ": " + text +
                        " (use none|odd|even)");
}

Options parse_args(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&](const std::string& name) -> const char* {
            if (i + 1 >= argc)
                throw sensor::Error("missing value for " + name);
            return argv[++i];
        };
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            std::exit(0);
        } else if (arg == "--port") {
            opt.port = next(arg);
        } else if (arg == "--baud") {
            opt.baudrate = (int)parse_number(arg, next(arg), 1200, 115200);
        } else if (arg == "--timeout") {
            opt.timeout_ms = (int)parse_number(arg, next(arg), 10, 10000);
        } else if (arg == "--retries") {
            opt.retries = (int)parse_number(arg, next(arg), 0, 10);
        } else if (arg == "--frame-delay") {
            opt.frame_delay_ms = (int)parse_number(arg, next(arg), 0, 1000);
        } else if (arg == "--ws-addr") {
            opt.ws_address = (uint8_t)parse_number(arg, next(arg), 1, 247);
        } else if (arg == "--gz-addr") {
            opt.gz_address = (uint8_t)parse_number(arg, next(arg), 1, 247);
        } else if (arg == "--soil-addr") {
            opt.soil_address = (uint8_t)parse_number(arg, next(arg), 1, 247);
        } else if (arg == "--loop") {
            opt.loops = (int)parse_number(arg, next(arg), 0, 1000000);
        } else if (arg == "--interval") {
            opt.interval_ms = (int)parse_number(arg, next(arg), 0, 3600000);
        } else if (arg == "--info") {
            opt.show_info = true;
        } else if (arg == "--version") {
            opt.show_version = true;
        } else if (arg == "--broadcast") {
            opt.broadcast = true;
        } else if (arg == "--set-ws-calib") {
            opt.set_ws_calib = true;
            opt.ws_calib_humidity =
                (uint16_t)parse_number(arg, next(arg), 0, 65535);
            opt.ws_calib_temperature =
                (uint16_t)parse_number(arg, next(arg), 0, 65535);
        } else if (arg == "--set-soil-range") {
            opt.set_soil_range = true;
            opt.soil_temp_low = parse_float(arg, next(arg), -3276.8f, 3276.7f);
            opt.soil_temp_high = parse_float(arg, next(arg), -3276.8f, 3276.7f);
            opt.soil_hum_low = parse_float(arg, next(arg), 0.0f, 6553.5f);
            opt.soil_hum_high = parse_float(arg, next(arg), 0.0f, 6553.5f);
        } else if (arg == "--set-soil-addr") {
            opt.set_soil_addr = true;
            opt.new_soil_addr = (int)parse_number(arg, next(arg), 1, 247);
        } else if (arg == "--set-soil-serial") {
            opt.set_soil_serial = true;
            opt.soil_baud =
                (int)parse_number(arg, next(arg), 1200, 38400);
            opt.soil_parity = parse_parity(arg, next(arg));
            opt.soil_data_bits = (int)parse_number(arg, next(arg), 8, 9);
            opt.soil_stop_bits = (int)parse_number(arg, next(arg), 1, 2);
        } else {
            throw sensor::Error("unknown option: " + arg);
        }
    }
    return opt;
}

// 把命令行参数填进 SDK 的 Config（集成到自己的工程时也照着这样填）
sensor::Config make_config(const Options& opt) {
    sensor::Config cfg;
    cfg.port = opt.port;
    cfg.baudrate = opt.baudrate;
    cfg.data_bits = 8;
    cfg.stop_bits = 1;
    cfg.parity = sensor::Parity::None;
    cfg.timeout_ms = opt.timeout_ms;
    cfg.retries = opt.retries;
    cfg.inter_frame_delay_ms = opt.frame_delay_ms;
    cfg.rs485_kernel_mode = false;  // 板载 UART 需内核控制 RS485 时可改 true
    return cfg;
}

const char* parity_name(sensor::Parity parity) {
    switch (parity) {
        case sensor::Parity::None: return "none";
        case sensor::Parity::Odd:  return "odd";
        case sensor::Parity::Even: return "even";
        default: return "?";
    }
}

void read_all(sensor::TemperatureHumiditySensor& ws,
              sensor::LightSensor& light, sensor::SoilSensor& soil) {
    int ok_count = 0;

    try {
        const sensor::TemperatureHumidity v = ws.read();
        std::printf("[TAS-WS   addr=0x%02X] temperature=%6.1f C   humidity=%5.1f %%RH\n",
                    ws.address(), v.temperature_c, v.humidity_pct);
        ++ok_count;
    } catch (const std::exception& e) {
        std::printf("[TAS-WS   addr=0x%02X] ERROR: %s\n", ws.address(), e.what());
    }

    try {
        const sensor::Light v = light.read();
        std::printf("[TAS-GZ   addr=0x%02X] illuminance=%u LUX\n",
                    light.address(), (unsigned)v.lux);
        ++ok_count;
    } catch (const std::exception& e) {
        std::printf("[TAS-GZ   addr=0x%02X] ERROR: %s\n", light.address(), e.what());
    }

    try {
        const sensor::Soil v = soil.read();
        std::printf(
            "[SOIL     addr=0x%02X] temp=%5.1f C  moisture=%5.1f %%  EC=%u uS/cm  "
            "salinity=%u  N=%u mg/kg  P=%u mg/kg  K=%u mg/kg  pH=%.1f\n",
            soil.address(), v.temperature_c, v.moisture_pct,
            (unsigned)v.conductivity_us_cm, (unsigned)v.salinity,
            (unsigned)v.nitrogen_mg_kg, (unsigned)v.phosphorus_mg_kg,
            (unsigned)v.potassium_mg_kg, v.ph);
        ++ok_count;
    } catch (const std::exception& e) {
        std::printf("[SOIL     addr=0x%02X] ERROR: %s\n", soil.address(), e.what());
    }

    std::printf("[summary] %d/3 sensors ok\n", ok_count);
}

void print_info(sensor::TemperatureHumiditySensor& ws,
                sensor::LightSensor& light, sensor::SoilSensor& soil,
                bool show_version) {
    try {
        const sensor::TemperatureHumiditySensor::Calibration c =
            ws.read_calibration();
        std::printf("[INFO] TAS-WS calibration: humidity_raw=%u temperature_raw=%u\n",
                    (unsigned)c.humidity, (unsigned)c.temperature);
    } catch (const std::exception& e) {
        std::printf("[INFO] TAS-WS calibration ERROR: %s\n", e.what());
    }

    try {
        const sensor::SoilSensor::DeviceConfig c = soil.read_device_config();
        std::printf("[INFO] SOIL config: address=0x%02X baud=%d parity=%s "
                    "data_bits=%d stop_bits=%d\n",
                    (unsigned)c.address, c.baudrate, parity_name(c.parity),
                    c.data_bits, c.stop_bits);
    } catch (const std::exception& e) {
        std::printf("[INFO] SOIL config ERROR: %s\n", e.what());
    }

    try {
        const sensor::SoilSensor::AnalogRange r = soil.read_analog_range();
        std::printf("[INFO] SOIL analog range: temperature=%.1f..%.1f C  "
                    "humidity=%.1f..%.1f %%\n",
                    r.temperature_low_c, r.temperature_high_c,
                    r.humidity_low_pct, r.humidity_high_pct);
    } catch (const std::exception& e) {
        std::printf("[INFO] SOIL analog range ERROR: %s\n", e.what());
    }

    if (show_version) {
        std::printf("[VERSION] note: special command FE FE FE 04 11 9F has no "
                    "slave address; keep only ONE sensor on the bus\n");
        try {
            const sensor::VersionInfo v = ws.read_version();
            std::printf("[VERSION] TAS-WS  raw=(%s) text=\"%s\"\n",
                        sensor::to_hex(v.raw).c_str(), v.text.c_str());
        } catch (const std::exception& e) {
            std::printf("[VERSION] TAS-WS  ERROR: %s\n", e.what());
        }
        try {
            const sensor::VersionInfo v = light.read_version();
            std::printf("[VERSION] TAS-GZ  raw=(%s) text=\"%s\"\n",
                        sensor::to_hex(v.raw).c_str(), v.text.c_str());
        } catch (const std::exception& e) {
            std::printf("[VERSION] TAS-GZ  ERROR: %s\n", e.what());
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    try {
        opt = parse_args(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s: %s\n\n", argv[0], e.what());
        print_usage(argv[0]);
        return 2;
    }

    try {
        const sensor::Config cfg = make_config(opt);
        sensor::Bus bus(cfg);

        // 地址按项目约定 01 / 02 / 03；可在构造函数里传其他地址
        sensor::TemperatureHumiditySensor ws(bus, opt.ws_address);
        sensor::LightSensor light(bus, opt.gz_address);
        sensor::SoilSensor soil(bus, opt.soil_address);

        std::printf("port=%s baud=%d timeout=%dms retries=%d addresses: ws=0x%02X "
                    "gz=0x%02X soil=0x%02X\n",
                    cfg.port.c_str(), cfg.baudrate, cfg.timeout_ms, cfg.retries,
                    ws.address(), light.address(), soil.address());

        // ---- 配置类操作（显式传 --set-* 才会执行，会写入设备 FLASH）----
        if (opt.set_ws_calib) {
            ws.set_calibration(opt.ws_calib_humidity, opt.ws_calib_temperature);
            std::printf("[SET] TAS-WS calibration written: humidity_raw=%u "
                        "temperature_raw=%u\n",
                        (unsigned)opt.ws_calib_humidity,
                        (unsigned)opt.ws_calib_temperature);
        }

        if (opt.set_soil_range) {
            sensor::SoilSensor::AnalogRange r;
            r.temperature_low_c = opt.soil_temp_low;
            r.temperature_high_c = opt.soil_temp_high;
            r.humidity_low_pct = opt.soil_hum_low;
            r.humidity_high_pct = opt.soil_hum_high;
            soil.set_analog_range(r, opt.broadcast);
            std::printf("[SET] SOIL analog range written: temperature=%.1f..%.1f C "
                        "humidity=%.1f..%.1f %%\n",
                        r.temperature_low_c, r.temperature_high_c,
                        r.humidity_low_pct, r.humidity_high_pct);
        }

        if (opt.set_soil_addr) {
            soil.set_address((uint8_t)opt.new_soil_addr, opt.broadcast);
            std::printf("[SET] SOIL address written: now 0x%02X%s\n",
                        soil.address(),
                        opt.broadcast ? " (broadcast 0x00, no reply)" : "");
        }

        if (opt.set_soil_serial) {
            soil.set_serial_config(opt.soil_baud, opt.soil_parity,
                                   opt.soil_data_bits, opt.soil_stop_bits,
                                   opt.broadcast);
            std::printf("[SET] SOIL serial config written: baud=%d parity=%s "
                        "data_bits=%d stop_bits=%d%s\n",
                        opt.soil_baud, parity_name(opt.soil_parity),
                        opt.soil_data_bits, opt.soil_stop_bits,
                        opt.broadcast ? " (broadcast 0x00, no reply)" : "");
            std::printf("[SET] reopen bus with: --baud %d (serial 8%s%d)\n",
                        opt.soil_baud,
                        opt.soil_parity == sensor::Parity::Odd ? "O"
                        : opt.soil_parity == sensor::Parity::Even ? "E" : "N",
                        opt.soil_stop_bits);
            return 0;  // 串口参数已变，当前总线仍为旧参数，退出让用户重连
        }

        if (opt.show_info || opt.show_version)
            print_info(ws, light, soil, opt.show_version);

        for (int round = 1; opt.loops == 0 || round <= opt.loops; ++round) {
            std::printf("\n=== round %d ===\n", round);
            read_all(ws, light, soil);
            if (opt.loops != 0 && round >= opt.loops) break;
            if (opt.interval_ms > 0)
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(opt.interval_ms));
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s: ERROR: %s\n", argv[0], e.what());
        return 1;
    }
    return 0;
}
