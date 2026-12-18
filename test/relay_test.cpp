// ============================================================================
// relay_test.cpp - Modbus 继电器模块（8 路继电器 + 8 路光耦）完整示例
//
// 本项目配置：模块地址已改为 0x04（出厂 0xFF），仅前 4 路继电器可用；
// 可用路数用 --channels 配置（默认 4，最大 8），通道号从 1 开始。
//
// 编译: ./scripts/build_device.sh（主机） 或 ./scripts/build_arm.sh（ARM 板端）
// 运行（板端 RS485 节点 /dev/ttyAS5）:
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --status
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --on 1
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --off 1
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --all-on
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --all-off
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --flash-close 1 2000
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --flash-open 1 3000
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --info
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --read-addr
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --set-addr 4
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --read-baud
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --set-baud 9600
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --status --loop 0 --interval 1000
//
// 多个动作按命令行顺序执行，例如:
//   /mnt/UDISK/relay_test --port /dev/ttyAS5 --all-off --on 1 --status
// ============================================================================

#include <device/device.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

namespace {

struct Action {
    enum Kind {
        Status,
        On,
        Off,
        AllOn,
        AllOff,
        FlashClose,
        FlashOpen,
        Info,
        ReadAddress,
        SetAddress,
        ReadBaudrate,
        SetBaudrate
    };
    Kind kind = Status;
    int channel = 0;
    uint32_t value = 0;
};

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
    uint8_t relay_address = device::kDefaultRelayAddress;  // 0x04
    int channels = device::kDefaultRelayChannels;          // 4（仅前 4 路可用）
    int loops = 1;          // 0 = 无限循环
    int interval_ms = 1000;
    std::vector<Action> actions;
};

void print_usage(const char* program) {
    std::printf(
        "Usage: %s [options] [actions...]\n"
        "  --port <path>       串口设备，默认 /dev/ttyUSB0（板载 T153: /dev/ttyAS5；Windows 如 COM3）\n"
        "  --baud <n>          波特率，默认 9600（继电器支持 4800/9600/19200）\n"
        "  --timeout <ms>      单次应答超时，默认 300\n"
        "  --retries <n>       失败重试次数，默认 2\n"
        "  --frame-delay <ms>  帧间空闲延时，默认 5（干扰大时加大到 20~50）\n"
        "  --addr <n>          继电器模块地址，默认 0x04（支持 1 或 0x04）\n"
        "  --channels <n>      可用继电器路数（硬件仅前 4 路，默认 4，最大 8）\n"
        "  --loop <n>          动作执行轮数，默认 1；0 = 无限循环\n"
        "  --interval <ms>     每轮间隔毫秒，默认 1000\n"
        "\n动作（按命令行顺序执行；不指定动作时默认 --status）:\n"
        "  --status                读继电器状态 + 光耦输入状态\n"
        "  --on <ch>               手动模式闭合指定继电器（通道 1..channels）\n"
        "  --off <ch>              手动模式断开指定继电器\n"
        "  --all-on                闭合全部可用通道（前 channels 路，逐路 FC05）\n"
        "  --all-off               断开全部可用通道\n"
        "  --flash-close <ch> <ms> 闪闭: 闭合 ms 后自动断开（100..6553500ms）\n"
        "  --flash-open <ch> <ms>  闪断: 断开 ms 后自动闭合\n"
        "  --info                  读取模块地址与波特率\n"
        "  --read-addr             读取设备地址（固定用从机地址 0x00）\n"
        "  --set-addr <n>          修改设备地址（1..247），成功后后续动作用新地址\n"
        "  --read-baud             读取波特率\n"
        "  --set-baud <n>          修改波特率（4800/9600/19200），需断电重启生效\n"
        "  -h, --help              显示帮助\n",
        program);
}

long parse_number(const std::string& option, const char* text, long min_value,
                  long max_value) {
    char* end = nullptr;
    const long value = std::strtol(text, &end, 0);  // 自动识别十进制 / 0x 十六进制
    if (end == text || *end != '\0' || value < min_value || value > max_value)
        throw device::Error("invalid value for " + option + ": " + text +
                            " (expect " + std::to_string(min_value) + ".." +
                            std::to_string(max_value) + ")");
    return value;
}

Options parse_args(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&](const std::string& name) -> const char* {
            if (i + 1 >= argc)
                throw device::Error("missing value for " + name);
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
        } else if (arg == "--addr") {
            opt.relay_address = (uint8_t)parse_number(arg, next(arg), 1, 247);
        } else if (arg == "--channels") {
            opt.channels = (int)parse_number(arg, next(arg), 1, 8);
        } else if (arg == "--loop") {
            opt.loops = (int)parse_number(arg, next(arg), 0, 1000000);
        } else if (arg == "--interval") {
            opt.interval_ms = (int)parse_number(arg, next(arg), 0, 3600000);
        } else if (arg == "--status") {
            Action a;
            a.kind = Action::Status;
            opt.actions.push_back(a);
        } else if (arg == "--on" || arg == "--off") {
            Action a;
            a.kind = (arg == "--on") ? Action::On : Action::Off;
            a.channel = (int)parse_number(arg, next(arg), 1, 8);
            opt.actions.push_back(a);
        } else if (arg == "--all-on") {
            Action a;
            a.kind = Action::AllOn;
            opt.actions.push_back(a);
        } else if (arg == "--all-off") {
            Action a;
            a.kind = Action::AllOff;
            opt.actions.push_back(a);
        } else if (arg == "--flash-close" || arg == "--flash-open") {
            Action a;
            a.kind = (arg == "--flash-close") ? Action::FlashClose
                                              : Action::FlashOpen;
            a.channel = (int)parse_number(arg, next(arg), 1, 8);
            a.value = (uint32_t)parse_number(arg, next(arg), 100, 6553500);
            opt.actions.push_back(a);
        } else if (arg == "--info") {
            Action a;
            a.kind = Action::Info;
            opt.actions.push_back(a);
        } else if (arg == "--read-addr") {
            Action a;
            a.kind = Action::ReadAddress;
            opt.actions.push_back(a);
        } else if (arg == "--set-addr") {
            Action a;
            a.kind = Action::SetAddress;
            a.value = (uint32_t)parse_number(arg, next(arg), 1, 247);
            opt.actions.push_back(a);
        } else if (arg == "--read-baud") {
            Action a;
            a.kind = Action::ReadBaudrate;
            opt.actions.push_back(a);
        } else if (arg == "--set-baud") {
            Action a;
            a.kind = Action::SetBaudrate;
            const int baud = (int)parse_number(arg, next(arg), 1200, 115200);
            if (baud != 4800 && baud != 9600 && baud != 19200)
                throw device::Error("invalid value for --set-baud: " +
                                    std::to_string(baud) +
                                    " (supported: 4800/9600/19200)");
            a.value = (uint32_t)baud;
            opt.actions.push_back(a);
        } else {
            throw device::Error("unknown option: " + arg);
        }
    }
    if (opt.actions.empty()) {
        Action a;
        a.kind = Action::Status;
        opt.actions.push_back(a);
    }
    return opt;
}

device::Config make_config(const Options& opt) {
    device::Config cfg;
    cfg.port = opt.port;
    cfg.baudrate = opt.baudrate;
    cfg.data_bits = 8;
    cfg.stop_bits = 1;
    cfg.parity = device::Parity::None;
    cfg.timeout_ms = opt.timeout_ms;
    cfg.retries = opt.retries;
    cfg.inter_frame_delay_ms = opt.frame_delay_ms;
    cfg.rs485_kernel_mode = false;
    return cfg;
}

void print_status(device::RelayModule& relay) {
    try {
        const std::vector<bool> states = relay.read_relays();
        std::printf("[RELAY addr=0x%02X channels=%u] relays:",
                    relay.address(), (unsigned)relay.channel_count());
        for (size_t i = 0; i < states.size(); ++i) {
            std::printf(" #%u=%s", (unsigned)(i + 1),
                        states[i] ? "ON" : "OFF");
        }
        std::printf("\n");
    } catch (const std::exception& e) {
        std::printf("[RELAY] read relays ERROR: %s\n", e.what());
    }

    try {
        const device::RelayModule::Optocouplers op = relay.read_optocouplers();
        std::printf("[RELAY] optocouplers:");
        uint8_t raw_mask = 0;
        for (size_t i = 0; i < op.high.size(); ++i) {
            if (op.raw[i]) raw_mask |= (uint8_t)(1u << i);
            std::printf(" #%u=%s", (unsigned)(i + 1),
                        op.high[i] ? "HIGH" : "LOW");
        }
        std::printf("  (raw=0x%02X, manual bit: 0=high 1=low)\n",
                    (unsigned)raw_mask);
    } catch (const std::exception& e) {
        std::printf("[RELAY] read optocouplers ERROR: %s\n", e.what());
    }
}

void execute_action(device::RelayModule& relay, const Action& action) {
    switch (action.kind) {
        case Action::Status:
            print_status(relay);
            break;
        case Action::On:
            relay.relay_on((uint8_t)action.channel);
            std::printf("[RELAY] #%d ON (manual mode)\n", action.channel);
            break;
        case Action::Off:
            relay.relay_off((uint8_t)action.channel);
            std::printf("[RELAY] #%d OFF (manual mode)\n", action.channel);
            break;
        case Action::AllOn:
            relay.relay_all_on();
            std::printf("[RELAY] channels 1..%u ON\n",
                        (unsigned)relay.channel_count());
            break;
        case Action::AllOff:
            relay.relay_all_off();
            std::printf("[RELAY] channels 1..%u OFF\n",
                        (unsigned)relay.channel_count());
            break;
        case Action::FlashClose:
            relay.flash_close((uint8_t)action.channel, action.value);
            std::printf("[RELAY] #%d flash-close: ON for %u ms then auto OFF\n",
                        action.channel, (unsigned)action.value);
            break;
        case Action::FlashOpen:
            relay.flash_open((uint8_t)action.channel, action.value);
            std::printf("[RELAY] #%d flash-open: OFF for %u ms then auto ON\n",
                        action.channel, (unsigned)action.value);
            break;
        case Action::Info:
            std::printf("[INFO] RELAY channels=%u\n",
                        (unsigned)relay.channel_count());
            try {
                std::printf("[INFO] RELAY address=0x%02X\n",
                            relay.read_address());
            } catch (const std::exception& e) {
                std::printf("[INFO] read address ERROR: %s\n", e.what());
            }
            try {
                std::printf("[INFO] RELAY baudrate=%d\n",
                            relay.read_baudrate());
            } catch (const std::exception& e) {
                std::printf("[INFO] read baudrate ERROR: %s\n", e.what());
            }
            break;
        case Action::ReadAddress:
            std::printf("[RELAY] address=0x%02X\n", relay.read_address());
            break;
        case Action::SetAddress:
            relay.set_address((uint8_t)action.value);
            std::printf("[RELAY] address set to 0x%02X (object address updated)\n",
                        relay.address());
            break;
        case Action::ReadBaudrate:
            std::printf("[RELAY] baudrate=%d\n", relay.read_baudrate());
            break;
        case Action::SetBaudrate:
            relay.set_baudrate((int)action.value);
            std::printf("[RELAY] baudrate set to %d "
                        "(power-cycle device, then reopen bus with --baud %d)\n",
                        (int)action.value, (int)action.value);
            break;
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

    int failures = 0;
    try {
        const device::Config cfg = make_config(opt);
        device::Bus bus(cfg);
        device::RelayModule relay(bus, opt.relay_address, (uint8_t)opt.channels);

        std::printf("port=%s baud=%d timeout=%dms retries=%d "
                    "relay_addr=0x%02X channels=%d\n",
                    cfg.port.c_str(), cfg.baudrate, cfg.timeout_ms,
                    cfg.retries, relay.address(),
                    (int)relay.channel_count());

        for (int round = 1; opt.loops == 0 || round <= opt.loops; ++round) {
            if (opt.loops == 0 || opt.loops > 1)
                std::printf("\n=== round %d ===\n", round);
            for (size_t i = 0; i < opt.actions.size(); ++i) {
                try {
                    execute_action(relay, opt.actions[i]);
                } catch (const std::exception& e) {
                    std::printf("[RELAY] ERROR: %s\n", e.what());
                    ++failures;
                }
            }
            if (opt.loops != 0 && round >= opt.loops) break;
            if (opt.interval_ms > 0)
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(opt.interval_ms));
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s: ERROR: %s\n", argv[0], e.what());
        return 1;
    }
    return failures ? 1 : 0;
}
