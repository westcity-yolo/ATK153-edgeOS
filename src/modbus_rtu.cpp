// modbus_rtu.cpp - RS485 + Modbus-RTU 主站实现（CRC16 / 超时重试 / 广播 / 异常码）
#include <sensor/sensor.hpp>

#include "serial_port.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

namespace sensor {

// ---------------------------------------------------------------------------
// CRC16 (Modbus) 与文本工具
// ---------------------------------------------------------------------------

uint16_t modbus_crc16(const uint8_t* data, size_t size) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)data[i];
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x0001) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

std::string to_hex(const std::vector<uint8_t>& data) {
    static const char* kDigits = "0123456789ABCDEF";
    std::string out;
    out.reserve(data.size() * 3);
    for (size_t i = 0; i < data.size(); ++i) {
        if (i) out.push_back(' ');
        out.push_back(kDigits[(data[i] >> 4) & 0x0F]);
        out.push_back(kDigits[data[i] & 0x0F]);
    }
    return out;
}

namespace {

void sleep_ms(int ms) {
    if (ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

std::string hex_u8(uint8_t value) {
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%02X", (unsigned)value);
    return std::string(buf);
}

void append_u16(std::vector<uint8_t>& out, uint16_t value) {
    out.push_back((uint8_t)((value >> 8) & 0xFF));
    out.push_back((uint8_t)(value & 0xFF));
}

uint16_t read_u16(const std::vector<uint8_t>& frame, size_t pos) {
    return (uint16_t)(((uint16_t)frame[pos] << 8) | (uint16_t)frame[pos + 1]);
}

std::vector<uint8_t> append_crc(std::vector<uint8_t> body) {
    const uint16_t crc = modbus_crc16(body.data(), body.size());
    body.push_back((uint8_t)(crc & 0xFF));
    body.push_back((uint8_t)((crc >> 8) & 0xFF));
    return body;
}

std::string exception_text(uint8_t code) {
    const char* desc = "unknown error";
    switch (code) {
        case 0x01: desc = "illegal function"; break;
        case 0x02: desc = "illegal data address"; break;
        case 0x03: desc = "illegal data value"; break;
        case 0x04: desc = "slave device failure"; break;
        case 0x05: desc = "acknowledge"; break;
        case 0x06: desc = "slave device busy"; break;
        case 0x08: desc = "memory parity error"; break;
        case 0x0A: desc = "gateway path unavailable"; break;
        case 0x0B: desc = "gateway target device failed to respond"; break;
        default: break;
    }
    return "modbus: exception 0x" + hex_u8(code) + " (" + desc + ")";
}

// 读操作要求单播地址 1..247；写操作允许 0（广播，无应答）
void validate_address(uint8_t address, bool allow_broadcast) {
    if (address == 0 && allow_broadcast) return;
    if (address < 1 || address > 247)
        throw Error("modbus: invalid slave address 0x" + hex_u8(address) +
                    (allow_broadcast ? " (must be 0(broadcast) or 1..247)"
                                     : " (must be 1..247)"));
}

detail::SerialSettings make_serial_settings(const Config& cfg) {
    if (cfg.timeout_ms <= 0) throw Error("bus: timeout_ms must be > 0");
    if (cfg.retries < 0) throw Error("bus: retries must be >= 0");
    if (cfg.inter_frame_delay_ms < 0)
        throw Error("bus: inter_frame_delay_ms must be >= 0");

    detail::SerialSettings s;
    s.port = cfg.port;
    s.baudrate = cfg.baudrate;
    s.data_bits = cfg.data_bits;
    s.stop_bits = cfg.stop_bits;
    switch (cfg.parity) {
        case Parity::None: s.parity = 0; break;
        case Parity::Odd:  s.parity = 1; break;
        case Parity::Even: s.parity = 2; break;
        default: throw Error("bus: invalid parity");
    }
    s.rs485_kernel_mode = cfg.rs485_kernel_mode;
    return s;
}

std::string version_printable(const std::vector<uint8_t>& raw) {
    std::string text;
    for (size_t i = 0; i < raw.size(); ++i) {
        const uint8_t b = raw[i];
        if (b == '\n' || b == '\r' || b == '\t' || (b >= 0x20 && b <= 0x7E))
            text.push_back((char)b);
    }
    // 去掉首尾空白/控制字符
    size_t begin = 0;
    while (begin < text.size() &&
           (unsigned char)text[begin] <= ' ')
        ++begin;
    size_t end = text.size();
    while (end > begin && (unsigned char)text[end - 1] <= ' ')
        --end;
    return text.substr(begin, end - begin);
}

}  // namespace

// ---------------------------------------------------------------------------
// Bus::Impl
// ---------------------------------------------------------------------------

struct Bus::Impl {
    Config cfg;
    std::unique_ptr<detail::SerialPort> port;

    explicit Impl(const Config& c) : cfg(c) {
        port.reset(new detail::SerialPort(make_serial_settings(cfg)));
    }

    void reopen(const Config& c) {
        // 先尝试打开新串口；失败时保持原配置和原串口不动
        std::unique_ptr<detail::SerialPort> next(
            new detail::SerialPort(make_serial_settings(c)));
        port = std::move(next);
        cfg = c;
    }

    // 广播写：发送后不等待应答（从机不应答广播帧）
    void send_broadcast(const std::vector<uint8_t>& request) {
        sleep_ms(std::max(cfg.inter_frame_delay_ms, 10));
        port->discard_input();
        port->write(request.data(), request.size());
        sleep_ms(std::max(cfg.inter_frame_delay_ms, 10));
    }

    // 发送请求并接收一帧应答；expected_data_bytes >= 0 表示读应答
    // （应答第 3 字节为数据字节数：读寄存器 count*2，读线圈/离散输入 (count+7)/8），
    // expected_data_bytes < 0 表示写应答（固定 8 字节）
    std::vector<uint8_t> exchange(const std::vector<uint8_t>& request,
                                  uint8_t address, uint8_t func,
                                  int expected_data_bytes) {
        const int attempts = cfg.retries + 1;
        std::string last_error;

        for (int attempt = 0; attempt < attempts; ++attempt) {
            try {
                port->discard_input();
                port->write(request.data(), request.size());

                uint8_t head[3];
                port->read_exact(head, sizeof(head), cfg.timeout_ms);
                if (head[0] != address)
                    throw Error("modbus: reply slave address mismatch (got 0x" +
                                hex_u8(head[0]) + ", expect 0x" +
                                hex_u8(address) + ")");

                std::vector<uint8_t> frame(head, head + sizeof(head));
                if (head[1] == (uint8_t)(func | 0x80)) {
                    // 异常应答: 地址 功能码|0x80 异常码 CRC(2)
                    uint8_t tail[2];
                    port->read_exact(tail, sizeof(tail), cfg.timeout_ms);
                    frame.push_back(tail[0]);
                    frame.push_back(tail[1]);
                } else {
                    if (head[1] != func)
                        throw Error("modbus: reply function mismatch (got 0x" +
                                    hex_u8(head[1]) + ", expect 0x" +
                                    hex_u8(func) + ")");
                    if (expected_data_bytes >= 0) {
                        if ((int)head[2] != expected_data_bytes)
                            throw Error("modbus: unexpected byte count " +
                                        std::to_string((int)head[2]) +
                                        " (expect " +
                                        std::to_string(expected_data_bytes) + ")");
                        std::vector<uint8_t> rest((size_t)head[2] + 2);
                        port->read_exact(rest.data(), rest.size(), cfg.timeout_ms);
                        frame.insert(frame.end(), rest.begin(), rest.end());
                    } else {
                        // 0x06 / 0x10 正常应答共 8 字节，已读 3 字节
                        uint8_t rest[5];
                        port->read_exact(rest, sizeof(rest), cfg.timeout_ms);
                        frame.insert(frame.end(), rest, rest + sizeof(rest));
                    }
                }

                if (frame.size() < 5)
                    throw Error("modbus: reply too short");
                const uint16_t got_crc = (uint16_t)frame[frame.size() - 2] |
                                         ((uint16_t)frame[frame.size() - 1] << 8);
                const uint16_t calc_crc =
                    modbus_crc16(frame.data(), frame.size() - 2);
                if (got_crc != calc_crc)
                    throw Error("modbus: CRC mismatch (got 0x" +
                                hex_u8((uint8_t)(got_crc & 0xFF)) +
                                hex_u8((uint8_t)(got_crc >> 8)) + ", expect 0x" +
                                hex_u8((uint8_t)(calc_crc & 0xFF)) +
                                hex_u8((uint8_t)(calc_crc >> 8)) + ")");
                if (frame[1] == (uint8_t)(func | 0x80))
                    throw Error(exception_text(frame[2]));

                sleep_ms(cfg.inter_frame_delay_ms);
                return frame;
            } catch (const Error& e) {
                last_error = e.what();
                if (attempt + 1 < attempts) sleep_ms(cfg.inter_frame_delay_ms);
            }
        }
        throw Error("modbus: no valid response after " +
                    std::to_string(attempts) + " attempt(s) [addr=0x" +
                    hex_u8(address) + " func=0x" + hex_u8(func) + "]: " +
                    last_error);
    }

    std::vector<uint16_t> read_registers(uint8_t address, uint8_t func,
                                         uint16_t start, uint16_t count) {
        validate_address(address, false);
        if (count < 1 || count > 125)
            throw Error("modbus: register count must be 1..125, got " +
                        std::to_string((int)count));

        std::vector<uint8_t> body;
        body.push_back(address);
        body.push_back(func);
        append_u16(body, start);
        append_u16(body, count);
        const std::vector<uint8_t> request = append_crc(body);

        const std::vector<uint8_t> frame =
            exchange(request, address, func, (int)(count * 2));

        std::vector<uint16_t> regs;
        regs.reserve(count);
        for (uint16_t i = 0; i < count; ++i)
            regs.push_back(read_u16(frame, 3 + (size_t)i * 2));
        return regs;
    }

    void write_single(uint8_t address, uint16_t reg, uint16_t value) {
        validate_address(address, true);
        std::vector<uint8_t> body;
        body.push_back(address);
        body.push_back(0x06);
        append_u16(body, reg);
        append_u16(body, value);
        const std::vector<uint8_t> request = append_crc(body);
        if (address == 0) {
            send_broadcast(request);
            return;
        }
        const std::vector<uint8_t> frame =
            exchange(request, address, 0x06, -1);
        if (frame.size() != 8 || read_u16(frame, 2) != reg ||
            read_u16(frame, 4) != value)
            throw Error("modbus: write single register echo mismatch");
    }

    void write_multiple(uint8_t address, uint16_t start,
                        const std::vector<uint16_t>& values) {
        validate_address(address, true);
        if (values.empty() || values.size() > 123)
            throw Error("modbus: write register count must be 1..123, got " +
                        std::to_string((int)values.size()));
        std::vector<uint8_t> body;
        body.push_back(address);
        body.push_back(0x10);
        append_u16(body, start);
        append_u16(body, (uint16_t)values.size());
        body.push_back((uint8_t)(values.size() * 2));
        for (size_t i = 0; i < values.size(); ++i) append_u16(body, values[i]);
        const std::vector<uint8_t> request = append_crc(body);
        if (address == 0) {
            send_broadcast(request);
            return;
        }
        const std::vector<uint8_t> frame =
            exchange(request, address, 0x10, -1);
        if (frame.size() != 8 || read_u16(frame, 2) != start ||
            read_u16(frame, 4) != (uint16_t)values.size())
            throw Error("modbus: write multiple registers echo mismatch");
    }

    std::vector<bool> read_bits(uint8_t address, uint8_t func,
                                uint16_t start, uint16_t count) {
        validate_address(address, false);
        if (count < 1 || count > 2000)
            throw Error("modbus: bit count must be 1..2000, got " +
                        std::to_string((int)count));

        std::vector<uint8_t> body;
        body.push_back(address);
        body.push_back(func);
        append_u16(body, start);
        append_u16(body, count);
        const std::vector<uint8_t> request = append_crc(body);

        const int data_bytes = (int)((count + 7) / 8);
        const std::vector<uint8_t> frame =
            exchange(request, address, func, data_bytes);

        std::vector<bool> bits;
        bits.reserve(count);
        for (uint16_t i = 0; i < count; ++i) {
            const uint8_t byte = frame[3 + i / 8];
            bits.push_back(((byte >> (i % 8)) & 1) != 0);
        }
        return bits;
    }

    void write_coil(uint8_t address, uint16_t coil, bool on) {
        validate_address(address, true);
        const uint16_t value = on ? 0xFF00 : 0x0000;
        std::vector<uint8_t> body;
        body.push_back(address);
        body.push_back(0x05);
        append_u16(body, coil);
        append_u16(body, value);
        const std::vector<uint8_t> request = append_crc(body);
        if (address == 0) {
            send_broadcast(request);
            return;
        }
        const std::vector<uint8_t> frame =
            exchange(request, address, 0x05, -1);
        if (frame.size() != 8 || read_u16(frame, 2) != coil ||
            read_u16(frame, 4) != value)
            throw Error("modbus: write coil echo mismatch");
    }

    void write_coils(uint8_t address, uint16_t start,
                     const std::vector<bool>& values) {
        validate_address(address, true);
        if (values.empty() || values.size() > 1968)
            throw Error("modbus: write coil count must be 1..1968, got " +
                        std::to_string((int)values.size()));
        const size_t bytes = (values.size() + 7) / 8;
        std::vector<uint8_t> data(bytes, 0);
        for (size_t i = 0; i < values.size(); ++i) {
            if (values[i]) data[i / 8] |= (uint8_t)(1u << (i % 8));
        }
        std::vector<uint8_t> body;
        body.push_back(address);
        body.push_back(0x0F);
        append_u16(body, start);
        append_u16(body, (uint16_t)values.size());
        body.push_back((uint8_t)bytes);
        body.insert(body.end(), data.begin(), data.end());
        const std::vector<uint8_t> request = append_crc(body);
        if (address == 0) {
            send_broadcast(request);
            return;
        }
        const std::vector<uint8_t> frame =
            exchange(request, address, 0x0F, -1);
        if (frame.size() != 8 || read_u16(frame, 2) != start ||
            read_u16(frame, 4) != (uint16_t)values.size())
            throw Error("modbus: write coils echo mismatch");
    }

    std::vector<uint8_t> transact_raw(const std::vector<uint8_t>& request,
                                      int timeout_ms) {
        if (request.empty()) throw Error("modbus: raw request is empty");
        if (timeout_ms < 0) timeout_ms = cfg.timeout_ms;
        const int attempts = cfg.retries + 1;
        std::vector<uint8_t> response;
        for (int attempt = 0; attempt < attempts; ++attempt) {
            port->discard_input();
            port->write(request.data(), request.size());
            response = port->read_available(timeout_ms);
            sleep_ms(cfg.inter_frame_delay_ms);
            if (!response.empty()) return response;
            if (attempt + 1 < attempts) sleep_ms(cfg.inter_frame_delay_ms);
        }
        throw Error("modbus: raw request got no response after " +
                    std::to_string(attempts) + " attempt(s)");
    }
};

// ---------------------------------------------------------------------------
// Bus 对外接口
// ---------------------------------------------------------------------------

Bus::Bus(const Config& cfg) : impl_(new Impl(cfg)) {}

Bus::~Bus() = default;

const Config& Bus::config() const {
    return impl_->cfg;
}

void Bus::reopen(const Config& cfg) {
    impl_->reopen(cfg);
}

std::vector<uint16_t> Bus::read_holding_registers(uint8_t address,
                                                  uint16_t start,
                                                  uint16_t count) {
    return impl_->read_registers(address, 0x03, start, count);
}

std::vector<uint16_t> Bus::read_input_registers(uint8_t address,
                                                uint16_t start,
                                                uint16_t count) {
    return impl_->read_registers(address, 0x04, start, count);
}

void Bus::write_holding_register(uint8_t address, uint16_t reg,
                                 uint16_t value) {
    impl_->write_single(address, reg, value);
}

void Bus::write_holding_registers(uint8_t address, uint16_t start,
                                  const std::vector<uint16_t>& values) {
    impl_->write_multiple(address, start, values);
}

std::vector<bool> Bus::read_coils(uint8_t address, uint16_t start,
                                  uint16_t count) {
    return impl_->read_bits(address, 0x01, start, count);
}

std::vector<bool> Bus::read_discrete_inputs(uint8_t address, uint16_t start,
                                            uint16_t count) {
    return impl_->read_bits(address, 0x02, start, count);
}

void Bus::write_coil(uint8_t address, uint16_t coil, bool on) {
    impl_->write_coil(address, coil, on);
}

void Bus::write_coils(uint8_t address, uint16_t start,
                      const std::vector<bool>& values) {
    impl_->write_coils(address, start, values);
}

std::vector<uint8_t> Bus::transact_raw(const std::vector<uint8_t>& request,
                                       int timeout_ms) {
    return impl_->transact_raw(request, timeout_ms);
}

// ---------------------------------------------------------------------------
// 软件版本号查询（TAS-WS V1.6 §6.5 / TAS-GZ V1.7 §6.2 特殊指令）
// ---------------------------------------------------------------------------

VersionInfo query_firmware_version(Bus& bus) {
    static const uint8_t kCmd[6] = {0xFE, 0xFE, 0xFE, 0x04, 0x11, 0x9F};
    VersionInfo info;
    info.raw = bus.transact_raw(std::vector<uint8_t>(kCmd, kCmd + sizeof(kCmd)));
    info.text = version_printable(info.raw);
    return info;
}

}  // namespace sensor
