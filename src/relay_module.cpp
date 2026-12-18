// relay_module.cpp - Modbus 继电器模块驱动（8 路继电器 + 8 路光耦输入）
// 手册参考: 《Modbus继电器模块详细说明》
//
// 本项目: 模块地址已改为 0x04；仅前 4 路继电器可用（可用路数可配置，最大 8）
// 复用 device::Bus 的 RS485 收发、超时重试与 CRC 校验。
//
// 帧格式（与手册核对）:
//   读继电器状态 FC01:  [addr] 01 00 00 00 N CRC -> [addr] 01 01 [bits] CRC
//   读光耦输入   FC02:  [addr] 02 00 00 00 08 CRC -> [addr] 02 01 [bits] CRC
//   单路开/关    FC05:  [addr] 05 00 0i FF/00 00 CRC（原样回显）
//   全部开/关    FC0F:  [addr] 0F 00 00 00 0N 01 FF/00 CRC
//                       应答 [addr] 0F 00 00 00 0N CRC
//   设备地址     FC03/FC10 固定从机地址 0x00，寄存器 0x0000
//   波特率       FC03/FC10 寄存器 0x03E9（读兼容手册示例的 0x03E8）
//   闪闭/闪断    FC10 起始 0x0003+(channel-1)*5，2 个寄存器（模式 + 延时 0.1s）

#include <device/device.hpp>

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

namespace device {

namespace {

std::string hex_u8(uint8_t value) {
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%02X", (unsigned)value);
    return std::string(buf);
}

std::string hex_u16(uint16_t value) {
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%04X", (unsigned)value);
    return std::string(buf);
}

std::vector<uint8_t> make_frame(const std::vector<uint8_t>& body) {
    std::vector<uint8_t> frame = body;
    const uint16_t crc = modbus_crc16(body.data(), body.size());
    frame.push_back((uint8_t)(crc & 0xFF));
    frame.push_back((uint8_t)((crc >> 8) & 0xFF));
    return frame;
}

// 校验应答帧的 CRC 与 Modbus 异常帧
void verify_frame(const std::vector<uint8_t>& frame, const char* action) {
    if (frame.size() < 5)
        throw Error(std::string("relay: ") + action + ": reply too short (" +
                    std::to_string(frame.size()) + " bytes)");
    const uint16_t got = (uint16_t)frame[frame.size() - 2] |
                         ((uint16_t)frame[frame.size() - 1] << 8);
    const uint16_t calc = modbus_crc16(frame.data(), frame.size() - 2);
    if (got != calc)
        throw Error(std::string("relay: ") + action + ": CRC mismatch (got " +
                    hex_u8((uint8_t)(got & 0xFF)) +
                    hex_u8((uint8_t)(got >> 8)) + ", expect " +
                    hex_u8((uint8_t)(calc & 0xFF)) +
                    hex_u8((uint8_t)(calc >> 8)) + ")");
    if ((frame[1] & 0x80) != 0)
        throw Error(std::string("relay: ") + action +
                    ": modbus exception 0x" + hex_u8(frame[2]));
}

int decode_baudrate(uint16_t code) {
    switch (code) {
        case 0x0002: return 4800;
        case 0x0003: return 9600;
        case 0x0004: return 19200;
        default: return 0;
    }
}

uint16_t encode_baudrate(int baudrate) {
    switch (baudrate) {
        case 4800:  return 0x0002;
        case 9600:  return 0x0003;
        case 19200: return 0x0004;
        default:
            throw Error("relay: unsupported baudrate " +
                        std::to_string(baudrate) +
                        " (supported: 4800/9600/19200)");
    }
}

}  // namespace

RelayModule::RelayModule(Bus& bus, uint8_t address, uint8_t channel_count)
    : bus_(bus), address_(address), channel_count_(channel_count) {
    if (address < 1 || address > 247)
        throw Error("relay: invalid address 0x" + hex_u8(address) +
                    " (must be 1..247)");
    if (channel_count < 1 || channel_count > kRelayMaxChannels)
        throw Error("relay: channel_count must be 1.." +
                    std::to_string((int)kRelayMaxChannels) + ", got " +
                    std::to_string((int)channel_count));
}

uint8_t RelayModule::address() const {
    return address_;
}

uint8_t RelayModule::channel_count() const {
    return channel_count_;
}

void RelayModule::check_channel(uint8_t channel) const {
    if (channel < 1 || channel > channel_count_)
        throw Error("relay: channel " + std::to_string((int)channel) +
                    " out of range (configured 1.." +
                    std::to_string((int)channel_count_) + ")");
}

// ---------------------------------------------------------------------------
// 继电器（手动模式）
// ---------------------------------------------------------------------------

// 模块固件按 8 路设计：FC01/FC0F 必须下发 8 路线圈帧，少发（如 4 路）会被忽略不应答。
// 上层只暴露前 channel_count 路（默认 4 路可用），应答里多余的位直接丢弃。
std::vector<bool> RelayModule::read_relays() {
    const std::vector<bool> all =
        bus_.read_coils(address_, kRelayStartCoil, kRelayMaxChannels);
    if (all.size() < channel_count_)
        throw Error("relay: reply has fewer coils than configured");
    return std::vector<bool>(all.begin(), all.begin() + channel_count_);
}

bool RelayModule::read_relay(uint8_t channel) {
    check_channel(channel);
    return read_relays()[channel - 1];
}

void RelayModule::set_relay(uint8_t channel, bool on) {
    check_channel(channel);
    bus_.write_coil(address_, (uint16_t)(kRelayStartCoil + channel - 1), on);
}

void RelayModule::relay_on(uint8_t channel) {
    set_relay(channel, true);
}

void RelayModule::relay_off(uint8_t channel) {
    set_relay(channel, false);
}

void RelayModule::relay_all_on() {
    // FC0F 固定写 8 路线圈：仅前 channel_count 路置 1，未用通道保持断开(0)
    std::vector<bool> values(kRelayMaxChannels, false);
    std::fill(values.begin(), values.begin() + channel_count_, true);
    bus_.write_coils(address_, kRelayStartCoil, values);
}

void RelayModule::relay_all_off() {
    const std::vector<bool> values(kRelayMaxChannels, false);
    bus_.write_coils(address_, kRelayStartCoil, values);
}

// ---------------------------------------------------------------------------
// 光耦输入
// ---------------------------------------------------------------------------

RelayModule::Optocouplers RelayModule::read_optocouplers() {
    const std::vector<bool> raw = bus_.read_discrete_inputs(
        address_, kOptocouplerStartInput, kOptocouplerCount);
    Optocouplers out;
    out.raw = raw;
    out.high.resize(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
        // 手册: Bit=0 为高电平，Bit=1 为低电平
        out.high[i] = !raw[i];
    }
    return out;
}

// ---------------------------------------------------------------------------
// 闪闭 / 闪断
// ---------------------------------------------------------------------------

uint16_t RelayModule::flash_register(uint8_t channel) const {
    return (uint16_t)(kFlashBaseRegister +
                      (uint16_t)(channel - 1) * kFlashRegisterStride);
}

void RelayModule::flash_close(uint8_t channel, uint32_t delay_ms) {
    check_channel(channel);
    if (delay_ms < 100 || delay_ms > 6553500u)
        throw Error("relay: flash delay must be 100..6553500 ms, got " +
                    std::to_string(delay_ms));
    uint32_t ticks = (delay_ms + 50) / 100;  // 四舍五入到 0.1s
    if (ticks < 1) ticks = 1;
    if (ticks > 0xFFFFu) ticks = 0xFFFFu;
    const std::vector<uint16_t> values = {0x0004, (uint16_t)ticks};
    bus_.write_holding_registers(address_, flash_register(channel), values);
}

void RelayModule::flash_open(uint8_t channel, uint32_t delay_ms) {
    check_channel(channel);
    if (delay_ms < 100 || delay_ms > 6553500u)
        throw Error("relay: flash delay must be 100..6553500 ms, got " +
                    std::to_string(delay_ms));
    uint32_t ticks = (delay_ms + 50) / 100;  // 四舍五入到 0.1s
    if (ticks < 1) ticks = 1;
    if (ticks > 0xFFFFu) ticks = 0xFFFFu;
    const std::vector<uint16_t> values = {0x0002, (uint16_t)ticks};
    bus_.write_holding_registers(address_, flash_register(channel), values);
}

// ---------------------------------------------------------------------------
// 设备地址（固定从机地址 0x00，寄存器 0x0000）
// ---------------------------------------------------------------------------

uint8_t RelayModule::read_address() {
    const std::vector<uint8_t> request =
        make_frame({0x00, 0x03, 0x00, 0x00, 0x00, 0x01});
    const std::vector<uint8_t> frame = bus_.transact_raw(request);
    verify_frame(frame, "read address");
    if (frame.size() != 7 || frame[0] != 0x00 || frame[1] != 0x03 ||
        frame[2] != 0x02)
        throw Error("relay: read address: unexpected reply " + to_hex(frame));
    const uint16_t value = ((uint16_t)frame[3] << 8) | frame[4];
    if (value < 1 || value > 255)
        throw Error("relay: read address: invalid value 0x" + hex_u16(value));
    return (uint8_t)value;
}

void RelayModule::set_address(uint8_t new_address) {
    if (new_address < 1 || new_address > 247)
        throw Error("relay: invalid new address 0x" + hex_u8(new_address) +
                    " (must be 1..247)");
    const std::vector<uint8_t> request =
        make_frame({0x00, 0x10, 0x00, 0x00, 0x00, 0x01, 0x02, 0x00,
                    new_address});
    const std::vector<uint8_t> frame = bus_.transact_raw(request);
    verify_frame(frame, "set address");
    // 实测/手册: 设备原样返回请求帧；标准 FC10 应答为 00 10 00 00 00 01 CRC
    bool ok = (frame.size() == request.size() &&
               std::equal(frame.begin(), frame.end(), request.begin()));
    if (!ok)
        ok = (frame.size() == 8 && frame[0] == 0x00 && frame[1] == 0x10 &&
              frame[2] == 0x00 && frame[3] == 0x00 &&
              frame[4] == 0x00 && frame[5] == 0x01);
    if (!ok)
        throw Error("relay: set address: unexpected reply " + to_hex(frame));
    address_ = new_address;
}

// ---------------------------------------------------------------------------
// 波特率
// ---------------------------------------------------------------------------

int RelayModule::read_baudrate() {
    uint16_t raw = 0;
    bool have_value = false;
    try {
        const std::vector<uint16_t> regs =
            bus_.read_holding_registers(address_, kRegBaudrateRead, 1);
        if (regs.size() == 1) {
            raw = regs[0];
            have_value = true;
        }
    } catch (const Error&) {
        have_value = false;
    }
    int baud = have_value ? decode_baudrate(raw) : 0;
    if (baud == 0) {
        // 手册写波特率用 0x03E9、读示例用 0x03E8，两个地址都尝试
        const std::vector<uint16_t> regs =
            bus_.read_holding_registers(address_, kRegBaudrate, 1);
        if (regs.size() != 1)
            throw Error("relay: read baudrate: unexpected register count");
        raw = regs[0];
        baud = decode_baudrate(raw);
    }
    if (baud == 0)
        throw Error("relay: unsupported baudrate register value 0x" +
                    hex_u16(raw));
    return baud;
}

void RelayModule::set_baudrate(int baudrate) {
    const uint16_t code = encode_baudrate(baudrate);
    const std::vector<uint16_t> values = {code};
    bus_.write_holding_registers(address_, kRegBaudrate, values);
}

}  // namespace device
