// sensor_soil.cpp - 土壤温湿度/电导率/氮磷钾/pH 传感器（RS485 Modbus-RTU）
//
// 协议（说明书 V2.1 §7.2 / 寄存器表）:
//   实时数据（0x0000 起 8 个保持寄存器，功能码 03）:
//     reg0 温度: 有符号补码，÷10 -> ℃（例 0xFFDD = -35 -> -3.5℃）
//     reg1 湿度: ÷10 -> %
//     reg2 电导率: 原始值 -> uS/cm
//     reg3 盐分: 原始值
//     reg4 氮 / reg5 磷 / reg6 钾: 原始值 -> mg/kg
//     reg7 pH: ÷10 -> pH
//   参数配置寄存器（读写，手册示例用 0x10 写单寄存器）:
//     0x0080 设备地址（1~247；广播地址 0x00 仅单设备时使用）
//     0x0081 波特率（类 BCD 编码: 9600->0x9600、19200->0x1920；支持 1200~38400）
//     0x0082 奇偶校验（0 无 / 1 奇 / 2 偶）
//     0x0083 数据位（8 / 9）
//     0x0084 停止位（1 / 2）
//   模拟量量程（0x00BF 起 4 个寄存器，0.1 单位，有符号/无符号）:
//     0x00BF 温度低值, 0x00C0 温度高值, 0x00C1 湿度低值, 0x00C2 湿度高值
//     例: 0xFE70 = -400 -> -40.0℃, 0x0258 = 600 -> 60.0℃

#include <sensor/sensor.hpp>

#include <cmath>

namespace sensor {

constexpr uint16_t SoilSensor::kRegDataStart;
constexpr uint16_t SoilSensor::kRegDataCount;
constexpr uint16_t SoilSensor::kRegDeviceAddress;
constexpr uint16_t SoilSensor::kRegBaudrate;
constexpr uint16_t SoilSensor::kRegParity;
constexpr uint16_t SoilSensor::kRegDataBits;
constexpr uint16_t SoilSensor::kRegStopBits;
constexpr uint16_t SoilSensor::kRegAnalogRangeStart;
constexpr uint16_t SoilSensor::kRegAnalogRangeCount;

namespace {

void validate_baudrate(int baudrate) {
    switch (baudrate) {
        case 1200:
        case 2400:
        case 4800:
        case 9600:
        case 19200:
        case 38400:
            return;
        default:
            throw Error("SOIL: unsupported baudrate " + std::to_string(baudrate) +
                        " (manual: 1200/2400/4800/9600/19200/38400)");
    }
}

// 0x0081 波特率按类 BCD 十六进制数字存储:
//   9600 -> 0x9600（实机读回值）; 19200 -> 0x1920（手册示例）; 38400 -> 0x3840
uint16_t encode_baudrate(int baudrate) {
    validate_baudrate(baudrate);
    switch (baudrate) {
        case 1200:  return 0x1200;
        case 2400:  return 0x2400;
        case 4800:  return 0x4800;
        case 9600:  return 0x9600;
        case 19200: return 0x1920;
        case 38400: return 0x3840;
        default:    throw Error("SOIL: unsupported baudrate");
    }
}

int decode_baudrate(uint16_t raw) {
    switch (raw) {
        case 0x1200: return 1200;
        case 0x2400: return 2400;
        case 0x4800: return 4800;
        case 0x9600: return 9600;
        case 0x1920: return 19200;
        case 0x3840: return 38400;
        default:     return -1;
    }
}

void validate_parity(Parity parity) {
    switch (parity) {
        case Parity::None:
        case Parity::Odd:
        case Parity::Even:
            return;
        default:
            throw Error("SOIL: invalid parity");
    }
}

void validate_data_bits(int data_bits) {
    if (data_bits != 8 && data_bits != 9)
        throw Error("SOIL: data_bits must be 8 or 9, got " +
                    std::to_string(data_bits));
}

void validate_stop_bits(int stop_bits) {
    if (stop_bits != 1 && stop_bits != 2)
        throw Error("SOIL: stop_bits must be 1 or 2, got " +
                    std::to_string(stop_bits));
}

uint16_t encode_temperature_tenths(float value_c, const char* what) {
    const long raw = std::lround((double)value_c * 10.0);
    if (raw < -32768 || raw > 32767)
        throw Error(std::string("SOIL: ") + what + " out of int16 range: " +
                    std::to_string(value_c));
    return (uint16_t)(int16_t)raw;
}

uint16_t encode_humidity_tenths(float value_pct, const char* what) {
    const long raw = std::lround((double)value_pct * 10.0);
    if (raw < 0 || raw > 65535)
        throw Error(std::string("SOIL: ") + what + " out of uint16 range: " +
                    std::to_string(value_pct));
    return (uint16_t)raw;
}

}  // namespace

SoilSensor::SoilSensor(Bus& bus, uint8_t address)
    : bus_(bus), address_(address) {
    if (address < 1 || address > 247)
        throw Error("SOIL: invalid modbus address (must be 1..247)");
}

Soil SoilSensor::read() {
    const std::vector<uint16_t> regs =
        bus_.read_holding_registers(address_, kRegDataStart, kRegDataCount);
    if (regs.size() != kRegDataCount)
        throw Error("SOIL: unexpected register count");

    Soil out;
    out.temperature_c = (float)(int16_t)regs[0] * 0.1f;
    out.moisture_pct = (float)regs[1] * 0.1f;
    out.conductivity_us_cm = regs[2];
    out.salinity = regs[3];
    out.nitrogen_mg_kg = regs[4];
    out.phosphorus_mg_kg = regs[5];
    out.potassium_mg_kg = regs[6];
    out.ph = (float)regs[7] * 0.1f;
    return out;
}

SoilSensor::AnalogRange SoilSensor::read_analog_range() {
    const std::vector<uint16_t> regs = bus_.read_holding_registers(
        address_, kRegAnalogRangeStart, kRegAnalogRangeCount);
    if (regs.size() != kRegAnalogRangeCount)
        throw Error("SOIL: unexpected analog range register count");

    AnalogRange range;
    range.temperature_low_c = (float)(int16_t)regs[0] * 0.1f;
    range.temperature_high_c = (float)(int16_t)regs[1] * 0.1f;
    range.humidity_low_pct = (float)regs[2] * 0.1f;
    range.humidity_high_pct = (float)regs[3] * 0.1f;
    return range;
}

void SoilSensor::set_analog_range(const AnalogRange& range, bool broadcast) {
    const uint16_t temp_low =
        encode_temperature_tenths(range.temperature_low_c, "temperature_low_c");
    const uint16_t temp_high =
        encode_temperature_tenths(range.temperature_high_c, "temperature_high_c");
    const uint16_t hum_low =
        encode_humidity_tenths(range.humidity_low_pct, "humidity_low_pct");
    const uint16_t hum_high =
        encode_humidity_tenths(range.humidity_high_pct, "humidity_high_pct");

    bus_.write_holding_registers(write_target(broadcast), kRegAnalogRangeStart,
                                 {temp_low, temp_high, hum_low, hum_high});
}

SoilSensor::DeviceConfig SoilSensor::read_device_config() {
    const std::vector<uint16_t> regs = bus_.read_holding_registers(
        address_, kRegDeviceAddress, 5);
    if (regs.size() != 5)
        throw Error("SOIL: unexpected device config register count");

    if (regs[0] < 1 || regs[0] > 247)
        throw Error("SOIL: invalid device address in register 0x0080: " +
                    std::to_string(regs[0]));
    const int decoded_baud = decode_baudrate(regs[1]);
    if (decoded_baud < 0)
        throw Error("SOIL: invalid baudrate register 0x0081 raw value 0x" +
                    std::to_string((unsigned)regs[1]));
    if (regs[2] > 2)
        throw Error("SOIL: invalid parity code in register 0x0082: " +
                    std::to_string(regs[2]));
    if (regs[3] != 8 && regs[3] != 9)
        throw Error("SOIL: invalid data bits in register 0x0083: " +
                    std::to_string(regs[3]));
    if (regs[4] != 1 && regs[4] != 2)
        throw Error("SOIL: invalid stop bits in register 0x0084: " +
                    std::to_string(regs[4]));

    DeviceConfig cfg;
    cfg.address = (uint8_t)regs[0];
    cfg.baudrate = decoded_baud;
    cfg.parity = (Parity)regs[2];
    cfg.data_bits = (int)regs[3];
    cfg.stop_bits = (int)regs[4];
    return cfg;
}

uint8_t SoilSensor::write_target(bool broadcast) const {
    return broadcast ? 0x00 : address_;
}

void SoilSensor::write_config_register(uint16_t reg, uint16_t value,
                                       bool broadcast) {
    // 手册修改地址/波特率示例使用功能码 0x10（写单个寄存器）
    bus_.write_holding_registers(write_target(broadcast), reg, {value});
}

void SoilSensor::set_address(uint8_t new_address, bool broadcast) {
    if (new_address < 1 || new_address > 247)
        throw Error("SOIL: new address must be 1..247, got " +
                    std::to_string((int)new_address));
    write_config_register(kRegDeviceAddress, (uint16_t)new_address, broadcast);
    address_ = new_address;  // 后续请求按新地址通信
}

void SoilSensor::set_baudrate(int baudrate, bool broadcast) {
    // 0x0081 是类 BCD 编码（9600 -> 0x9600），不是二进制数值
    write_config_register(kRegBaudrate, encode_baudrate(baudrate), broadcast);
}

void SoilSensor::set_parity(Parity parity, bool broadcast) {
    validate_parity(parity);
    write_config_register(kRegParity, (uint16_t)(int)parity, broadcast);
}

void SoilSensor::set_data_bits(int data_bits, bool broadcast) {
    validate_data_bits(data_bits);
    write_config_register(kRegDataBits, (uint16_t)data_bits, broadcast);
}

void SoilSensor::set_stop_bits(int stop_bits, bool broadcast) {
    validate_stop_bits(stop_bits);
    write_config_register(kRegStopBits, (uint16_t)stop_bits, broadcast);
}

void SoilSensor::set_serial_config(int baudrate, Parity parity, int data_bits,
                                   int stop_bits, bool broadcast) {
    validate_baudrate(baudrate);
    validate_parity(parity);
    validate_data_bits(data_bits);
    validate_stop_bits(stop_bits);
    // 0x0081~0x0084 连续四个寄存器一次写入（功能码 0x10）
    // 修改波特率后当前串口仍是旧参数，需要 Bus::reopen 切到新参数再通信；
    // 手册备注：改波特率时建议 broadcast=true（总线仅一台设备）避免新旧波特率应答错位。
    bus_.write_holding_registers(write_target(broadcast), kRegBaudrate,
                                 {encode_baudrate(baudrate),
                                  (uint16_t)(int)parity,
                                  (uint16_t)data_bits, (uint16_t)stop_bits});
}

uint8_t SoilSensor::address() const {
    return address_;
}

}  // namespace sensor
