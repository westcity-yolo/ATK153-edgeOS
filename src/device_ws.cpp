// device_ws.cpp - 塔石壁挂式王字壳温湿度传感器 TAS-WS（RS485 Modbus-RTU）
//
// 协议（说明书 V1.6 §4.3 / §6.1~6.5）:
//   寄存器 0x0000: 湿度，无符号，单位 0.1 %RH（0~100%），功能码 03/04
//   寄存器 0x0001: 温度，有符号补码，单位 0.1 ℃（-40~85℃），功能码 03/04
//   寄存器 0x0050: 湿度校准值，读写（03/04/06/10），默认 0，写 FLASH 立即生效
//   寄存器 0x0051: 温度校准值，读写（03/04/06/10），默认 0，写 FLASH 立即生效
//   软件版本号: 特殊指令 FE FE FE 04 11 9F（见 modbus_rtu.cpp）
//   支持功能码 03/04/06/10；串口默认 9600, 8, N, 1
//   请求: [addr] 03 00 00 00 02 CRC
//   应答: [addr] 03 04 [湿度高 湿度低 温度高 温度低] CRC
//   例: 01 03 04 02 92 FF 9B 5A 3D -> 湿度 65.8%，温度 -10.1℃

#include <device/device.hpp>

namespace device {

constexpr uint16_t TemperatureHumiditySensor::kRegHumidity;
constexpr uint16_t TemperatureHumiditySensor::kRegTemperature;
constexpr uint16_t TemperatureHumiditySensor::kRegHumidityCalibration;
constexpr uint16_t TemperatureHumiditySensor::kRegTemperatureCalibration;

TemperatureHumiditySensor::TemperatureHumiditySensor(Bus& bus, uint8_t address)
    : bus_(bus), address_(address) {
    if (address < 1 || address > 247)
        throw Error("TAS-WS: invalid modbus address (must be 1..247)");
}

TemperatureHumidity TemperatureHumiditySensor::read() {
    const std::vector<uint16_t> regs =
        bus_.read_holding_registers(address_, kRegHumidity, 2);
    if (regs.size() != 2)
        throw Error("TAS-WS: unexpected register count");

    TemperatureHumidity out;
    out.humidity_pct = (float)regs[0] * 0.1f;
    out.temperature_c = (float)(int16_t)regs[1] * 0.1f;
    return out;
}

float TemperatureHumiditySensor::read_humidity() {
    const std::vector<uint16_t> regs =
        bus_.read_holding_registers(address_, kRegHumidity, 1);
    if (regs.size() != 1)
        throw Error("TAS-WS: unexpected register count");
    return (float)regs[0] * 0.1f;
}

float TemperatureHumiditySensor::read_temperature() {
    const std::vector<uint16_t> regs =
        bus_.read_holding_registers(address_, kRegTemperature, 1);
    if (regs.size() != 1)
        throw Error("TAS-WS: unexpected register count");
    return (float)(int16_t)regs[0] * 0.1f;
}

TemperatureHumiditySensor::Calibration
TemperatureHumiditySensor::read_calibration() {
    const std::vector<uint16_t> regs = bus_.read_holding_registers(
        address_, kRegHumidityCalibration, 2);
    if (regs.size() != 2)
        throw Error("TAS-WS: unexpected calibration register count");
    Calibration out;
    out.humidity = regs[0];
    out.temperature = regs[1];
    return out;
}

uint16_t TemperatureHumiditySensor::read_humidity_calibration() {
    const std::vector<uint16_t> regs =
        bus_.read_holding_registers(address_, kRegHumidityCalibration, 1);
    if (regs.size() != 1)
        throw Error("TAS-WS: unexpected calibration register count");
    return regs[0];
}

uint16_t TemperatureHumiditySensor::read_temperature_calibration() {
    const std::vector<uint16_t> regs =
        bus_.read_holding_registers(address_, kRegTemperatureCalibration, 1);
    if (regs.size() != 1)
        throw Error("TAS-WS: unexpected calibration register count");
    return regs[0];
}

void TemperatureHumiditySensor::set_humidity_calibration(uint16_t raw_value) {
    // 手册允许 06/10；单寄存器用 0x06
    bus_.write_holding_register(address_, kRegHumidityCalibration, raw_value);
}

void TemperatureHumiditySensor::set_temperature_calibration(uint16_t raw_value) {
    bus_.write_holding_register(address_, kRegTemperatureCalibration, raw_value);
}

void TemperatureHumiditySensor::set_calibration(uint16_t humidity_raw,
                                                uint16_t temperature_raw) {
    // 实机验证：该固件对 0x0050/0x0051 的 0x10 多寄存器写会回异常码 0x02，
    // 因此逐个用 0x06 单寄存器写（手册同样允许 06）。
    set_humidity_calibration(humidity_raw);
    set_temperature_calibration(temperature_raw);
}

VersionInfo TemperatureHumiditySensor::read_version() {
    return query_firmware_version(bus_);
}

uint8_t TemperatureHumiditySensor::address() const {
    return address_;
}

}  // namespace device
