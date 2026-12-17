// sensor_gz.cpp - 塔石壁挂式王字壳光照传感器 TAS-GZ（RS485 Modbus-RTU）
//
// 协议（说明书 V1.7 §4.3 / §6.1~6.2）:
//   寄存器 0x0007: 光照强度，无符号 16 位，单位 LUX（0~65535），功能码 03/04
//   软件版本号: 特殊指令 FE FE FE 04 11 9F（见 modbus_rtu.cpp）
//   支持功能码 03/04/06/10；串口默认 9600, 8, N, 1
//   请求: [addr] 03 00 07 00 01 CRC
//   应答: [addr] 03 02 [光照高 光照低] CRC
//   例: 01 03 02 02 8F F8 80 -> 0x028F = 655 LUX

#include <sensor/sensor.hpp>

namespace sensor {

constexpr uint16_t LightSensor::kRegIlluminance;

LightSensor::LightSensor(Bus& bus, uint8_t address)
    : bus_(bus), address_(address) {
    if (address < 1 || address > 247)
        throw Error("TAS-GZ: invalid modbus address (must be 1..247)");
}

Light LightSensor::read() {
    const std::vector<uint16_t> regs =
        bus_.read_holding_registers(address_, kRegIlluminance, 1);
    if (regs.size() != 1)
        throw Error("TAS-GZ: unexpected register count");

    Light out;
    out.lux = regs[0];
    return out;
}

VersionInfo LightSensor::read_version() {
    return query_firmware_version(bus_);
}

uint8_t LightSensor::address() const {
    return address_;
}

}  // namespace sensor
