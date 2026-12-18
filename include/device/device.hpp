// device.hpp - 塔石 RS485 传感器统一 API（Modbus-RTU）
//
// 支持设备（手册 V1.6 / V1.7 / V2.1）:
//   - 温湿度传感器 TAS-WS  默认地址 0x01
//       0x0000 湿度(只读), 0x0001 温度(只读)
//       0x0050 湿度校准(读写), 0x0051 温度校准(读写)
//       软件版本号: 特殊指令 FE FE FE 04 11 9F
//   - 光照传感器   TAS-GZ  默认地址 0x02
//       0x0007 光照强度(只读)
//       软件版本号: 特殊指令 FE FE FE 04 11 9F
//   - 土壤多参数传感器      默认地址 0x03
//       0x0000~0x0007 连续 8 个数据寄存器（温度/湿度/电导率/盐分/氮/磷/钾/pH）
//       0x0080 设备地址, 0x0081 波特率, 0x0082 奇偶校验,
//       0x0083 数据位, 0x0084 停止位
//       0x00BF~0x00C2 模拟量量程（温度低/高、湿度低/高）
//
// 默认串口参数: 9600, 8, N, 1（三份手册出厂默认一致）
// 三个传感器挂在同一条 RS485 总线上，共用一个 device::Bus，地址不能冲突。
//
// 设计:
//   1. device::Bus 只负责 RS485 串口 + Modbus-RTU 收发（03/04/06/10、广播、原始帧、
//      CRC16、超时重试、串口重配）
//   2. 每个传感器单独一个驱动实现（device_ws / device_gz / device_soil），
//      只负责「读/写手册规定的寄存器 + 按手册换算物理量」
//   3. 对外只暴露本头文件；使用步骤: Bus(cfg) -> 构造传感器(总线, 地址) -> read()
//
// 最小用法:
//     device::Config cfg;
//     cfg.port = "/dev/ttyUSB0";                 // Windows: "COM3"
//     device::Bus bus(cfg);
//     device::TemperatureHumiditySensor th(bus, 0x01);
//     device::LightSensor                light(bus, 0x02);
//     device::SoilSensor                 soil(bus, 0x03);
//
//     device::TemperatureHumidity v = th.read();   // 失败抛 device::Error
//     device::Light               l = light.read();
//     device::Soil                s = soil.read();

#ifndef DEVICE_DEVICE_HPP
#define DEVICE_DEVICE_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace device {

// SDK 内所有失败统一抛 device::Error（继承 std::runtime_error）
class Error : public std::runtime_error {
public:
    explicit Error(const std::string& message) : std::runtime_error(message) {}
};

// 校验位（寄存器值: 0=无, 1=奇, 2=偶）
enum class Parity {
    None = 0,
    Odd = 1,
    Even = 2,
};

// 总线 / 串口配置
struct Config {
    std::string port = "/dev/ttyUSB0";   // Linux: /dev/ttyUSB0 /dev/ttyAS5；Windows: COM3
    int baudrate = 9600;                 // 1200 ~ 115200，手册默认 9600
    int data_bits = 8;                   // 仅支持 8
    int stop_bits = 1;                   // 1 或 2（手册默认 1）
    Parity parity = Parity::None;        // 手册默认无校验

    int timeout_ms = 300;                // 单次等待应答超时
    int retries = 2;                     // 失败重试次数（总尝试次数 = 1 + retries）
    int inter_frame_delay_ms = 5;        // 帧间空闲延时（Modbus-RTU t3.5 余量）

    // Linux 板载 UART 若由内核控制 RS485 收发方向，可设为 true（ioctl TIOCSRS485）。
    // 常见 USB 转 RS485 模块自动控制方向，保持 false 即可。
    bool rs485_kernel_mode = false;
};

// 三个传感器的默认 Modbus 地址（对应本项目分配: 01 / 02 / 03）
constexpr uint8_t kDefaultTemperatureHumidityAddress = 0x01;
constexpr uint8_t kDefaultLightAddress = 0x02;
constexpr uint8_t kDefaultSoilAddress = 0x03;

// ---------------------------------------------------------------------------
// 采集结果
// ---------------------------------------------------------------------------

// 温湿度传感器 TAS-WS
struct TemperatureHumidity {
    float temperature_c = 0.0f;   // 温度 ℃（-40 ~ 85，0.1℃ 分辨率，负数为补码）
    float humidity_pct = 0.0f;    // 相对湿度 %RH（0 ~ 100，0.1%RH 分辨率）
};

// 光照传感器 TAS-GZ
struct Light {
    uint16_t lux = 0;             // 光照强度 LUX（0 ~ 65535）
};

// 土壤多参数传感器（寄存器 0x0000 ~ 0x0007 一次读出）
struct Soil {
    float temperature_c = 0.0f;        // 土壤温度 ℃（0.1℃ 分辨率，负数为补码）
    float moisture_pct = 0.0f;         // 土壤湿度 %（0.1% 分辨率）
    uint16_t conductivity_us_cm = 0;   // 电导率 uS/cm
    uint16_t salinity = 0;             // 盐分（手册未注明单位，按原始值返回）
    uint16_t nitrogen_mg_kg = 0;       // 氮 mg/kg
    uint16_t phosphorus_mg_kg = 0;     // 磷 mg/kg
    uint16_t potassium_mg_kg = 0;      // 钾 mg/kg
    float ph = 0.0f;                   // pH（0.1 分辨率）
};

// 固件版本查询结果（TAS-WS / TAS-GZ 手册「软件版本号」特殊指令）
struct VersionInfo {
    std::vector<uint8_t> raw;    // 原始应答字节
    std::string text;            // 过滤出的可打印 ASCII 文本（若原始应答为文本版本号）
};

// ---------------------------------------------------------------------------
// 公共工具
// ---------------------------------------------------------------------------

// Modbus CRC16（多项式 0xA001，初值 0xFFFF）；报文里低字节在前
uint16_t modbus_crc16(const uint8_t* data, size_t size);

// 字节数组转十六进制文本（便于日志打印，例如 "01 03 04 ..."）
std::string to_hex(const std::vector<uint8_t>& data);

// ---------------------------------------------------------------------------
// Bus: 一条 RS485 总线（串口 + Modbus-RTU 主站）
// 注意: 非线程安全，多线程请自行加锁或每线程独立总线。
// ---------------------------------------------------------------------------
class Bus {
public:
    // 打开并配置串口；失败抛 device::Error
    explicit Bus(const Config& cfg);
    ~Bus();

    Bus(const Bus&) = delete;
    Bus& operator=(const Bus&) = delete;

    const Config& config() const;

    // 用新的串口参数重新打开（例如传感器改完波特率/校验位后调用）
    // 失败抛 device::Error，原配置保持不变
    void reopen(const Config& cfg);

    // 功能码 0x03: 读保持寄存器（地址 1~247，数量 1~125）
    std::vector<uint16_t> read_holding_registers(uint8_t address, uint16_t start,
                                                 uint16_t count);
    // 功能码 0x04: 读输入寄存器（地址 1~247，数量 1~125）
    std::vector<uint16_t> read_input_registers(uint8_t address, uint16_t start,
                                               uint16_t count);

    // 功能码 0x01: 读线圈（地址 1~247，数量 1~2000）
    std::vector<bool> read_coils(uint8_t address, uint16_t start,
                                 uint16_t count);
    // 功能码 0x02: 读离散输入（地址 1~247，数量 1~2000）
    std::vector<bool> read_discrete_inputs(uint8_t address, uint16_t start,
                                           uint16_t count);

    // 功能码 0x06: 写单个保持寄存器
    // address == 0 表示广播（不等待从机应答，仅总线上接一台设备时使用）
    void write_holding_register(uint8_t address, uint16_t reg, uint16_t value);
    // 功能码 0x10: 写多个保持寄存器（数量 1~123）
    // address == 0 表示广播（不等待从机应答）
    void write_holding_registers(uint8_t address, uint16_t start,
                                 const std::vector<uint16_t>& values);

    // 发送任意原始帧并按超时等待返回字节（用于特殊指令，如版本号查询）
    // 不做 CRC/格式校验；timeout_ms < 0 时使用 Config::timeout_ms
    std::vector<uint8_t> transact_raw(const std::vector<uint8_t>& request,
                                      int timeout_ms = -1);

    // 功能码 0x05: 写单个线圈（on=true 对应 0xFF00 闭合；address == 0 广播）
    void write_coil(uint8_t address, uint16_t coil, bool on);
    // 功能码 0x0F: 写多个线圈（address == 0 广播）
    void write_coils(uint8_t address, uint16_t start,
                     const std::vector<bool>& values);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// 软件版本号查询：发送特殊指令 FE FE FE 04 11 9F
// 注意：该指令不带从机地址，总线上接多台设备时会同时应答导致冲突，
//       查询版本时请只保留一台设备（或各自单独上电查询）。
VersionInfo query_firmware_version(Bus& bus);

// ---------------------------------------------------------------------------
// 三个传感器驱动（同一总线，不同地址；每个类只做寄存器读写 + 物理量换算）
// ---------------------------------------------------------------------------

// 温湿度传感器 TAS-WS（说明书 V1.6）
class TemperatureHumiditySensor {
public:
    static constexpr uint16_t kRegHumidity = 0x0000;              // 湿度，只读
    static constexpr uint16_t kRegTemperature = 0x0001;           // 温度，只读
    static constexpr uint16_t kRegHumidityCalibration = 0x0050;   // 湿度校准，读写
    static constexpr uint16_t kRegTemperatureCalibration = 0x0051; // 温度校准，读写

    struct Calibration {
        uint16_t humidity = 0;     // 0x0050 原始值，默认 0
        uint16_t temperature = 0;  // 0x0051 原始值，默认 0
    };

    explicit TemperatureHumiditySensor(
        Bus& bus,
        uint8_t address = kDefaultTemperatureHumidityAddress);

    // 一次读取湿度 + 温度（0x0000 起 2 个寄存器）
    TemperatureHumidity read();
    // 只读湿度（0x0000）或只读温度（0x0001）
    float read_humidity();
    float read_temperature();

    // 校准寄存器（0x0050 / 0x0051，写 FLASH，立即生效，手册未说明单位，按原始值读写）
    Calibration read_calibration();
    uint16_t read_humidity_calibration();
    uint16_t read_temperature_calibration();
    void set_humidity_calibration(uint16_t raw_value);
    void set_temperature_calibration(uint16_t raw_value);
    void set_calibration(uint16_t humidity_raw, uint16_t temperature_raw);

    // 软件版本号查询（特殊指令，建议总线上仅一台设备）
    VersionInfo read_version();

    uint8_t address() const;

private:
    Bus& bus_;
    uint8_t address_;
};

// 光照传感器 TAS-GZ（说明书 V1.7）
class LightSensor {
public:
    static constexpr uint16_t kRegIlluminance = 0x0007;   // 光照强度，只读

    explicit LightSensor(Bus& bus,
                         uint8_t address = kDefaultLightAddress);

    // 读 0x0007 起 1 个寄存器（光照强度 LUX）
    Light read();
    // 软件版本号查询（特殊指令，建议总线上仅一台设备）
    VersionInfo read_version();

    uint8_t address() const;

private:
    Bus& bus_;
    uint8_t address_;
};

// 土壤多参数传感器（说明书 V2.1）
class SoilSensor {
public:
    static constexpr uint16_t kRegDataStart = 0x0000;          // 实时数据起始，8 个
    static constexpr uint16_t kRegDataCount = 8;
    static constexpr uint16_t kRegDeviceAddress = 0x0080;      // 设备地址
    static constexpr uint16_t kRegBaudrate = 0x0081;           // 波特率（类 BCD 编码: 9600 -> 0x9600）
    static constexpr uint16_t kRegParity = 0x0082;             // 0 无 / 1 奇 / 2 偶
    static constexpr uint16_t kRegDataBits = 0x0083;           // 8 / 9（手册值）
    static constexpr uint16_t kRegStopBits = 0x0084;           // 1 / 2
    static constexpr uint16_t kRegAnalogRangeStart = 0x00BF;   // 模拟量量程起始，4 个
    static constexpr uint16_t kRegAnalogRangeCount = 4;

    // 模拟量量程（0x00BF 温度低值, 0x00C0 温度高值, 0x00C1 湿度低值, 0x00C2 湿度高值）
    struct AnalogRange {
        float temperature_low_c = 0.0f;
        float temperature_high_c = 0.0f;
        float humidity_low_pct = 0.0f;
        float humidity_high_pct = 0.0f;
    };

    // 设备参数（0x0080~0x0084）
    struct DeviceConfig {
        uint8_t address = kDefaultSoilAddress;
        int baudrate = 9600;
        Parity parity = Parity::None;
        int data_bits = 8;
        int stop_bits = 1;
    };

    explicit SoilSensor(Bus& bus,
                        uint8_t address = kDefaultSoilAddress);

    // 实时数据：0x0000 起 8 个保持寄存器
    Soil read();

    // 模拟量量程：读/写 0x00BF~0x00C2
    AnalogRange read_analog_range();
    void set_analog_range(const AnalogRange& range, bool broadcast = false);

    // 设备参数：读 0x0080~0x0084
    DeviceConfig read_device_config();

    // 修改设备参数（写后保存 FLASH，修改地址/串口参数后需按新参数通信）
    // broadcast = true 时使用广播地址 0x00 发送（不等待应答，仅总线上接一台设备时使用）
    // 改完地址后本对象缓存的 address() 会自动更新为 new_address。
    void set_address(uint8_t new_address, bool broadcast = false);
    void set_baudrate(int baudrate, bool broadcast = false);   // 1200/2400/4800/9600/19200/38400
    void set_parity(Parity parity, bool broadcast = false);
    void set_data_bits(int data_bits, bool broadcast = false); // 8 或 9（手册值）
    void set_stop_bits(int stop_bits, bool broadcast = false); // 1 或 2
    // 一次写 0x0081~0x0084 四项串口参数；改波特率后需用 Bus::reopen 切到新参数
    void set_serial_config(int baudrate, Parity parity, int data_bits,
                           int stop_bits, bool broadcast = false);

    uint8_t address() const;

private:
    uint8_t write_target(bool broadcast) const;
    void write_config_register(uint16_t reg, uint16_t value, bool broadcast);

    Bus& bus_;
    uint8_t address_;
};

// ---------------------------------------------------------------------------
// Modbus 继电器模块（8 路继电器 + 8 路光耦输入，手册《Modbus继电器模块详细说明》）
//
// 本项目硬件配置:
//   - 模块地址已改为 0x04（出厂默认 0xFF；避开传感器地址 01/02/03）
//   - 只有前 4 路继电器可用，可用路数由构造参数 channel_count 配置（默认 4）
//   - 继电器通道号从 1 开始，范围 1..channel_count
//
// 寄存器/线圈（手册）:
//   线圈 0x0000~0x0007      #1~#8 继电器: 0=断开 1=闭合（FC01/05/0F）
//   离散输入 0x0000~0x0007  #1~#8 光耦输入: 0=高电平 1=低电平（FC02）
//   保持寄存器 0x0000       设备地址（固定用从机地址 0x00 读写: FC03/FC10）
//   保持寄存器 0x03E8/0x03E9 波特率（0x0002=4800 0x0003=9600 0x0004=19200）
//   闪闭/闪断（FC10 写 2 个寄存器）:
//       #1~#8 起始地址 0x0003 + (channel-1)*5
//       寄存器 1: 0x0004=闪闭（闭合后延时自动断开）
//                 0x0002=闪断（断开后延时自动闭合）
//       寄存器 2: 延时 0x0001~0xFFFF，单位 0.1s
// ---------------------------------------------------------------------------
constexpr uint8_t kDefaultRelayAddress = 0x04;     // 本项目已改好的地址
constexpr uint8_t kDefaultRelayChannels = 4;       // 仅前 4 路继电器可用

class RelayModule {
public:
    static constexpr uint8_t kRelayMaxChannels = 8;             // 模块硬件最多 8 路
    static constexpr uint8_t kOptocouplerCount = 8;             // 8 路光耦输入
    static constexpr uint16_t kRelayStartCoil = 0x0000;         // #1 继电器线圈地址
    static constexpr uint16_t kOptocouplerStartInput = 0x0000;  // #1 光耦输入地址
    static constexpr uint16_t kRegDeviceAddress = 0x0000;       // 设备地址寄存器
    static constexpr uint16_t kRegBaudrateRead = 0x03E8;        // 手册读波特率指令地址
    static constexpr uint16_t kRegBaudrate = 0x03E9;            // 手册写波特率指令地址
    static constexpr uint16_t kFlashBaseRegister = 0x0003;      // #1 闪闭/闪断起始寄存器
    static constexpr uint16_t kFlashRegisterStride = 5;         // 每路间隔 5 个寄存器

    // 光耦输入状态
    struct Optocouplers {
        std::vector<bool> raw;   // 手册原始位（bit=0 高电平, bit=1 低电平）
        std::vector<bool> high;  // 换算结果: true=高电平
    };

    // address: 模块地址（1..247）；channel_count: 可用继电器路数（1..8，默认 4）
    explicit RelayModule(Bus& bus,
                         uint8_t address = kDefaultRelayAddress,
                         uint8_t channel_count = kDefaultRelayChannels);

    uint8_t address() const;
    uint8_t channel_count() const;

    // ---- 继电器（手动模式，通道号 1..channel_count）----
    // 注意: 模块固件按 8 路设计，总线帧固定 8 路线圈（FC01/FC0F 少发会被忽略）；
    //       本类只暴露前 channel_count 路（默认 4），应答多余位丢弃；FC0F 按手册发 8 路全 1/全 0。
    // 读全部可用通道状态（线圈 0x0000 起固定读 8 路，取前 channel_count 位）
    std::vector<bool> read_relays();
    // 读单路状态（内部按 8 路帧读，取对应位）
    bool read_relay(uint8_t channel);
    // 单路开/关（FC05）
    void set_relay(uint8_t channel, bool on);
    void relay_on(uint8_t channel);
    void relay_off(uint8_t channel);
    // 全部可用通道开/关（FC0F 固定下发 8 路线圈帧，全开=8 路全 1 / 全关=8 路全 0）
    void relay_all_on();
    void relay_all_off();

    // ---- 光耦输入（读 8 路）----
    Optocouplers read_optocouplers();

    // ---- 闪闭 / 闪断（通道号 1..channel_count）----
    // flash_close: 继电器闭合 delay_ms 后自动断开（闪闭）
    // flash_open : 继电器断开 delay_ms 后自动闭合（闪断）
    // delay_ms 范围 100..6553500，按 0.1s 四舍五入写入（手册单位 0.1s）
    void flash_close(uint8_t channel, uint32_t delay_ms);
    void flash_open(uint8_t channel, uint32_t delay_ms);

    // ---- 设备地址（保持寄存器 0x0000，固定用从机地址 0x00 访问）----
    // set_address: 写入新地址 1..247，成功后本对象 address() 同步更新
    uint8_t read_address();
    void set_address(uint8_t new_address);

    // ---- 波特率（仅支持 4800 / 9600 / 19200）----
    // 修改后需断电重启设备，并用新波特率重新打开总线（Bus::reopen）
    int read_baudrate();
    void set_baudrate(int baudrate);

private:
    void check_channel(uint8_t channel) const;
    uint16_t flash_register(uint8_t channel) const;

    Bus& bus_;
    uint8_t address_;
    uint8_t channel_count_;
};

}  // namespace device

#endif  // DEVICE_DEVICE_HPP
