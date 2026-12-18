// serial_port.hpp - 跨平台串口封装（内部使用，不对外暴露）
#ifndef DEVICE_SERIAL_PORT_HPP
#define DEVICE_SERIAL_PORT_HPP

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace device {
namespace detail {

struct SerialSettings {
    std::string port;
    int baudrate = 9600;
    int data_bits = 8;
    int stop_bits = 1;
    int parity = 0;          // 0=None, 1=Odd, 2=Even
    bool rs485_kernel_mode = false;
};

class SerialPort {
public:
    // 打开并配置串口；失败抛 device::Error
    explicit SerialPort(const SerialSettings& settings);
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    void discard_input();
    void write(const uint8_t* data, size_t size);
    // 在 timeout_ms 内读满 size 字节，否则抛 device::Error
    void read_exact(uint8_t* data, size_t size, int timeout_ms);
    // 等待并读取应答字节：timeout_ms 内无首个字节返回空；收到首字节后
    // 持续读取直到线路空闲 idle_ms 或达到 max_size（用于长度未知的原始帧）
    std::vector<uint8_t> read_available(int timeout_ms, int idle_ms = 30,
                                        size_t max_size = 512);

private:
#ifdef _WIN32
    void* handle_ = nullptr;
#else
    int fd_ = -1;
#endif
};

}  // namespace detail
}  // namespace device

#endif  // DEVICE_SERIAL_PORT_HPP
