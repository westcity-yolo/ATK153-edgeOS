// serial_port.cpp - 跨平台串口实现（POSIX termios / Windows COM）
#include "serial_port.hpp"

#include <sensor/sensor.hpp>

#include <chrono>
#include <cerrno>
#include <cstring>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/serial.h>
#include <sys/ioctl.h>
#endif
#endif

namespace sensor {
namespace detail {
namespace {

bool is_supported_baud(int baud) {
    switch (baud) {
        case 1200:
        case 2400:
        case 4800:
        case 9600:
        case 19200:
        case 38400:
        case 57600:
        case 115200:
            return true;
        default:
            return false;
    }
}

void validate_settings(const SerialSettings& s) {
    if (s.port.empty()) throw Error("serial: port is empty");
    if (!is_supported_baud(s.baudrate))
        throw Error("serial: unsupported baudrate " + std::to_string(s.baudrate) +
                    " (use 1200/2400/4800/9600/19200/38400/57600/115200)");
    if (s.data_bits != 8)
        throw Error("serial: only 8 data bits is supported, got " +
                    std::to_string(s.data_bits));
    if (s.stop_bits != 1 && s.stop_bits != 2)
        throw Error("serial: stop_bits must be 1 or 2, got " +
                    std::to_string(s.stop_bits));
    if (s.parity < 0 || s.parity > 2)
        throw Error("serial: invalid parity value " + std::to_string(s.parity));
}

#ifdef _WIN32

std::string win_error_text(const char* what, DWORD code) {
    char* msg = nullptr;
    const DWORD len = FormatMessageA(
        FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM |
            FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr, code, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
        (LPSTR)&msg, 0, nullptr);
    std::string detail;
    if (len > 0 && msg) {
        detail.assign(msg, len);
        while (!detail.empty() &&
               (detail.back() == '\r' || detail.back() == '\n' ||
                detail.back() == ' '))
            detail.pop_back();
        LocalFree(msg);
    } else {
        detail = "Win32 error " + std::to_string((unsigned long)code);
    }
    return std::string(what) + ": " + detail;
}

#else

std::string errno_text(const char* what) {
    return std::string(what) + ": " + std::strerror(errno);
}

speed_t to_speed(int baud) {
    switch (baud) {
        case 1200:   return B1200;
        case 2400:   return B2400;
        case 4800:   return B4800;
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        default:     throw Error("serial: unsupported baudrate");
    }
}

#endif

}  // namespace

// ---------------------------------------------------------------------------
// 构造 / 析构
// ---------------------------------------------------------------------------

SerialPort::SerialPort(const SerialSettings& settings) {
    validate_settings(settings);

#ifdef _WIN32
    std::string path = settings.port;
    if (path.compare(0, 4, "\\\\.\\") != 0) path = "\\\\.\\" + path;
    HANDLE h = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                           OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE)
        throw Error(win_error_text(("serial: open failed: " + settings.port).c_str(),
                                   GetLastError()));
    handle_ = (void*)h;

    SetupComm(h, 4096, 4096);
    DCB dcb;
    ZeroMemory(&dcb, sizeof(dcb));
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) {
        const DWORD err = GetLastError();
        CloseHandle(h);
        handle_ = nullptr;
        throw Error(win_error_text("serial: GetCommState failed", err));
    }
    dcb.BaudRate = (DWORD)settings.baudrate;
    dcb.ByteSize = (BYTE)settings.data_bits;
    dcb.StopBits = (settings.stop_bits == 2) ? TWOSTOPBITS : ONESTOPBIT;
    dcb.Parity = (settings.parity == 1) ? ODDPARITY
               : (settings.parity == 2) ? EVENPARITY
                                        : NOPARITY;
    dcb.fBinary = TRUE;
    dcb.fParity = (settings.parity != 0) ? TRUE : FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_DISABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fErrorChar = FALSE;
    dcb.fNull = FALSE;
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    dcb.fAbortOnError = FALSE;
    if (!SetCommState(h, &dcb)) {
        const DWORD err = GetLastError();
        CloseHandle(h);
        handle_ = nullptr;
        throw Error(win_error_text("serial: SetCommState failed", err));
    }
    if (settings.rs485_kernel_mode) {
        CloseHandle(h);
        handle_ = nullptr;
        throw Error("serial: rs485_kernel_mode is only supported on Linux");
    }
    COMMTIMEOUTS to;
    ZeroMemory(&to, sizeof(to));
    to.ReadIntervalTimeout = MAXDWORD;
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 1000;
    to.WriteTotalTimeoutMultiplier = 0;
    to.WriteTotalTimeoutConstant = 1000;
    SetCommTimeouts(h, &to);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
#else
    fd_ = ::open(settings.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
        throw Error(errno_text(("serial: open failed: " + settings.port).c_str()));

    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd_, &tty) != 0) {
        const std::string msg = errno_text("serial: tcgetattr failed");
        ::close(fd_);
        fd_ = -1;
        throw Error(msg);
    }
    cfmakeraw(&tty);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CSTOPB;
    if (settings.stop_bits == 2) tty.c_cflag |= CSTOPB;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~PARODD;
    if (settings.parity == 2) {
        tty.c_cflag |= PARENB;
    } else if (settings.parity == 1) {
        tty.c_cflag |= (PARENB | PARODD);
    }
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    const speed_t sp = to_speed(settings.baudrate);
    cfsetispeed(&tty, sp);
    cfsetospeed(&tty, sp);

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        const std::string msg = errno_text("serial: tcsetattr failed");
        ::close(fd_);
        fd_ = -1;
        throw Error(msg);
    }
    tcflush(fd_, TCIOFLUSH);

#ifdef __linux__
    if (settings.rs485_kernel_mode) {
        struct serial_rs485 rs485;
        std::memset(&rs485, 0, sizeof(rs485));
        rs485.flags = SER_RS485_ENABLED;
        if (ioctl(fd_, TIOCSRS485, &rs485) < 0) {
            const std::string msg = errno_text("serial: TIOCSRS485 failed");
            ::close(fd_);
            fd_ = -1;
            throw Error(msg);
        }
    }
#else
    if (settings.rs485_kernel_mode) {
        ::close(fd_);
        fd_ = -1;
        throw Error("serial: rs485_kernel_mode is only supported on Linux");
    }
#endif
#endif
}

SerialPort::~SerialPort() {
#ifdef _WIN32
    if (handle_) {
        CloseHandle((HANDLE)handle_);
        handle_ = nullptr;
    }
#else
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
#endif
}

// ---------------------------------------------------------------------------
// 丢弃残留输入
// ---------------------------------------------------------------------------

void SerialPort::discard_input() {
#ifdef _WIN32
    PurgeComm((HANDLE)handle_, PURGE_RXCLEAR | PURGE_TXCLEAR);
#else
    tcflush(fd_, TCIOFLUSH);
#endif
}

// ---------------------------------------------------------------------------
// 写数据
// ---------------------------------------------------------------------------

void SerialPort::write(const uint8_t* data, size_t size) {
    if (size == 0) return;
#ifdef _WIN32
    COMMTIMEOUTS to;
    ZeroMemory(&to, sizeof(to));
    to.ReadIntervalTimeout = MAXDWORD;
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 1000;
    to.WriteTotalTimeoutMultiplier = 0;
    to.WriteTotalTimeoutConstant = 1000;
    SetCommTimeouts((HANDLE)handle_, &to);
    size_t done = 0;
    while (done < size) {
        DWORD written = 0;
        if (!WriteFile((HANDLE)handle_, data + done, (DWORD)(size - done),
                       &written, nullptr))
            throw Error(win_error_text("serial: write failed", GetLastError()));
        if (written == 0) throw Error("serial: write timed out");
        done += written;
    }
#else
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
    size_t done = 0;
    while (done < size) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) throw Error("serial: write timeout");
        const long remain_ms =
            (long)std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - now)
                .count();
        struct pollfd pfd;
        pfd.fd = fd_;
        pfd.events = POLLOUT;
        pfd.revents = 0;
        const int pr = ::poll(&pfd, 1, (int)(remain_ms > 0 ? remain_ms : 1));
        if (pr < 0) {
            if (errno == EINTR) continue;
            throw Error(errno_text("serial: poll(POLLOUT) failed"));
        }
        if (pr == 0) throw Error("serial: write timeout");
        const ssize_t n = ::write(fd_, data + done, size - done);
        if (n > 0) {
            done += (size_t)n;
        } else if (n < 0 && (errno == EINTR || errno == EAGAIN ||
                             errno == EWOULDBLOCK)) {
            continue;
        } else {
            throw Error(errno_text("serial: write failed"));
        }
    }
#endif
}

// ---------------------------------------------------------------------------
// 读满 size 字节（总超时 timeout_ms）
// ---------------------------------------------------------------------------

void SerialPort::read_exact(uint8_t* data, size_t size, int timeout_ms) {
    if (size == 0) return;
    if (timeout_ms <= 0) timeout_ms = 1;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms);
#ifdef _WIN32
    size_t done = 0;
    while (done < size) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) throw Error("serial: read timeout");
        long remain_ms =
            (long)std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - now)
                .count();
        if (remain_ms < 1) remain_ms = 1;
        COMMTIMEOUTS to;
        ZeroMemory(&to, sizeof(to));
        to.ReadIntervalTimeout = MAXDWORD;
        to.ReadTotalTimeoutMultiplier = 0;
        to.ReadTotalTimeoutConstant = (DWORD)remain_ms;
        to.WriteTotalTimeoutMultiplier = 0;
        to.WriteTotalTimeoutConstant = 1000;
        SetCommTimeouts((HANDLE)handle_, &to);
        DWORD got = 0;
        if (!ReadFile((HANDLE)handle_, data + done, (DWORD)(size - done), &got,
                      nullptr))
            throw Error(win_error_text("serial: read failed", GetLastError()));
        if (got == 0) {
            if (std::chrono::steady_clock::now() >= deadline)
                throw Error("serial: read timeout");
            continue;
        }
        done += got;
    }
#else
    size_t done = 0;
    while (done < size) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) throw Error("serial: read timeout");
        long remain_ms =
            (long)std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - now)
                .count();
        struct pollfd pfd;
        pfd.fd = fd_;
        pfd.events = POLLIN;
        pfd.revents = 0;
        const int pr = ::poll(&pfd, 1, (int)(remain_ms > 0 ? remain_ms : 1));
        if (pr < 0) {
            if (errno == EINTR) continue;
            throw Error(errno_text("serial: poll(POLLIN) failed"));
        }
        if (pr == 0) throw Error("serial: read timeout");
        const ssize_t n = ::read(fd_, data + done, size - done);
        if (n > 0) {
            done += (size_t)n;
        } else if (n == 0) {
            continue;
        } else if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
            continue;
        } else {
            throw Error(errno_text("serial: read failed"));
        }
    }
#endif
}

// ---------------------------------------------------------------------------
// 读取不定长应答：等待首个字节最多 timeout_ms；收到后按空闲间隔 idle_ms 收完
// ---------------------------------------------------------------------------

std::vector<uint8_t> SerialPort::read_available(int timeout_ms, int idle_ms,
                                                size_t max_size) {
    std::vector<uint8_t> out;
    if (max_size == 0) return out;
    if (timeout_ms <= 0) timeout_ms = 1;
    if (idle_ms < 1) idle_ms = 1;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(timeout_ms);

#ifdef _WIN32
    // 首字节：最多等待 timeout_ms
    {
        COMMTIMEOUTS to;
        ZeroMemory(&to, sizeof(to));
        to.ReadIntervalTimeout = MAXDWORD;
        to.ReadTotalTimeoutMultiplier = 0;
        to.ReadTotalTimeoutConstant = (DWORD)timeout_ms;
        to.WriteTotalTimeoutMultiplier = 0;
        to.WriteTotalTimeoutConstant = 1000;
        SetCommTimeouts((HANDLE)handle_, &to);
        uint8_t first = 0;
        DWORD got = 0;
        if (!ReadFile((HANDLE)handle_, &first, 1, &got, nullptr))
            throw Error(win_error_text("serial: read failed", GetLastError()));
        if (got == 0) return out;
        out.push_back(first);
    }
    // 后续字节：相邻字节间隔超过 idle_ms 或已读满即返回
    while (out.size() < max_size) {
        COMMTIMEOUTS to;
        ZeroMemory(&to, sizeof(to));
        to.ReadIntervalTimeout = (DWORD)idle_ms;
        to.ReadTotalTimeoutMultiplier = 0;
        to.ReadTotalTimeoutConstant = 0;
        to.WriteTotalTimeoutMultiplier = 0;
        to.WriteTotalTimeoutConstant = 1000;
        SetCommTimeouts((HANDLE)handle_, &to);
        uint8_t buf[64];
        const size_t want =
            (max_size - out.size() < sizeof(buf)) ? (max_size - out.size())
                                                  : sizeof(buf);
        DWORD got = 0;
        if (!ReadFile((HANDLE)handle_, buf, (DWORD)want, &got, nullptr))
            throw Error(win_error_text("serial: read failed", GetLastError()));
        if (got == 0) break;
        out.insert(out.end(), buf, buf + got);
    }
#else
    while (out.size() < max_size) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) break;
        long wait_ms =
            (long)std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - now)
                .count();
        if (!out.empty() && wait_ms > idle_ms) wait_ms = idle_ms;
        if (wait_ms < 1) wait_ms = 1;

        struct pollfd pfd;
        pfd.fd = fd_;
        pfd.events = POLLIN;
        pfd.revents = 0;
        const int pr = ::poll(&pfd, 1, wait_ms);
        if (pr < 0) {
            if (errno == EINTR) continue;
            throw Error(errno_text("serial: poll(POLLIN) failed"));
        }
        if (pr == 0) break;  // 首字节超时或后续空闲间隔到

        uint8_t buf[64];
        const size_t want =
            (max_size - out.size() < sizeof(buf)) ? (max_size - out.size())
                                                  : sizeof(buf);
        const ssize_t n = ::read(fd_, buf, want);
        if (n > 0) {
            out.insert(out.end(), buf, buf + n);
        } else if (n < 0 && (errno == EINTR || errno == EAGAIN ||
                             errno == EWOULDBLOCK)) {
            continue;
        } else if (n == 0) {
            continue;
        } else {
            throw Error(errno_text("serial: read failed"));
        }
    }
#endif
    return out;
}

}  // namespace detail
}  // namespace sensor
