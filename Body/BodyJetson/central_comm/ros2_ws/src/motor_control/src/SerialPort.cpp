#include "SerialPort.h"

#include <rclcpp/logging.hpp>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <chrono>
#include <utility>

namespace {
constexpr int READ_POLL_MS = 50;
constexpr std::chrono::milliseconds WRITE_TIMEOUT{20};
constexpr speed_t BAUD_RATE = B115200;
} // namespace

SerialPort::SerialPort(FrameHandler handler)
    : logger_(rclcpp::get_logger("serial")), handler_(std::move(handler)) {}

SerialPort::~SerialPort() { disconnect(); }

bool SerialPort::connect(const char* port_name) {
    // Copy first: reconnect() may pass port_name_.c_str().
    const std::string name(port_name);
    disconnect();
    port_name_ = name;
    const int fd = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return false;

    termios tty{};
    if (tcgetattr(fd, &tty) != 0) { close(fd); return false; }
    cfmakeraw(&tty);
    tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8 | CREAD | CLOCAL;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | INPCK | IGNPAR);
    tty.c_cc[VTIME] = 0;
    tty.c_cc[VMIN] = 1;
    cfsetispeed(&tty, BAUD_RATE);
    cfsetospeed(&tty, BAUD_RATE);
    if (tcsetattr(fd, TCSANOW, &tty) != 0) { close(fd); return false; }
    // Drop buffered bytes belonging to a previous connection.
    if (tcflush(fd, TCIFLUSH) != 0) { close(fd); return false; }

    serial_port_fd_ = fd;
    connected_ = true;
    try {
        listener_thread_ = std::thread(&SerialPort::listen, this);
    } catch (...) {
        connected_ = false;
        close(serial_port_fd_);
        serial_port_fd_ = -1;
        return false;
    }
    return true;
}

void SerialPort::listen() {
    pico_protocol::Decoder decoder;
    std::array<uint8_t, 256> buffer{};
    pollfd event{serial_port_fd_, POLLIN, 0};
    while (connected_) {
        event.revents = 0;
        const int ready = poll(&event, 1, READ_POLL_MS);
        if (!connected_) break;
        if (ready < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (ready == 0) {
            // Return packets are sent contiguously; abandon a partial idle frame.
            decoder.reset();
            continue;
        }
        if (event.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
        if (!(event.revents & POLLIN)) continue;

        const ssize_t count = read(serial_port_fd_, buffer.data(), buffer.size());
        if (count < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
            break;
        }
        if (count == 0) break;
        for (ssize_t i = 0; i < count; ++i) {
            decoder.push(buffer[static_cast<std::size_t>(i)], [this](const auto& packet) {
                if (connected_ && handler_) handler_(packet);
            });
        }
    }
    // The ROS executor owns reconnect/close. A listener failure must be visible to it.
    if (connected_.exchange(false)) {
        RCLCPP_WARN(logger_, "Pico serial listener stopped; reconnect required");
    }
}

bool SerialPort::write_data(const uint8_t* data, std::size_t size) const {
    if (!connected_) return false;
    // Called only by the single-threaded ROS executor, like connect/disconnect.
    const auto deadline = std::chrono::steady_clock::now() + WRITE_TIMEOUT;
    std::size_t sent = 0;
    while (sent < size && connected_) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        const ssize_t count = write(serial_port_fd_, data + sent, size - sent);
        if (count > 0) { sent += static_cast<std::size_t>(count); continue; }
        if (count < 0 && errno == EINTR) continue;
        if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return false;
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remaining <= 0) return false;
        pollfd event{serial_port_fd_, POLLOUT, 0};
        const int ready = poll(&event, 1, static_cast<int>(remaining));
        if (ready < 0 && errno == EINTR) continue;
        if (ready <= 0 || (event.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
    }
    return sent == size;
}

bool SerialPort::reconnect() {
    if (port_name_.empty()) return false;
    return connect(port_name_.c_str());
}

void SerialPort::disconnect() {
    // Stop the reader and join even if it already reported a disconnect.
    connected_ = false;
    if (listener_thread_.joinable()) listener_thread_.join();
    if (serial_port_fd_ >= 0) {
        close(serial_port_fd_);
        serial_port_fd_ = -1;
    }
}

bool SerialPort::is_connected() const { return connected_; }