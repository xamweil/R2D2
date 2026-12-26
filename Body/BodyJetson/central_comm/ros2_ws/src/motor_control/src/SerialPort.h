#pragma once
#include "pico_protocol.h"
#include <rclcpp/logger.hpp>

#include <atomic>
#include <cstdint>
#include <cstddef>
#include <functional>
#include <string>
#include <thread>

class SerialPort {
public:
    using FrameHandler = std::function<void(const pico_protocol::Packet&)>;
    explicit SerialPort(FrameHandler handler = {});
    ~SerialPort();
    bool write_data(const uint8_t *data, std::size_t size) const;
    bool connect(const char *port_name);
    bool reconnect();
    void disconnect();
    [[nodiscard]] bool is_connected() const;

private:
    void listen();

    const rclcpp::Logger logger_;
    FrameHandler handler_;
    std::string port_name_;
    int serial_port_fd_ = -1;
    std::thread listener_thread_;
    std::atomic<bool> connected_{false};
};
