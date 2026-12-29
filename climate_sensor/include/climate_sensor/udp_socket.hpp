#pragma once
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

#include <netinet/in.h>

namespace climate_sensor {

struct Datagram {
    std::span<std::uint8_t> data{}; ///< the part of the buffer that was filled
    sockaddr_in from{};
    std::int64_t received_ns{}; ///< system time, taken by the kernel when the packet arrived
};

/// A UDP socket that is closed with the object. Throws std::system_error when it cannot be opened.
class UdpSocket {
  public:
    /// Port 0 takes any free port.
    explicit UdpSocket(std::uint16_t port);
    ~UdpSocket();
    UdpSocket(const UdpSocket &) = delete;
    UdpSocket &operator=(const UdpSocket &) = delete;

    std::optional<Datagram> receive(std::span<std::uint8_t> buffer,
                                    std::chrono::milliseconds timeout);
    bool send(std::span<const std::uint8_t> data, const sockaddr_in &to);
    std::uint16_t port() const;

  private:
    int fd_{-1};
};

/// Throws std::invalid_argument when `ip` is not an IPv4 address.
sockaddr_in address(const std::string &ip, std::uint16_t port);

/// Nanoseconds since 1970 on the clock of this computer.
std::int64_t system_time_ns();

} // namespace climate_sensor
