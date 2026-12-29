#include "climate_sensor/udp_socket.hpp"

#include <array>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace climate_sensor {

UdpSocket::UdpSocket(std::uint16_t port) : fd_{::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)} {
    if (fd_ < 0) {
        throw std::system_error{errno, std::generic_category(), "UDP socket"};
    }
    const int on{1};
    ::setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof on);
    const sockaddr_in local{address("0.0.0.0", port)};
    if (::bind(fd_, reinterpret_cast<const sockaddr *>(&local), sizeof local) != 0) {
        const int error{errno};
        ::close(fd_);
        throw std::system_error{error, std::generic_category(), "UDP port " + std::to_string(port)};
    }
}

UdpSocket::~UdpSocket() { ::close(fd_); }

std::optional<Datagram> UdpSocket::receive(std::span<std::uint8_t> buffer,
                                           std::chrono::milliseconds timeout) {
    pollfd waiting{fd_, POLLIN, 0};
    if (::poll(&waiting, 1, static_cast<int>(timeout.count())) <= 0) {
        return std::nullopt;
    }
    Datagram datagram{};
    alignas(cmsghdr) std::array<char, 128> control{};
    iovec part{buffer.data(), buffer.size()};
    msghdr message{};
    message.msg_name = &datagram.from;
    message.msg_namelen = sizeof datagram.from;
    message.msg_iov = &part;
    message.msg_iovlen = 1;
    message.msg_control = control.data();
    message.msg_controllen = control.size();
    const ssize_t size{::recvmsg(fd_, &message, MSG_DONTWAIT)};
    if (size < 0) {
        return std::nullopt;
    }
    datagram.data = buffer.first(static_cast<std::size_t>(size));
    datagram.received_ns = system_time_ns();
    for (cmsghdr *c{CMSG_FIRSTHDR(&message)}; c != nullptr; c = CMSG_NXTHDR(&message, c)) {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS) {
            timespec stamp{};
            std::memcpy(&stamp, CMSG_DATA(c), sizeof stamp);
            datagram.received_ns = stamp.tv_sec * 1'000'000'000LL + stamp.tv_nsec;
        }
    }
    return datagram;
}

bool UdpSocket::send(std::span<const std::uint8_t> data, const sockaddr_in &to) {
    return ::sendto(fd_, data.data(), data.size(), 0, reinterpret_cast<const sockaddr *>(&to),
                    sizeof to) == static_cast<ssize_t>(data.size());
}

std::uint16_t UdpSocket::port() const {
    sockaddr_in local{};
    socklen_t size{sizeof local};
    ::getsockname(fd_, reinterpret_cast<sockaddr *>(&local), &size);
    return ntohs(local.sin_port);
}

sockaddr_in address(const std::string &ip, std::uint16_t port) {
    sockaddr_in result{};
    result.sin_family = AF_INET;
    result.sin_port = htons(port);
    if (::inet_pton(AF_INET, ip.c_str(), &result.sin_addr) != 1) {
        throw std::invalid_argument{"not an IPv4 address: " + ip};
    }
    return result;
}

std::int64_t system_time_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

} // namespace climate_sensor
