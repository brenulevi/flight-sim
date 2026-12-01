#include "udp_socket.h"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <stdexcept>
#include <string>

namespace
{
#ifdef _WIN32
    using AddressLength = int;
#else
    using AddressLength = socklen_t;
#endif

    sockaddr_in socketAddress(FlightEndpoint endpoint)
    {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_port = htons(endpoint.port);
        address.sin_addr.s_addr = endpoint.address;
        return address;
    }
}

struct FlightSocket::Impl
{
#ifdef _WIN32
    SOCKET handle = INVALID_SOCKET;
    bool started = false;

    bool open()
    {
        WSADATA data{};
        started = WSAStartup(MAKEWORD(2, 2), &data) == 0;
        if (!started) return false;
        handle = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        u_long nonblocking = 1;
        return handle != INVALID_SOCKET && ioctlsocket(handle, FIONBIO, &nonblocking) == 0;
    }

    ~Impl()
    {
        if (handle != INVALID_SOCKET) closesocket(handle);
        if (started) WSACleanup();
    }
#else
    int handle = -1;

    bool open()
    {
        handle = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (handle < 0) return false;
        const int flags = fcntl(handle, F_GETFL, 0);
        return flags >= 0 && fcntl(handle, F_SETFL, flags | O_NONBLOCK) == 0;
    }

    ~Impl()
    {
        if (handle >= 0) close(handle);
    }
#endif
};

FlightEndpoint FlightEndpoint::parse(std::string_view address, std::uint16_t port)
{
    if (address == "localhost") address = "127.0.0.1";
    in_addr value{};
    const std::string ip{address};
    if (inet_pton(AF_INET, ip.c_str(), &value) != 1)
        throw std::invalid_argument("Use an IPv4 address or localhost for --join");
    return {value.s_addr, port};
}

FlightSocket::FlightSocket(std::uint16_t port) : impl_(std::make_unique<Impl>())
{
    if (!impl_->open()) throw std::runtime_error("Could not open a multiplayer UDP socket");
    const auto address = socketAddress({htonl(INADDR_ANY), port});
    if (bind(impl_->handle, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0)
        throw std::runtime_error("Could not bind multiplayer UDP port " + std::to_string(port));
}

FlightSocket::~FlightSocket() = default;

std::uint16_t FlightSocket::localPort() const
{
    sockaddr_in address{};
    AddressLength length = sizeof(address);
    if (getsockname(impl_->handle, reinterpret_cast<sockaddr*>(&address), &length) != 0)
        throw std::runtime_error("Could not read the multiplayer UDP port");
    return ntohs(address.sin_port);
}

void FlightSocket::send(FlightEndpoint to, std::span<const std::uint8_t> bytes) const
{
    const auto address = socketAddress(to);
    sendto(impl_->handle, reinterpret_cast<const char*>(bytes.data()), static_cast<int>(bytes.size()), 0,
           reinterpret_cast<const sockaddr*>(&address), sizeof(address));
}

std::size_t FlightSocket::receive(FlightEndpoint& from, std::span<std::uint8_t> buffer) const
{
    sockaddr_in address{};
    AddressLength length = sizeof(address);
    const auto size = recvfrom(impl_->handle, reinterpret_cast<char*>(buffer.data()), static_cast<int>(buffer.size()), 0,
                               reinterpret_cast<sockaddr*>(&address), &length);
    if (size <= 0) return 0;
    from = {address.sin_addr.s_addr, ntohs(address.sin_port)};
    return static_cast<std::size_t>(size);
}
