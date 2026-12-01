#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

struct UdpEndpoint
{
    std::uint32_t address = 0;
    std::uint16_t port = 0;

    static UdpEndpoint parse(std::string_view address, std::uint16_t port);
    bool operator==(const UdpEndpoint&) const = default;
};

class UdpSocket
{
public:
    // A zero port asks the OS for an ephemeral port.
    explicit UdpSocket(std::uint16_t port);
    ~UdpSocket();
    std::uint16_t localPort() const;
    void send(UdpEndpoint to, std::span<const std::uint8_t> bytes) const;
    std::size_t receive(UdpEndpoint& from, std::span<std::uint8_t> buffer) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
