#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

struct FlightEndpoint
{
    std::uint32_t address = 0;
    std::uint16_t port = 0;

    static FlightEndpoint parse(std::string_view address, std::uint16_t port);
    bool operator==(const FlightEndpoint&) const = default;
};

class FlightSocket
{
public:
    // A zero port asks the OS for an ephemeral port.
    explicit FlightSocket(std::uint16_t port);
    ~FlightSocket();
    std::uint16_t localPort() const;
    void send(FlightEndpoint to, std::span<const std::uint8_t> bytes) const;
    std::size_t receive(FlightEndpoint& from, std::span<std::uint8_t> buffer) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
