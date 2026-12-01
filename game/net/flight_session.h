#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

class FlightWorld;

inline constexpr std::uint16_t flightDefaultPort = 42420;
std::uint16_t parseFlightPort(std::string_view value);

class FlightHost
{
public:
    FlightHost(FlightWorld& world, std::uint16_t port, bool localPilot);
    ~FlightHost();

    void receive();
    void broadcast(float seconds);
    void resetLocalPilot();
    std::uint16_t port() const;
    std::string status() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

class FlightClient
{
public:
    FlightClient(FlightWorld& world, std::string_view address, std::uint16_t port);
    ~FlightClient();

    // Returns true when the local pilot first spawns or resets.
    bool receive(float seconds);
    void sendControls(float seconds);
    void requestReset();
    void requestReload();
    void setTrigger(bool pressed);
    bool connected() const;
    std::string status() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
