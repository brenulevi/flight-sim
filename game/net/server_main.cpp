#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "flight/flight_world.h"
#include "flight_session.h"

namespace
{
    volatile std::sig_atomic_t running = 1;
    void stop(int) { running = 0; }
}

int main(int argc, char** argv)
{
    try
    {
        if (argc > 2) throw std::invalid_argument("Usage: mine-flight-server [port]");
        const auto port = argc == 2 ? parseFlightPort(argv[1]) : flightDefaultPort;
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);

        entt::registry entities;
        FlightWorld world(entities, FlightWorldMode::dedicated);
        FlightHost host(world, port, false);
        std::cout << "MineFlight dedicated server listening on UDP " << port << std::endl;

        using Clock = std::chrono::steady_clock;
        const auto step = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<float>{PhysicsWorld::fixedStep});
        auto previous = Clock::now();
        auto next = previous + step;
        while (running)
        {
            std::this_thread::sleep_until(next);
            const auto now = Clock::now();
            const float seconds = std::chrono::duration<float>(now - previous).count();
            previous = now;
            next = std::max(next + step, now);
            host.receive();
            world.update(seconds);
            host.broadcast(seconds);
        }
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << "MineFlight server: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
