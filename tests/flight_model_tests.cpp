#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>

#include "flight/flight_model.h"

namespace
{
    void require(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }

    void diagonalAimKeepsRollAuthority()
    {
        for (const float heading : {0.0f, 1.2f, -2.4f})
        {
            BodyState body{};
            body.transform.position.y = 1000.0f;
            body.transform.rotation = glm::angleAxis(heading, glm::vec3{0, 1, 0});
            body.linearVelocity = body.transform.rotation * glm::vec3{0, 0, -55};
            for (const float pitch : {0.3f, 0.0f, -0.15f, -0.3f, -0.6f, -1.0f})
            {
                float rightAileron = 0.0f;
                for (const float side : {1.0f, -1.0f})
                {
                    Aircraft aircraft;
                    const float yaw = side * 0.4f;
                    aircraft.aim = body.transform.rotation * glm::vec3{
                        std::sin(yaw) * std::cos(pitch), std::sin(pitch),
                        -std::cos(yaw) * std::cos(pitch)};
                    const auto forces = calculateFlightForces(body, aircraft, PhysicsWorld::fixedStep);
                    require(forces.surfaces.aileron * side > 0.01f,
                            "Diagonal aim lost roll authority above or below the horizon");
                    const auto torque = glm::conjugate(body.transform.rotation) * forces.torque;
                    require(torque.z * side < -1.0f, "Diagonal aim produced roll torque in the wrong direction");
                    if (side > 0.0f) rightAileron = forces.surfaces.aileron;
                    else require(std::abs(rightAileron + forces.surfaces.aileron) < 0.0001f,
                                 "Left and right aim produced asymmetric roll commands");
                }

                Aircraft centered;
                centered.aim = body.transform.rotation * glm::vec3{0, std::sin(pitch), -std::cos(pitch)};
                require(std::abs(calculateFlightForces(body, centered, PhysicsWorld::fixedStep).surfaces.aileron) < 0.0001f,
                        "Vertically centered aim introduced an unwanted roll command");
            }
        }
    }
}

int main()
{
    try
    {
        diagonalAimKeepsRollAuthority();
        std::cout << "Diagonal flight aim preserves left and right roll authority\n";
        return EXIT_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
