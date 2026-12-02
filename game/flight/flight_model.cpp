#include "flight_model.h"

#include <algorithm>
#include <cmath>

#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/trigonometric.hpp>

namespace
{
    constexpr glm::vec3 worldUp{0, 1, 0};
    constexpr glm::vec3 localForward{0, 0, -1};
    constexpr float gravity = 9.81f;
    constexpr float wingArea = 16.5f;
    constexpr float wingSpan = 9.6f;
    constexpr float meanChord = 1.65f;
    constexpr float liftAtZeroAlpha = 0.22f;
    constexpr float liftSlope = 4.9f;
    constexpr float criticalAlpha = glm::radians(15.5f);
    constexpr float maxPropulsivePower = 225000.0f;
    constexpr float maxStaticThrust = 3500.0f;
    constexpr float maxJetThrust = 4200.0f;
    constexpr float elevatorGain = 0.56f;
    constexpr float aileronGain = 0.35f;
    constexpr float rudderGain = 0.24f;

    glm::vec3 unitOr(glm::vec3 direction, glm::vec3 fallback)
    {
        const float magnitude = glm::length(direction);
        return magnitude > 0.001f ? direction / magnitude : fallback;
    }

    ControlSurfaces moveSurfaces(const Aircraft& aircraft, ControlSurfaces assist, float seconds)
    {
        const float elevator = std::clamp(assist.elevator + aircraft.manualPitch * glm::radians(20.0f),
                                         -glm::radians(29.0f), glm::radians(29.0f));
        // Keep aim correction during a keyboard roll, with enough aileron authority to pass through inverted.
        const float bankAssistWeight = aircraft.manualRoll == 0.0f ? 1.0f : 0.20f;
        const float rollCommand = aircraft.manualRoll * glm::radians(26.0f) + assist.aileron * bankAssistWeight;
        const float aileron = std::clamp(rollCommand, -glm::radians(27.0f), glm::radians(27.0f));
        const float yawAssistWeight = aircraft.manualYaw == 0.0f ? 1.0f : 0.20f;
        const float yawCommand = aircraft.manualYaw * glm::radians(25.0f) + assist.rudder * yawAssistWeight;
        const float rudder = std::clamp(yawCommand, -glm::radians(26.0f), glm::radians(26.0f));
        const float response = 1.0f - std::exp(-seconds / 0.048f);
        return {std::lerp(aircraft.surfaces.elevator, elevator, response),
                std::lerp(aircraft.surfaces.aileron, aileron, response),
                std::lerp(aircraft.surfaces.rudder, rudder, response)};
    }
}

FlightForces calculateFlightForces(const BodyState& body, const Aircraft& aircraft, float seconds,
                                   FlightForceSamples* samples)
{
    if (samples) *samples = {};
    if (aircraft.obliterated) return {};
    const auto rotation = body.transform.rotation;
    const auto forward = rotation * localForward;
    const auto aim = aircraft.grounded ? unitOr({forward.x, 0, forward.z}, localForward) :
                                        aircraft.steeringDirection(rotation);
    const auto right = rotation * glm::vec3{1, 0, 0};
    const auto up = rotation * worldUp;
    const auto localVelocity = glm::conjugate(rotation) * body.linearVelocity;
    const auto angularVelocity = glm::conjugate(rotation) * body.angularVelocity;
    const float altitude = std::max(0.0f, body.transform.position.y);
    const float densityRatio = std::exp(-altitude / 8500.0f);
    const float airspeed = glm::length(body.linearVelocity);
    const float enginePower = std::clamp(aircraft.enginePower, 0.0f, 1.0f) * aircraft.integrity.engine;
    const float mass = std::max(aircraft.currentMass, 0.1f);
    float survivingAreaScale = 0.0f;
    float intactAreaScale = 0.0f;
    for (const auto& section : aircraft.integrity.wings)
    {
        survivingAreaScale += section.areaScale * section.fraction;
        intactAreaScale += section.areaScale;
    }
    const float wingFraction = intactAreaScale > 0 ? survivingAreaScale / intactAreaScale : 0;
    const float liftAreaScale = survivingAreaScale / aircraft.integrity.wings.size();
    const float propulsiveThrust = aircraft.engineKind == EngineKind::jet ? maxJetThrust :
        std::min(maxStaticThrust, maxPropulsivePower / std::max(airspeed, 1.0f));
    FlightForces result;
    result.recovering = aircraft.recovering;
    result.force = rotation * aircraft.thrustDirection * (enginePower * densityRatio * propulsiveThrust);
    const auto thrustPoint = aircraft.thrustMount.value_or(aircraft.aerodynamicReferenceCenter);
    result.torque = glm::cross(rotation * (thrustPoint - body.centerOfMass), result.force);
    if (samples)
    {
        samples->thrustPoint = body.transform.position + rotation * thrustPoint;
        samples->thrust = result.force;
    }
    result.telemetry.airspeed = airspeed;
    result.telemetry.verticalSpeed = body.linearVelocity.y;
    result.telemetry.track = forward;
    if (airspeed < 0.25f)
    {
        result.surfaces = aircraft.crashed ? ControlSurfaces{} : moveSurfaces(aircraft, {}, seconds);
        return result;
    }

    const auto airflow = body.linearVelocity / airspeed;
    result.telemetry.track = airflow;
    const float alpha = std::atan2(-localVelocity.y, -localVelocity.z);
    const float beta = std::asin(std::clamp(localVelocity.x / airspeed, -1.0f, 1.0f));
    const float separation = glm::smoothstep(criticalAlpha, criticalAlpha + glm::radians(12.0f), std::abs(alpha));
    const float attachedLift = liftAtZeroAlpha + liftSlope * std::clamp(alpha, -criticalAlpha, criticalAlpha);
    const float separatedLift = 0.90f * std::sin(2.0f * alpha);
    const float liftCoefficient = std::lerp(attachedLift, separatedLift, separation);
    const float crossflow = std::sin(alpha);
    const float dragCoefficient = 0.031f + 0.055f * liftCoefficient * liftCoefficient + 0.16f * beta * beta +
                                  separation * (0.11f + 0.90f * crossflow * crossflow);
    const float pressureArea = 0.5f * 1.225f * densityRatio * airspeed * airspeed * wingArea;
    const auto liftDirection = unitOr(glm::cross(right, airflow), up);
    const auto sideDirection = unitOr(glm::cross(airflow, liftDirection), right);
    const float bodyDrag = 0.031f * 0.35f;
    glm::vec3 sectionTorque{0};
    for (std::size_t i = 0; i < aircraft.integrity.wings.size(); ++i)
    {
        const auto& section = aircraft.integrity.wings[i];
        if (section.fraction <= 0) continue;
        const auto offset = rotation * (section.center - body.centerOfMass);
        const auto velocity = body.linearVelocity + glm::cross(body.angularVelocity, offset);
        const float speed = glm::length(velocity);
        if (speed < 0.01f) continue;
        const auto flow = velocity / speed;
        const auto local = glm::conjugate(rotation) * velocity;
        const float sectionAlpha = std::atan2(-local.y, -local.z);
        const float sectionBeta = std::asin(std::clamp(local.x / speed, -1.0f, 1.0f));
        const float separated = glm::smoothstep(criticalAlpha, criticalAlpha + glm::radians(12.0f), std::abs(sectionAlpha));
        const float cl = std::lerp(liftAtZeroAlpha + liftSlope * std::clamp(sectionAlpha, -criticalAlpha, criticalAlpha),
                                   0.90f * std::sin(2.0f * sectionAlpha), separated);
        const float cd = 0.031f - bodyDrag + 0.055f*cl*cl + 0.16f*sectionBeta*sectionBeta +
                         separated*(0.11f+0.90f*std::pow(std::sin(sectionAlpha),2));
        const float area = wingArea / aircraft.integrity.wings.size() * section.areaScale * section.fraction;
        const float qArea = 0.5f * 1.225f * densityRatio * speed * speed * area;
        const auto lift = unitOr(glm::cross(right,flow),up) * (cl * std::cos(sectionBeta));
        const auto force = qArea * (lift - flow * cd);
        if (samples)
            samples->wingLift[i] = {body.transform.position + rotation * section.center, qArea * lift};
        result.force += force;
        sectionTorque += glm::cross(offset, force);
    }
    // The original pitch coefficients include intact-airframe trim. Keep that reference,
    // while allowing lost area and a shifted COM to change the actual moment balance.
    const auto referenceForce = pressureArea * (liftDirection * (liftCoefficient * std::cos(beta)) - airflow * (dragCoefficient-bodyDrag));
    sectionTorque -= glm::cross(rotation * (aircraft.integrity.referenceWingCenter - aircraft.aerodynamicReferenceCenter), referenceForce * liftAreaScale);
    const float tornDrag = (1.0f-wingFraction) * wingFraction * 0.18f;
    result.force -= airflow * (pressureArea * (bodyDrag*aircraft.integrity.airframe+tornDrag)) +
                    sideDirection * (pressureArea * 0.48f * beta * aircraft.integrity.airframe);
    result.telemetry.angleOfAttack = alpha;
    result.telemetry.loadFactor = glm::dot(result.force, up) / (mass * gravity);
    result.telemetry.stalled = !aircraft.grounded && std::abs(alpha) > criticalAlpha;

    const float pathAngle = std::asin(std::clamp(airflow.y, -1.0f, 1.0f));
    const float desiredPath = std::asin(std::clamp(aim.y, -1.0f, 1.0f));
    const float nosePitch = std::asin(std::clamp(forward.y, -1.0f, 1.0f));

    const auto levelNose = unitOr({forward.x, 0, forward.z}, localForward);
    const auto levelTrack = unitOr({airflow.x, 0, airflow.z}, levelNose);
    const auto trackRight = glm::cross(levelTrack, worldUp);
    const auto trackUp = glm::cross(trackRight, airflow);
    // Follow the shortest arc on the direction sphere. The tangent gives a single turn demand,
    // including diagonal aim and the coupling between heading and flight-path angle.
    const float alignment = std::clamp(glm::dot(aim, airflow), -1.0f, 1.0f);
    const auto tangent = aim - airflow * alignment;
    const float errorAngle = std::atan2(glm::length(tangent), alignment);
    const bool cursorSteering = !aircraft.keyboardSteering && !aircraft.autopilotSteering && !result.telemetry.stalled;
    constexpr float basePathGain = 1.05f;
    // Give small cursor corrections more authority and blend back to the base gain for large maneuvers.
    const float pathGain = cursorSteering && !aircraft.recovering
        ? std::lerp(1.45f, basePathGain, glm::smoothstep(glm::radians(5.0f), glm::radians(25.0f), errorAngle))
        : basePathGain;
    const auto steer = unitOr(tangent, trackRight) * (airspeed * pathGain * std::min(errorAngle, glm::radians(50.0f)));
    const auto liftDemand = steer + gravity * (worldUp - airflow * airflow.y);
    const float pathAcceleration = glm::dot(liftDemand, trackUp);
    const float lateralAcceleration = glm::dot(liftDemand, trackRight);
    // A descending aim still needs lateral steering, even when the pitch demand unloads the wings.
    const float bankCommand = std::atan2(lateralAcceleration, std::max(4.0f, pathAcceleration));

    // Reserve vertical lift before banking. Predict some of the commanded bank so the elevator
    // starts compensating before the wings reach the requested angle.
    const float liftBudget = pressureArea * liftAreaScale * (liftAtZeroAlpha + liftSlope * criticalAlpha * 0.83f) * std::cos(beta);
    const float bankLimit = std::acos(std::clamp(mass * std::max(0.0f, pathAcceleration) /
                                                std::max(liftBudget, 1.0f), 0.0f, 1.0f));
    const float bankWithReserve = std::min(glm::radians(64.0f), bankLimit);
    float desiredBank = std::clamp(bankCommand, -bankWithReserve, bankWithReserve);
    const float liftUp = std::clamp(liftDirection.y / std::max(0.2f, std::cos(pathAngle)), 0.45f, 1.0f);
    const float predictedLiftUp = std::lerp(liftUp, std::min(liftUp, std::cos(desiredBank)), 0.5f);
    // Keep positive lift in a steep descending turn so banking redirects the flight path.
    // Partial weight support still lets the airplane descend while it rolls in.
    const float turnWeight = aircraft.keyboardSteering || aircraft.recovering ? 0.0f :
        glm::smoothstep(glm::radians(12.0f), glm::radians(50.0f), std::abs(desiredBank));
    const float descentSupport = 0.5f * gravity * std::cos(pathAngle);
    const float verticalLiftDemand = std::lerp(pathAcceleration, std::max(pathAcceleration, descentSupport), turnWeight);
    const float desiredLift = mass * verticalLiftDemand / predictedLiftUp;
    float targetAlpha = std::clamp((desiredLift / std::max(pressureArea * liftAreaScale * std::cos(beta), 1.0f) - liftAtZeroAlpha) /
                                   liftSlope, -glm::radians(13.0f), glm::radians(25.0f));
    if (aircraft.grounded)
    {
        desiredBank = 0.0f;
        targetAlpha = 0.0f;
    }

    // After an unload command, keep the wing attached while speed returns. Otherwise a steep
    // sink rate would immediately make the flight-path controller command another pull-up.
    const float stallAim = aircraft.telemetry.stalled ? aircraft.stallAimPitch : desiredPath;
    const float stallSign = std::copysign(1.0f, alpha);
    const float unload = std::max(stallSign * (nosePitch - desiredPath), stallSign * (stallAim - desiredPath));
    if (result.telemetry.stalled && (unload > glm::radians(5.0f) || aircraft.manualPitch * stallSign < 0.0f))
    {
        result.recovering = true;
    }
    else if (airspeed >= 35.0f && std::abs(alpha) < criticalAlpha * 0.7f && std::abs(targetAlpha) < criticalAlpha * 0.78f)
    {
        result.recovering = false;
    }
    if (result.recovering)
    {
        const float alphaLimit = std::lerp(glm::radians(2.0f), criticalAlpha * 0.80f,
                                           glm::smoothstep(27.0f, 46.0f, airspeed));
        targetAlpha = std::clamp(targetAlpha, -alphaLimit, alphaLimit);
        desiredBank = std::clamp(desiredBank, -glm::radians(18.0f), glm::radians(18.0f));
    }

    const auto desiredUp = worldUp * std::cos(desiredBank) + glm::cross(levelNose, worldUp) * std::sin(desiredBank);
    const float rollError = std::atan2(glm::dot(desiredUp, right), glm::dot(desiredUp, up));

    const float authority = std::lerp(1.0f, 0.32f, separation) * std::cos(beta);
    const float elevatorAuthority = std::lerp(1.0f, 0.68f, separation) * std::cos(beta);
    const auto acceleration = result.force / mass - worldUp * gravity;
    const float horizontalSpeed = std::hypot(body.linearVelocity.x, body.linearVelocity.z);
    const float headingRate = -glm::cross(levelTrack, acceleration).y / std::max(horizontalSpeed, 15.0f);
    // Turning around world up also rotates the airplane about its local pitch axis when banked.
    // Damp the rate relative to that turn, so the elevator can maintain the commanded lift.
    const float turnPitchRate = -right.y * std::clamp(headingRate, -0.65f, 0.65f);
    const auto dampingRates = (angularVelocity - glm::vec3{turnPitchRate, 0, 0}) *
                              (55.0f / std::max(airspeed, 20.0f));
    const float flowPitchRate = glm::dot(acceleration, liftDirection) / std::max(airspeed, 12.0f);
    const float recoveryPitch = result.recovering ? std::clamp(0.46f * flowPitchRate, -0.19f, 0.11f) : 0.0f;
    const float bank = std::atan2(-right.y, up.y);
    const float coordinatedRate = gravity * std::tan(std::clamp(bank, -1.12f, 1.12f)) / std::max(airspeed, 15.0f);
    const auto localAim = glm::conjugate(rotation) * aim;
    const float noseYawError = std::atan2(localAim.x, -localAim.z);
    const float aimRudder = aircraft.grounded ? 0.0f :
        0.052f * std::clamp(noseYawError, -0.7f, 0.7f) * (1.0f - separation);
    const float bankGain = cursorSteering && !result.recovering ? 0.35f : 0.25f;
    const ControlSurfaces assist{
        (std::clamp(1.10f * (targetAlpha - alpha), -0.205f, 0.205f) + recoveryPitch / std::max(elevatorAuthority, 0.35f)) /
            elevatorGain,
        std::clamp(bankGain * rollError, -0.14f, 0.14f) / aileronGain,
        (0.17f * beta + 0.055f * coordinatedRate + aimRudder) / rudderGain,
    };
    result.surfaces = aircraft.crashed ? ControlSurfaces{} : moveSurfaces(aircraft, assist, seconds);
    const float ailerons = 0.5f * (aircraft.integrity.ailerons[0] * aircraft.controlScale[0] +
                                    aircraft.integrity.ailerons[1] * aircraft.controlScale[1]);
    const float pitch = aircraft.integrity.elevator *
                        (aircraft.controlScale[2] * elevatorAuthority * elevatorGain * result.surfaces.elevator -
                         std::abs(aircraft.controlScale[2]) * 0.38f * dampingRates.x) -
                        0.035f * separation * stallSign * wingFraction;
    const float roll = authority * aileronGain * result.surfaces.aileron * ailerons + 0.11f * dampingRates.z * wingFraction;
    const float yaw = aircraft.integrity.rudder *
                      (aircraft.controlScale[3] * authority * rudderGain * result.surfaces.rudder +
                       std::abs(aircraft.controlScale[3]) * 0.080f * dampingRates.y);
    result.torque += sectionTorque + rotation * (pressureArea * glm::vec3{meanChord * pitch, -wingSpan * yaw, -wingSpan * roll});
    return result;
}

void stepAircraft(PhysicsWorld& physics, entt::entity entity, Aircraft& aircraft, float seconds)
{
    if (aircraft.obliterated) return; // The terminal crash removes this body's collider.
    aircraft.enginePower = std::lerp(aircraft.enginePower, aircraft.crashed ? 0.0f : aircraft.throttle, 1.0f - std::exp(-seconds / 0.45f));
    const auto body = physics.bodyState(entity);
    const auto forces = calculateFlightForces(body, aircraft, seconds);
    if (forces.telemetry.stalled && !aircraft.telemetry.stalled)
    {
        aircraft.stallAimPitch = std::asin(std::clamp(aircraft.steeringDirection(body.transform.rotation).y, -1.0f, 1.0f));
    }
    aircraft.recovering = forces.recovering;
    aircraft.telemetry = forces.telemetry;
    aircraft.surfaces = forces.surfaces;
    physics.applyForceAndTorque(entity, forces.force, forces.torque);
}
