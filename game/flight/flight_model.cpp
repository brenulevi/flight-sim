#include "flight_model.h"

#include <algorithm>
#include <cmath>

#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/matrix.hpp>
#include <glm/trigonometric.hpp>

namespace
{
    constexpr glm::vec3 worldUp{0, 1, 0};
    constexpr glm::vec3 localForward{0, 0, -1};
    constexpr float gravity = 9.81f;
    constexpr float seaLevelDensity = 1.225f;
    constexpr float maxPropulsivePower = 225000.0f;
    constexpr float maxStaticThrust = 3500.0f;
    constexpr float maxJetThrust = 4200.0f;
    constexpr float stripProfileDrag = 0.010f;
    // The flight assist asks every design for the angular accelerations the original
    // airplane had (these reference dimensions), scaled by the design's own inertia.
    constexpr float handlingArea = 16.5f;
    constexpr float handlingSpan = 9.6f;
    constexpr float handlingChord = 1.65f;

    glm::vec3 unitOr(glm::vec3 direction, glm::vec3 fallback)
    {
        const float magnitude = glm::length(direction);
        return magnitude > 0.001f ? direction / magnitude : fallback;
    }

    // Rotates `direction` by the shortest arc that takes `from` onto `to` (both unit vectors).
    glm::vec3 rotateByArc(glm::vec3 direction, glm::vec3 from, glm::vec3 to)
    {
        const auto axis = glm::cross(from, to);
        const float sine = glm::length(axis);
        if (sine < 1e-6f) return direction;
        return glm::angleAxis(std::atan2(sine, glm::dot(from, to)), axis / sine) * direction;
    }

    ControlSurfaces moveSurfaces(const Aircraft& aircraft, glm::vec3 assist, float seconds)
    {
        // In the air manual pitch is flown through the assist's protected angle-of-attack
        // target; on the ground it moves the elevator directly to rotate for takeoff.
        const float manualElevator = aircraft.grounded ? aircraft.manualPitch * 0.69f : 0.0f;
        const float pitch = std::clamp(assist.x + manualElevator, -1.0f, 1.0f);
        // Keep aim correction during a keyboard roll, with enough aileron authority to pass through inverted.
        const float bankAssistWeight = aircraft.manualRoll == 0.0f ? 1.0f : 0.20f;
        const float roll = std::clamp(aircraft.manualRoll * 0.96f + assist.y * bankAssistWeight, -1.0f, 1.0f);
        const float yawAssistWeight = aircraft.manualYaw == 0.0f ? 1.0f : 0.20f;
        const float yaw = std::clamp(aircraft.manualYaw * 0.96f + assist.z * yawAssistWeight, -1.0f, 1.0f);
        const float response = 1.0f - std::exp(-seconds / 0.048f);
        return {std::lerp(aircraft.surfaces.elevator, pitch, response),
                std::lerp(aircraft.surfaces.aileron, roll, response),
                std::lerp(aircraft.surfaces.rudder, yaw, response)};
    }

    using Deflections = std::array<float, AircraftLayout::maxControls>;

    // Finds pitch, roll and yaw commands whose moments best match the demand. Errors are
    // weighed as angular accelerations, with yaw (usually the weakest axis) last. A command
    // that saturates is pinned at its limit and the remaining axes are solved again, so an
    // unreachable yaw demand does not borrow the ailerons.
    glm::vec3 allocateCommands(const glm::mat3& effect, glm::vec3 demand, const glm::mat3& inverseInertia)
    {
        const glm::mat3 weight{glm::vec3{1, 0, 0}, glm::vec3{0, 0.35f, 0}, glm::vec3{0, 0, 1}};
        const auto scaled = weight * inverseInertia;
        glm::vec3 fixed{0};
        std::array<bool, 3> pinned{};
        glm::vec3 result{0};
        for (int pass = 0; pass < 3; ++pass)
        {
            auto free = scaled * effect;
            for (int axis = 0; axis < 3; ++axis)
                if (pinned[static_cast<std::size_t>(axis)]) free[axis] = glm::vec3{0};
            const auto target = scaled * (demand - effect * fixed);
            const auto normal = glm::transpose(free) * free;
            const float regularization = 1e-5f * (normal[0][0] + normal[1][1] + normal[2][2]) + 1e-9f;
            const auto solved = glm::inverse(normal + glm::mat3{regularization}) * (glm::transpose(free) * target);
            if (!std::isfinite(solved.x) || !std::isfinite(solved.y) || !std::isfinite(solved.z)) return result;
            result = fixed + solved;
            int worst = -1;
            float excess = 1.0f;
            for (int axis = 0; axis < 3; ++axis)
                if (!pinned[static_cast<std::size_t>(axis)] && std::abs(result[axis]) > excess)
                {
                    excess = std::abs(result[axis]);
                    worst = axis;
                }
            if (worst < 0) break;
            pinned[static_cast<std::size_t>(worst)] = true;
            fixed[worst] = std::copysign(1.0f, result[worst]);
            result[worst] = fixed[worst];
        }
        return result;
    }

    Deflections deflectionsFor(const AeroModel& model, glm::vec3 commands)
    {
        Deflections result{};
        controlDeflections(model, commands, std::span(result).first(std::min(model.controls.size(), result.size())));
        return result;
    }
}

void controlDeflections(const AeroModel& model, glm::vec3 commands, std::span<float> deflections)
{
    for (std::size_t i = 0; i < deflections.size() && i < model.controls.size(); ++i)
    {
        const auto& control = model.controls[i];
        deflections[i] = control.maxDeflection * std::clamp(glm::dot(control.mix, commands), -1.0f, 1.0f);
    }
}

float engineThrust(const EngineUnit& engine, float airspeed, float densityRatio)
{
    const float thrust = engine.kind == EngineKind::jet
        ? maxJetThrust * engine.rating
        : std::min(maxStaticThrust * engine.rating, maxPropulsivePower * engine.rating / std::max(airspeed, 1.0f));
    return thrust * densityRatio;
}

AeroLoads aerodynamicLoads(const AeroModel& model, glm::vec3 centerOfMass, glm::vec3 velocity,
                           glm::vec3 angularVelocity, float density, std::span<const float> deflections,
                           std::vector<WingLiftSample>* samples)
{
    AeroLoads result;
    const float bodyAlpha = std::atan2(-velocity.y, std::max(-velocity.z, 0.1f));
    for (const auto& strip : model.strips)
    {
        const auto arm = strip.center - centerOfMass;
        const auto local = velocity + glm::cross(angularVelocity, arm);
        const auto spanAxis = glm::cross(strip.chord, strip.normal);
        // Spanwise flow does not produce lift.
        const auto planar = local - spanAxis * glm::dot(local, spanAxis);
        const float speed = glm::length(planar);
        if (speed < 0.5f) continue;
        const auto flow = planar / speed;
        float alpha = std::atan2(-glm::dot(planar, strip.normal), glm::dot(planar, strip.chord)) - strip.downwash * bodyAlpha;
        if (strip.control >= 0 && static_cast<std::size_t>(strip.control) < deflections.size())
            alpha += strip.flapEffect * deflections[static_cast<std::size_t>(strip.control)];
        const float critical = strip.criticalAlpha;
        const float separated = glm::smoothstep(critical, critical + glm::radians(12.0f), std::abs(alpha));
        const float attached = strip.zeroLift + strip.liftSlope * std::clamp(alpha, -critical, critical);
        const float cl = std::lerp(attached, 0.90f * std::sin(2.0f * alpha), separated);
        const float crossflow = std::sin(alpha);
        const float cd = stripProfileDrag + strip.inducedDrag * cl * cl +
                         separated * (0.11f + 0.90f * crossflow * crossflow);
        const float pressureArea = 0.5f * density * speed * speed * strip.area;
        const auto liftDirection = unitOr(glm::cross(spanAxis, flow), strip.normal);
        const auto lift = liftDirection * (pressureArea * cl);
        const auto force = lift - flow * (pressureArea * cd);
        result.force += force;
        result.lift += lift;
        result.torque += glm::cross(arm, force);
        if (samples) samples->push_back({strip.center, lift, -flow * (pressureArea * cd)});
    }
    // Fuselage and other blocks: quadratic drag along each body axis.
    const auto arm = model.bodyCenter - centerOfMass;
    const auto local = velocity + glm::cross(angularVelocity, arm);
    const auto drag = -0.5f * density * model.bodyDrag * glm::abs(local) * local;
    result.force += drag;
    result.torque += glm::cross(arm, drag);
    result.bodyDrag = drag;
    return result;
}

FlightForces calculateFlightForces(const BodyState& body, const Aircraft& aircraft, float seconds,
                                   FlightForceSamples* samples)
{
    if (samples) *samples = {};
    if (aircraft.obliterated) return {};
    const auto& model = aircraft.aero;
    const auto rotation = body.transform.rotation;
    const auto inverse = glm::conjugate(rotation);
    const auto forward = rotation * localForward;
    const auto aim = aircraft.grounded ? unitOr({forward.x, 0, forward.z}, localForward) :
                                        aircraft.steeringDirection(rotation);
    const auto right = rotation * glm::vec3{1, 0, 0};
    const auto up = rotation * worldUp;
    const auto localVelocity = inverse * body.linearVelocity;
    const auto angularVelocity = inverse * body.angularVelocity;
    const float altitude = std::max(0.0f, body.transform.position.y);
    const float densityRatio = std::exp(-altitude / 8500.0f);
    const float density = seaLevelDensity * densityRatio;
    const float airspeed = glm::length(body.linearVelocity);
    const float enginePower = std::clamp(aircraft.enginePower, 0.0f, 1.0f);
    const float mass = std::max(aircraft.currentMass, 0.1f);
    const auto center = body.centerOfMass;

    FlightForces result;
    result.recovering = aircraft.recovering;
    glm::vec3 thrustForce{0}, thrustTorque{0}, thrustPoint{0};
    float thrustWeight = 0;
    for (const auto& engine : model.engines)
    {
        const auto force = engine.direction * (engineThrust(engine, airspeed, densityRatio) * enginePower * engine.health);
        thrustForce += force;
        thrustTorque += glm::cross(engine.mount - center, force);
        const float weight = glm::length(force) + 1e-3f;
        thrustPoint += engine.mount * weight;
        thrustWeight += weight;
        if (samples) samples->engines.push_back({body.transform.position + rotation * engine.mount, rotation * force});
    }
    if (samples && thrustWeight > 0)
    {
        samples->thrustPoint = body.transform.position + rotation * (thrustPoint / thrustWeight);
        samples->thrust = rotation * thrustForce;
    }
    result.telemetry.airspeed = airspeed;
    result.telemetry.verticalSpeed = body.linearVelocity.y;
    result.telemetry.track = forward;
    const auto finish = [&](const ControlSurfaces& surfaces) {
        result.surfaces = surfaces;
        const auto deflections = deflectionsFor(model, surfaces.axes());
        std::vector<WingLiftSample>* lift = samples ? &samples->wingLift : nullptr;
        const auto loads = aerodynamicLoads(model, center, localVelocity, angularVelocity, density, deflections, lift);
        result.force = rotation * (thrustForce + loads.force);
        result.torque = rotation * (thrustTorque + loads.torque);
        if (samples)
        {
            for (auto& sample : samples->wingLift)
                sample = {body.transform.position + rotation * sample.point, rotation * sample.force, rotation * sample.drag};
            samples->body = {body.transform.position + rotation * model.bodyCenter, glm::vec3{0}, rotation * loads.bodyDrag};
            samples->centerOfMass = body.transform.position + rotation * center;
            samples->force = result.force;
            samples->torque = result.torque;
        }
        result.telemetry.loadFactor = glm::dot(result.force, up) / (mass * gravity);
        return result;
    };
    if (airspeed < 0.25f) return finish(aircraft.crashed ? ControlSurfaces{} : moveSurfaces(aircraft, glm::vec3{0}, seconds));

    const auto airflow = body.linearVelocity / airspeed;
    result.telemetry.track = airflow;
    const float criticalAlpha = model.criticalAlpha;
    const float liftSlope = std::max(model.liftSlope, 0.1f);
    const float alpha = std::atan2(-localVelocity.y, -localVelocity.z);
    const float beta = std::asin(std::clamp(localVelocity.x / airspeed, -1.0f, 1.0f));
    const float separation = glm::smoothstep(criticalAlpha, criticalAlpha + glm::radians(12.0f), std::abs(alpha));
    const float pressure = 0.5f * density * airspeed * airspeed;
    const float pressureArea = pressure * std::max(model.referenceArea, 0.05f);
    const float wingFraction = model.intactReferenceArea > 0 ? std::min(1.0f, model.referenceArea / model.intactReferenceArea) : 0.0f;
    const auto liftDirection = unitOr(glm::cross(right, airflow), up);
    result.telemetry.angleOfAttack = alpha;
    result.telemetry.stalled = !aircraft.grounded && std::abs(alpha) > criticalAlpha;

    const float pathAngle = std::asin(std::clamp(airflow.y, -1.0f, 1.0f));
    const float desiredPath = std::asin(std::clamp(aim.y, -1.0f, 1.0f));
    const float nosePitch = std::asin(std::clamp(forward.y, -1.0f, 1.0f));

    const auto levelNose = unitOr({forward.x, 0, forward.z}, localForward);
    const auto levelTrack = unitOr({airflow.x, 0, airflow.z}, levelNose);
    const auto trackRight = glm::cross(levelTrack, worldUp);
    const auto trackUp = glm::cross(trackRight, airflow);
    // The pilot's aim commands the nose; the autopilot's aim is a flight path. Offsetting the
    // aim by the current angle of attack and sideslip turns a nose demand into a path demand
    // that is met exactly when the nose points at the aim.
    const bool noseCommand = !aircraft.autopilotSteering && !aircraft.grounded;
    const auto pathAim = noseCommand ? rotateByArc(aim, forward, airflow) : aim;
    // Follow the shortest arc on the direction sphere. The tangent gives a single turn demand,
    // including diagonal aim and the coupling between heading and flight-path angle.
    const float alignment = std::clamp(glm::dot(pathAim, airflow), -1.0f, 1.0f);
    const auto tangent = pathAim - airflow * alignment;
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
    const float liftBudget = pressureArea * (model.zeroLift + liftSlope * criticalAlpha * 0.83f) * std::cos(beta);
    const float bankLimit = std::acos(std::clamp(mass * std::max(0.0f, pathAcceleration) /
                                                std::max(liftBudget, 1.0f), 0.0f, 1.0f));
    // At the lift limit, still lean a little into a lateral aim so the turn starts while climbing.
    const float bankWithReserve = std::min(glm::radians(64.0f), std::max(bankLimit, glm::radians(10.0f)));
    float desiredBank = std::clamp(bankCommand, -bankWithReserve, bankWithReserve);
    const float liftUp = std::clamp(liftDirection.y / std::max(0.2f, std::cos(pathAngle)), 0.45f, 1.0f);
    const float predictedLiftUp = std::lerp(liftUp, std::min(liftUp, std::cos(desiredBank)), 0.5f);
    // Keep positive lift in a steep descending turn so banking redirects the flight path.
    // Partial weight support still lets the airplane descend while it rolls in.
    const float turnWeight = aircraft.keyboardSteering || aircraft.recovering ? 0.0f :
        glm::smoothstep(glm::radians(12.0f), glm::radians(50.0f), std::abs(desiredBank));
    const float descentSupport = 0.5f * gravity * std::cos(pathAngle);
    const float verticalLiftDemand = std::lerp(pathAcceleration, std::max(pathAcceleration, descentSupport), turnWeight);
    const auto loadsFor = [&](glm::vec3 commands) {
        return aerodynamicLoads(model, center, localVelocity, angularVelocity, density, deflectionsFor(model, commands));
    };
    // The lift curve assumes neutral surfaces. Holding an angle of attack takes tail download
    // (or a flap's extra lift), so measure the lift at the current deflections and ask for
    // the difference too; otherwise a stable design pulls less g than the assist expects.
    const float modelLift = pressureArea * (model.zeroLift + liftSlope * std::clamp(alpha, -criticalAlpha, criticalAlpha)) * std::cos(beta);
    const float currentLift = glm::dot(rotation * loadsFor(aircraft.surfaces.axes()).force, liftDirection);
    const float liftBias = aircraft.grounded ? 0.0f : std::clamp(modelLift - currentLift, -0.4f * mass * gravity, 0.4f * mass * gravity);
    const float desiredLift = mass * verticalLiftDemand / predictedLiftUp + liftBias;
    float targetAlpha = std::clamp((desiredLift / std::max(pressureArea * std::cos(beta), 1.0f) - model.zeroLift) /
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
    if (!aircraft.grounded)
    {
        // Envelope protection: never command an angle of attack past the stall, or more
        // load than the limits. Manual pitch flies toward these limits instead of moving
        // the elevator directly, so full elevator gives the best turn without stalling.
        constexpr float stallMargin = 0.80f;
        constexpr float maxLoad = 7.5f;
        constexpr float minLoad = -3.0f;
        const float liftArea = std::max(pressureArea * std::cos(beta), 1.0f);
        const auto alphaForLoad = [&](float load) {
            return (load * mass * gravity / liftArea - model.zeroLift) / liftSlope;
        };
        const float upper = std::max(0.0f, std::min(stallMargin * criticalAlpha, alphaForLoad(maxLoad)));
        const float lower = std::min(0.0f, std::max(-stallMargin * criticalAlpha, alphaForLoad(minLoad)));
        if (aircraft.manualPitch > 0.0f)
            targetAlpha = std::lerp(targetAlpha, upper, aircraft.manualPitch);
        else if (aircraft.manualPitch < 0.0f)
            targetAlpha = std::lerp(targetAlpha, lower, -aircraft.manualPitch);
        targetAlpha = std::clamp(targetAlpha, lower, upper);
    }

    const auto desiredUp = worldUp * std::cos(desiredBank) + glm::cross(levelNose, worldUp) * std::sin(desiredBank);
    const float rollError = std::atan2(glm::dot(desiredUp, right), glm::dot(desiredUp, up));

    const float authority = std::lerp(1.0f, 0.32f, separation) * std::cos(beta);
    const float elevatorAuthority = std::lerp(1.0f, 0.68f, separation) * std::cos(beta);
    const auto neutralLoads = loadsFor(glm::vec3{0});
    const auto acceleration = (rotation * (thrustForce + neutralLoads.force)) / mass - worldUp * gravity;
    const float horizontalSpeed = std::hypot(body.linearVelocity.x, body.linearVelocity.z);
    const float headingRate = -glm::cross(levelTrack, acceleration).y / std::max(horizontalSpeed, 15.0f);
    // Turning around world up also rotates the airplane about its local pitch axis when banked.
    // Damp the rate relative to that turn, so the elevator can maintain the commanded lift.
    // Manual pitch damps relative to the flight path's whole rotation (the angle-of-attack
    // rate) instead, so a sustained pull or loop reaches the protected angle of attack.
    const float flowPitchRate = glm::dot(acceleration, liftDirection) / std::max(airspeed, 12.0f);
    const float turnPitchRate = aircraft.manualPitch != 0.0f
        ? std::clamp(flowPitchRate, -0.9f, 0.9f)
        : -right.y * std::clamp(headingRate, -0.65f, 0.65f);
    const auto dampingRates = (angularVelocity - glm::vec3{turnPitchRate, 0, 0}) *
                              (55.0f / std::max(airspeed, 20.0f));
    const float recoveryPitch = result.recovering ? std::clamp(0.46f * flowPitchRate, -0.19f, 0.11f) : 0.0f;
    const float bank = std::atan2(-right.y, up.y);
    const float coordinatedRate = gravity * std::tan(std::clamp(bank, -1.12f, 1.12f)) / std::max(airspeed, 15.0f);
    const auto localAim = inverse * aim;
    const float noseYawError = std::atan2(localAim.x, -localAim.z);
    const float aimRudder = aircraft.grounded ? 0.0f :
        0.052f * std::clamp(noseYawError, -0.7f, 0.7f) * (1.0f - separation);
    const float bankGain = cursorSteering && !result.recovering ? 0.35f : 0.25f;

    // Desired moments of the reference airplane, as body-axis angular accelerations.
    const float pitchCoefficient = elevatorAuthority * std::clamp(1.10f * (targetAlpha - alpha), -0.205f, 0.205f) +
                                   recoveryPitch - 0.38f * dampingRates.x - 0.035f * separation * stallSign * wingFraction;
    const float rollCoefficient = authority * std::clamp(bankGain * rollError, -0.14f, 0.14f) +
                                  0.12f * dampingRates.z * wingFraction;
    const float yawCoefficient = authority * (0.17f * beta + 0.055f * coordinatedRate + aimRudder) + 0.080f * dampingRates.y;
    const float handling = pressure * handlingArea;
    const glm::vec3 referenceMoment{handling * handlingChord * pitchCoefficient, -handling * handlingSpan * yawCoefficient,
                                    -handling * handlingSpan * rollCoefficient};
    const auto& reference = AeroModel::stock();
    const auto desiredMoment = model.inertia * (glm::inverse(reference.inertia) * referenceMoment);

    // Invert the airframe's own moments: find the pitch, roll and yaw commands whose surface
    // deflections, with thrust and the current airflow, produce the desired moment.
    glm::vec3 assist{0};
    if (!aircraft.crashed && !model.controls.empty())
    {
        // Pitch follows the flight-path demand exactly, so its natural moments are all cancelled.
        // In roll and yaw only a steady turn's moments are cancelled: the airframe's own damping
        // still resists other rotation on top of the commanded moment, so bank changes settle.
        const auto turnRate = inverse * worldUp * std::clamp(headingRate, -0.65f, 0.65f);
        const glm::vec3 steadyTurn{angularVelocity.x, turnRate.y, turnRate.z};
        const auto staticLoads = [&](glm::vec3 commands) {
            return aerodynamicLoads(model, center, localVelocity, steadyTurn, density, deflectionsFor(model, commands)).torque;
        };
        const auto neutral = staticLoads(glm::vec3{0}) + thrustTorque;
        constexpr float probe = 0.25f;
        glm::mat3 effect{0};
        for (int axis = 0; axis < 3; ++axis)
        {
            glm::vec3 command{0};
            command[axis] = probe;
            effect[axis] = (staticLoads(command) + thrustTorque - neutral) / probe;
        }
        assist = allocateCommands(effect, desiredMoment - neutral, glm::inverse(model.inertia));
    }
    return finish(aircraft.crashed ? ControlSurfaces{} : moveSurfaces(aircraft, assist, seconds));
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
