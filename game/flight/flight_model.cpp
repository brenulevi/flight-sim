#include "flight_model.h"

#include <algorithm>
#include <bit>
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
    constexpr float maxStaticThrust = 3500.0f;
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
        // Keep aim correction during a keyboard roll, with enough aileron authority to pass through inverted.
        const float bankAssistWeight = aircraft.manualRoll == 0.0f ? 1.0f : 0.20f;
        const float roll = std::clamp(aircraft.manualRoll * 0.96f + assist.y * bankAssistWeight, -1.0f, 1.0f);
        const float yawAssistWeight = aircraft.manualYaw == 0.0f ? 1.0f : 0.20f;
        const float yaw = std::clamp(aircraft.manualYaw * 0.96f + assist.z * yawAssistWeight, -1.0f, 1.0f);
        const float response = 1.0f - std::exp(-seconds / 0.048f);
        const float elevator = aircraft.grounded && aircraft.manualPitch != 0.0f ? std::clamp(aircraft.manualPitch, -1.0f, 1.0f) :
            std::lerp(aircraft.surfaces.elevator, std::clamp(assist.x, -1.0f, 1.0f), response);
        return {elevator,
                std::lerp(aircraft.surfaces.aileron, roll, response),
                std::lerp(aircraft.surfaces.rudder, yaw, response)};
    }

    using Deflections = std::array<float, AircraftLayout::maxControls>;

    // Finds pitch, roll and yaw commands whose moments best match the demand. Errors are
    // weighed as angular accelerations. A command that saturates is pinned at its limit
    // and the remaining axes are solved again.
    glm::vec3 allocateCommands(const glm::mat3& effect, glm::vec3 demand, const glm::mat3& inverseInertia,
                                bool directElevator, bool cursorSteering)
    {
        // Leave runway pitch to the pilot even when the remaining surfaces produce coupled moments.
        const float yawWeight = cursorSteering ? 3.0f : 0.35f;
        const glm::mat3 weight{glm::vec3{directElevator ? 0.0f : 1.0f, 0, 0}, glm::vec3{0, yawWeight, 0}, glm::vec3{0, 0, 1}};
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
    const float thrust = std::min(maxStaticThrust * engine.rating, stockEnginePower * engine.rating / std::max(airspeed, 1.0f));
    return thrust * densityRatio;
}

float Aircraft::loadedMass() const
{
    return static_cast<float>(std::max(0.1f, aero.mass) + fuelMass());
}

double Aircraft::fuelBurnLitersPerSecond() const
{
    if (fuelLiters.value_or(0.0) <= 0.0) return 0.0;
    double litersPerHour = 0.0;
    for (const auto& engine : aero.engines)
        litersPerHour += 60.0 * engine.rating * engine.health;
    return litersPerHour * std::clamp(enginePower, 0.0f, 1.0f) / 3600.0;
}

double Aircraft::fuelLeakLitersPerSecond() const
{
    constexpr double litersPerSecondPerTank = 0.6;
    return !obliterated && fuelLiters.value_or(0.0) > 0.0 ? litersPerSecondPerTank * std::popcount(leakingTanks) : 0.0;
}

std::optional<double> Aircraft::fuelEnduranceSeconds() const
{
    if (fuelLiters == 0.0) return 0.0;
    const double loss = fuelBurnLitersPerSecond() + fuelLeakLitersPerSecond();
    if (loss <= 0.0) return std::nullopt;
    return *fuelLiters / loss;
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
    const float yawRate = std::abs(angularVelocity.y);
    const float altitude = std::max(0.0f, body.transform.position.y);
    const float densityRatio = std::exp(-altitude / 8500.0f);
    const float density = seaLevelDensity * densityRatio;
    const float airspeed = glm::length(body.linearVelocity);
    const float enginePower = aircraft.fuelLiters.value_or(1.0) > 0.0 ? std::clamp(aircraft.enginePower, 0.0f, 1.0f) : 0.0f;
    const float mass = std::max(aircraft.currentMass, 0.1f);
    const auto center = body.centerOfMass;

    FlightForces result;
    result.recovering = aircraft.recovering && !aircraft.grounded;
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

    const auto levelNose = unitOr({forward.x, 0, forward.z}, localForward);
    const auto levelTrack = unitOr({airflow.x, 0, airflow.z}, levelNose);
    const auto trackRight = glm::cross(levelTrack, worldUp);
    const auto trackUp = glm::cross(trackRight, airflow);
    // The pilot's aim commands the nose; the autopilot's aim is a flight path. Offsetting the
    // aim by the current angle of attack and sideslip turns a nose demand into a path demand
    // that is met exactly when the nose points at the aim.
    const bool noseCommand = !aircraft.autopilotSteering && !aircraft.grounded;
    const bool protectedPitch = noseCommand && aircraft.manualPitch != 0.0f;
    const auto pathAim = noseCommand ? rotateByArc(aim, forward, airflow) : aim;
    // Follow the shortest arc on the direction sphere. The tangent gives a single turn demand,
    // including diagonal aim and the coupling between heading and flight-path angle.
    const float alignment = std::clamp(glm::dot(pathAim, airflow), -1.0f, 1.0f);
    const auto tangent = pathAim - airflow * alignment;
    const float errorAngle = std::atan2(glm::length(tangent), alignment);
    const bool cursorSteering = noseCommand && !aircraft.keyboardSteering && !protectedPitch;
    constexpr float basePathGain = 1.05f;
    // Give small cursor corrections more authority and blend back to the base gain for large maneuvers.
    const float pathGain = cursorSteering
        ? std::lerp(1.45f, basePathGain, glm::smoothstep(glm::radians(5.0f), glm::radians(25.0f), errorAngle))
        : basePathGain;
    const auto steer = unitOr(tangent, trackRight) * (airspeed * pathGain * std::min(errorAngle, glm::radians(50.0f)));
    const auto liftDemand = steer + gravity * (worldUp - airflow * airflow.y);
    const float pathAcceleration = glm::dot(liftDemand, trackUp);
    const float lateralAcceleration = glm::dot(liftDemand, trackRight);
    // A descending aim still needs lateral steering, even when the pitch demand unloads the wings.
    const float bankCommand = std::atan2(lateralAcceleration, std::max(4.0f, pathAcceleration));
    const float targetPathAngle = std::asin(std::clamp(pathAim.y, -1.0f, 1.0f));
    const float descentError = pathAngle - targetPathAngle;
    const float steepDive = cursorSteering && !result.recovering ?
        glm::smoothstep(glm::radians(42.0f), glm::radians(59.0f), -targetPathAngle) *
        glm::smoothstep(glm::radians(3.0f), glm::radians(27.0f), descentError) *
        glm::smoothstep(2.0f, 12.0f, std::abs(lateralAcceleration)) : 0.0f;
    // A steep diagonal dive can bank past vertical to aim the lift into the descent.
    const float diveBankLimit = glm::radians(110.0f);
    const float diveBank = std::clamp(std::atan2(lateralAcceleration, std::max(-gravity, pathAcceleration)),
                                      -diveBankLimit, diveBankLimit);

    // Reserve vertical lift before banking. Predict some of the commanded bank so the elevator
    // starts compensating before the wings reach the requested angle.
    const float liftBudget = pressureArea * (model.zeroLift + liftSlope * criticalAlpha * 0.83f) * std::cos(beta);
    const float bankLimit = std::acos(std::clamp(mass * std::max(0.0f, pathAcceleration) /
                                                std::max(liftBudget, 1.0f), 0.0f, 1.0f));
    // At the lift limit, still lean a little into a lateral aim so the turn starts while climbing.
    const float bankWithReserve = std::min(glm::radians(64.0f), std::max(bankLimit, glm::radians(10.0f)));
    const float coordinatedBank = std::clamp(bankCommand, -bankWithReserve, bankWithReserve);
    float desiredBank = std::lerp(coordinatedBank, diveBank, steepDive);
    const float liftUp = std::clamp(liftDirection.y / std::max(0.2f, std::cos(pathAngle)), 0.45f, 1.0f);
    const float predictedLiftUp = std::lerp(liftUp, std::min(liftUp, std::cos(coordinatedBank)), 0.5f);
    // Keep positive lift in a steep descending turn so banking redirects the flight path.
    // Partial weight support still lets the airplane descend while it rolls in.
    const float turnWeight = aircraft.keyboardSteering || result.recovering ? 0.0f :
        glm::smoothstep(glm::radians(12.0f), glm::radians(50.0f), std::abs(coordinatedBank));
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
    const float liftArea = std::max(pressureArea * std::cos(beta), 1.0f);
    const auto alphaForLift = [&](float lift) { return (lift / liftArea - model.zeroLift) / liftSlope; };
    float targetAlpha = alphaForLift(mass * verticalLiftDemand / predictedLiftUp + liftBias);
    const float protectedAlpha = criticalAlpha * 0.80f;
    if (noseCommand)
    {
        if (protectedPitch)
        {
            // Leave a margin below the stall angle. At high airspeed the load limit can
            // require an even smaller angle of attack.
            const float maneuverAlpha = criticalAlpha * 0.86f;
            const float lower = std::clamp(alphaForLift(-3.0f * mass * gravity), -protectedAlpha, maneuverAlpha);
            const float upper = std::clamp(alphaForLift(7.5f * mass * gravity), -protectedAlpha, maneuverAlpha);
            const float command = std::clamp(aircraft.manualPitch, -1.0f, 1.0f);
            targetAlpha = std::lerp(std::clamp(targetAlpha, lower, upper), command > 0.0f ? upper : lower, std::abs(command));

            // Ease the pull toward zero lift when the wing is running out of lift in the climb.
            const float liftToWeight = liftBudget / (mass * gravity);
            const float reserve = 0.40f + 0.45f * std::max(airflow.y, 0.0f);
            const float pitchAuthority = glm::smoothstep(reserve, reserve + 0.38f, liftToWeight);
            const float unloadAlpha = std::clamp(alphaForLift(0.0f), lower, upper);
            targetAlpha = std::min(targetAlpha, std::lerp(unloadAlpha, upper, pitchAuthority));
        }
        else
        {
            // Leave a stall margin for bank compensation while allowing direct climb and dive commands.
            const float unbankedAlpha = alphaForLift(mass * pathAcceleration);
            targetAlpha = std::clamp(targetAlpha, std::min(unbankedAlpha, -protectedAlpha), std::max(unbankedAlpha, protectedAlpha));
            // Apply only the component of the commanded acceleration that the wings can produce at the current bank.
            const float diveLift = mass * std::clamp(glm::dot(liftDemand, liftDirection), 0.0f, 6.5f * gravity);
            const float diveAlpha = std::clamp(alphaForLift(diveLift + liftBias), -protectedAlpha, protectedAlpha);
            targetAlpha = std::lerp(targetAlpha, diveAlpha, steepDive);
        }

        // Cursor steering can deliberately pitch through the stall warning. Protected pitch
        // assists recovery even while the key is held.
        const bool pitchingIntoStall = std::copysign(1.0f, alpha) * (aim.y - forward.y) > std::sin(glm::radians(5.0f));
        const bool spinning = std::abs(beta) > glm::radians(35.0f) && yawRate > 0.55f;
        if (spinning || (result.telemetry.stalled && (protectedPitch || !pitchingIntoStall || separation > 0.5f)))
            result.recovering = true;
        else if (std::abs(alpha) < criticalAlpha * 0.60f && std::abs(beta) < glm::radians(12.0f) && yawRate < 0.45f)
            result.recovering = false;
        if (result.recovering)
        {
            targetAlpha = 0.0f;
            desiredBank = 0.0f;
        }
    }
    if (aircraft.grounded)
    {
        desiredBank = 0.0f;
        targetAlpha = 0.0f;
    }

    if (aircraft.autopilotSteering)
    {
        // Keep the wing unloaded while the autopilot regains speed after a stall.
        targetAlpha = std::clamp(targetAlpha, -glm::radians(13.0f), glm::radians(25.0f));
        if (result.telemetry.stalled)
            result.recovering = true;
        else if (airspeed >= 35.0f && std::abs(alpha) < criticalAlpha * 0.7f && std::abs(targetAlpha) < criticalAlpha * 0.78f)
            result.recovering = false;
        if (result.recovering)
        {
            const float alphaLimit = std::lerp(glm::radians(2.0f), criticalAlpha * 0.80f,
                                               glm::smoothstep(27.0f, 46.0f, airspeed));
            targetAlpha = std::clamp(targetAlpha, -alphaLimit, alphaLimit);
            desiredBank = std::clamp(desiredBank, -glm::radians(18.0f), glm::radians(18.0f));
        }
    }

    const bool playerRecovery = noseCommand && result.recovering;
    const auto desiredUp = worldUp * std::cos(desiredBank) + glm::cross(levelNose, worldUp) * std::sin(desiredBank);
    // During a manual pull or rudder maneuver, damp roll rate without leveling the wings.
    const bool manualManeuver = noseCommand && !playerRecovery && (protectedPitch || aircraft.manualYaw != 0.0f);
    // In a spin, use the surfaces to arrest rotation before asking them to level the wings.
    const float leveling = playerRecovery ? 1.0f - separation * glm::smoothstep(0.45f, 1.0f, yawRate) : 1.0f;
    const float rollError = manualManeuver ? 0.0f : leveling * std::atan2(glm::dot(desiredUp, right), glm::dot(desiredUp, up));

    const float authority = std::lerp(1.0f, 0.32f, separation) * std::cos(beta);
    const float elevatorAuthority = aircraft.autopilotSteering ? std::lerp(1.0f, 0.68f, separation) * std::cos(beta) : 1.0f;
    const auto neutralLoads = loadsFor(glm::vec3{0});
    const auto acceleration = (rotation * (thrustForce + neutralLoads.force)) / mass - worldUp * gravity;
    const float horizontalSpeed = std::hypot(body.linearVelocity.x, body.linearVelocity.z);
    const float headingRate = -glm::cross(levelTrack, acceleration).y / std::max(horizontalSpeed, 15.0f);
    const float flowPitchRate = glm::dot(acceleration, liftDirection) / std::max(airspeed, 12.0f);
    // Follow the flight path's pitch rate through manual pulls and steep dives.
    // Ordinary cursor turns use the pitch rotation of a coordinated banked turn.
    const float coordinatedPitchRate = -right.y * std::clamp(headingRate, -0.65f, 0.65f);
    const float flightPathPitchRate = std::clamp(flowPitchRate, -0.9f, 0.9f);
    const float turnPitchRate = protectedPitch && !playerRecovery ? flightPathPitchRate :
        std::lerp(coordinatedPitchRate, flightPathPitchRate, playerRecovery ? 0.0f : steepDive);
    const auto dampingRates = (angularVelocity - glm::vec3{turnPitchRate, 0, 0}) *
                              (55.0f / std::max(airspeed, 20.0f));
    const float recoveryPitch = result.recovering ? std::clamp(0.46f * flowPitchRate, -0.19f, 0.11f) : 0.0f;
    const float bank = std::atan2(-right.y, up.y);
    const float coordinatedRate = manualManeuver ? 0.0f :
        gravity * std::tan(std::clamp(bank, -1.12f, 1.12f)) / std::max(airspeed, 15.0f);
    const auto localAim = inverse * aim;
    // The sideways component of the nose-to-target rotation drives the rudder in body axes.
    // It still points toward the target when the wings are steeply banked.
    const float tangentLength = std::hypot(localAim.x, localAim.y);
    const float noseYawError = tangentLength > 1e-6f ? std::atan2(tangentLength, -localAim.z) * localAim.x / tangentLength : 0.0f;
    const float aimRudder = cursorSteering && !playerRecovery ?
        (1.0f - separation) * std::clamp(0.24f * noseYawError, -0.16f, 0.16f) : 0.0f;
    const float pathRudder = aircraft.autopilotSteering && !aircraft.grounded ?
        0.052f * std::clamp(std::atan2(localAim.x, -localAim.z), -0.7f, 0.7f) * (1.0f - separation) : 0.0f;
    const float bankGain = cursorSteering ? 0.35f : 0.25f;
    // Brake yaw during spin recovery and as the nose approaches a direct cursor target.
    const float yawDamping = cursorSteering || playerRecovery ? 0.24f : 0.080f;

    // Desired moments of the reference airplane, as body-axis angular accelerations.
    const float stallPitch = aircraft.autopilotSteering ? 0.035f * separation * std::copysign(wingFraction, alpha) : 0.0f;
    const float pitchCoefficient = elevatorAuthority * std::clamp(1.10f * (targetAlpha - alpha), -0.205f, 0.205f) +
                                   recoveryPitch - 0.38f * dampingRates.x - stallPitch;
    const float rollCoefficient = (playerRecovery ? 1.0f : authority) * std::clamp(bankGain * rollError, -0.14f, 0.14f) +
                                  0.12f * dampingRates.z * wingFraction;
    const float yawCoefficient = aimRudder + (playerRecovery ? 0.17f * beta :
        authority * (0.17f * beta + 0.055f * coordinatedRate + pathRudder)) + yawDamping * dampingRates.y;
    const float handling = pressure * handlingArea;
    const glm::vec3 referenceMoment{handling * handlingChord * pitchCoefficient, -handling * handlingSpan * yawCoefficient,
                                    -handling * handlingSpan * rollCoefficient};
    const auto& reference = AeroModel::stock();
    const auto inertia = aircraft.fuelLiters ? model.inertia * (mass / std::max(0.1f, model.mass)) : model.inertia;
    const auto desiredMoment = inertia * (glm::inverse(reference.inertia) * referenceMoment);

    if (!aircraft.crashed && playerRecovery && !model.controls.empty())
    {
        // Separated flow can reverse control effectiveness. Evaluate the actual moment
        // across the available travel so recovery can use either side of a stalled surface.
        const auto inverseInertia = glm::inverse(inertia);
        const auto error = [&](glm::vec3 commands) {
            const auto residual = inverseInertia * (loadsFor(commands).torque + thrustTorque - desiredMoment);
            const auto weighted = residual * glm::vec3{2.0f, 1.0f, 1.0f};
            return glm::dot(weighted, weighted);
        };
        auto commands = aircraft.surfaces.axes();
        float best = error(commands);
        for (const bool refine : {false, true})
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                const float center = refine ? commands[axis] : 0.0f;
                const float step = refine ? 0.125f : 0.25f;
                const int samplesPerSide = refine ? 1 : 4;
                auto candidate = commands;
                for (int offset = -samplesPerSide; offset <= samplesPerSide; ++offset)
                {
                    candidate[axis] = std::clamp(center + offset * step, -1.0f, 1.0f);
                    const float score = error(candidate);
                    if (score < best)
                    {
                        best = score;
                        commands = candidate;
                    }
                }
            }
        }
        return finish(moveSurfaces(aircraft, commands, seconds));
    }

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
        // On the runway, solve the remaining axes around the direct elevator setting.
        const bool directElevator = aircraft.grounded && aircraft.manualPitch != 0.0f;
        const glm::vec3 baseline{directElevator ? std::clamp(aircraft.manualPitch, -1.0f, 1.0f) : 0.0f, 0, 0};
        const auto neutral = staticLoads(baseline) + thrustTorque;
        constexpr float probe = 0.25f;
        glm::mat3 effect{0};
        for (int axis = directElevator ? 1 : 0; axis < 3; ++axis)
        {
            auto command = baseline;
            command[axis] += probe;
            effect[axis] = (staticLoads(command) + thrustTorque - neutral) / probe;
        }
        assist = allocateCommands(effect, desiredMoment - neutral, glm::inverse(inertia), directElevator, cursorSteering);
    }
    return finish(aircraft.crashed ? ControlSurfaces{} : moveSurfaces(aircraft, assist, seconds));
}

void stepAircraft(PhysicsWorld& physics, entt::entity entity, Aircraft& aircraft, float seconds)
{
    if (aircraft.obliterated) return; // The terminal crash removes this body's collider.
    aircraft.enginePower = std::lerp(aircraft.enginePower, aircraft.crashed ? 0.0f : aircraft.throttle, 1.0f - std::exp(-seconds / 0.45f));
    if (aircraft.fuelLiters)
    {
        auto& fuel = *aircraft.fuelLiters;
        const double loss = aircraft.fuelBurnLitersPerSecond() + aircraft.fuelLeakLitersPerSecond();
        fuel = std::max(0.0, fuel - loss * seconds);
        if (fuel == 0.0) aircraft.enginePower = 0.0f;
        const float mass = aircraft.loadedMass();
        if (mass != aircraft.currentMass)
        {
            physics.setBodyMass(entity, mass);
            aircraft.currentMass = mass;
        }
    }
    const auto body = physics.bodyState(entity);
    const auto forces = calculateFlightForces(body, aircraft, seconds);
    aircraft.recovering = forces.recovering;
    aircraft.telemetry = forces.telemetry;
    aircraft.surfaces = forces.surfaces;
    physics.applyForceAndTorque(entity, forces.force, forces.torque);
}
