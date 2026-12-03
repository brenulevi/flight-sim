#include "flight_session.h"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <random>
#include <span>
#include <stdexcept>
#include <vector>

#include "flight/aircraft_weapon.h"
#include "flight/flight_world.h"
#include "net/udp_socket.h"

namespace
{
    using Clock = std::chrono::steady_clock;
    constexpr auto connectionTimeout = std::chrono::seconds{5};
    constexpr auto triggerTimeout = std::chrono::milliseconds{250};
    constexpr auto resetInterval = std::chrono::milliseconds{500};
    constexpr float snapshotInterval = 1.0f / 30.0f;
    constexpr std::size_t maxPilots = 8;
    constexpr std::size_t maxPacketSize = 1200;
    constexpr int maxPacketsPerUpdate = 128;
    constexpr std::uint32_t localHostId = 1;
    constexpr auto maxAircraft = maxPilots + 1;
    constexpr std::uint32_t aiId = 0xffffffff;
    constexpr std::uint32_t protocol = 0x4d463037; // MF07
    constexpr std::size_t headerBytes = 13; // protocol, message type and client token
    constexpr std::size_t terrainBatch = (maxPacketSize - headerBytes - 5) / 16;
    constexpr std::size_t terrainPacketsPerSnapshot = 4;
    constexpr std::size_t tracerBatch = (maxPacketSize - headerBytes - 6) / 24;
    static_assert(headerBytes + 17 + maxAircraft * 130 <= maxPacketSize);
    static_assert(headerBytes + 5 + FlightWorld::maxImpactEffects * 41 <= maxPacketSize);
    constexpr std::size_t feedLimit = 32;
    enum class Message : std::uint8_t { join = 1, controls, snapshot, leave, damage, terrain, tracers, impacts, feed };

    struct FeedEntry
    {
        std::uint32_t sequence;
        std::uint32_t pilot;
        FlightFeedKind kind;
    };

    struct Packet
    {
        std::array<std::uint8_t, maxPacketSize + 1> bytes;
        std::size_t size = 0;

        Packet(Message type, const std::array<std::uint32_t, 2>& token)
        {
            integer(protocol);
            byte(static_cast<std::uint8_t>(type));
            for (const auto part : token) integer(part);
        }

        void byte(std::uint8_t value) { bytes.at(size++) = value; }

        void integer(std::uint32_t value)
        {
            for (int shift = 24; shift >= 0; shift -= 8)
                byte(static_cast<std::uint8_t>(value >> shift));
        }

        void signedInteger(int value) { integer(std::bit_cast<std::uint32_t>(static_cast<std::int32_t>(value))); }

        void raw(std::span<const std::uint8_t> values)
        {
            auto destination = std::span{bytes}.first(maxPacketSize).subspan(size);
            if (values.size() > destination.size()) throw std::length_error("Aircraft damage mask exceeds the packet budget");
            std::ranges::copy(values, destination.begin());
            size += values.size();
        }

        void real(float value) { integer(std::bit_cast<std::uint32_t>(value)); }
        void vector(glm::vec3 value) { real(value.x); real(value.y); real(value.z); }
        void fraction(float value)
        {
            const auto fixed = static_cast<std::uint16_t>(std::lround(std::clamp(value, 0.0f, 1.0f) * 65535.0f));
            byte(static_cast<std::uint8_t>(fixed >> 8));
            byte(static_cast<std::uint8_t>(fixed));
        }

        void send(const UdpSocket& socket, UdpEndpoint endpoint) const
        {
            socket.send(endpoint, std::span{bytes}.first(size));
        }
    };

    struct Reader
    {
        std::span<const std::uint8_t> bytes;
        bool valid = true;

        std::uint8_t byte()
        {
            if (bytes.empty())
            {
                valid = false;
                return 0;
            }
            const auto value = bytes.front();
            bytes = bytes.subspan(1);
            return value;
        }

        std::uint32_t integer()
        {
            std::uint32_t value = 0;
            for (int i = 0; i < 4; ++i) value = (value << 8) | byte();
            return value;
        }

        int signedInteger() { return std::bit_cast<std::int32_t>(integer()); }

        float real()
        {
            const float value = std::bit_cast<float>(integer());
            valid = valid && std::isfinite(value);
            return value;
        }

        glm::vec3 vector() { return {real(), real(), real()}; }
        float fraction()
        {
            const auto high = byte();
            const auto low = byte();
            return ((high << 8) | low) / 65535.0f;
        }
        bool finished() const { return valid && bytes.empty(); }
    };

    struct PilotSnapshot
    {
        std::uint32_t id = 0;
        std::uint32_t generation = 0;
        std::uint32_t damageRevision = 0;
        int ammunition = 0;
        float hitFeedback = 0;
        BodyState body{};
        ControlSurfaces surfaces;
        float angleOfAttack = 0;
        float loadFactor = 0;
        float throttle = 0;
        float enginePower = 0;
        std::array<float, 2> wingIntegrity{};
        float engineIntegrity = 0;
        float airframeIntegrity = 0;
        float fuelLiters = 0;
        float currentMass = 0;
        std::uint8_t leakingTanks = 0;
        std::uint8_t burningTanks = 0;
        std::uint8_t detonatedBoxes = 0;
        bool stalled = false;
        bool crashed = false;
        bool obliterated = false;
        bool grounded = false;
        std::uint8_t failedGear = 0;
    };

    void writePilot(Packet& packet, std::uint32_t id, std::uint32_t generation,
                    const FlightWorld& world, const AircraftInstance& pilot, const ProjectileWeapon* weapons)
    {
        // A terminal damage mask can arrive after the aircraft body has been removed.
        const auto& breakupBody = pilot.breakupBody();
        const auto body = breakupBody ? *breakupBody : world.bodyState(pilot);
        const auto& state = pilot.state();
        const auto rotation = body.transform.rotation;
        packet.integer(id);
        packet.integer(generation);
        packet.integer(pilot.damageRevision());
        packet.integer(weapons ? weapons->ammunition() : 0);
        packet.real(weapons ? weapons->hitFeedback() : 0.0f);
        packet.vector(body.transform.position);
        packet.real(rotation.w);
        packet.vector({rotation.x, rotation.y, rotation.z});
        packet.vector(body.linearVelocity);
        packet.vector(body.angularVelocity);
        packet.vector(body.centerOfMass);
        packet.real(state.surfaces.elevator);
        packet.real(state.surfaces.aileron);
        packet.real(state.surfaces.rudder);
        packet.real(state.telemetry.angleOfAttack);
        packet.real(state.telemetry.loadFactor);
        packet.real(state.throttle);
        packet.real(state.enginePower);
        packet.fraction(state.integrity.wingFraction(0));
        packet.fraction(state.integrity.wingFraction(1));
        packet.fraction(state.integrity.engine);
        packet.fraction(state.integrity.airframe);
        packet.real(static_cast<float>(state.fuelLiters.value_or(0.0)));
        packet.real(state.currentMass);
        packet.byte(state.leakingTanks);
        packet.byte(state.burningTanks);
        packet.byte(state.detonatedBoxes);
        packet.byte((state.telemetry.stalled ? 1 : 0) | (state.crashed ? 2 : 0) | (state.obliterated ? 4 : 0) |
                    (state.grounded ? 8 : 0) | (state.failedGear << 4));
    }

    PilotSnapshot readPilot(Reader& packet)
    {
        PilotSnapshot pilot;
        pilot.id = packet.integer();
        pilot.generation = packet.integer();
        pilot.damageRevision = packet.integer();
        const auto ammo = packet.integer();
        if (ammo > static_cast<unsigned int>(aircraftWeapon.ammunition)) packet.valid = false;
        else pilot.ammunition = static_cast<int>(ammo);
        pilot.hitFeedback = packet.real();
        pilot.body.transform.position = packet.vector();
        const float w = packet.real();
        const auto xyz = packet.vector();
        const glm::quat rotation{w, xyz};
        const float length = glm::length(rotation);
        if (length < 0.99f || length > 1.01f) packet.valid = false;
        if (packet.valid) pilot.body.transform.rotation = rotation / length;
        pilot.body.linearVelocity = packet.vector();
        pilot.body.angularVelocity = packet.vector();
        pilot.body.centerOfMass = packet.vector();
        pilot.surfaces = {packet.real(), packet.real(), packet.real()};
        pilot.angleOfAttack = packet.real();
        pilot.loadFactor = packet.real();
        pilot.throttle = packet.real();
        pilot.enginePower = packet.real();
        pilot.wingIntegrity = {packet.fraction(), packet.fraction()};
        pilot.engineIntegrity = packet.fraction();
        pilot.airframeIntegrity = packet.fraction();
        pilot.fuelLiters = packet.real();
        pilot.currentMass = packet.real();
        pilot.leakingTanks = packet.byte();
        pilot.burningTanks = packet.byte();
        pilot.detonatedBoxes = packet.byte();
        if (pilot.fuelLiters < 0 || pilot.currentMass < 0 || pilot.leakingTanks >= (1u << AircraftLayout::maxTanks) ||
            pilot.burningTanks >= (1u << AircraftLayout::maxTanks))
            packet.valid = false;
        const auto flags = packet.byte();
        pilot.stalled = (flags & 1) != 0;
        pilot.crashed = (flags & 2) != 0;
        pilot.obliterated = (flags & 4) != 0;
        pilot.grounded = (flags & 8) != 0;
        pilot.failedGear = (flags >> 4) & 7;
        return pilot;
    }

    bool newer(std::uint32_t received, std::uint32_t previous)
    {
        return received != previous && received - previous < 0x80000000u;
    }

    bool due(float& remaining, float seconds, float interval)
    {
        remaining -= seconds;
        if (remaining > 0) return false;
        remaining = std::max(0.0f, remaining + interval);
        return true;
    }

    std::array<std::uint32_t, 2> connectionToken()
    {
        std::random_device random;
        return {random(), random()};
    }

    struct DamageAck
    {
        std::uint32_t id = 0;
        std::uint32_t generation = 0;
        std::uint32_t revision = 0;
    };

    struct Replica
    {
        AircraftInstance* aircraft = nullptr;
        PilotSnapshot target;
        Transform from;
        float elapsed = 0;
        std::uint32_t appliedDamage = 0;
        std::uint32_t initialDamage = 0;

        bool accept(const PilotSnapshot& snapshot, bool local, FlightWorld& world, float localReloadRemaining)
        {
            const bool spawn = target.id == 0 || target.generation != snapshot.generation;
            from = spawn ? snapshot.body.transform : aircraft->transform();
            elapsed = spawn ? snapshotInterval : 0;
            auto& effects = world.weapons();
            if (spawn)
            {
                aircraft->resetReplica();
                appliedDamage = 0;
                initialDamage = snapshot.damageRevision;
            }
            else if (snapshot.ammunition < target.ammunition)
            {
                effects.emitMuzzle(snapshot.body);
                world.emitGunSound(Ballistics::muzzlePosition(snapshot.body, effects.definition()), aircraft->entity());
            }
            target = snapshot;
            if (local) effects.setReplicaState(snapshot.ammunition, snapshot.hitFeedback, localReloadRemaining);
            auto& state = aircraft->state();
            if (spawn && local)
            {
                const auto nose = snapshot.body.transform.rotation * glm::vec3{0, 0, -1};
                state.aim = glm::normalize(glm::vec3{nose.x, 0, nose.z});
                state.manualPitch = state.manualRoll = state.manualYaw = 0;
                state.keyboardSteering = false;
                state.pitchAimLocked = false;
                state.wheelBrake = false;
                state.throttle = snapshot.throttle;
            }
            state.surfaces = snapshot.surfaces;
            state.enginePower = snapshot.enginePower;
            state.fuelLiters = snapshot.fuelLiters;
            state.currentMass = snapshot.currentMass;
            state.leakingTanks = snapshot.leakingTanks;
            state.burningTanks = snapshot.burningTanks;
            state.detonatedBoxes = snapshot.detonatedBoxes;
            state.crashed = snapshot.crashed;
            state.obliterated = snapshot.obliterated;
            state.grounded = snapshot.grounded;
            state.failedGear = snapshot.failedGear;
            state.integrity.engine = snapshot.engineIntegrity;
            state.integrity.airframe = snapshot.airframeIntegrity;
            state.integrity.wings = snapshot.wingIntegrity;
            // Multiplayer currently uses the stock single-engine aircraft.
            if (state.aero.engines.size() == 1) state.aero.engines.front().health = snapshot.engineIntegrity;
            const auto velocity = snapshot.obliterated ? glm::vec3{0} : snapshot.body.linearVelocity;
            const float speed = glm::length(velocity);
            const auto track = speed > 0.01f ? velocity / speed :
                snapshot.body.transform.rotation * glm::vec3{0, 0, -1};
            state.telemetry = {speed, snapshot.angleOfAttack, velocity.y, snapshot.loadFactor, track, snapshot.stalled};
            if (snapshot.obliterated) aircraft->setVisible(false);
            return spawn;
        }

        void applyDamage(std::uint32_t generation, std::uint32_t revision, std::span<const std::uint8_t> mask)
        {
            if (generation != target.generation || revision <= appliedDamage || revision > target.damageRevision) return;
            if (aircraft->applyReplicaDamage(mask, target.body, revision > initialDamage)) appliedDamage = revision;
        }

        void update(float seconds)
        {
            elapsed = std::min(elapsed + seconds, snapshotInterval);
            const float fraction = elapsed / snapshotInterval;
            auto body = target.body;
            body.transform.position = glm::mix(from.position, body.transform.position, fraction);
            body.transform.rotation = glm::slerp(from.rotation, body.transform.rotation, fraction);
            if (target.obliterated) body = {body.transform, glm::vec3{0}, glm::vec3{0}};
            aircraft->setReplicaPose(body);
        }
    };
}

std::uint16_t parseFlightPort(std::string_view value)
{
    unsigned int port = 0;
    const auto [end, error] = std::from_chars(value.data(), value.data() + value.size(), port);
    if (error != std::errc{} || end != value.data() + value.size() || port == 0 || port > 65535)
        throw std::invalid_argument("The UDP port must be an integer from 1 to 65535");
    return static_cast<std::uint16_t>(port);
}

struct FlightHost::Impl
{
    struct Peer
    {
        UdpEndpoint endpoint;
        std::array<std::uint32_t, 2> token;
        AircraftInstance* aircraft;
        unsigned int slot;
        Clock::time_point heard;
        Clock::time_point nextReset{};
        std::uint32_t generation = 0;
        std::uint32_t inputSequence = 0;
        std::uint32_t reloadRequest = 0;
        std::uint32_t terrainAck = 0;
        std::array<DamageAck, maxAircraft> damageAcks{};
        std::uint32_t feedAck = 0;
        bool destructionReported = false;
    };

    FlightWorld& world;
    UdpSocket socket;
    std::uint16_t port;
    bool localPilot;
    std::map<std::uint32_t, Peer> peers;
    FlightFeedSink feed;
    std::deque<FeedEntry> feedEntries;
    std::uint32_t feedSequence = 0;
    bool localDestructionReported = false;
    std::uint32_t nextId = localHostId + 1;
    std::uint32_t localGeneration = 0;
    std::uint32_t snapshotSequence = 0;
    float broadcastIn = 0;

    void report(FlightFeedKind kind, std::uint32_t pilot)
    {
        if (feedEntries.size() == feedLimit) feedEntries.pop_front();
        feedEntries.push_back({++feedSequence, pilot, kind});
        if (feed) feed({kind, pilot, pilot == localHostId});
    }

    void reportDestructions()
    {
        const auto check = [this](std::uint32_t id, const AircraftInstance& aircraft, bool& reported) {
            const bool destroyed = aircraft.state().crashed;
            if (destroyed && !reported) report(FlightFeedKind::destroyed, id);
            reported = destroyed;
        };
        if (localPilot) check(localHostId, world.aircraft(), localDestructionReported);
        for (auto& [id, peer] : peers) check(id, *peer.aircraft, peer.destructionReported);
    }

    void sendFeed(const Peer& peer) const
    {
        const auto first = std::ranges::find_if(feedEntries, [&](const auto& entry) {
            return newer(entry.sequence, peer.feedAck);
        });
        if (first == feedEntries.end()) return;
        Packet packet{Message::feed, peer.token};
        packet.byte(static_cast<std::uint8_t>(feedEntries.end() - first));
        for (auto entry = first; entry != feedEntries.end(); ++entry)
        {
            packet.integer(entry->sequence);
            packet.integer(entry->pilot);
            packet.byte(static_cast<std::uint8_t>(entry->kind));
        }
        packet.send(socket, peer.endpoint);
    }

    void receive(UdpEndpoint from, Reader packet, Clock::time_point now)
    {
        if (packet.integer() != protocol) return;
        const auto type = static_cast<Message>(packet.byte());
        const std::array token{packet.integer(), packet.integer()};
        if (!packet.valid) return;

        auto peer = std::ranges::find_if(peers, [&](const auto& entry) {
            return entry.second.endpoint == from && entry.second.token == token;
        });

        if (type == Message::join && packet.finished())
        {
            if (peer != peers.end())
            {
                peer->second.heard = now;
                return;
            }
            if (peers.size() + localPilot >= maxPilots || std::ranges::any_of(peers, [&](const auto& entry) {
                return entry.second.endpoint == from;
            })) return;
            unsigned int slot = 1;
            while (std::ranges::any_of(peers, [&](const auto& entry) { return entry.second.slot == slot; })) ++slot;
            const auto id = nextId++;
            auto& pilot = world.addPeerAircraft(id, slot);
            auto& joined = peers.emplace(id, Peer{from, token, &pilot, slot, now}).first->second;
            joined.feedAck = feedSequence;
            report(FlightFeedKind::connected, id);
            return;
        }

        if (peer == peers.end()) return;
        auto& pilot = peer->second;
        if (type == Message::leave && packet.finished())
        {
            report(FlightFeedKind::disconnected, peer->first);
            world.removePeerAircraft(peer->first);
            peers.erase(peer);
            return;
        }
        if (type != Message::controls) return;

        const auto sequence = packet.integer();
        const auto generation = packet.integer();
        const auto aim = packet.vector();
        const float pitch = packet.real();
        const float roll = packet.real();
        const float yaw = packet.real();
        const float throttle = packet.real();
        const auto flags = packet.byte();
        const auto reloadRequest = packet.integer();
        const auto terrainAck = packet.integer();
        const auto feedAck = packet.integer();
        const auto ackCount = packet.byte();
        if (ackCount > maxAircraft) return;
        std::array<DamageAck, maxAircraft> damageAcks{};
        for (std::size_t i = 0; i < ackCount; ++i)
            damageAcks[i] = {packet.integer(), packet.integer(), packet.integer()};
        const float aimLength = glm::length(aim);
        if (!packet.finished() || aimLength < 0.95f || aimLength > 1.05f || std::abs(pitch) > 1 ||
            std::abs(roll) > 1 || std::abs(yaw) > 1 || throttle < 0 || throttle > 1 || flags > 15) return;

        if (!newer(sequence, pilot.inputSequence)) return;
        pilot.inputSequence = sequence;
        pilot.heard = now;
        pilot.damageAcks = damageAcks;
        if (terrainAck <= world.terrain().recordedEdits().size())
            pilot.terrainAck = std::max(pilot.terrainAck, terrainAck);
        if (newer(feedAck, pilot.feedAck) && !newer(feedAck, feedSequence)) pilot.feedAck = feedAck;
        if (generation != pilot.generation) return;
        auto& state = pilot.aircraft->state();
        if ((flags & 2) && state.crashed && now >= pilot.nextReset)
        {
            world.resetPeerAircraft(peer->first);
            pilot.destructionReported = false;
            ++pilot.generation;
            pilot.nextReset = now + resetInterval;
            return;
        }

        auto& weapons = world.peerWeapons(peer->first);
        weapons.setTrigger((flags & 4) != 0);
        if (newer(reloadRequest, pilot.reloadRequest))
        {
            pilot.reloadRequest = reloadRequest;
            if (!state.crashed) weapons.requestReload();
        }
        if (state.crashed) return;
        state.aim = aim / aimLength;
        state.manualPitch = pitch;
        state.manualRoll = roll;
        state.manualYaw = yaw;
        state.throttle = throttle;
        state.keyboardSteering = (flags & 1) != 0;
        state.wheelBrake = (flags & 8) != 0;
    }

    void sendDamage(const Peer& peer, std::uint32_t id, std::uint32_t generation, const AircraftInstance& aircraft)
    {
        const auto revision = aircraft.damageRevision();
        if (revision == 0 || std::ranges::any_of(peer.damageAcks, [&](const auto& ack) {
            return ack.id == id && ack.generation == generation && ack.revision == revision;
        })) return;

        Packet packet{Message::damage, peer.token};
        packet.integer(id);
        packet.integer(generation);
        packet.integer(revision);
        packet.raw(aircraft.damageMask());
        packet.send(socket, peer.endpoint);
    }

    void sendTerrain(const Peer& peer, std::span<const TerrainRemoval> edits)
    {
        std::size_t offset = peer.terrainAck;
        for (std::size_t i = 0; i < terrainPacketsPerSnapshot && offset < edits.size(); ++i)
        {
            const auto batch = edits.subspan(offset, std::min(terrainBatch, edits.size() - offset));
            Packet packet{Message::terrain, peer.token};
            packet.integer(static_cast<std::uint32_t>(offset));
            packet.byte(static_cast<std::uint8_t>(batch.size()));
            for (const auto& removal : batch)
            {
                packet.signedInteger(removal.x);
                packet.signedInteger(removal.z);
                packet.signedInteger(removal.firstY);
                packet.signedInteger(removal.lastY);
            }
            packet.send(socket, peer.endpoint);
            offset += batch.size();
        }
    }

    void sendTracers(const Peer& peer, std::span<const GunProjectile> tracers)
    {
        std::uint8_t partIndex = 0;
        while (!tracers.empty())
        {
            const auto batch = tracers.first(std::min(tracerBatch, tracers.size()));
            Packet packet{Message::tracers, peer.token};
            packet.integer(snapshotSequence);
            packet.byte(partIndex++);
            packet.byte(static_cast<std::uint8_t>(batch.size()));
            for (const auto& tracer : batch)
            {
                packet.vector(tracer.position);
                packet.vector(tracer.velocity);
            }
            packet.send(socket, peer.endpoint);
            tracers = tracers.subspan(batch.size());
        }
    }

    void sendImpacts(const Peer& peer, std::span<const WorldImpactEffect> effects)
    {
        if (effects.empty()) return;
        Packet packet{Message::impacts, peer.token};
        packet.integer(snapshotSequence);
        packet.byte(static_cast<std::uint8_t>(effects.size()));
        for (const auto& [kind, impact] : effects)
        {
            packet.byte(static_cast<std::uint8_t>(kind));
            packet.vector(impact.point);
            packet.vector(impact.normal);
            packet.real(impact.closingSpeed);
            packet.vector(impact.velocity);
        }
        packet.send(socket, peer.endpoint);
    }

};

FlightHost::FlightHost(FlightWorld& world, std::uint16_t port, bool localPilot, FlightFeedSink feed)
    : impl_(new Impl{world, UdpSocket{port}, port, localPilot, {}, std::move(feed)})
{
    impl_->port = impl_->socket.localPort();
    world.spawnAiAircraft();
}

FlightHost::~FlightHost() = default;

void FlightHost::receive()
{
    impl_->reportDestructions();
    const auto now = Clock::now();
    std::erase_if(impl_->peers, [&](const auto& entry) {
        const auto silence = now - entry.second.heard;
        if (silence >= triggerTimeout)
        {
            impl_->world.peerWeapons(entry.first).setTrigger(false);
            entry.second.aircraft->state().wheelBrake = false;
        }
        if (silence < connectionTimeout) return false;
        impl_->report(FlightFeedKind::disconnected, entry.first);
        impl_->world.removePeerAircraft(entry.first);
        return true;
    });
    std::array<std::uint8_t, maxPacketSize + 1> bytes;
    for (int i = 0; i < maxPacketsPerUpdate; ++i)
    {
        UdpEndpoint from;
        const auto size = impl_->socket.receive(from, bytes);
        if (size == 0) break;
        if (size <= maxPacketSize) impl_->receive(from, Reader{std::span{bytes}.first(size)}, now);
    }
}

void FlightHost::broadcast(float seconds)
{
    impl_->reportDestructions();
    if (!due(impl_->broadcastIn, seconds, snapshotInterval)) return;
    if (impl_->peers.empty())
    {
        impl_->world.clearImpactEffects();
        return;
    }
    ++impl_->snapshotSequence;
    const auto& ai = *impl_->world.aiAircraft();
    const auto edits = impl_->world.terrain().recordedEdits();
    std::vector<GunProjectile> tracers;
    const auto collectTracers = [&](const ProjectileWeapon& weapons) {
        for (const auto& round : weapons.projectiles())
            if (round.tracer) tracers.push_back(round);
    };
    if (impl_->localPilot) collectTracers(impl_->world.weapons());
    for (const auto& [id, peer] : impl_->peers) collectTracers(impl_->world.peerWeapons(id));

    for (const auto& [id, peer] : impl_->peers)
    {
        Packet packet{Message::snapshot, peer.token};
        packet.integer(impl_->snapshotSequence);
        packet.integer(id);
        packet.integer(static_cast<std::uint32_t>(edits.size()));
        packet.real(impl_->world.peerWeapons(id).reloadRemaining());
        packet.byte(static_cast<std::uint8_t>(impl_->peers.size() + impl_->localPilot + 1));
        if (impl_->localPilot)
            writePilot(packet, localHostId, impl_->localGeneration, impl_->world, impl_->world.aircraft(), &impl_->world.weapons());
        for (const auto& [pilotId, pilot] : impl_->peers)
            writePilot(packet, pilotId, pilot.generation, impl_->world, *pilot.aircraft, &impl_->world.peerWeapons(pilotId));
        writePilot(packet, aiId, 0, impl_->world, ai, nullptr);
        packet.send(impl_->socket, peer.endpoint);
        impl_->sendFeed(peer);

        if (impl_->localPilot) impl_->sendDamage(peer, localHostId, impl_->localGeneration, impl_->world.aircraft());
        for (const auto& [pilotId, pilot] : impl_->peers)
            impl_->sendDamage(peer, pilotId, pilot.generation, *pilot.aircraft);
        impl_->sendDamage(peer, aiId, 0, ai);
        impl_->sendTerrain(peer, edits);
        impl_->sendTracers(peer, tracers);
        impl_->sendImpacts(peer, impl_->world.impactEffects());
    }
    impl_->world.clearImpactEffects();
}

void FlightHost::resetLocalPilot()
{
    if (!impl_->world.aircraft().state().crashed) return;
    impl_->reportDestructions();
    impl_->world.resetAircraft();
    impl_->localDestructionReported = false;
    ++impl_->localGeneration;
}

std::uint16_t FlightHost::port() const { return impl_->port; }

std::string FlightHost::status() const
{
    const auto total = impl_->peers.size() + impl_->localPilot;
    return "Hosting on UDP " + std::to_string(impl_->port) + "  |  " +
        std::to_string(total) + "/" + std::to_string(maxPilots) + " pilots";
}

struct FlightClient::Impl
{
    FlightWorld& world;
    UdpSocket socket{0};
    UdpEndpoint server;
    std::string address;
    FlightFeedSink feed;
    std::array<std::uint32_t, 2> token = connectionToken();
    Clock::time_point heard{};
    std::map<std::uint32_t, Replica> replicas;
    std::uint32_t localId = 0;
    std::uint32_t snapshotSequence = 0;
    std::uint32_t inputSequence = 0;
    std::uint32_t reloadRequest = 0;
    float sendIn = 0;
    bool reset = false;
    bool trigger = false;
    std::uint32_t terrainApplied = 0;
    std::uint32_t terrainLatest = 0;
    std::uint32_t tracerSequence = 0;
    std::uint16_t tracerParts = 0;
    std::uint32_t impactSequence = 0;
    std::optional<std::uint32_t> feedSequence;

    bool receive(Reader packet, Clock::time_point now)
    {
        if (packet.integer() != protocol) return false;
        const auto type = static_cast<Message>(packet.byte());
        if (std::array{packet.integer(), packet.integer()} != token) return false;
        if (!packet.valid) return false;
        if (type != Message::snapshot)
        {
            if (localId) receiveEffects(type, packet);
            return false;
        }
        const auto sequence = packet.integer();
        const auto id = packet.integer();
        const auto edits = packet.integer();
        const auto reloadRemaining = packet.real();
        const auto count = packet.byte();
        if (!packet.valid || id == 0 || count == 0 || count > maxAircraft ||
            reloadRemaining < 0 || reloadRemaining > ProjectileWeapon::reloadSeconds ||
            (localId && (id != localId || !newer(sequence, snapshotSequence)))) return false;

        std::vector<PilotSnapshot> pilots;
        pilots.reserve(count);
        for (int i = 0; i < count; ++i)
        {
            auto pilot = readPilot(packet);
            if (!packet.valid || pilot.id == 0 || std::ranges::any_of(pilots, [&](const auto& previous) {
                return previous.id == pilot.id;
            })) return false;
            pilots.push_back(pilot);
        }
        if (!packet.finished() || std::ranges::none_of(pilots, [&](const auto& pilot) { return pilot.id == id; }))
            return false;

        localId = id;
        snapshotSequence = sequence;
        terrainLatest = edits;
        heard = now;
        std::erase_if(replicas, [&](const auto& entry) {
            if (std::ranges::any_of(pilots, [&](const auto& pilot) { return pilot.id == entry.first; })) return false;
            world.removePeerAircraft(entry.first);
            return true;
        });

        bool localSpawn = false;
        for (const auto& pilot : pilots)
        {
            const bool local = pilot.id == localId;
            auto& replica = replicas[pilot.id];
            if (!replica.aircraft)
                replica.aircraft = local ? &world.aircraft() : &world.addPeerAircraft(pilot.id, 0, pilot.id != aiId);
            if (replica.accept(pilot, local, world, reloadRemaining) && local)
            {
                localSpawn = true;
                reset = false;
            }
        }
        return localSpawn;
    }

    void receiveEffects(Message type, Reader packet)
    {
        switch (type)
        {
        case Message::damage:
        {
            const auto id = packet.integer();
            const auto generation = packet.integer();
            const auto revision = packet.integer();
            const auto replica = replicas.find(id);
            if (packet.valid && replica != replicas.end())
                replica->second.applyDamage(generation, revision, packet.bytes);
            break;
        }
        case Message::terrain:
            receiveTerrain(packet);
            break;
        case Message::tracers:
            receiveTracers(packet);
            break;
        case Message::impacts:
            receiveImpacts(packet);
            break;
        case Message::feed:
            receiveFeed(packet);
            break;
        default:
            break;
        }
    }

    void receiveFeed(Reader packet)
    {
        const auto count = packet.byte();
        if (count > feedLimit) return;
        std::array<FeedEntry, feedLimit> entries;
        const auto batch = std::span{entries}.first(count);
        for (auto& entry : batch)
        {
            entry = {packet.integer(), packet.integer(), static_cast<FlightFeedKind>(packet.byte())};
            if (entry.pilot == 0 || entry.kind > FlightFeedKind::destroyed) return;
        }
        if (!packet.finished()) return;
        for (const auto& entry : batch)
        {
            if (feedSequence && !newer(entry.sequence, *feedSequence)) continue;
            feedSequence = entry.sequence;
            if (feed) feed({entry.kind, entry.pilot, entry.pilot == localId});
        }
    }

    void receiveTerrain(Reader packet)
    {
        const auto offset = packet.integer();
        const auto count = packet.byte();
        if (count > terrainBatch || offset > terrainApplied || terrainApplied - offset >= count) return;

        std::array<TerrainRemoval, terrainBatch> edits;
        for (std::size_t i = 0; i < count; ++i)
        {
            auto& edit = edits[i];
            edit = {packet.signedInteger(), packet.signedInteger(), packet.signedInteger(), packet.signedInteger()};
            // The largest crater spans fewer than 30 cells on each axis.
            constexpr int limit = 1 << 23;
            if (edit.x < -limit || edit.x > limit || edit.z < -limit || edit.z > limit ||
                edit.firstY < -4096 || edit.lastY > 4096 || edit.lastY < edit.firstY || edit.lastY - edit.firstY >= 30)
                return;
        }
        if (!packet.finished()) return;
        world.applyTerrainRemovals(std::span{edits}.first(count).subspan(terrainApplied - offset));
        terrainApplied = offset + count;
    }

    void receiveTracers(Reader packet)
    {
        const auto sequence = packet.integer();
        const auto part = packet.byte();
        const auto count = packet.byte();
        if (count > tracerBatch || part >= 16 ||
            (sequence != snapshotSequence && !newer(sequence, snapshotSequence))) return;
        if (sequence != tracerSequence)
        {
            if (!newer(sequence, tracerSequence)) return;
            tracerSequence = sequence;
            tracerParts = 0;
        }
        const auto bit = static_cast<std::uint16_t>(1u << part);
        if (tracerParts & bit) return;

        struct Tracer { glm::vec3 position, velocity; };
        std::array<Tracer, tracerBatch> tracers;
        for (std::size_t i = 0; i < count; ++i)
            tracers[i] = {packet.vector(), packet.vector()};
        if (!packet.finished()) return;
        tracerParts |= bit;
        for (const auto& [position, velocity] : std::span{tracers}.first(count))
            world.weapons().emitTracer(position - velocity * 0.018f, position, 10);
    }

    void receiveImpacts(Reader packet)
    {
        const auto sequence = packet.integer();
        const auto count = packet.byte();
        if (count > FlightWorld::maxImpactEffects || !newer(sequence, impactSequence)) return;

        std::array<WorldImpactEffect, FlightWorld::maxImpactEffects> effects;
        for (std::size_t i = 0; i < count; ++i)
        {
            auto& effect = effects[i];
            effect.kind = static_cast<WorldImpactKind>(packet.byte());
            effect.impact = {packet.vector(), packet.vector(), packet.real(), packet.vector()};
            const auto normalLength = glm::length(effect.impact.normal);
            if (effect.kind > WorldImpactKind::explosion || normalLength < 0.99f || normalLength > 1.01f ||
                effect.impact.closingSpeed < 0.0f) return;
        }
        if (!packet.finished()) return;
        impactSequence = sequence;
        for (const auto& effect : std::span{effects}.first(count)) world.emitReplicaImpact(effect);
    }

    void reconnect()
    {
        if (feed) feed({FlightFeedKind::disconnected, localId, true});
        for (const auto& [id, replica] : replicas)
            if (id != localId) world.removePeerAircraft(id);
        world.aircraft().resetReplica();
        world.aircraft().setVisible(false);
        world.weapons().reset();
        world.clearReplicaTerrain();
        replicas.clear();
        token = connectionToken();
        localId = 0;
        reset = trigger = false;
        reloadRequest = 0;
        sendIn = 0;
        terrainApplied = terrainLatest = 0;
        tracerSequence = impactSequence = 0;
        tracerParts = 0;
        feedSequence.reset();
    }
};

FlightClient::FlightClient(FlightWorld& world, std::string_view address, std::uint16_t port, FlightFeedSink feed)
    : impl_(new Impl{world, UdpSocket{0}, UdpEndpoint::parse(address, port), std::string{address}, std::move(feed)})
{
}

FlightClient::~FlightClient()
{
    if (!connected()) return;
    Packet packet{Message::leave, impl_->token};
    packet.send(impl_->socket, impl_->server);
}

bool FlightClient::receive(float seconds)
{
    const auto now = Clock::now();
    bool spawned = false;
    std::array<std::uint8_t, maxPacketSize + 1> bytes;
    for (int i = 0; i < maxPacketsPerUpdate; ++i)
    {
        UdpEndpoint from;
        const auto size = impl_->socket.receive(from, bytes);
        if (size == 0) break;
        if (size <= maxPacketSize && from == impl_->server)
            spawned = impl_->receive(Reader{std::span{bytes}.first(size)}, now) || spawned;
    }
    if (connected() && now - impl_->heard >= connectionTimeout) impl_->reconnect();
    for (auto& [id, replica] : impl_->replicas) replica.update(seconds);
    return spawned;
}

void FlightClient::sendControls(float seconds)
{
    if (!due(impl_->sendIn, seconds, connected() ? snapshotInterval : 0.25f)) return;
    Packet packet{connected() ? Message::controls : Message::join, impl_->token};
    if (connected())
    {
        const auto& state = impl_->world.aircraft().state();
        packet.integer(++impl_->inputSequence);
        packet.integer(impl_->replicas.at(impl_->localId).target.generation);
        packet.vector(state.aim);
        packet.real(state.manualPitch);
        packet.real(state.manualRoll);
        packet.real(state.manualYaw);
        packet.real(state.throttle);
        packet.byte((state.keyboardSteering ? 1 : 0) | (impl_->reset ? 2 : 0) | (impl_->trigger ? 4 : 0) |
                    (state.wheelBrake ? 8 : 0));
        packet.integer(impl_->reloadRequest);
        packet.integer(impl_->terrainApplied);
        packet.integer(impl_->feedSequence.value_or(0));
        const auto ackCount = std::ranges::count_if(impl_->replicas, [](const auto& entry) {
            return entry.second.appliedDamage != 0;
        });
        packet.byte(static_cast<std::uint8_t>(ackCount));
        for (const auto& [id, replica] : impl_->replicas)
        {
            if (replica.appliedDamage == 0) continue;
            packet.integer(id);
            packet.integer(replica.target.generation);
            packet.integer(replica.appliedDamage);
        }
    }
    packet.send(impl_->socket, impl_->server);
}

void FlightClient::requestReset()
{
    if (connected() && impl_->world.aircraft().state().crashed) impl_->reset = true;
}
void FlightClient::requestReload()
{
    if (connected() && !impl_->world.aircraft().state().crashed) ++impl_->reloadRequest;
}
void FlightClient::setTrigger(bool pressed) { impl_->trigger = pressed; }
bool FlightClient::connected() const { return impl_->localId != 0; }

std::string FlightClient::status() const
{
    const char* status = "Connecting to ";
    if (connected()) status = impl_->terrainApplied < impl_->terrainLatest ? "Syncing terrain from " : "Connected to ";
    return status + impl_->address + ":" + std::to_string(impl_->server.port);
}
