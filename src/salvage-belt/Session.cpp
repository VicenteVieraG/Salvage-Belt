#include "salvage-belt/Session.hpp"
#include "salvage-core/execution/Executor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <utility>
#if SALVAGE_ENABLE_THREADS
#include <thread>
#endif

namespace salvage::visual {
namespace {
using namespace core;

constexpr double lockTime = 1.5;
constexpr double pi = std::numbers::pi;
constexpr double maxFrameTime = 8.0 / 120.0;
constexpr Material shipMaterial{0.72, 0.25};

Vec3 limited(Vec3 vector, double limit) {
    const auto length = vector.length();
    return length > limit ? vector * (limit / length) : vector;
}

SimulationConfig rescueConfig() {
    SimulationConfig config;
    config.seed = 26;
    config.algorithm = Algorithm::sweepAndPrune;
    FieldSettings field;
    field.asteroids = 266;
    field.debris = 104;
    field.spawnBounds = {{-91, -23, -115}, {91, 31, 83}};
    field.extent = {0.65, 3.4};
    field.velocity = {-1.75, 1.75};

    Executor executor;
    const World generated{field, config.seed, executor};
    // The wreck's deck and fractured hull are represented by three static AABBs.
    // The transfer lane has a clear initial approach; drifting debris remains live.
    std::vector<Body> bodies{
        Body{{-14, 9.0, 52}, {}, 0.18, SphereCollider{RescueMission::shipRadius}, shipMaterial},
        Body{RescueMission::wreckOrigin + Vec3{0, 0.5, -18}, {}, 0, BoxCollider{{4.5, 2.65, 3.7}}, shipMaterial},
        Body{RescueMission::wreckOrigin + Vec3{0, -0.6, -10}, {}, 0, BoxCollider{{4.7, 2.58, 4.25}}, shipMaterial},
        Body{RescueMission::wreckOrigin + Vec3{0, 0.1, 1}, {}, 0, BoxCollider{{4.4, 3.1, 6.6}}, shipMaterial}
    };
    const auto fixedBodies = bodies.size();
    const auto initialField = generated.view().bodies;
    bodies.reserve(fixedBodies + initialField.size());
    for (const auto& body : initialField) {
        const auto gap = body.getPosition() - RescueMission::dock;
        const bool overlapsHull = std::ranges::any_of(std::span{bodies}.first(fixedBodies),
            [&](const Body& fixed) { return overlaps(body.aabb(), fixed.aabb()); });
        const auto launchGap = body.getPosition() - bodies.front().getPosition();
        if (gap.lengthSquared() > 15 * 15 && launchGap.lengthSquared() > 13 * 13 && !overlapsHull)
            bodies.push_back(body);
    }
    config.scene = std::move(bodies);
    return config;
}

bool hazardAhead(WorldView world, const Body& ship) {
    const auto speed = ship.getVelocity().length();
    if (speed < 1.0) return false;
    const auto direction = ship.getVelocity() * (1.0 / speed);
    for (const auto& body : world.bodies.subspan(1)) {
        const auto offset = body.getPosition() - ship.getPosition();
        const auto along = offset.dot(direction);
        if (along <= 0.0 || along > 7.0 + speed * 0.85) continue;
        const auto expanded = getExtents(body.getCollider()) + Vec3{3.7, 3.7, 3.7};
        const auto closest = offset - direction * along;
        if (std::abs(closest.x) < expanded.x && std::abs(closest.y) < expanded.y &&
            std::abs(closest.z) < expanded.z)
            return true;
    }
    return false;
}
}

std::size_t sandboxThreadLimit() noexcept {
#if SALVAGE_ENABLE_THREADS
    return std::max(1u, std::thread::hardware_concurrency());
#else
    return 1;
#endif
}

core::SimulationConfig sandboxConfig(const SandboxSettings& settings, core::Algorithm algorithm) {
    SimulationConfig config;
    config.seed = settings.seed;
    config.algorithm = algorithm;
    config.workers = settings.workers;
    FieldSettings field;
    field.asteroids = settings.bodies - settings.bodies / 3;
    field.debris = settings.bodies / 3;
    // Grow the volume with N. Snap the scale to a binary grid so cbrt rounding
    // cannot perturb the seeded positions between optimized setup call sites.
    constexpr std::array scale{5.4, 3.8, 2.45};
    const auto root = std::round(std::cbrt(static_cast<double>(settings.bodies)) * 256.0) / 256.0;
    const auto half = root * scale.at(static_cast<unsigned>(settings.density));
    field.spawnBounds = {{-half, -half, -half}, {half, half, half}};
    field.velocity = {-settings.drift, settings.drift};
    field.maxPlacementAttempts = 256;
    config.scene = field;
    return config;
}

core::Vec3 RescueMission::forward() const noexcept {
    return {std::sin(yaw_) * std::cos(pitch_), std::sin(pitch_), -std::cos(yaw_) * std::cos(pitch_)};
}

DockTelemetry RescueMission::telemetry(const Body& ship) const noexcept {
    const auto toAnchor = anchor - ship.getPosition();
    const auto error = ship.getPosition() - dock;
    const auto range = toAnchor.length();
    const auto closing = range > 0 ? ship.getVelocity().dot(toAnchor) / range : 0.0;
    const auto horizontal = std::hypot(error.x, error.z);
    const auto heading = std::max(std::abs(yaw_), std::abs(pitch_));
    const auto speed = ship.getVelocity().length();
    const bool aligned = horizontal <= dockRadius && std::abs(error.y) <= dockHeightTolerance &&
                         heading <= dockHeadingTolerance && speed <= dockSpeedLimit;
    return {range, closing, horizontal, error.y, heading, speed, aligned};
}

double RescueMission::sequenceTime() const noexcept {
    return std::clamp(stageTime_ - lockTime, 0.0, liftDuration);
}

RescueEvents RescueMission::takeEvents() noexcept {
    return std::exchange(events_, {});
}

void RescueMission::step(Simulation& simulation, const FlightInput& input) {
    const double dt = simulation.config().fixedStep;
    const auto beforeTick = simulation.world().bodies;
    const auto& before = beforeTick[shipId];
    const auto oldVelocity = before.getVelocity();
    const auto oldPosition = before.getPosition();
    const auto telemetryBefore = telemetry(before);
    if (std::exchange(extractionRequested_, false) && stage_ == RescueStage::approach && telemetryBefore.aligned) {
        stage_ = RescueStage::extraction;
        events_.latch = true;
    }

    Vec3 thrust;
    if (stage_ == RescueStage::extraction) {
        yaw_ *= std::exp(-4.0 * dt);
        pitch_ *= std::exp(-4.0 * dt);
        thrust = limited((dock - oldPosition) * 6.0 - oldVelocity * 4.5, 22.0);
    } else {
        yaw_ = std::remainder(yaw_ + input.yawRate * dt, 2 * pi);
        pitch_ = std::clamp(pitch_ + input.pitchRate * dt, -1.05, 1.05);
        const Vec3 right{std::cos(yaw_), 0, std::sin(yaw_)};
        const auto axes = limited(forward() * input.forward + right * input.strafe + Vec3{0, input.vertical, 0}, 1.0);
        // A speed-dependent drag sets a 24 u/s terminal speed at full thrust.
        thrust = input.brake ? limited(oldVelocity * -6.0, 32.0) : axes * 12.0 - oldVelocity * 0.5;
    }
    const BodyInput shipInput{shipId, thrust * (1.0 / before.getInverseMass()), {}};
    simulation.step(std::span{&shipInput, 1});

    const auto afterTick = simulation.world();
    const auto& after = afterTick.bodies[shipId];
    impactCooldown_ = std::max(0.0, impactCooldown_ - dt);
    const auto hitShip = [](const Contact& contact) { return contact.first == shipId || contact.second == shipId; };
    if (impactCooldown_ == 0.0 && (after.getVelocity() - oldVelocity).lengthSquared() > 0.64 &&
        std::ranges::any_of(simulation.contacts(), hitShip)) {
        events_.impact = true;
        impactCooldown_ = 0.4;
    }

    const bool imminent = stage_ != RescueStage::extraction && hazardAhead(afterTick, after);
    if (imminent && !proximity_) events_.proximity = true;
    proximity_ = imminent;
    if (stage_ != RescueStage::extraction) return;

    if ((after.getPosition() - dock).lengthSquared() > 4.8 * 4.8 || after.getVelocity().lengthSquared() > 36) {
        stage_ = RescueStage::approach;
        stageTime_ = 0;
        events_.abort = true;
        return;
    }

    const double previous = stageTime_;
    stageTime_ += dt;
    const auto crossed = [&](double time) { return previous < time && stageTime_ >= time; };
    events_.lower |= crossed(lockTime);
    events_.lock |= crossed(lockTime + 2.0);
    events_.transfer |= crossed(lockTime + 2.35);
    events_.retract |= crossed(lockTime + 4.0);
    if (stageTime_ >= lockTime + liftDuration) {
        stage_ = RescueStage::complete;
        events_.complete = true;
    }
}

Session::Session() : simulation_(sandboxConfig(sandboxSettings_, Algorithm::kdTree)) {}

void Session::startSandbox(const SandboxSettings& settings, Algorithm algorithm) {
    simulation_.reset(sandboxConfig(settings, algorithm));
    sandboxSettings_ = settings;
    mission_.reset();
    resetClock();
}

void Session::startRescue() {
    simulation_.reset(rescueConfig());
    mission_.emplace();
    resetClock();
}

void Session::restart() {
    simulation_.reset();
    if (mission_) mission_.emplace();
    resetClock();
}

void Session::resetClock() noexcept {
    paused_ = true;
    accumulator_ = 0;
    elapsedWallTime_ = {};
    totalFrameSeconds_ = 0;
    renderedFrames_ = 0;
}

void Session::setPaused(bool paused) noexcept {
    if (paused != paused_) {
        const auto now = Clock::now();
        if (paused) elapsedWallTime_ += now - resumedAt_;
        else resumedAt_ = now;
        paused_ = paused;
    }
    accumulator_ = 0;
}

void Session::tick(const FlightInput& input) {
    if (mission_) mission_->step(simulation_, input);
    else simulation_.step();
}

void Session::stepOnce(const FlightInput& input) {
    if (!paused_) return;
    const auto start = Clock::now();
    tick(input);
    elapsedWallTime_ += Clock::now() - start;
}

void Session::advance(double frameSeconds, const FlightInput& input) {
    if (paused_ || !(frameSeconds > 0)) return;
    const auto fixedStep = simulation_.config().fixedStep;
    accumulator_ += std::min(frameSeconds, maxFrameTime);
    while (accumulator_ >= fixedStep) {
        tick(input);
        accumulator_ -= fixedStep;
    }
}

void Session::recordFrame(double frameSeconds) noexcept {
    if (paused_ || !(frameSeconds > 0) || !std::isfinite(frameSeconds)) return;
    totalFrameSeconds_ += frameSeconds;
    ++renderedFrames_;
}

double Session::averageFps() const noexcept {
    return renderedFrames_ ? static_cast<double>(renderedFrames_) / totalFrameSeconds_ : 0;
}

double Session::simulatedSeconds() const noexcept {
    return static_cast<double>(simulation_.metrics().stepIndex) * simulation_.config().fixedStep;
}

double Session::wallClockSeconds() const noexcept {
    const auto runningTime = paused_ ? Clock::duration::zero() : Clock::now() - resumedAt_;
    return core::Duration(elapsedWallTime_ + runningTime).count();
}

}
