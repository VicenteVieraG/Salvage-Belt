#include "salvage-belt/Session.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

using namespace salvage::core;
using namespace salvage::visual;
using Catch::Approx;

TEST_CASE("Explorer cold starts keep the field identical and clear both clocks") {
    Session session;
    const SandboxSettings field{std::numeric_limits<std::uint64_t>::max(), 128, Density::dense, 10};
    constexpr std::array algorithms{Algorithm::kdTree, Algorithm::bruteForce, Algorithm::sweepAndPrune};
    session.startSandbox(field, algorithms.front());
    const auto initial = session.simulation().snapshot();

    for (auto algorithm : algorithms) {
        session.startSandbox(field, algorithm);
        REQUIRE(session.settings() == field);
        REQUIRE(session.paused());
        REQUIRE(session.simulation().config().algorithm == algorithm);
        REQUIRE(session.simulation().config().seed == field.seed);
        REQUIRE(session.simulatedSeconds() == 0);
        REQUIRE(session.wallClockSeconds() == 0);
        REQUIRE(session.simulation().metrics().stepIndex == 0);
        REQUIRE(session.simulation().metrics().totalPairsExamined == 0);
        REQUIRE(session.simulation().candidates().empty());

        const auto actual = session.simulation().world().bodies;
        REQUIRE(actual.size() == initial.bodies.size());
        for (std::size_t i = 0; i < actual.size(); ++i) {
            const auto& expected = initial.bodies[i];
            const auto& body = actual[i];
            REQUIRE(body.getId() == expected.getId());
            REQUIRE(body.getPosition() == expected.getPosition());
            REQUIRE(body.getVelocity() == expected.getVelocity());
            REQUIRE(body.getInverseMass() == expected.getInverseMass());
            REQUIRE(body.aabb().min == expected.aabb().min);
            REQUIRE(body.aabb().max == expected.aabb().max);
        }
        session.advance(1);
        REQUIRE(session.simulation().metrics().stepIndex == 0);
        REQUIRE(session.wallClockSeconds() == 0);
        session.stepOnce();
        REQUIRE(session.simulation().metrics().stepIndex == 1);
        REQUIRE(session.simulatedSeconds() == Approx(1.0 / 120));
        const auto tick = session.simulation().metrics();
        REQUIRE(tick.totalPairsExamined == tick.detection.pairsExamined);
        const auto stepTime = session.wallClockSeconds();
        REQUIRE(stepTime > 0);
        session.setPaused(false);
        session.stepOnce();
        REQUIRE(session.simulation().metrics().stepIndex == 1);
        session.advance(1.0 / 60);
        REQUIRE(session.simulation().metrics().stepIndex == 3);
        session.setPaused(true);
        const auto pausedTime = session.wallClockSeconds();
        REQUIRE(pausedTime > stepTime);
        session.advance(1);
        REQUIRE(session.wallClockSeconds() == pausedTime);
        session.setPaused(false);
        REQUIRE(session.wallClockSeconds() >= pausedTime);
    }
    session.restart();
    REQUIRE(session.paused());
    REQUIRE(session.simulation().metrics().stepIndex == 0);
    REQUIRE(session.wallClockSeconds() == 0);
    REQUIRE(session.simulation().config().algorithm == Algorithm::sweepAndPrune);
    session.startRescue();
    session.startSandbox(field, Algorithm::kdTree);
    const auto regenerated = session.simulation().world().bodies;
    for (std::size_t i = 0; i < regenerated.size(); ++i)
        REQUIRE(regenerated[i].getPosition() == initial.bodies[i].getPosition());
}

TEST_CASE("Explorer average FPS uses full frame durations and resets between runs") {
    Session session;
    session.recordFrame(0.01);
    REQUIRE(session.averageFps() == 0);

    session.setPaused(false);
    session.recordFrame(0.01);
    session.recordFrame(0.19);
    REQUIRE(session.averageFps() == Approx(10));

    session.setPaused(true);
    session.stepOnce();
    session.recordFrame(0.5);
    REQUIRE(session.averageFps() == Approx(10));

    session.setPaused(false);
    session.recordFrame(0.04);
    REQUIRE(session.averageFps() == Approx(12.5));

    session.startSandbox(session.settings(), Algorithm::bruteForce);
    REQUIRE(session.averageFps() == 0);
    session.setPaused(false);
    session.recordFrame(0.04);
    REQUIRE(session.averageFps() == Approx(25));
    session.restart();
    REQUIRE(session.averageFps() == 0);
}

TEST_CASE("Explorer thread changes preserve the seeded field and restart the run") {
    Session session;
    auto field = session.settings();
    REQUIRE(field.workers == 1);
    REQUIRE(sandboxThreadLimit() >= 1);
    session.stepOnce();

#if SALVAGE_ENABLE_THREADS
    const auto serial = session.simulation().snapshot();
    const auto serialMetrics = session.simulation().metrics();
    session.setPaused(false);
    session.recordFrame(0.01);

    field.workers = 3;
    session.startSandbox(field, Algorithm::kdTree);
    REQUIRE(session.paused());
    REQUIRE(session.settings() == field);
    REQUIRE(session.simulation().config().workers == field.workers);
    REQUIRE(session.simulatedSeconds() == 0);
    REQUIRE(session.wallClockSeconds() == 0);
    REQUIRE(session.averageFps() == 0);
    REQUIRE(session.simulation().metrics().totalPairsExamined == 0);

    session.stepOnce();
    const auto parallel = session.simulation().snapshot();
    REQUIRE(parallel.candidates == serial.candidates);
    REQUIRE(parallel.bodies.size() == serial.bodies.size());
    REQUIRE(session.simulation().metrics().detection.pairsExamined == serialMetrics.detection.pairsExamined);
    for (std::size_t i = 0; i < parallel.bodies.size(); ++i) {
        REQUIRE(parallel.bodies[i].getPosition() == serial.bodies[i].getPosition());
        REQUIRE(parallel.bodies[i].getVelocity() == serial.bodies[i].getVelocity());
    }

    session.startSandbox(session.settings(), Algorithm::sweepAndPrune);
    REQUIRE(session.simulation().config().workers == field.workers);
    session.restart();
    REQUIRE(session.simulation().config().workers == field.workers);
    session.startRescue();
    REQUIRE(session.simulation().config().workers == 1);
    session.startSandbox(session.settings(), Algorithm::sweepAndPrune);
    REQUIRE(session.simulation().config().workers == field.workers);

    field.workers = 1;
    session.startSandbox(field, Algorithm::bruteForce);
    REQUIRE(session.simulation().config().workers == 1);
#else
    REQUIRE(sandboxThreadLimit() == 1);
    field.workers = 2;
    REQUIRE_THROWS_AS(session.startSandbox(field, Algorithm::kdTree), std::invalid_argument);
    REQUIRE(session.settings().workers == 1);
    REQUIRE(session.simulation().config().workers == 1);
    REQUIRE(session.simulation().metrics().stepIndex == 1);
#endif
}

TEST_CASE("A rescue ship bounces through the shared contact solver") {
    const Material elastic{1, 0};
    SimulationConfig config;
    config.scene = std::vector{
        Body{{0, 0, 0}, {0, 0, -10}, 0.18, SphereCollider{RescueMission::shipRadius}, elastic},
        Body{{0, 0, -4.27}, {}, 0, BoxCollider{{1, 1, 1}}, elastic}
    };
    Simulation simulation(config);
    RescueMission mission;
    mission.requestExtraction();
    mission.step(simulation, {});
    REQUIRE(mission.stage() == RescueStage::approach);
    REQUIRE(simulation.contacts().size() == 1);
    REQUIRE(simulation.world().bodies.front().getVelocity().z > 0);
    REQUIRE(mission.takeEvents().impact);
    REQUIRE_FALSE(mission.takeEvents().impact);
}

TEST_CASE("The largest dense Explorer preset checks all 32768 bodies") {
    Session session;
    constexpr std::size_t count = 32768;
    session.startSandbox({42, count, Density::dense, 10}, Algorithm::bruteForce);
    REQUIRE(session.simulation().world().bodies.size() == count);
    session.stepOnce();
    REQUIRE(session.simulation().metrics().detection.pairsExamined == count * (count - 1) / 2);
    REQUIRE(session.simulation().candidates().size() == session.simulation().metrics().detection.uniqueCandidates);
}

TEST_CASE("Piloting the rescue field can secure the pod while the shared simulation still runs") {
    Session session;
    session.startRescue();
    auto* mission = session.mission();
    REQUIRE(mission);
    mission->requestExtraction();
    session.stepOnce();
    REQUIRE(mission->stage() == RescueStage::approach);

    // Fly toward the deck with the starting heading, then fine-tune position with the thrusters.
    for (int tick = 0; tick < 1900; ++tick) {
        const auto bodies = session.simulation().world().bodies;
        const auto& body = bodies.front();
        if (mission->telemetry(body).aligned) break;
        const auto offset = RescueMission::dock - body.getPosition();
        const auto velocity = body.getVelocity();
        const auto right = Vec3{std::cos(mission->yaw()), 0, std::sin(mission->yaw())};
        const auto forward = mission->forward();
        const auto thrust = offset * 0.9 - velocity * 1.3;
        const auto normalize = [](double command) { return std::clamp(command / 12.0, -1.0, 1.0); };
        session.stepOnce({normalize(thrust.dot(forward)), normalize(thrust.dot(right)), normalize(thrust.y)});
    }
    CHECK(mission->telemetry(session.simulation().world().bodies.front()).aligned);
    mission->requestExtraction();
    session.stepOnce();
    REQUIRE(mission->stage() == RescueStage::extraction);
    REQUIRE(mission->takeEvents().latch);
    for (int tick = 0; tick < 910; ++tick) session.stepOnce({.forward = 1, .yawRate = 1});
    REQUIRE(mission->stage() == RescueStage::complete);
    REQUIRE(mission->sequenceTime() == 6);
    const auto events = mission->takeEvents();
    REQUIRE(events.lower);
    REQUIRE(events.lock);
    REQUIRE(events.transfer);
    REQUIRE(events.retract);
    REQUIRE(events.complete);
    REQUIRE_FALSE(events.abort);
    session.restart();
    REQUIRE(session.mission()->stage() == RescueStage::approach);
    REQUIRE(session.simulatedSeconds() == 0);
}
