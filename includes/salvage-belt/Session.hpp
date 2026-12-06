/**
 * @file
 * @brief Fixed-tick simulation control and rescue rules for the visual application.
 */
#pragma once

#include "salvage-core/simulation/Simulation.hpp"

#include <chrono>
#include <numbers>
#include <optional>

namespace salvage::visual {

enum class Density { sparse, standard, dense };

struct SandboxSettings {
    std::uint64_t seed{42};
    std::size_t bodies{256};
    Density density{Density::standard};
    double drift{5}; ///< Maximum initial speed component in world units per second.
    std::size_t workers{1}; ///< Total CPU threads, including the calling thread.
    bool operator==(const SandboxSettings&) const = default;
};

/// Upper bound for the Explorer's thread selector, given the build and reported CPU concurrency.
std::size_t sandboxThreadLimit() noexcept;

/// Field generation is identical across algorithms and thread counts for the same field settings.
core::SimulationConfig sandboxConfig(const SandboxSettings& settings, core::Algorithm algorithm);

struct FlightInput {
    double forward{}, strafe{}, vertical{}; ///< Thrust axes in [-1, 1].
    double yawRate{}, pitchRate{}; ///< Radians per simulated second.
    bool brake{};
};

enum class RescueStage { approach, extraction, complete };

struct DockTelemetry {
    double range{}, closingSpeed{}; ///< Range and signed closing speed relative to the wreck anchor.
    double horizontal{}, altitude{}, headingError{}, speed{};
    bool aligned{};
};

struct RescueEvents {
    bool impact{}, proximity{}, latch{}, lower{}, lock{}, transfer{}, retract{}, complete{}, abort{};
};

/// Thrusters and station keeping submit forces through the same integrator as the sandbox uses.
class RescueMission {
public:
    void step(core::Simulation& simulation, const FlightInput& input);
    void requestExtraction() noexcept { extractionRequested_ = true; }
    RescueEvents takeEvents() noexcept;
    DockTelemetry telemetry(const core::Body& ship) const noexcept;

    RescueStage stage() const noexcept { return stage_; }
    double sequenceTime() const noexcept; ///< Authored six-second lift sequence after the docking latch.
    double yaw() const noexcept { return yaw_; }
    double pitch() const noexcept { return pitch_; }
    core::Vec3 forward() const noexcept;
    bool nearbyHazard() const noexcept { return proximity_; }

    static constexpr core::BodyId shipId{0};
    static constexpr core::Vec3 wreckOrigin{0, 0, -61};
    static constexpr core::Vec3 anchor = wreckOrigin + core::Vec3{0, 2.085, -11.3};
    static constexpr core::Vec3 dock = wreckOrigin + core::Vec3{0, 5.75, -10.82};
    static constexpr core::Vec3 podCradle = wreckOrigin + core::Vec3{3.05, 2.14, -11.3};
    static constexpr double shipRadius{3.25};
    static constexpr double dockRadius{2.6};
    static constexpr double dockHeightTolerance{1.3};
    static constexpr double dockHeadingTolerance{std::numbers::pi / 10};
    static constexpr double dockSpeedLimit{2.25};
    static constexpr double liftDuration{6};
    static constexpr std::size_t firstFieldBody{4};

private:
    RescueStage stage_{RescueStage::approach};
    RescueEvents events_{};
    double yaw_{0.11}, pitch_{};
    double stageTime_{}, impactCooldown_{};
    bool extractionRequested_{}, proximity_{};
};

/// Owns the simulation clock. Construction and resets are paused so step zero can be inspected.
class Session {
public:
    Session();
    void startSandbox(const SandboxSettings& settings, core::Algorithm algorithm);
    void startRescue();
    void restart();
    void setPaused(bool paused) noexcept;
    void stepOnce(const FlightInput& input = {});
    void advance(double frameSeconds, const FlightInput& input = {});
    void recordFrame(double frameSeconds) noexcept; ///< Record the full duration of a rendered frame while running.

    const core::Simulation& simulation() const noexcept { return simulation_; }
    const SandboxSettings& settings() const noexcept { return sandboxSettings_; }
    double simulatedSeconds() const noexcept;
    double wallClockSeconds() const noexcept; ///< Elapsed running time plus time spent executing manual ticks.
    double averageFps() const noexcept; ///< Run average across completed frames, or zero before the first sample.
    RescueMission* mission() noexcept { return mission_ ? &*mission_ : nullptr; }
    bool paused() const noexcept { return paused_; }

private:
    using Clock = std::chrono::steady_clock;

    void resetClock() noexcept;
    void tick(const FlightInput& input);

    SandboxSettings sandboxSettings_;
    core::Simulation simulation_;
    std::optional<RescueMission> mission_;
    Clock::time_point resumedAt_{};
    Clock::duration elapsedWallTime_{};
    double accumulator_{};
    double totalFrameSeconds_{};
    std::uint64_t renderedFrames_{};
    bool paused_{true};
};

}
