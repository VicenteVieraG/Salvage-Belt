/**
 * @file
 * @brief Raylib rendering, collision overlays, and audio for the visual session.
 */
#pragma once

#include "salvage-belt/Game.hpp"
#include "salvage-belt/RingSky.hpp"
#include "salvage-belt/Session.hpp"

#include <raylib.h>

#include <array>
#include <string>

namespace salvage::visual {

namespace palette {
inline constexpr Color ink{7, 15, 27, 255};
inline constexpr Color panel{11, 23, 37, 247};
inline constexpr Color line{37, 61, 77, 255};
inline constexpr Color text{228, 241, 245, 255};
inline constexpr Color muted{148, 178, 194, 255};
inline constexpr Color cyan{98, 233, 224, 255};
inline constexpr Color amber{255, 183, 107, 255};
inline constexpr Color rose{255, 122, 137, 255};
inline constexpr Color blue{102, 165, 255, 255};
}

struct Overlays {
    bool shapes{}, aabbs{}, index{true}, pairs{true}, contacts{true};
};

inline constexpr std::size_t shapeDrawLimit = 160;
inline constexpr std::size_t indexDrawLimit = 112;
inline constexpr std::size_t pairDrawLimit = 192;
inline constexpr std::size_t contactDrawLimit = 128;

enum class TreeBody { outside, leaf, left, right, crossing };
inline constexpr std::array treeAxisColors{palette::blue, palette::cyan, Color{191, 145, 255, 255}};
inline constexpr Color treeLeftColor{132, 239, 158, 255};
inline constexpr Color treeRightColor{247, 157, 220, 255};

Vector3 asVector(core::Vec3 v);
core::Vec3 asCore(Vector3 v);

enum class RescueIcon { direction, wreck, align, aligned, transfer, complete };

/// Owns GPU resources, which must be created and released with the raylib window open.
class SceneRenderer {
public:
    explicit SceneRenderer(const std::string& root);
    ~SceneRenderer();
    SceneRenderer(const SceneRenderer&) = delete;
    SceneRenderer& operator=(const SceneRenderer&) = delete;

    bool ready() const;
    void background(const Camera3D& camera) const;
    void distantObjects(const Camera3D& camera);
    void field(const Camera3D& camera, core::WorldView world, std::size_t firstBody, double time, bool menu,
               std::span<const TreeBody> treeBodies = {}) const;
    void rescue(const core::Body& ship, float yaw, float pitch, double sequenceTime, RescueStage stage) const;
    void overlays(const core::Simulation& simulation, const Overlays& options) const;
    void treeOverlay(core::WorldView world, const core::KDTreeDebugNode& active,
                     std::span<const core::KDTreeDebugNode* const> planes, std::span<const TreeBody> roles) const;
    void icon(RescueIcon icon, Vector2 center, float size, Color tint, float rotation = 0) const;

private:
    RingSky sky_;
    Texture2D guidance_{};
    std::array<Model, 3> rocks_{};
    std::array<Model, 5> debris_{};
    Model ship_{}, wreck_{}, pod_{};
};

/// Audio owns the device and degrades to silence when a device cannot be opened.
class FlightAudio {
public:
    explicit FlightAudio(const std::string& root);
    ~FlightAudio();
    FlightAudio(const FlightAudio&) = delete;
    FlightAudio& operator=(const FlightAudio&) = delete;

    void update(Screen screen, bool paused, bool muted, bool nearWreck, RescueStage stage,
                float throttle, float dt, const RescueEvents& events);

private:
    enum Effect { latch, lower, lock, transfer, retract, proximity, effectCount };
    std::array<Sound, effectCount> effects_{};
    std::array<Music, 3> music_{};
    std::array<Music, 2> engines_{};
    std::array<float, 3> gains_{};
    bool available_{};
};

}
