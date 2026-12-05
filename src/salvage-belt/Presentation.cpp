#include "salvage-belt/Presentation.hpp"

#include <raymath.h>
#include <rlgl.h>

#include <algorithm>
#include <cmath>

namespace salvage::visual {
namespace {
using namespace core;

template <typename T, typename Draw>
void drawSample(std::span<const T> values, std::size_t limit, Draw draw) {
    const auto count = std::min(values.size(), limit);
    for (std::size_t i = 0; i < count; ++i) draw(values[i * values.size() / count]);
}

BoundingBox asBox(const AABB& bounds) {
    return {asVector(bounds.min), asVector(bounds.max)};
}

float unitProgress(double time, double start, double end) {
    const auto t = static_cast<float>(std::clamp((time - start) / (end - start), 0.0, 1.0));
    return t * t * (3.0f - 2.0f * t);
}

Model loadModel(const std::string& path) {
    return FileExists(path.c_str()) ? LoadModel(path.c_str()) : Model{};
}

bool loadedModel(const Model& model) {
    // Software raylib backends render from CPU arrays without uploading vertex buffers.
    return model.meshCount > 0 && model.meshes && model.materialCount > 0 && model.materials && model.meshMaterial;
}

void drawPlane(const SplitPlane& plane, float opacity, bool active = false) {
    constexpr std::array axes{&Vec3::x, &Vec3::y, &Vec3::z};
    const auto fixed = axes[plane.axis];
    const auto u = axes[(plane.axis + 1) % 3];
    const auto v = axes[(plane.axis + 2) % 3];
    auto a = plane.region.min;
    a.*fixed = plane.coordinate;
    auto b = a;
    b.*u = plane.region.max.*u;
    auto c = b;
    c.*v = plane.region.max.*v;
    auto d = a;
    d.*v = plane.region.max.*v;
    const auto color = treeAxisColors[plane.axis];
    if (active) {
        const auto tint = Fade(color, 0.21f);
        rlDrawRenderBatchActive();
        rlDisableBackfaceCulling();
        rlDisableDepthMask();
        DrawTriangle3D(asVector(a), asVector(b), asVector(c), tint);
        DrawTriangle3D(asVector(a), asVector(c), asVector(d), tint);
        rlDrawRenderBatchActive();
        rlEnableDepthMask();
        rlEnableBackfaceCulling();
    }
    const auto edge = Fade(color, opacity);
    DrawLine3D(asVector(a), asVector(b), edge);
    DrawLine3D(asVector(b), asVector(c), edge);
    DrawLine3D(asVector(c), asVector(d), edge);
    DrawLine3D(asVector(d), asVector(a), edge);
}
}

Vector3 asVector(core::Vec3 v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

core::Vec3 asCore(Vector3 v) { return {v.x, v.y, v.z}; }

SceneRenderer::SceneRenderer(const std::string& root) : sky_(root) {
    guidance_ = LoadTexture((root + "ui/rescue/guidance.png").c_str());
    if (IsTextureValid(guidance_)) SetTextureFilter(guidance_, TEXTURE_FILTER_BILINEAR);
    const auto models = root + "models/";
    rocks_ = {loadModel(models + "asteroid-cratered.glb"), loadModel(models + "asteroid-ice.glb"),
              loadModel(models + "asteroid-iron.glb")};
    debris_ = {loadModel(models + "debris-avionics-rack.glb"), loadModel(models + "debris-cargo-pod.glb"),
               loadModel(models + "debris-drive-core.glb"), loadModel(models + "debris-l-bracket.glb"),
               loadModel(models + "debris-u-yoke.glb")};
    ship_ = loadModel(models + "fleet-rescue.glb");
    wreck_ = loadModel(models + "merchant-wreck.glb");
    pod_ = loadModel(models + "evacuation-pod.glb");
}

SceneRenderer::~SceneRenderer() {
    for (auto& model : rocks_) if (model.meshCount > 0) UnloadModel(model);
    for (auto& model : debris_) if (model.meshCount > 0) UnloadModel(model);
    for (auto model : {pod_, wreck_, ship_}) if (model.meshCount > 0) UnloadModel(model);
    if (guidance_.id) UnloadTexture(guidance_);
}

bool SceneRenderer::ready() const {
    return IsTextureValid(guidance_) &&
           loadedModel(ship_) && loadedModel(wreck_) && loadedModel(pod_) &&
           std::ranges::all_of(rocks_, loadedModel) && std::ranges::all_of(debris_, loadedModel);
}

void SceneRenderer::background(const Camera3D& camera) const { sky_.background(camera); }
void SceneRenderer::distantObjects(const Camera3D& camera) { sky_.distantObjects(camera); }

void SceneRenderer::field(const Camera3D& camera, core::WorldView world, std::size_t firstBody, double time,
                          bool menu, std::span<const TreeBody> treeBodies) const {
    const auto cameraAim = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
    constexpr std::array rockColors{Color{137, 117, 107, 255}, Color{141, 181, 209, 255}, Color{157, 120, 112, 255}};
    constexpr std::array debrisColors{Color{123, 142, 156, 255}, Color{184, 144, 115, 255}, Color{165, 176, 179, 255}};
    for (const auto& body : world.bodies.subspan(firstBody)) {
        const auto position = asVector(body.getPosition());
        const auto offset = Vector3Subtract(position, camera.position);
        const auto distanceSquared = Vector3LengthSqr(offset);
        if (menu && distanceSquared < 32.0f * 32.0f) continue;
        if (distanceSquared > 950.0f * 950.0f || Vector3DotProduct(cameraAim, offset) < -8.0f) continue;
        const auto extents = asVector(getExtents(body.getCollider()));
        const auto id = body.getId();
        const auto size = std::max({extents.x, extents.y, extents.z});
        const bool rock = std::holds_alternative<SphereCollider>(body.getCollider());
        const auto* compound = std::get_if<CompundCollider>(&body.getCollider());
        auto style = id % (rock ? rocks_.size() : debris_.size());
        // Rescue scenes reassign IDs after filtering. Keep the mesh matched to the actual collider.
        if (compound) style = compound->profile == CompundCollider::Profile::lBracket ? 3 : 4;
        else if (!rock && style >= 3) style = id % 3;
        auto baseColor = rock ? rockColors[style] : debrisColors[id % debrisColors.size()];
        Color tint = WHITE;
        if (!treeBodies.empty()) {
            switch (treeBodies[id]) {
            case TreeBody::outside: tint = {72, 87, 101, 255}; break;
            case TreeBody::left: tint = treeLeftColor; break;
            case TreeBody::right: tint = treeRightColor; break;
            case TreeBody::crossing: tint = palette::amber; break;
            case TreeBody::leaf: tint = WHITE; break;
            }
            baseColor = ColorLerp(baseColor, tint, 0.75f);
            if (treeBodies[id] == TreeBody::outside) baseColor = ColorTint(baseColor, tint);
        }
        const auto distantColor = ColorLerp(baseColor, {28, 42, 58, 255},
            std::clamp((distanceSquared - 550.0f) / 16000.0f, 0.1f, 0.68f));
        if (distanceSquared > size * size * 330.0f * 330.0f) {
            DrawPoint3D(position, ColorAlpha(distantColor, 0.65f));
        } else if (distanceSquared < std::max(400.0f, size * size * 390.0f)) {
            const auto angle = std::fmod(static_cast<float>(time) * (5.0f + static_cast<float>(id % 7)) +
                                         static_cast<float>(id % 360) * 11.0f, 360.0f);
            if (rock) DrawModelEx(rocks_[style], position, {0.27f, 0.9f, 0.31f}, angle, extents, tint);
            else DrawModelEx(debris_[style], position, {0, 1, 0}, 0, Vector3Scale(extents, 2), tint);
        } else if (rock) {
            DrawSphereEx(position, extents.x * 0.86f, 4, 6, distantColor);
        } else if (compound) {
            compound->forEachBox(body.getPosition(), [&](const AABB& box) {
                DrawCubeV(asVector((box.min + box.max) * 0.5), asVector(box.max - box.min), distantColor);
            });
        } else {
            DrawCubeV(position, Vector3Scale(extents, 1.83f), distantColor);
        }
    }
}

void SceneRenderer::treeOverlay(core::WorldView world, const core::KDTreeDebugNode& active,
                                std::span<const core::KDTreeDebugNode* const> planes, std::span<const TreeBody> roles) const {
    DrawBoundingBox(asBox(active.region), Fade(palette::muted, 0.56f));
    drawSample(planes, indexDrawLimit - 1, [&](const KDTreeDebugNode* node) {
        drawPlane(*node->split, node->depth == active.depth ? 0.64f : 0.26f);
    });
    if (active.split) drawPlane(*active.split, 1.0f, true);
    constexpr std::size_t crossingHighlightLimit = 160;
    std::size_t drawn = 0;
    for (const auto& body : world.bodies) {
        if (roles[body.getId()] != TreeBody::crossing) continue;
        DrawBoundingBox(asBox(body.aabb()), Fade(palette::amber, 0.90f));
        if (++drawn == crossingHighlightLimit) break;
    }
}

void SceneRenderer::rescue(const core::Body& ship, float yaw, float pitch, double time, RescueStage stage) const {
    const auto wreck = asVector(RescueMission::wreckOrigin);
    const auto position = asVector(ship.getPosition());
    DrawModel(wreck_, wreck, 1.0f, WHITE);

    const float lift = unitProgress(time, 0, 2) * (1 - unitProgress(time, 4, 6));
    const auto rotation = MatrixMultiply(MatrixRotateX(pitch), MatrixRotateY(-yaw));
    const auto placement = MatrixMultiply(rotation, MatrixTranslate(position.x, position.y, position.z));
    if (ship_.meshCount == 15) {
        // The authored GLB has ten hull primitives, one sleeve, then four platform primitives.
        // Rigid node translations are applied here because raylib's GLB animation loader needs a skin.
        for (int i = 0; i < ship_.meshCount; ++i) {
            const auto offset = i < 10 ? 0.0f : lift * (i == 10 ? -0.85f : -1.7f);
            const auto transform = MatrixMultiply(MatrixTranslate(0, offset, 0), placement);
            DrawMesh(ship_.meshes[i], ship_.materials[ship_.meshMaterial[i]], transform);
        }
    } else {
        auto model = ship_;
        model.transform = rotation;
        DrawModel(model, position, 1.0f, WHITE);
    }

    if (stage != RescueStage::complete) {
        const auto cradle = asVector(RescueMission::podCradle);
        const auto track = Vector3Transform({0, -3.17f, -0.48f}, placement);
        const auto raised = Vector3Transform({0, -1.47f, -0.48f}, placement);
        auto pod = Vector3Lerp(cradle, Vector3Add(cradle, {0, 0.44f, 0}), unitProgress(time, 2, 2.35));
        pod = Vector3Lerp(pod, track, unitProgress(time, 2.35, 3.85));
        pod = Vector3Lerp(pod, raised, unitProgress(time, 4, 6));
        DrawModel(pod_, pod, 1.0f, WHITE);
    }

    const Color signal = stage == RescueStage::extraction ? palette::amber : palette::cyan;
    DrawCircle3D(asVector(RescueMission::anchor + Vec3{0, 0.12, 0}), 2.75f, {1, 0, 0}, 90, signal);
    DrawCircle3D(asVector(RescueMission::dock), static_cast<float>(RescueMission::dockRadius),
                 {1, 0, 0}, 90, Fade(signal, 0.55f));
    const auto beacon = asVector(RescueMission::dock);
    DrawLine3D(beacon, Vector3Add(beacon, {0, 8, 0}), Fade(signal, 0.48f));
}

void SceneRenderer::overlays(const core::Simulation& simulation, const Overlays& options) const {
    const auto bodies = simulation.world().bodies;
    if (options.shapes) {
        const auto sphereColor = Fade(palette::cyan, 0.64f);
        for (const auto& body : bodies) {
            const auto position = asVector(body.getPosition());
            if (const auto* sphere = std::get_if<core::SphereCollider>(&body.getCollider())) {
                DrawSphereWires(position, static_cast<float>(sphere->radius), 7, 10, sphereColor);
            } else if (const auto* compound = std::get_if<CompundCollider>(&body.getCollider())) {
                compound->forEachBox(body.getPosition(), [&](const AABB& box) {
                    DrawBoundingBox(asBox(box), palette::cyan);
                });
            } else {
                DrawCubeWiresV(position, Vector3Scale(asVector(getExtents(body.getCollider())), 2), palette::cyan);
            }
        }
    }
    if (options.aabbs) {
        const auto color = Fade(palette::muted, 0.65f);
        for (const auto& body : bodies) DrawBoundingBox(asBox(body.aabb()), color);
    }
    if (options.index && simulation.config().algorithm == Algorithm::sweepAndPrune) {
        const auto debug = simulation.debug();
        drawSample(std::span{debug.intervals}, indexDrawLimit, [&](const core::SweepInterval& interval) {
            auto start = bodies[interval.body].getPosition();
            start.y = bodies[interval.body].aabb().max.y + 0.35;
            auto end = start;
            start.x = interval.min;
            end.x = interval.max;
            DrawLine3D(asVector(start), asVector(end), palette::blue);
            DrawLine3D(asVector(start - Vec3{0, 0.23, 0}), asVector(start + Vec3{0, 0.23, 0}), palette::blue);
            DrawLine3D(asVector(end - Vec3{0, 0.23, 0}), asVector(end + Vec3{0, 0.23, 0}), palette::blue);
        });
    }
    if (options.pairs) {
        drawSample(simulation.candidates(), pairDrawLimit, [&](core::CollisionPair pair) {
            DrawLine3D(asVector(bodies[pair.first].getPosition()), asVector(bodies[pair.second].getPosition()),
                       palette::amber);
        });
    }
    if (options.contacts) {
        drawSample(simulation.contacts(), contactDrawLimit, [](const core::Contact& contact) {
            DrawSphereEx(asVector(contact.point), 0.19f, 4, 6, palette::rose);
            DrawLine3D(asVector(contact.point), asVector(contact.point + contact.normal * 1.4), palette::rose);
        });
    }
}

void SceneRenderer::icon(RescueIcon icon, Vector2 center, float size, Color tint, float rotation) const {
    // The 3 x 2 atlas has six 128 px frames in RescueIcon order; each pivot is at frame center.
    const auto index = static_cast<int>(icon);
    const Rectangle source{static_cast<float>(index % 3) * 128, static_cast<float>(index / 3) * 128, 128, 128};
    DrawTexturePro(guidance_, source, {center.x, center.y, size, size}, {size / 2, size / 2}, rotation, tint);
}

FlightAudio::FlightAudio(const std::string& root) {
    InitAudioDevice();
    available_ = IsAudioDeviceReady();
    if (!available_) return;
    const auto audio = root + "audio/";
    constexpr std::array effectNames{"docking-latch.wav", "lift-lower.wav", "pod-lock.wav", "pod-transfer.wav",
                                     "lift-retract.wav", "proximity-alert.wav"};
    for (std::size_t i = 0; i < effects_.size(); ++i) {
        effects_[i] = LoadSound((audio + effectNames[i]).c_str());
        if (IsSoundValid(effects_[i])) SetSoundVolume(effects_[i], i == proximity ? 0.35f : 0.72f);
    }
    music_ = {LoadMusicStream((audio + "music/ring-flight.wav").c_str()),
              LoadMusicStream((audio + "music/wreck-response.wav").c_str()),
              LoadMusicStream((audio + "music/crew-aboard.wav").c_str())};
    engines_ = {LoadMusicStream((audio + "engine-idle.wav").c_str()),
                LoadMusicStream((audio + "engine-thrust.wav").c_str())};
    for (auto& track : music_) track.looping = true;
    for (auto& engine : engines_) engine.looping = true;
}

FlightAudio::~FlightAudio() {
    if (!available_) return;
    for (auto sound : effects_) if (IsSoundValid(sound)) UnloadSound(sound);
    for (auto track : music_) if (IsMusicValid(track)) UnloadMusicStream(track);
    for (auto engine : engines_) if (IsMusicValid(engine)) UnloadMusicStream(engine);
    CloseAudioDevice();
}

void FlightAudio::update(Screen screen, bool paused, bool muted, bool nearWreck, RescueStage stage,
                         float throttle, float dt, const RescueEvents& events) {
    if (!available_) return;
    const bool flying = screen == Screen::rescue;
    const std::size_t activeTrack = stage == RescueStage::complete ? 2 : flying && nearWreck ? 1 : 0;
    const float musicVolume = screen == Screen::sandbox ? 0.20f : 0.38f;
    for (std::size_t i = 0; i < music_.size(); ++i) {
        auto& track = music_[i];
        if (!IsMusicValid(track)) continue;
        const float target = i == activeTrack && !muted ? musicVolume : 0.0f;
        gains_[i] = std::lerp(gains_[i], target, 1 - std::exp(-3.0f * dt));
        SetMusicVolume(track, gains_[i]);
        if (target > 0 || gains_[i] > 0.003f) {
            if (!IsMusicStreamPlaying(track)) PlayMusicStream(track);
            UpdateMusicStream(track);
        } else if (IsMusicStreamPlaying(track)) {
            StopMusicStream(track);
        }
    }
    for (std::size_t i = 0; i < engines_.size(); ++i) {
        auto& engine = engines_[i];
        if (!IsMusicValid(engine)) continue;
        if (flying && !paused && !muted) {
            SetMusicVolume(engine, i == 0 ? (1 - throttle) * 0.24f : throttle * 0.34f);
            if (!IsMusicStreamPlaying(engine)) PlayMusicStream(engine);
            UpdateMusicStream(engine);
        } else if (IsMusicStreamPlaying(engine)) {
            StopMusicStream(engine);
        }
    }
    const std::array play{events.latch, events.lower, events.lock, events.transfer, events.retract,
                          events.proximity || events.impact};
    for (std::size_t i = 0; i < effects_.size(); ++i) {
        if (!IsSoundValid(effects_[i])) continue;
        if (muted) StopSound(effects_[i]);
        else if (play[i]) PlaySound(effects_[i]);
    }
}

}
