/**
 * @file
 * @brief World-oriented Saturn backdrop and decorative ring particles.
 */
#include "salvage-belt/RingSky.hpp"

#include <raymath.h>
#include <rlgl.h>

#include <array>
#include <cmath>
#include <random>

namespace salvage::visual {
namespace {
constexpr Vector3 planetCenter{1350, 0, -2300};
constexpr float planetRadius = 565;
constexpr Vector2 ringRadii{900, 3710};
constexpr float rockDrawDistance = 920;
constexpr float rockHideDistance = 105;

bool customShader(Shader shader) {
    return IsShaderValid(shader) && shader.id != rlGetShaderIdDefault();
}

enum SkyUniform { eye, forward, right, up, screenSize, halfFrustum, center, radii };
constexpr std::array skyNames{"eye", "viewForward", "viewRight", "viewUp", "screenSize", "halfFrustum",
                              "planetCenter", "ringRadii"};
}

RingSky::RingSky(const std::string& root) {
    const auto shaders = root + "shaders/";
    sky_ = LoadShader(nullptr, (shaders + "ring-sky.fs").c_str());
    if (customShader(sky_)) {
        for (std::size_t i = 0; i < skyNames.size(); ++i)
            skyUniforms_[i] = GetShaderLocation(sky_, skyNames[i]);
        SetShaderValue(sky_, skyUniforms_[center], &planetCenter, SHADER_UNIFORM_VEC3);
        SetShaderValue(sky_, skyUniforms_[radii], &ringRadii, SHADER_UNIFORM_VEC2);
    }

    planet_ = GenMeshSphere(planetRadius, 48, 80);
    planetMaterial_ = LoadMaterialDefault();
    const auto saturn = LoadShader((shaders + "saturn.vs").c_str(), (shaders + "saturn.fs").c_str());
    if (customShader(saturn)) planetMaterial_.shader = saturn;
    else planetMaterial_.maps[MATERIAL_MAP_DIFFUSE].color = {196, 146, 90, 255};

    rockShader_ = LoadShader((shaders + "distant-rock.vs").c_str(), (shaders + "distant-rock.fs").c_str());
    if (!customShader(rockShader_)) return;
    rockShader_.locs[SHADER_LOC_VERTEX_INSTANCETRANSFORM] =
        GetShaderLocationAttrib(rockShader_, "instanceTransform");
    rockEye_ = GetShaderLocation(rockShader_, "eye");
    rockMaterial_ = LoadMaterialDefault();
    rockMaterial_.shader = rockShader_;
    rockMesh_ = GenMeshSphere(1, 3, 5);

    // A fixed seed places the visual rocks in a shallow section of the same
    // annulus as the dust. Only the playable field owns collision bodies.
    std::mt19937 rng(517);
    std::uniform_real_distribution<float> horizontal{-1380, 1380};
    std::uniform_real_distribution<float> height{-24, 24};
    std::uniform_real_distribution<float> unit{0, 1};
    constexpr std::array colors{Color{157, 179, 192, 255}, Color{179, 156, 129, 255}, Color{131, 146, 154, 255}};
    for (std::size_t i = 0; i < rockGroups_.size(); ++i) {
        auto& group = rockGroups_[i];
        group.color = colors[i];
        for (int sample = 0; sample < 1400; ++sample) {
            const Vector3 position{horizontal(rng), height(rng), horizontal(rng)};
            const auto radius = std::hypot(position.x - planetCenter.x, position.z - planetCenter.z);
            if (radius < ringRadii.x || radius > ringRadii.y || std::abs(radius - 2110.0f) < 45) continue;
            const float size = 0.45f + 2.2f * std::pow(unit(rng), 2.0f);
            const auto scale = MatrixScale(size, size * (0.48f + 0.36f * unit(rng)), size * (0.64f + 0.5f * unit(rng)));
            const Vector3 angles{PI * unit(rng), PI * unit(rng), PI * unit(rng)};
            const auto rotation = MatrixRotateXYZ(angles);
            const auto model = MatrixMultiply(MatrixMultiply(scale, rotation),
                                              MatrixTranslate(position.x, position.y, position.z));
            group.rocks.push_back({position, model});
        }
        group.visible.reserve(group.rocks.size());
    }
}

RingSky::~RingSky() {
    if (customShader(sky_)) UnloadShader(sky_);
    if (rockMaterial_.maps) {
        UnloadMesh(rockMesh_);
        UnloadMaterial(rockMaterial_);
    }
    UnloadMesh(planet_);
    UnloadMaterial(planetMaterial_);
}

void RingSky::background(const Camera3D& camera) const {
    if (!customShader(sky_)) return;
    const auto direction = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
    const auto horizontal = Vector3Normalize(Vector3CrossProduct(direction, camera.up));
    const auto vertical = Vector3CrossProduct(horizontal, direction);
    const Vector2 pixels{static_cast<float>(GetRenderWidth()), static_cast<float>(GetRenderHeight())};
    const float halfHeight = std::tan(camera.fovy * DEG2RAD / 2);
    const Vector2 frustum{halfHeight * pixels.x / pixels.y, halfHeight};

    SetShaderValue(sky_, skyUniforms_[eye], &camera.position, SHADER_UNIFORM_VEC3);
    SetShaderValue(sky_, skyUniforms_[forward], &direction, SHADER_UNIFORM_VEC3);
    SetShaderValue(sky_, skyUniforms_[right], &horizontal, SHADER_UNIFORM_VEC3);
    SetShaderValue(sky_, skyUniforms_[up], &vertical, SHADER_UNIFORM_VEC3);
    SetShaderValue(sky_, skyUniforms_[screenSize], &pixels, SHADER_UNIFORM_VEC2);
    SetShaderValue(sky_, skyUniforms_[halfFrustum], &frustum, SHADER_UNIFORM_VEC2);
    BeginShaderMode(sky_);
    DrawRectangle(0, 0, GetScreenWidth(), GetScreenHeight(), WHITE);
    EndShaderMode();
}

void RingSky::distantObjects(const Camera3D& camera) {
    DrawMesh(planet_, planetMaterial_, MatrixTranslate(planetCenter.x, planetCenter.y, planetCenter.z));
    if (!rockMaterial_.maps) return;

    SetShaderValue(rockShader_, rockEye_, &camera.position, SHADER_UNIFORM_VEC3);
    const auto direction = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
    for (auto& group : rockGroups_) {
        group.visible.clear();
        for (const auto& rock : group.rocks) {
            const auto delta = Vector3Subtract(rock.center, camera.position);
            const auto distance = Vector3LengthSqr(delta);
            if (distance > rockHideDistance * rockHideDistance && distance < rockDrawDistance * rockDrawDistance &&
                Vector3DotProduct(direction, delta) > 0)
                group.visible.push_back(rock.transform);
        }
        if (group.visible.empty()) continue;
        rockMaterial_.maps[MATERIAL_MAP_DIFFUSE].color = group.color;
        DrawMeshInstanced(rockMesh_, rockMaterial_, group.visible.data(), static_cast<int>(group.visible.size()));
    }
}

}
