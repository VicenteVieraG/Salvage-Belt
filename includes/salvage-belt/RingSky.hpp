#pragma once

#include <raylib.h>

#include <array>
#include <string>
#include <vector>

namespace salvage::visual {

/// Renders Saturn and the decorative layers of the belt. All objects in this class are visual only.
class RingSky {
public:
    explicit RingSky(const std::string& assetRoot);
    ~RingSky();
    RingSky(const RingSky&) = delete;
    RingSky& operator=(const RingSky&) = delete;

    void background(const Camera3D& camera) const; ///< Full-screen shader in 2D drawing mode.
    void distantObjects(const Camera3D& camera); ///< World-space planet and asteroid instances in 3D mode.

private:
    struct Rock {
        Vector3 center;
        Matrix transform;
    };
    struct RockGroup {
        std::vector<Rock> rocks;
        std::vector<Matrix> visible;
        Color color{};
    };

    Shader sky_{}, rockShader_{};
    std::array<int, 8> skyUniforms_{};
    int rockEye_{};
    Mesh planet_{}, rockMesh_{};
    Material planetMaterial_{}, rockMaterial_{};
    std::array<RockGroup, 3> rockGroups_;
};

}
