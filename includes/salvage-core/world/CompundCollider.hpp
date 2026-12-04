/**
 * @file
 * @brief Convex box decompositions of the translating debris models.
 */
#pragma once

#include "../physics/AABB.hpp"

namespace salvage::core {

/// @brief Union of axis-aligned boxes sharing a body origin and scale.
struct CompundCollider {
    enum class Profile { lBracket, uYoke };
    Profile profile{Profile::lBracket};
    Vec3 halfExtents{0.5, 0.5, 0.5}; ///< Half-size of the complete model on each axis.

    /// @brief Visit the solid boxes in model order, scaled and translated to world space.
    template<class Visit>
    constexpr void forEachBox(Vec3 position, Visit visit) const {
        // The GLBs span [-0.5, 0.5]. Express their inner faces in half-extent units.
        auto box = [&](double xmin, double ymin, double xmax, double ymax) {
            visit(AABB{position + Vec3{xmin, ymin, -1} * halfExtents,
                       position + Vec3{xmax, ymax,  1} * halfExtents});
        };
        if (profile == Profile::lBracket) {
            box(-1, -1, 1, -0.32);
            box(-1, -1, -0.32, 1);
        } else {
            box(-1, -1, 1, -0.46);
            box(-1, -1, -0.48, 1);
            box(0.48, -1, 1, 1);
        }
    }
};

}
