#pragma once

#include "kinematics/ForwardKinematics.h"

#include <QVector3D>

#include <array>
#include <optional>

namespace Qt3DCore {
class QEntity;
class QTransform;
}
namespace Qt3DExtras {
class QPhongMaterial;
}

namespace stewart {

// The view owns the root and its Qt 3D nodes. Meshes are built once; pose
// updates only change assembly transforms and the exposed piston length.
class StewartScene {
public:
    explicit StewartScene(Qt3DCore::QEntity* root);

    void updatePose(const Pose6& measured,
                    const QVector<double>& legLengthsMm,
                    const std::optional<Pose6>& ghost);

    static constexpr float assemblyRadiusMm = 815.0f;
    static constexpr float floorHeightMm = -118.0f;

private:
    struct Leg {
        Qt3DCore::QTransform* barrel = nullptr;
        Qt3DCore::QTransform* rod = nullptr;
        Qt3DCore::QTransform* rodEnd = nullptr;
        Qt3DExtras::QPhongMaterial* casing = nullptr;
    };
    std::array<QVector3D, 6> m_base{};
    std::array<QVector3D, 6> m_upper{};
    std::array<Leg, 6> m_legs{};
    Qt3DCore::QTransform* m_platform = nullptr;
    Qt3DCore::QEntity* m_ghost = nullptr;
    Qt3DCore::QTransform* m_ghostPlatform = nullptr;
    std::array<Qt3DCore::QTransform*, 6> m_ghostLegs{};
};

} // namespace stewart
