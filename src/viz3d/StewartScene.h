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
class QText2DEntity;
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
    void setAxesVisible(bool visible);
    void setPositionVisible(bool visible);
    void setAttitudeVisible(bool visible);
    void setPoseCurrent(bool current);
    void setCameraPosition(const QVector3D& position, const QVector3D& up);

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
    Qt3DCore::QEntity* m_axes = nullptr;
    Qt3DCore::QEntity* m_axisLabels = nullptr;
    Qt3DExtras::QText2DEntity* m_positionText = nullptr;
    Qt3DExtras::QText2DEntity* m_attitudeText = nullptr;
    Qt3DCore::QTransform* m_positionTextTransform = nullptr;
    Qt3DCore::QTransform* m_attitudeTextTransform = nullptr;
    std::array<Qt3DCore::QTransform*, 3> m_axisLabelTransforms{};
    Pose6 m_pose;
    QVector3D m_cameraPosition;
    QVector3D m_cameraUp{0, 1, 0};
    bool m_poseCurrent = false;
    void updateLabels();
    Qt3DCore::QEntity* m_ghost = nullptr;
    Qt3DCore::QTransform* m_ghostPlatform = nullptr;
    std::array<Qt3DCore::QTransform*, 6> m_ghostLegs{};
};

} // namespace stewart
