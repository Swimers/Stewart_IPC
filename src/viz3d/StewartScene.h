#pragma once

#include "geometry/StewartGeometry.h"
#include "kinematics/ForwardKinematics.h"

#include <QObject>
#include <QVector>

#include <array>
#include <optional>

namespace Qt3DCore {
class QEntity;
class QTransform;
}
namespace Qt3DExtras {
class QCylinderMesh;
class QPhongMaterial;
class QPhongAlphaMaterial;
class QSphereMesh;
}

namespace stewart {

// Owns the Qt 3D entity tree representing one Stewart platform under a single
// root entity provided by the host view. The class is QObject-free: lifetime is
// tied to the root entity that the caller (StewartView3D) keeps alive.
class StewartScene {
public:
    explicit StewartScene(Qt3DCore::QEntity* rootEntity);
    ~StewartScene();

    void setGeometry(const StewartGeometry& g);
    void updatePose(const Pose6& measured,
                    const QVector<double>& legLengthsMm,
                    const std::optional<Pose6>& ghost);

    Qt3DCore::QEntity* rootEntity() const { return m_root; }

private:
    struct LegEntity {
        Qt3DCore::QEntity*           entity = nullptr;
        Qt3DCore::QTransform*        transform = nullptr;
        Qt3DExtras::QCylinderMesh*   mesh = nullptr;
        Qt3DExtras::QPhongMaterial*  material = nullptr;
    };
    struct GhostPlatform {
        Qt3DCore::QEntity*           platform = nullptr;
        Qt3DCore::QTransform*        platformXform = nullptr;
        std::array<LegEntity, 6>     legs{};
    };

    void buildOnce();
    void rebuildForGeometry();
    void layoutLeg(LegEntity& leg, const QVector3D& base, const QVector3D& top);
    void layoutGhostLeg(LegEntity& leg, const QVector3D& base, const QVector3D& top);

    Qt3DCore::QEntity* m_root = nullptr;
    StewartGeometry    m_geom{};
    bool               m_built = false;

    // Static base
    Qt3DCore::QEntity*    m_baseDisk = nullptr;
    Qt3DCore::QTransform* m_baseDiskXform = nullptr;
    Qt3DExtras::QCylinderMesh* m_baseDiskMesh = nullptr;
    std::array<Qt3DCore::QEntity*, 6> m_baseJointSpheres{};
    std::array<Qt3DCore::QTransform*, 6> m_baseJointXforms{};

    // Dynamic upper platform
    Qt3DCore::QEntity*    m_platform = nullptr;
    Qt3DCore::QTransform* m_platformXform = nullptr;
    Qt3DCore::QEntity*    m_topDisk = nullptr;
    Qt3DCore::QTransform* m_topDiskXform = nullptr;
    Qt3DExtras::QCylinderMesh* m_topDiskMesh = nullptr;
    std::array<Qt3DCore::QEntity*, 6> m_platformJointSpheres{};
    std::array<Qt3DCore::QTransform*, 6> m_platformJointXforms{};

    std::array<LegEntity, 6> m_legs{};
    GhostPlatform m_ghost{};

    // Y-up world mapping helpers. The math side uses Z-up; we map (x,y,z)
    // math → (x, z, -y) Qt 3D world.
    static QVector3D toY(const QVector3D& zUp);
    static QQuaternion toYQuat(double roll, double pitch, double yaw);
};

} // namespace stewart
