#include "StewartScene.h"

#include <Qt3DCore/QEntity>
#include <Qt3DCore/QNode>
#include <Qt3DCore/QTransform>
#include <Qt3DExtras/QCylinderMesh>
#include <Qt3DExtras/QPhongAlphaMaterial>
#include <Qt3DExtras/QPhongMaterial>
#include <Qt3DExtras/QSphereMesh>

#include <QColor>
#include <QQuaternion>
#include <QVector3D>
#include <QtMath>

#include <cmath>

namespace stewart {
namespace {

constexpr float kBaseJointR  = 10.0f;
constexpr float kTopJointR   = 9.0f;
constexpr float kLegR        = 12.0f;
constexpr float kBaseDiskH   = 12.0f;
constexpr float kTopDiskH    = 10.0f;

QVector3D zToY(double x, double y, double z)
{
    return QVector3D(static_cast<float>(x),
                     static_cast<float>(z),
                     static_cast<float>(-y));
}

QQuaternion alignYAxisTo(const QVector3D& target)
{
    const QVector3D from(0.0f, 1.0f, 0.0f);
    const QVector3D to = target.normalized();
    return QQuaternion::rotationTo(from, to);
}

Qt3DExtras::QPhongMaterial* makeMaterial(Qt3DCore::QNode* parent,
                                         const QColor& diffuse,
                                         const QColor& ambient = QColor(40, 40, 40),
                                         const QColor& specular = QColor(220, 220, 220))
{
    auto* mat = new Qt3DExtras::QPhongMaterial(parent);
    mat->setDiffuse(diffuse);
    mat->setAmbient(ambient);
    mat->setSpecular(specular);
    mat->setShininess(50.0f);
    return mat;
}

} // namespace

QVector3D StewartScene::toY(const QVector3D& zUp)
{
    return QVector3D(zUp.x(), zUp.z(), -zUp.y());
}

QQuaternion StewartScene::toYQuat(double roll, double pitch, double yaw)
{
    // Math frame rotation (ZYX, Z-up). Convert to Qt's Y-up world by composing
    // the basis swap (x → x, y → z, z → -y).
    QQuaternion qZ = QQuaternion::fromAxisAndAngle(QVector3D(0, 0, 1),
        static_cast<float>(yaw * 180.0 / M_PI));
    QQuaternion qY = QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0),
        static_cast<float>(pitch * 180.0 / M_PI));
    QQuaternion qX = QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0),
        static_cast<float>(roll * 180.0 / M_PI));
    QQuaternion rotZup = qZ * qY * qX;

    QVector3D axis;
    float angle;
    rotZup.getAxisAndAngle(&axis, &angle);
    return QQuaternion::fromAxisAndAngle(toY(axis), angle);
}

StewartScene::StewartScene(Qt3DCore::QEntity* rootEntity)
    : m_root(rootEntity)
{
    buildOnce();
    rebuildForGeometry();
}

StewartScene::~StewartScene() = default;

void StewartScene::buildOnce()
{
    if (m_built || m_root == nullptr) {
        return;
    }

    // Base disk
    m_baseDisk = new Qt3DCore::QEntity(m_root);
    m_baseDiskMesh = new Qt3DExtras::QCylinderMesh(m_baseDisk);
    m_baseDiskMesh->setRadius(static_cast<float>(m_geom.lowerRadiusMm));
    m_baseDiskMesh->setLength(kBaseDiskH);
    m_baseDiskMesh->setRings(2);
    m_baseDiskMesh->setSlices(64);
    m_baseDiskXform = new Qt3DCore::QTransform(m_baseDisk);
    m_baseDiskXform->setTranslation(QVector3D(0.0f, -kBaseDiskH * 0.5f, 0.0f));
    auto* baseMat = makeMaterial(m_baseDisk, QColor(80, 80, 90));
    m_baseDisk->addComponent(m_baseDiskMesh);
    m_baseDisk->addComponent(m_baseDiskXform);
    m_baseDisk->addComponent(baseMat);

    for (int i = 0; i < 6; ++i) {
        auto* ent = new Qt3DCore::QEntity(m_root);
        auto* mesh = new Qt3DExtras::QSphereMesh(ent);
        mesh->setRadius(kBaseJointR);
        mesh->setRings(16);
        mesh->setSlices(16);
        auto* xform = new Qt3DCore::QTransform(ent);
        auto* mat = makeMaterial(ent, QColor(80, 140, 220));
        ent->addComponent(mesh);
        ent->addComponent(xform);
        ent->addComponent(mat);
        m_baseJointSpheres[i] = ent;
        m_baseJointXforms[i] = xform;
    }

    // Upper platform (transformed each frame)
    m_platform = new Qt3DCore::QEntity(m_root);
    m_platformXform = new Qt3DCore::QTransform(m_platform);
    m_platform->addComponent(m_platformXform);

    m_topDisk = new Qt3DCore::QEntity(m_platform);
    m_topDiskMesh = new Qt3DExtras::QCylinderMesh(m_topDisk);
    m_topDiskMesh->setRadius(static_cast<float>(m_geom.upperRadiusMm));
    m_topDiskMesh->setLength(kTopDiskH);
    m_topDiskMesh->setRings(2);
    m_topDiskMesh->setSlices(64);
    m_topDiskXform = new Qt3DCore::QTransform(m_topDisk);
    m_topDiskXform->setTranslation(QVector3D(0.0f, kTopDiskH * 0.5f, 0.0f));
    auto* topMat = makeMaterial(m_topDisk, QColor(180, 180, 195));
    m_topDisk->addComponent(m_topDiskMesh);
    m_topDisk->addComponent(m_topDiskXform);
    m_topDisk->addComponent(topMat);

    for (int i = 0; i < 6; ++i) {
        auto* ent = new Qt3DCore::QEntity(m_platform);
        auto* mesh = new Qt3DExtras::QSphereMesh(ent);
        mesh->setRadius(kTopJointR);
        mesh->setRings(16);
        mesh->setSlices(16);
        auto* xform = new Qt3DCore::QTransform(ent);
        auto* mat = makeMaterial(ent, QColor(220, 90, 90));
        ent->addComponent(mesh);
        ent->addComponent(xform);
        ent->addComponent(mat);
        m_platformJointSpheres[i] = ent;
        m_platformJointXforms[i] = xform;
    }

    // Legs (parented to root so they live in world frame)
    for (int i = 0; i < 6; ++i) {
        LegEntity& leg = m_legs[i];
        leg.entity = new Qt3DCore::QEntity(m_root);
        leg.mesh = new Qt3DExtras::QCylinderMesh(leg.entity);
        leg.mesh->setRadius(kLegR);
        leg.mesh->setLength(1.0f);     // unit; scaled per frame via QTransform
        leg.mesh->setRings(2);
        leg.mesh->setSlices(20);
        leg.transform = new Qt3DCore::QTransform(leg.entity);
        leg.material = makeMaterial(leg.entity, QColor(200, 200, 210));
        leg.entity->addComponent(leg.mesh);
        leg.entity->addComponent(leg.transform);
        leg.entity->addComponent(leg.material);
    }

    // Ghost platform (parented under root; transformed independently)
    m_ghost.platform = new Qt3DCore::QEntity(m_root);
    m_ghost.platformXform = new Qt3DCore::QTransform(m_ghost.platform);
    m_ghost.platform->addComponent(m_ghost.platformXform);

    auto* ghostDisk = new Qt3DCore::QEntity(m_ghost.platform);
    auto* ghostMesh = new Qt3DExtras::QCylinderMesh(ghostDisk);
    ghostMesh->setRadius(static_cast<float>(m_geom.upperRadiusMm));
    ghostMesh->setLength(kTopDiskH);
    ghostMesh->setRings(2);
    ghostMesh->setSlices(64);
    auto* ghostDiskXform = new Qt3DCore::QTransform(ghostDisk);
    ghostDiskXform->setTranslation(QVector3D(0.0f, kTopDiskH * 0.5f, 0.0f));
    auto* ghostMat = new Qt3DExtras::QPhongAlphaMaterial(ghostDisk);
    ghostMat->setDiffuse(QColor(80, 180, 240));
    ghostMat->setAmbient(QColor(20, 60, 80));
    ghostMat->setSpecular(QColor(180, 220, 240));
    ghostMat->setAlpha(0.35f);
    ghostDisk->addComponent(ghostMesh);
    ghostDisk->addComponent(ghostDiskXform);
    ghostDisk->addComponent(ghostMat);

    for (int i = 0; i < 6; ++i) {
        LegEntity& leg = m_ghost.legs[i];
        leg.entity = new Qt3DCore::QEntity(m_root);
        leg.mesh = new Qt3DExtras::QCylinderMesh(leg.entity);
        leg.mesh->setRadius(kLegR * 0.6f);
        leg.mesh->setLength(1.0f);
        leg.mesh->setRings(2);
        leg.mesh->setSlices(12);
        leg.transform = new Qt3DCore::QTransform(leg.entity);
        auto* alpha = new Qt3DExtras::QPhongAlphaMaterial(leg.entity);
        alpha->setDiffuse(QColor(80, 180, 240));
        alpha->setAmbient(QColor(20, 60, 80));
        alpha->setSpecular(QColor(180, 220, 240));
        alpha->setAlpha(0.35f);
        leg.entity->addComponent(leg.mesh);
        leg.entity->addComponent(leg.transform);
        leg.entity->addComponent(alpha);
        leg.material = nullptr;  // QPhongAlphaMaterial; tinting handled differently
        leg.entity->setEnabled(false);   // hidden until a target arrives
    }
    m_ghost.platform->setEnabled(false);

    m_built = true;
}

void StewartScene::rebuildForGeometry()
{
    if (!m_built) {
        return;
    }
    m_baseDiskMesh->setRadius(static_cast<float>(m_geom.lowerRadiusMm));
    m_topDiskMesh->setRadius(static_cast<float>(m_geom.upperRadiusMm));

    const auto base = m_geom.baseJoints();
    const auto plat = m_geom.platformJoints();
    for (int i = 0; i < 6; ++i) {
        m_baseJointXforms[i]->setTranslation(toY(base[i]));
        m_platformJointXforms[i]->setTranslation(toY(plat[i]));
    }

    // Initial platform translation so legs aren't degenerate at startup.
    m_platformXform->setTranslation(QVector3D(0.0f,
                                              static_cast<float>(m_geom.homeHeightMm),
                                              0.0f));
    m_platformXform->setRotation(QQuaternion());

    // Lay legs out at home pose
    const QVector3D homeT(0.0f, 0.0f, static_cast<float>(m_geom.homeHeightMm));
    for (int i = 0; i < 6; ++i) {
        const QVector3D top = plat[i] + homeT;
        layoutLeg(m_legs[i], base[i], top);
    }
}

void StewartScene::setGeometry(const StewartGeometry& g)
{
    m_geom = g;
    rebuildForGeometry();
}

void StewartScene::layoutLeg(LegEntity& leg, const QVector3D& base, const QVector3D& top)
{
    const QVector3D baseY = toY(base);
    const QVector3D topY = toY(top);
    const QVector3D mid = 0.5f * (baseY + topY);
    const QVector3D dir = topY - baseY;
    const float len = dir.length();

    leg.transform->setTranslation(mid);
    leg.transform->setRotation(alignYAxisTo(dir));
    leg.transform->setScale3D(QVector3D(1.0f, len, 1.0f));
}

void StewartScene::layoutGhostLeg(LegEntity& leg, const QVector3D& base, const QVector3D& top)
{
    layoutLeg(leg, base, top);
}

void StewartScene::updatePose(const Pose6& measured,
                              const QVector<double>& legLengthsMm,
                              const std::optional<Pose6>& ghost)
{
    if (!m_built) {
        return;
    }

    const QVector3D tMath(static_cast<float>(measured.x),
                          static_cast<float>(measured.y),
                          static_cast<float>(measured.z));
    const QVector3D tWorld = toY(tMath);
    m_platformXform->setTranslation(tWorld);
    m_platformXform->setRotation(toYQuat(measured.roll, measured.pitch, measured.yaw));

    const auto base = m_geom.baseJoints();
    const auto platLocal = m_geom.platformJoints();

    // Rotation in math frame to compute top-joint world positions.
    const float roll  = static_cast<float>(measured.roll * 180.0 / M_PI);
    const float pitch = static_cast<float>(measured.pitch * 180.0 / M_PI);
    const float yaw   = static_cast<float>(measured.yaw * 180.0 / M_PI);
    const QQuaternion rotMath =
        QQuaternion::fromAxisAndAngle(QVector3D(0, 0, 1), yaw)
        * QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0), pitch)
        * QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), roll);

    for (int i = 0; i < 6; ++i) {
        const QVector3D topMath = rotMath.rotatedVector(platLocal[i]) + tMath;
        layoutLeg(m_legs[i], base[i], topMath);

        const double len = i < legLengthsMm.size() ? legLengthsMm[i] : 0.0;
        const QColor c = (len < m_geom.legMinMm || len > m_geom.legMaxMm)
                             ? QColor(230, 70, 70)
                             : QColor(200, 200, 210);
        m_legs[i].material->setDiffuse(c);
    }

    if (ghost.has_value()) {
        const Pose6& g = ghost.value();
        const QVector3D tgMath(static_cast<float>(g.x),
                               static_cast<float>(g.y),
                               static_cast<float>(g.z));
        m_ghost.platformXform->setTranslation(toY(tgMath));
        m_ghost.platformXform->setRotation(toYQuat(g.roll, g.pitch, g.yaw));
        m_ghost.platform->setEnabled(true);

        const float gr = static_cast<float>(g.roll * 180.0 / M_PI);
        const float gp = static_cast<float>(g.pitch * 180.0 / M_PI);
        const float gy = static_cast<float>(g.yaw * 180.0 / M_PI);
        const QQuaternion ghostRot =
            QQuaternion::fromAxisAndAngle(QVector3D(0, 0, 1), gy)
            * QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0), gp)
            * QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), gr);
        for (int i = 0; i < 6; ++i) {
            const QVector3D topMath = ghostRot.rotatedVector(platLocal[i]) + tgMath;
            layoutGhostLeg(m_ghost.legs[i], base[i], topMath);
            m_ghost.legs[i].entity->setEnabled(true);
        }
    } else {
        m_ghost.platform->setEnabled(false);
        for (int i = 0; i < 6; ++i) {
            m_ghost.legs[i].entity->setEnabled(false);
        }
    }
}

} // namespace stewart
