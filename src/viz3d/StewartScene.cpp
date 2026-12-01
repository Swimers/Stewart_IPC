#include "StewartScene.h"

#include <Qt3DCore/QEntity>
#include <Qt3DCore/QTransform>
#include <Qt3DExtras/QPhongAlphaMaterial>
#include <Qt3DExtras/QPhongMaterial>
#include <Qt3DExtras/QText2DEntity>
#include <Qt3DRender/QGeometryRenderer>
#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
#include <Qt3DRender/QAttribute>
#include <Qt3DRender/QBuffer>
#include <Qt3DRender/QGeometry>
#else
#include <Qt3DCore/QAttribute>
#include <Qt3DCore/QBuffer>
#include <Qt3DCore/QGeometry>
#endif

#include <QColor>
#include <QFont>
#include <QQuaternion>
#include <QVector2D>
#include <QtMath>

#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace stewart {
namespace {

using Qt3DCore::QEntity;
using Qt3DCore::QTransform;
using Qt3DExtras::QPhongMaterial;
using Qt3DRender::QGeometryRenderer;
using Qt3DRender::QMaterial;
#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
using Qt3DRender::QAttribute;
using Qt3DRender::QBuffer;
using Qt3DRender::QGeometry;
#else
using Qt3DCore::QAttribute;
using Qt3DCore::QBuffer;
using Qt3DCore::QGeometry;
#endif

const QVector3D kUp(0, 1, 0);
const QVector3D kPinAxis(1, 0, 0);
const QColor kCasingColor(57, 74, 91);
constexpr float kGlandEnd = 520.0f;
constexpr float kRodEndOffset = 58.0f;
constexpr float kMountBoltX = 32.0f;
constexpr float kMountBoltZ = 19.0f;

struct Vertex {
    float x, y, z;
    float nx, ny, nz;
};

class Mesh {
public:
    void triangle(const QVector3D& a, const QVector3D& b, const QVector3D& c)
    {
        const QVector3D normal = QVector3D::normal(a, b, c);
        if (normal.isNull()) {
            return;
        }
        for (const auto& p : {a, b, c}) {
            m_vertices.append({p.x(), p.y(), p.z(), normal.x(), normal.y(), normal.z()});
        }
    }

    void quad(const QVector3D& a, const QVector3D& b, const QVector3D& c, const QVector3D& d)
    {
        triangle(a, b, c);
        triangle(a, c, d);
    }

    QGeometryRenderer* renderer(QEntity* owner) const
    {
        auto* renderer = new QGeometryRenderer(owner);
        auto* geometry = new QGeometry(renderer);
        auto* buffer = new QBuffer(geometry);
        buffer->setData(QByteArray(reinterpret_cast<const char*>(m_vertices.constData()),
                                   static_cast<int>(m_vertices.size() * sizeof(Vertex))));
        const auto addAttribute = [&](const QString& name, unsigned offset) {
            auto* attribute = new QAttribute(buffer, name, QAttribute::Float, 3,
                                             m_vertices.size(), offset, sizeof(Vertex), geometry);
            geometry->addAttribute(attribute);
            return attribute;
        };
        geometry->setBoundingVolumePositionAttribute(addAttribute(QAttribute::defaultPositionAttributeName(), 0));
        addAttribute(QAttribute::defaultNormalAttributeName(), 3 * sizeof(float));
        renderer->setGeometry(geometry);
        renderer->setPrimitiveType(QGeometryRenderer::Triangles);
        renderer->setVertexCount(m_vertices.size());
        return renderer;
    }

private:
    QVector<Vertex> m_vertices;
};

// Sweep a closed (radius, Y) profile about Y. Each profile segment is a real
// surface, including the wall of the central bore and the machined bevels.
Mesh turnedProfile(std::initializer_list<QVector2D> points, int segments)
{
    Mesh mesh;
    const auto point = [segments](const QVector2D& p, int index) {
        const float angle = static_cast<float>(2 * M_PI * (index % segments) / segments);
        return QVector3D(p.x() * std::cos(angle), p.y(), p.x() * std::sin(angle));
    };
    for (auto current = points.begin(); current != points.end(); ++current) {
        const auto next = (current + 1 == points.end()) ? points.begin() : current + 1;
        for (int i = 0; i < segments; ++i) {
            mesh.quad(point(*current, i), point(*next, i),
                      point(*next, i + 1), point(*current, i + 1));
        }
    }
    return mesh;
}

Mesh pinMesh(float radius, float low, float high, int sides = 24)
{
    const float bevel = std::min(1.5f, (high - low) * 0.2f);
    return turnedProfile({{0, low}, {radius - bevel, low}, {radius, low + bevel},
                         {radius, high - bevel}, {radius - bevel, high}, {0, high}}, sides);
}

// A forged cheek has a tapered shoulder and a rounded-off head at the pivot.
// Extrude the convex outline in the YZ plane to form both sides of a fork.
Mesh cheekMesh(float lowX, float highX)
{
    const std::array<QVector2D, 8> outline{{
        {-15, -11}, {-7, -18}, {7, -18}, {15, -11},
        {22, 23}, {30, 40}, {-30, 40}, {-22, 23},
    }};
    const auto point = [&](size_t i, float x) { return QVector3D(x, outline[i].y(), outline[i].x()); };
    Mesh mesh;
    for (size_t i = 0; i < outline.size(); ++i) {
        const size_t j = (i + 1) % outline.size();
        mesh.quad(point(i, lowX), point(i, highX), point(j, highX), point(j, lowX));
        if (i > 1) {
            mesh.triangle(point(0, lowX), point(i - 1, lowX), point(i, lowX));
            mesh.triangle(point(0, highX), point(i, highX), point(i - 1, highX));
        }
    }
    return mesh;
}

QPhongMaterial* metal(QEntity* owner, const QColor& color, int shininess = 65)
{
    auto* material = new QPhongMaterial(owner);
    material->setDiffuse(color);
    material->setAmbient(color.darker(350));
    material->setSpecular(QColor(165, 177, 190));
    material->setShininess(shininess);
    return material;
}

QTransform* transform(QEntity* entity)
{
    auto* result = new QTransform(entity);
    entity->addComponent(result);
    return result;
}

QEntity* part(QEntity* parent, QGeometryRenderer* mesh, QMaterial* material)
{
    auto* entity = new QEntity(parent);
    entity->addComponent(mesh);
    entity->addComponent(material);
    return entity;
}

QTransform* place(QEntity* parent, QGeometryRenderer* mesh, QMaterial* material,
                  const QVector3D& position, const QQuaternion& rotation = {})
{
    auto* result = transform(part(parent, mesh, material));
    result->setTranslation(position);
    result->setRotation(rotation);
    return result;
}

QVector3D jointToWorld(const StewartGeometry::Joint& p)
{
    // Z-up platform coordinates -> Qt 3D Y-up coordinates.
    return QVector3D(p[0], p[2], -p[1]);
}

QQuaternion platformRotation(const Pose6& pose)
{
    return QQuaternion::fromAxisAndAngle(kUp, qRadiansToDegrees(pose.yaw))
         * QQuaternion::fromAxisAndAngle(QVector3D(0, 0, -1), qRadiansToDegrees(pose.pitch))
         * QQuaternion::fromAxisAndAngle(kPinAxis, qRadiansToDegrees(pose.roll));
}

QVector3D pinAxisAt(const QVector3D& hinge)
{
    return QVector3D::crossProduct(kUp, hinge).normalized();
}

QQuaternion frame(const QVector3D& x, const QVector3D& y)
{
    return QQuaternion::fromAxes(x, y, QVector3D::crossProduct(x, y));
}

QQuaternion movingForkRotation(const QVector3D& legDirection, const QVector3D& fixedPin)
{
    QVector3D secondPin = QVector3D::crossProduct(legDirection, fixedPin);
    if (secondPin.lengthSquared() < 1e-8f) {
        return QQuaternion::rotationTo(kUp, legDirection);
    }
    return frame(secondPin.normalized(), legDirection);
}

} // namespace

StewartScene::StewartScene(QEntity* root)
{
    const StewartGeometry geometry;
    auto* baseMetal = metal(root, QColor(81, 99, 117));
    auto* deckMetal = metal(root, QColor(174, 191, 202));
    auto* bracketMetal = metal(root, QColor(69, 86, 102));
    auto* brightMetal = metal(root, QColor(181, 197, 213), 110);
    auto* capMetal = metal(root, QColor(113, 140, 158));
    auto* sealMetal = metal(root, QColor(32, 38, 44), 16);
    auto* accentMetal = metal(root, QColor(194, 134, 63));

    const float outer = assemblyRadiusMm;
    auto* basePlate = turnedProfile({
        {598, -116}, {outer - 12, -116}, {outer, -104}, {outer, -80},
        {outer - 12, -68}, {598, -68}, {585, -79}, {585, -105},
    }, 96).renderer(root);
    auto* upperPlate = turnedProfile({
        {275, 68}, {549, 68}, {562, 79}, {562, 97},
        {552, 107}, {275, 107}, {264, 96}, {264, 79},
    }, 96).renderer(root);
    part(root, basePlate, baseMetal);
    auto* platform = new QEntity(root);
    m_platform = transform(platform);
    part(platform, upperPlate, deckMetal);

    // Axes are in platform-local coordinates, using the same Z-up to Y-up
    // conversion as the anchor geometry. They rotate with the moving plate.
    m_axes = new QEntity(platform);
    auto* axesOffset = transform(m_axes);
    axesOffset->setTranslation(QVector3D(0, 125, 0));
    auto* originStem = pinMesh(4, 0, 125).renderer(root);
    place(m_axes, originStem, metal(root, QColor(175, 184, 194)), QVector3D(0, -125, 0));
    auto* axisMesh = turnedProfile({{0, 0}, {6, 0}, {6, 280},
                                   {20, 280}, {0, 340}}, 24).renderer(root);
    const std::array<QVector3D, 3> axisDirections{{
        QVector3D(1, 0, 0), QVector3D(0, 0, -1), QVector3D(0, 1, 0)}};
    const std::array<QColor, 3> axisColors{{
        QColor(245, 76, 73), QColor(90, 219, 114), QColor(70, 154, 255)}};
    m_axisLabels = new QEntity(root);
    for (int i = 0; i < 3; ++i) {
        place(m_axes, axisMesh, metal(root, axisColors[i]), {},
              QQuaternion::rotationTo(kUp, axisDirections[i]));
        auto* label = new Qt3DExtras::QText2DEntity(m_axisLabels);
        QFont font(QStringLiteral("Arial"));
        font.setPixelSize(40);
        font.setBold(true);
        label->setFont(font);
        label->setColor(axisColors[i]);
        label->setText(QString(QChar('X' + i)));
        label->setWidth(80);
        label->setHeight(60);
        m_axisLabelTransforms[i] = transform(label);
        m_axisLabelTransforms[i]->setScale(1.8f);
    }
    const auto makeFloatingText = [root](Qt3DCore::QTransform** output) {
        auto* label = new Qt3DExtras::QText2DEntity(root);
        QFont font(QStringLiteral("Arial"));
        font.setPixelSize(28);
        font.setBold(true);
        label->setFont(font);
        label->setColor(QColor(240, 245, 255));
        label->setWidth(720);
        label->setHeight(48);
        *output = transform(label);
        (*output)->setScale(2.2f);
        return label;
    };
    m_positionText = makeFloatingText(&m_positionTextTransform);
    m_attitudeText = makeFloatingText(&m_attitudeTextTransform);

    auto* leftCheek = cheekMesh(-29, -17).renderer(root);
    auto* rightCheek = cheekMesh(17, 29).renderer(root);
    auto* flange = pinMesh(46, 38, 69, 8).renderer(root);
    auto* bearing = pinMesh(12, -34, 34).renderer(root);
    auto* shaftEnd = pinMesh(16, -37, -30).renderer(root);
    auto* shaftCap = pinMesh(16, 30, 37).renderer(root);
    auto* bolt = pinMesh(6, 32, 39, 6).renderer(root);
    auto* deckBolt = pinMesh(7, 0, 5, 6).renderer(root);
    auto* endAdapter = pinMesh(18, 38, 61).renderer(root);
    const QQuaternion toPin = QQuaternion::rotationTo(kUp, kPinAxis);

    const auto addFork = [&](QEntity* parent, QPhongMaterial* material) {
        part(parent, leftCheek, material);
        part(parent, rightCheek, material);
        place(parent, bearing, brightMetal, {}, toPin);
        place(parent, shaftEnd, capMetal, {}, toPin);
        place(parent, shaftCap, capMetal, {}, toPin);
    };
    const auto addMount = [&](QEntity* parent, const QVector3D& hinge, const QVector3D& towardPlate) {
        auto* mount = new QEntity(parent);
        auto* mountFrame = transform(mount);
        mountFrame->setTranslation(hinge);
        mountFrame->setRotation(frame(pinAxisAt(hinge), towardPlate));
        addFork(mount, bracketMetal);
        part(mount, flange, capMetal);
        for (float x : {-kMountBoltX, kMountBoltX}) {
            for (float z : {-kMountBoltZ, kMountBoltZ}) {
                place(mount, bolt, brightMetal, {x, 0, z});
            }
        }
    };

    // The housing and its guide gland stay at a fixed distance from the
    // lower hinge. The exposed piston grows through the gland as the leg extends.
    auto* housing = turnedProfile({
        {0, 55}, {32, 55}, {40, 64}, {40, 474}, {35, 483}, {0, 483},
    }, 16).renderer(root);
    auto* motorShell = turnedProfile({
        {0, 70}, {39, 70}, {53, 83}, {53, 173}, {46, 187}, {0, 187},
    }, 8).renderer(root);
    auto* rearCap = pinMesh(44, 64, 78, 16).renderer(root);
    auto* stripe = pinMesh(41, 184, 192, 16).renderer(root);
    auto* gland = turnedProfile({
        {14, 471}, {40, 471}, {43, 477}, {43, 490}, {34, 500},
        {33, 515}, {28, kGlandEnd}, {14, kGlandEnd},
    }, 32).renderer(root);
    auto* wiper = turnedProfile({{14, 517}, {22, 517}, {22, 523}, {14, 523}}, 32).renderer(root);
    auto* rod = turnedProfile({{0, 0}, {14, 0}, {14, 1}, {0, 1}}, 32).renderer(root);
    auto* ghostRod = turnedProfile({{0, 0}, {9, 0}, {9, 1}, {0, 1}}, 16).renderer(root);

    auto* ghostMaterial = new Qt3DExtras::QPhongAlphaMaterial(root);
    ghostMaterial->setDiffuse(QColor(75, 166, 210));
    ghostMaterial->setAmbient(QColor(37, 87, 116));
    ghostMaterial->setAlpha(0.35f);
    m_ghost = new QEntity(root);
    auto* ghostPlatform = new QEntity(m_ghost);
    m_ghostPlatform = transform(ghostPlatform);
    part(ghostPlatform, upperPlate, ghostMaterial);

    for (int i = 0; i < 6; ++i) {
        m_base[i] = jointToWorld(geometry.baseJoints()[i]);
        m_upper[i] = jointToWorld(geometry.platformJoints()[i]);
        addMount(root, m_base[i], -kUp);
        addMount(platform, m_upper[i], kUp);
        const QVector3D upperPin = pinAxisAt(m_upper[i]);
        const QVector3D upperRadial = m_upper[i].normalized();
        for (float side : {-1.0f, 1.0f}) {
            place(platform, deckBolt, capMetal,
                  m_upper[i] + kUp * 107.0f + upperPin * (side * kMountBoltX) + upperRadial * kMountBoltZ);
        }

        auto* barrel = new QEntity(root);
        auto* rodEnd = new QEntity(root);
        auto& leg = m_legs[i];
        leg.barrel = transform(barrel);
        leg.rodEnd = transform(rodEnd);
        leg.casing = metal(root, kCasingColor);
        addFork(barrel, capMetal);
        addFork(rodEnd, capMetal);
        part(barrel, endAdapter, capMetal);
        part(rodEnd, endAdapter, capMetal);
        part(barrel, housing, leg.casing);
        part(barrel, motorShell, leg.casing);
        part(barrel, rearCap, bracketMetal);
        part(barrel, stripe, accentMetal);
        part(barrel, gland, capMetal);
        part(barrel, wiper, sealMetal);
        leg.rod = transform(part(barrel, rod, brightMetal));

        m_ghostLegs[i] = transform(part(m_ghost, ghostRod, ghostMaterial));
    }

    Pose6 home;
    home.z = StewartGeometry::homeHeightMm;
    updatePose(home, geometry.homeLegLengths(), std::nullopt);
}

void StewartScene::updatePose(const Pose6& measured, const QVector<double>& legLengthsMm,
                              const std::optional<Pose6>& ghost)
{
    const QVector3D translation(measured.x, measured.z, -measured.y);
    const QQuaternion rotation = platformRotation(measured);
    m_pose = measured;
    m_platform->setTranslation(translation);
    m_platform->setRotation(rotation);
    updateLabels();

    for (int i = 0; i < 6; ++i) {
        Leg& leg = m_legs[i];
        const QVector3D top = translation + rotation.rotatedVector(m_upper[i]);
        const QVector3D span = top - m_base[i];
        const float length = span.length();
        const QVector3D direction = length > 0.0f ? span / length : kUp;
        leg.barrel->setTranslation(m_base[i]);
        leg.barrel->setRotation(movingForkRotation(direction, pinAxisAt(m_base[i])));
        leg.rodEnd->setTranslation(top);
        leg.rodEnd->setRotation(movingForkRotation(-direction, rotation.rotatedVector(pinAxisAt(m_upper[i]))));
        leg.rod->setTranslation({0, kGlandEnd, 0});
        leg.rod->setScale3D({1, std::max(0.0f, length - kGlandEnd - kRodEndOffset), 1});

        const bool outsideStroke = i < legLengthsMm.size()
            && (legLengthsMm[i] < StewartGeometry::legMinMm || legLengthsMm[i] > StewartGeometry::legMaxMm);
        leg.casing->setDiffuse(outsideStroke ? QColor(180, 69, 54) : kCasingColor);
    }

    m_ghost->setEnabled(ghost.has_value());
    if (ghost) {
        const QVector3D target(ghost->x, ghost->z, -ghost->y);
        const QQuaternion targetRotation = platformRotation(*ghost);
        m_ghostPlatform->setTranslation(target);
        m_ghostPlatform->setRotation(targetRotation);
        for (int i = 0; i < 6; ++i) {
            const QVector3D span = target + targetRotation.rotatedVector(m_upper[i]) - m_base[i];
            m_ghostLegs[i]->setTranslation(m_base[i]);
            m_ghostLegs[i]->setRotation(QQuaternion::rotationTo(kUp, span.normalized()));
            m_ghostLegs[i]->setScale3D({1, span.length(), 1});
        }
    }
}

void StewartScene::setAxesVisible(bool visible)
{
    m_axes->setEnabled(visible);
    m_axisLabels->setEnabled(visible);
}

void StewartScene::setPositionVisible(bool visible) { m_positionText->setEnabled(visible); }
void StewartScene::setAttitudeVisible(bool visible) { m_attitudeText->setEnabled(visible); }

void StewartScene::setPoseCurrent(bool current)
{
    if (m_poseCurrent != current) {
        m_poseCurrent = current;
        updateLabels();
    }
}

void StewartScene::setCameraPosition(const QVector3D& position, const QVector3D& up)
{
    m_cameraPosition = position;
    m_cameraUp = up;
    updateLabels();
}

void StewartScene::updateLabels()
{
    const QVector3D center(m_pose.x, m_pose.z, -m_pose.y);
    const QQuaternion rotation = platformRotation(m_pose);
    const QVector3D toCamera = m_cameraPosition - center;
    const QVector3D facing = toCamera.lengthSquared() > 1e-6f
        ? toCamera.normalized() : QVector3D(0, 0, 1);
    QVector3D right = QVector3D::crossProduct(m_cameraUp, facing).normalized();
    if (right.lengthSquared() < 1e-6f) right = QVector3D(1, 0, 0);
    const QVector3D up = QVector3D::crossProduct(facing, right).normalized();
    const QQuaternion billboard = QQuaternion::fromAxes(right, up, facing);
    const QVector3D annotation = center + QVector3D(0, 190, 0);
    m_positionTextTransform->setTranslation(annotation - right * 500.0f + up * 50.0f);
    m_positionTextTransform->setRotation(billboard);
    m_attitudeTextTransform->setTranslation(annotation - right * 500.0f);
    m_attitudeTextTransform->setRotation(billboard);
    const QString prefix = m_poseCurrent ? QString() : QStringLiteral("[held] ");
    m_positionText->setText(QStringLiteral("%1Center (world)  X %2   Y %3   Z %4 mm")
        .arg(prefix).arg(m_pose.x, 0, 'f', 2).arg(m_pose.y, 0, 'f', 2)
        .arg(m_pose.z, 0, 'f', 2));
    m_attitudeText->setText(QStringLiteral("%1Roll %2   Pitch %3   Yaw %4 deg")
        .arg(prefix).arg(qRadiansToDegrees(m_pose.roll), 0, 'f', 2)
        .arg(qRadiansToDegrees(m_pose.pitch), 0, 'f', 2)
        .arg(qRadiansToDegrees(m_pose.yaw), 0, 'f', 2));
    const std::array<QVector3D, 3> directions{{
        QVector3D(1, 0, 0), QVector3D(0, 0, -1), QVector3D(0, 1, 0)}};
    for (int i = 0; i < 3; ++i) {
        const float labelDistance = i == 2 ? 270.0f : 335.0f;
        m_axisLabelTransforms[i]->setTranslation(
            center + rotation.rotatedVector(QVector3D(0, 125, 0) + directions[i] * labelDistance));
        m_axisLabelTransforms[i]->setRotation(billboard);
    }
}

} // namespace stewart
