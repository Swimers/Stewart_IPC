#include "StewartView3D.h"
#include "StewartScene.h"

#include <Qt3DCore/QEntity>
#include <Qt3DCore/QTransform>
#include <Qt3DExtras/QAbstractCameraController>
#include <Qt3DExtras/QForwardRenderer>
#include <Qt3DExtras/Qt3DWindow>
#include <Qt3DExtras/QPlaneMesh>
#include <Qt3DExtras/QPhongMaterial>
#include <Qt3DRender/QCamera>
#include <Qt3DRender/QCameraLens>
#include <Qt3DRender/QDirectionalLight>

#include <QColor>
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace stewart {
namespace {

constexpr float kCameraFieldOfView = 43.0f;

class StewartCameraController final : public Qt3DExtras::QAbstractCameraController {
public:
    explicit StewartCameraController(Qt3DCore::QEntity* parent)
        : QAbstractCameraController(parent)
    {
    }

private:
    void moveCamera(const InputState& input, float dt) override
    {
        auto* view = camera();
        if (!view) {
            return;
        }

        const float linearStep = linearSpeed() * dt;
        const float angularStep = lookSpeed() * dt;
        const QVector3D worldUp(0, 1, 0);
        const auto dolly = [view](float distance) {
            constexpr float minDistance = 2.0f;
            const float room = std::max(0.0f, view->viewVector().length() - minDistance);
            view->translate({0, 0, std::min(distance, room)},
                            Qt3DRender::QCamera::DontTranslateViewCenter);
        };

        if (input.leftMouseButtonActive && input.rightMouseButtonActive) {
            dolly(input.ryAxisValue);
        } else if (input.rightMouseButtonActive) {
            // Camera translation moves the model in the opposite screen direction.
            const float x = std::clamp(input.txAxisValue - input.rxAxisValue, -1.0f, 1.0f);
            const float y = std::clamp(input.tyAxisValue - input.ryAxisValue, -1.0f, 1.0f);
            view->translate({x * linearStep, y * linearStep, 0});
        } else {
            if (input.leftMouseButtonActive) {
                view->panAboutViewCenter(-input.rxAxisValue * angularStep, worldUp);
                view->tiltAboutViewCenter(-input.ryAxisValue * angularStep);
            }

            if (input.altKeyActive) {
                view->panAboutViewCenter(input.txAxisValue * angularStep, worldUp);
                view->tiltAboutViewCenter(input.tyAxisValue * angularStep);
            } else if (input.shiftKeyActive) {
                dolly(input.tzAxisValue * linearStep);
            } else {
                view->translate(QVector3D(input.txAxisValue, input.tyAxisValue, input.tzAxisValue)
                                * linearStep);
            }
        }
    }
};

} // namespace

StewartView3D::StewartView3D(QWidget* parent)
    : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    m_window = new Qt3DExtras::Qt3DWindow();
    m_window->defaultFrameGraph()->setClearColor(QColor(34, 42, 51));

    m_container = QWidget::createWindowContainer(m_window, this);
    m_container->setMinimumSize(360, 280);
    m_container->setFocusPolicy(Qt::StrongFocus);
    layout->addWidget(m_container);

    buildScene();
}

StewartView3D::~StewartView3D() = default;

void StewartView3D::buildScene()
{
    m_root = new Qt3DCore::QEntity();

    // Ground reference plane (visual aid)
    auto* ground = new Qt3DCore::QEntity(m_root);
    auto* groundMesh = new Qt3DExtras::QPlaneMesh(ground);
    groundMesh->setWidth(3000.0f);
    groundMesh->setHeight(3000.0f);
    auto* groundXform = new Qt3DCore::QTransform(ground);
    groundXform->setTranslation(QVector3D(0.0f, StewartScene::floorHeightMm, 0.0f));
    auto* groundMat = new Qt3DExtras::QPhongMaterial(ground);
    groundMat->setDiffuse(QColor(45, 47, 55));
    groundMat->setAmbient(QColor(20, 20, 25));
    groundMat->setShininess(5.0f);
    ground->addComponent(groundMesh);
    ground->addComponent(groundXform);
    ground->addComponent(groundMat);

    // A directional key illuminates the whole 1.6 m frame consistently.
    auto* lightEntity = new Qt3DCore::QEntity(m_root);
    auto* key = new Qt3DRender::QDirectionalLight(lightEntity);
    key->setColor(QColor(255, 246, 232));
    key->setIntensity(0.92f);
    key->setWorldDirection(QVector3D(-0.6f, -1.0f, -0.7f).normalized());
    lightEntity->addComponent(key);

    // Fill light: dimmer directional, opposite side
    auto* fillEntity = new Qt3DCore::QEntity(m_root);
    auto* fill = new Qt3DRender::QDirectionalLight(fillEntity);
    fill->setColor(QColor(180, 200, 220));
    fill->setIntensity(0.52f);
    fill->setWorldDirection(QVector3D(0.5f, -1.0f, -0.5f).normalized());
    fillEntity->addComponent(fill);

    positionCamera();
    const auto updateAspect = [this]() {
        if (m_window->width() > 0 && m_window->height() > 0) {
            const float aspect = float(m_window->width()) / m_window->height();
            auto* camera = m_window->camera();
            camera->setAspectRatio(aspect);
            // Keep at least the square view's horizontal angle in a narrow dock.
            const float halfAngle = qDegreesToRadians(kCameraFieldOfView * 0.5f);
            camera->setFieldOfView(qRadiansToDegrees(
                2.0f * std::atan(std::tan(halfAngle) / std::min(aspect, 1.0f))));
        }
    };
    connect(m_window, &QWindow::widthChanged, this, updateAspect);
    connect(m_window, &QWindow::heightChanged, this, updateAspect);
    updateAspect();

    auto* controller = new StewartCameraController(m_root);
    controller->setLinearSpeed(800.0f);
    controller->setLookSpeed(220.0f);
    controller->setCamera(m_window->camera());

    m_scene = std::make_unique<StewartScene>(m_root);
    const auto updateLabels = [this]() {
        m_scene->setCameraPosition(m_window->camera()->position(), m_window->camera()->upVector());
    };
    connect(m_window->camera(), &Qt3DRender::QCamera::positionChanged, this, updateLabels);
    connect(m_window->camera(), &Qt3DRender::QCamera::upVectorChanged, this, updateLabels);
    updateLabels();

    m_window->setRootEntity(m_root);
}

void StewartView3D::setAxesVisible(bool visible)
{
    if (m_scene) m_scene->setAxesVisible(visible);
}

void StewartView3D::setPositionVisible(bool visible)
{
    if (m_scene) m_scene->setPositionVisible(visible);
}

void StewartView3D::setAttitudeVisible(bool visible)
{
    if (m_scene) m_scene->setAttitudeVisible(visible);
}

void StewartView3D::setPoseCurrent(bool current)
{
    if (m_scene) m_scene->setPoseCurrent(current);
}

void StewartView3D::positionCamera()
{
    auto* cam = m_window->camera();
    const float radius = StewartScene::assemblyRadiusMm;
    const float height = StewartGeometry::homeHeightMm;
    cam->lens()->setPerspectiveProjection(kCameraFieldOfView, 16.0f / 9.0f, 10.0f, 9000.0f);
    cam->setPosition(QVector3D(1.55f * radius, height + radius, 2.32f * radius));
    cam->setUpVector(QVector3D(0.0f, 1.0f, 0.0f));
    cam->setViewCenter(QVector3D(0.0f, height * 0.38f, 0.0f));
}

void StewartView3D::updatePose(const Pose6& measured,
                               const QVector<double>& legLengthsMm,
                               const std::optional<Pose6>& ghost)
{
    if (m_scene) {
        m_scene->updatePose(measured, legLengthsMm, ghost);
    }
}

} // namespace stewart
