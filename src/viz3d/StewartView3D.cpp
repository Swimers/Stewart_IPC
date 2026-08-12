#include "StewartView3D.h"
#include "StewartScene.h"

#include <Qt3DCore/QEntity>
#include <Qt3DCore/QTransform>
#include <Qt3DExtras/QFirstPersonCameraController>
#include <Qt3DExtras/QForwardRenderer>
#include <Qt3DExtras/QOrbitCameraController>
#include <Qt3DExtras/Qt3DWindow>
#include <Qt3DExtras/QPlaneMesh>
#include <Qt3DExtras/QPhongMaterial>
#include <Qt3DRender/QCamera>
#include <Qt3DRender/QCameraLens>
#include <Qt3DRender/QDirectionalLight>
#include <Qt3DRender/QPointLight>

#include <QColor>
#include <QVBoxLayout>

namespace stewart {

StewartView3D::StewartView3D(QWidget* parent)
    : QWidget(parent)
{
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    m_window = new Qt3DExtras::Qt3DWindow();
    m_window->defaultFrameGraph()->setClearColor(QColor(28, 30, 36));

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
    groundMesh->setWidth(2000.0f);
    groundMesh->setHeight(2000.0f);
    auto* groundXform = new Qt3DCore::QTransform(ground);
    groundXform->setTranslation(QVector3D(0.0f, -8.0f, 0.0f));
    auto* groundMat = new Qt3DExtras::QPhongMaterial(ground);
    groundMat->setDiffuse(QColor(45, 47, 55));
    groundMat->setAmbient(QColor(20, 20, 25));
    groundMat->setShininess(5.0f);
    ground->addComponent(groundMesh);
    ground->addComponent(groundXform);
    ground->addComponent(groundMat);

    // Point light above + slightly off-center for shading depth
    auto* lightEntity = new Qt3DCore::QEntity(m_root);
    auto* pointLight = new Qt3DRender::QPointLight(lightEntity);
    pointLight->setColor(QColor(255, 250, 245));
    pointLight->setIntensity(1.0f);
    auto* lightXform = new Qt3DCore::QTransform(lightEntity);
    lightXform->setTranslation(QVector3D(400.0f, 900.0f, 400.0f));
    lightEntity->addComponent(pointLight);
    lightEntity->addComponent(lightXform);

    // Fill light: dimmer directional, opposite side
    auto* fillEntity = new Qt3DCore::QEntity(m_root);
    auto* fill = new Qt3DRender::QDirectionalLight(fillEntity);
    fill->setColor(QColor(180, 200, 220));
    fill->setIntensity(0.35f);
    fill->setWorldDirection(QVector3D(0.5f, -1.0f, -0.5f).normalized());
    fillEntity->addComponent(fill);

    positionCamera();

    m_camController = new Qt3DExtras::QOrbitCameraController(m_root);
    m_camController->setLinearSpeed(800.0f);
    m_camController->setLookSpeed(220.0f);
    m_camController->setCamera(m_window->camera());

    m_scene = std::make_unique<StewartScene>(m_root);
    m_scene->setGeometry(m_geom);

    m_window->setRootEntity(m_root);
}

void StewartView3D::positionCamera()
{
    auto* cam = m_window->camera();
    const float R = static_cast<float>(m_geom.lowerRadiusMm);
    const float H = static_cast<float>(m_geom.homeHeightMm);
    cam->lens()->setPerspectiveProjection(45.0f,
                                           16.0f / 9.0f,
                                           10.0f,
                                           6000.0f);
    cam->setPosition(QVector3D(0.0f, H + 0.4f * R, 2.6f * R));
    cam->setUpVector(QVector3D(0.0f, 1.0f, 0.0f));
    cam->setViewCenter(QVector3D(0.0f, H * 0.5f, 0.0f));
}

void StewartView3D::setPlatformGeometry(const StewartGeometry& g)
{
    m_geom = g;
    if (m_scene) {
        m_scene->setGeometry(g);
    }
    positionCamera();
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
