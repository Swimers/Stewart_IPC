#pragma once

#include "geometry/StewartGeometry.h"
#include "kinematics/ForwardKinematics.h"

#include <QVector>
#include <QWidget>

#include <memory>
#include <optional>

namespace Qt3DCore {
class QEntity;
}
namespace Qt3DExtras {
class Qt3DWindow;
class QOrbitCameraController;
}

namespace stewart {

class StewartScene;

// QWidget that hosts a Qt3D scene rendering one Stewart platform.
// Uses QWidget::createWindowContainer; per Qt3D conventions, the container is
// a native window — DO NOT overlay other QWidgets on top of it. Keep it in its
// own tab/page with no widgets stacked over the scene area.
class StewartView3D : public QWidget {
    Q_OBJECT
public:
    explicit StewartView3D(QWidget* parent = nullptr);
    ~StewartView3D() override;

    void setPlatformGeometry(const StewartGeometry& g);
    void updatePose(const Pose6& measured,
                    const QVector<double>& legLengthsMm,
                    const std::optional<Pose6>& ghost);

private:
    void buildScene();
    void positionCamera();

    Qt3DExtras::Qt3DWindow*             m_window = nullptr;
    QWidget*                            m_container = nullptr;
    Qt3DCore::QEntity*                  m_root = nullptr;
    Qt3DExtras::QOrbitCameraController* m_camController = nullptr;
    std::unique_ptr<StewartScene>       m_scene;
    StewartGeometry                     m_geom{};
};

} // namespace stewart
