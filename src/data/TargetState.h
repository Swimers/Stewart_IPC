#pragma once

#include "geometry/StewartGeometry.h"
#include "kinematics/ForwardKinematics.h"

#include <QObject>
#include <QVector>

#include <array>
#include <optional>

namespace stewart {

enum class TargetKind {
    None,
    Follow3,
    Follow6,
};

struct TargetSample {
    TargetKind kind = TargetKind::None;
    quint8 cmd = 0;
    std::array<float, 6> values{};
    quint8 speedLevel = 0;
    qint64 capturedMs = 0;
};

// Captures the most recently issued follow command so the chart panel and the
// 3D ghost overlay can show what the operator asked for. Kept outside the
// protocol layer because RwProtocol::buildFollowN is a pure packet builder;
// the call site in MainWindow notifies this object right after building.
class TargetState : public QObject {
    Q_OBJECT
public:
    explicit TargetState(QObject* parent = nullptr);

    void captureFollow3(quint8 cmd, float v1, float v2, float v3, quint8 speed);
    void captureFollow6(quint8 cmd, const QVector<float>& v6, quint8 speed);
    void clear();

    TargetSample latest() const { return m_latest; }

    // Maps the captured target onto a 6-DOF pose suitable for the ghost overlay.
    //   0x20  : protocol values = (z, roll, pitch, yaw, x, y) in mm / deg.
    //   0x18  : values = (roll, pitch, yaw) in deg; xyz inherits currentMeasured.
    //   0x21  : values = 6 leg-length targets in mm; solved via an internal FK
    //           instance (separate seed from the live FK to avoid contention).
    //   other / None : std::nullopt.
    std::optional<Pose6> toTargetPose(const StewartGeometry& g,
                                       const Pose6& currentMeasured) const;

signals:
    void targetUpdated(const TargetSample& sample);

private:
    TargetSample m_latest;
    mutable ForwardKinematics m_ghostFk;  // seeded independently from the main FK
    mutable StewartGeometry   m_ghostGeom;
};

} // namespace stewart
