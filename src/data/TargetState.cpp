#include "TargetState.h"

#include <QDateTime>
#include <QtMath>

namespace stewart {
namespace {

constexpr double kDeg2Rad = M_PI / 180.0;

}

TargetState::TargetState(QObject* parent)
    : QObject(parent)
    , m_ghostFk(StewartGeometry{})
{
}

void TargetState::captureFollow3(quint8 cmd, float v1, float v2, float v3, quint8 speed)
{
    m_latest.kind = TargetKind::Follow3;
    m_latest.cmd = cmd;
    m_latest.values = {v1, v2, v3, 0.0f, 0.0f, 0.0f};
    m_latest.speedLevel = speed;
    m_latest.capturedMs = QDateTime::currentMSecsSinceEpoch();
    emit targetUpdated(m_latest);
}

void TargetState::captureFollow6(quint8 cmd, const QVector<float>& v6, quint8 speed)
{
    m_latest.kind = TargetKind::Follow6;
    m_latest.cmd = cmd;
    for (int i = 0; i < 6; ++i) {
        m_latest.values[i] = i < v6.size() ? v6[i] : 0.0f;
    }
    m_latest.speedLevel = speed;
    m_latest.capturedMs = QDateTime::currentMSecsSinceEpoch();
    emit targetUpdated(m_latest);
}

void TargetState::clear()
{
    m_latest = TargetSample{};
}

std::optional<Pose6> TargetState::toTargetPose(const StewartGeometry& g,
                                                const Pose6& currentMeasured) const
{
    switch (m_latest.cmd) {
    case 0x20: {
        // Protocol order is Z, A/Roll, B/Pitch, C/Yaw, X, Y.
        Pose6 p;
        p.x = static_cast<double>(m_latest.values[4]);
        p.y = static_cast<double>(m_latest.values[5]);
        p.z = static_cast<double>(m_latest.values[0]);
        p.roll  = static_cast<double>(m_latest.values[1]) * kDeg2Rad;
        p.pitch = static_cast<double>(m_latest.values[2]) * kDeg2Rad;
        p.yaw   = static_cast<double>(m_latest.values[3]) * kDeg2Rad;
        p.converged = true;
        return p;
    }
    case 0x18: {
        // Three-axis attitude follow: roll, pitch, yaw (deg). Position inherits.
        Pose6 p = currentMeasured;
        p.roll  = static_cast<double>(m_latest.values[0]) * kDeg2Rad;
        p.pitch = static_cast<double>(m_latest.values[1]) * kDeg2Rad;
        p.yaw   = static_cast<double>(m_latest.values[2]) * kDeg2Rad;
        p.converged = true;
        return p;
    }
    case 0x21: {
        // Six-axis electric-cylinder follow: target leg lengths in mm.
        QVector<double> targetLegs;
        targetLegs.reserve(6);
        for (int i = 0; i < 6; ++i) {
            targetLegs.append(static_cast<double>(m_latest.values[i]));
        }
        // Re-seed ghost solver to the current measured pose so it tracks the
        // same basin as the live FK rather than its own stale history.
        m_ghostGeom = g;
        m_ghostFk.setGeometry(g);
        m_ghostFk.setSeed(currentMeasured);
        const Pose6 solved = m_ghostFk.solve(targetLegs);
        if (!solved.converged) {
            return std::nullopt;
        }
        return solved;
    }
    case 0x17:
    case 0x19:
    default:
        return std::nullopt;
    }
}

} // namespace stewart
