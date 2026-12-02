#include "TargetState.h"

#include <QDateTime>
#include <QtMath>

namespace stewart {
TargetState::TargetState(QObject* parent)
    : QObject(parent)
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

} // namespace stewart
