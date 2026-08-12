#pragma once

#include "data/TargetState.h"
#include "kinematics/ForwardKinematics.h"

#include <QElapsedTimer>
#include <QVector>
#include <QWidget>

#include "TimeSeriesChart.h"

QT_BEGIN_NAMESPACE
class QTabWidget;
QT_END_NAMESPACE

namespace stewart {

// Hosts four rolling charts (legs, torques, pose, target-vs-measured) inside a
// nested QTabWidget. Routes new feedback frames into the right chart and pauses
// updates on charts whose tab isn't visible — at 50 Hz × 4 charts × ~12 series
// this is the difference between buttery and stuttery on modest hardware.
class ChartPanel : public QWidget {
    Q_OBJECT
public:
    explicit ChartPanel(QWidget* parent = nullptr);

    void appendLegs(qint64 tMs, const QVector<double>& legsMm);
    void appendTorques(qint64 tMs, const QVector<qint32>& torques);
    void appendPose(qint64 tMs, const Pose6& pose);
    void appendTargetVsMeasured(qint64 tMs,
                                const TargetSample& target,
                                const Pose6& measured,
                                const QVector<double>& legsMm);

    void setWindowMode(TimeSeriesChart::WindowMode m, int n, double seconds);
    void clearAll();

    qint64 elapsedMs() const { return m_clock.elapsed(); }

private:
    void rewireLiveness(int currentIndex);

    QTabWidget*       m_tabs = nullptr;
    TimeSeriesChart*  m_legs = nullptr;
    TimeSeriesChart*  m_torques = nullptr;
    TimeSeriesChart*  m_pose = nullptr;
    TimeSeriesChart*  m_target = nullptr;
    QElapsedTimer     m_clock;
    quint8            m_lastTargetCmd = 0;
};

} // namespace stewart
