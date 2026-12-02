#pragma once

#include "data/TargetState.h"
#include "kinematics/ForwardKinematics.h"
#include "CommandTrajectory.h"

#include <QElapsedTimer>
#include <QTimer>
#include <QWidget>

class QComboBox;
class QCheckBox;
class QLabel;
class QTableWidget;

namespace stewart {
class StewartView3D;

class RealtimePanel : public QWidget {
    Q_OBJECT
public:
    explicit RealtimePanel(QWidget* parent = nullptr);
    void setView(StewartView3D* view);
    void setSampleEnabled(bool enabled);
    void setSample(const QVector<double>& absoluteLengths, const Pose6& pose);
    void clearSample();
    void setTarget(const TargetSample& target);
    void setSineCommand(const QVector<float>& parameters);
    void stopCommand();
    QVector<double> commandLengths() const;

private:
    void refresh();
    bool acceptable(const Pose6& pose, const QVector<double>& lengths, QString* reason) const;
    void showStatus(const QString& status);

    StewartView3D* m_view = nullptr;
    StewartGeometry m_geometry;
    ForwardKinematics m_solver;
    CommandTrajectory m_command;
    QTimer m_timer;
    int m_framePhase = 0;
    QElapsedTimer m_sampleAge;
    bool m_sampleEnabled = false;
    QVector<double> m_sample;
    Pose6 m_samplePose;
    Pose6 m_lastValidPose;
    QComboBox* m_source = nullptr;
    QComboBox* m_mode = nullptr;
    QCheckBox* m_showAxes = nullptr;
    QCheckBox* m_showPosition = nullptr;
    QCheckBox* m_showAttitude = nullptr;
    QLabel* m_status = nullptr;
    QTableWidget* m_values = nullptr;
};
}
