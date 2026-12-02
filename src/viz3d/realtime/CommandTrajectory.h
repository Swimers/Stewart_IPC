#pragma once

#include "data/TargetState.h"
#include "kinematics/ForwardKinematics.h"

#include <QElapsedTimer>
#include <QString>
#include <QVector>

#include <array>

namespace stewart {

// Converts successfully sent follow commands to model-space poses or
// absolute pin-to-pin lengths. Motion time is measured from packet transmission.
class CommandTrajectory {
public:
    struct Frame {
        Pose6 pose;
        QVector<double> lengths;
        bool hasPose = false;
        QString description;
    };

    explicit CommandTrajectory(const StewartGeometry& geometry);
    void setFollow(const TargetSample& target, const Pose6& reference);
    void setSine(const QVector<float>& parameters);
    void stop();
    bool evaluate(Frame* frame, QString* error) const;
    bool evaluateAt(double elapsedSeconds, Frame* frame, QString* error) const;

private:
    StewartGeometry m_geometry;
    TargetSample m_target;
    QVector<float> m_sine;
    Pose6 m_reference;
    QVector<double> m_referenceLengths;
    std::array<double, 3> m_gyroOrigin{};
    bool m_hasGyroOrigin = false;
    bool m_hasCommand = false;
    QElapsedTimer m_clock;
    double m_stoppedSeconds = -1.0;
};
}
