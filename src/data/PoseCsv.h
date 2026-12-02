#pragma once

#include "kinematics/ForwardKinematics.h"
#include <QDateTime>
#include <QStringList>
#include <QtMath>

inline QByteArray poseCsvRow(const QDateTime& timestamp, const stewart::Pose6& pose)
{
    const auto number = [](double value) { return QString::number(value, 'f', 6); };
    QStringList cells{timestamp.toString(Qt::ISODateWithMs)};
    if (pose.converged) {
        cells << number(pose.x) << number(pose.y) << number(pose.z)
              << number(pose.z - stewart::StewartGeometry::homeHeightMm)
              << number(qRadiansToDegrees(pose.roll)) << number(qRadiansToDegrees(pose.pitch))
              << number(qRadiansToDegrees(pose.yaw));
    } else {
        for (int i = 0; i < 7; ++i) cells.append(QString());
    }
    cells << (pose.converged ? "1" : "0") << QString::number(pose.iterations) << number(pose.residualMm);
    return (cells.join(QLatin1Char(',')) + QLatin1Char('\n')).toUtf8();
}
