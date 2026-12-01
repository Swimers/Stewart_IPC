#include "viz3d/realtime/CommandTrajectory.h"

#include <QCoreApplication>
#include <QtMath>
#include <cmath>
#include <cstdio>

using namespace stewart;

static bool near(double a, double b) { return std::abs(a - b) < 1e-5; }

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    StewartGeometry geometry;
    CommandTrajectory trajectory(geometry);
    CommandTrajectory::Frame frame;
    QString error;
    QVector<float> sine(25, 0.0f);
    for (int axis = 0; axis < 6; ++axis) sine[axis * 4 + 1] = 4.0f;
    sine[0] = 10; sine[3] = 2;
    sine[4] = 5; sine[6] = 90;
    sine[16] = 20; sine[20] = 20; sine[22] = 90;
    trajectory.setSine(sine);
    if (!trajectory.evaluateAt(0, &frame, &error)
        || !near(frame.pose.z, 697) || !near(qRadiansToDegrees(frame.pose.roll), 5)
        || !near(frame.pose.x, 0) || !near(frame.pose.y, 20)) return 1;
    if (!trajectory.evaluateAt(1, &frame, &error)
        || !near(frame.pose.z, 707) || !near(frame.pose.x, 20)
        || !near(frame.pose.y, 0)) return 2;
    sine[24] = 1;
    trajectory.setSine(sine);
    if (!trajectory.evaluateAt(0, &frame, &error)
        || !near(frame.pose.z, 707) || !near(frame.pose.x, 20)) return 11;
    sine[24] = 0;
    sine[1] = 0;
    trajectory.setSine(sine);
    if (trajectory.evaluateAt(0, &frame, &error)) return 3;
    sine[0] = 0;
    trajectory.setSine(sine);
    if (!trajectory.evaluateAt(0, &frame, &error) || !near(frame.pose.z, 697)) return 4;

    TargetSample target;
    Pose6 reference;
    reference.x = 12; reference.y = 13; reference.z = 695; reference.yaw = 0.2;
    target.cmd = 0x18;
    target.values = {3, 4, 5, 0, 0, 0};
    trajectory.setFollow(target, reference);
    if (!trajectory.evaluateAt(0, &frame, &error) || !near(frame.pose.z, 698)
        || !near(frame.pose.x, 12) || !near(qRadiansToDegrees(frame.pose.roll), 4)
        || !near(frame.pose.yaw, 0.2)) return 5;
    target.cmd = 0x17;
    trajectory.setFollow(target, reference);
    if (!trajectory.evaluateAt(0, &frame, &error) || !near(frame.pose.z, 695)
        || !near(frame.pose.roll, 0) || !near(frame.pose.pitch, 0)) return 6;
    target.values = {5, 7, 9, 0, 0, 0};
    trajectory.setFollow(target, reference);
    if (!trajectory.evaluateAt(0, &frame, &error) || !near(frame.pose.z, 697)
        || !near(qRadiansToDegrees(frame.pose.roll), 3)
        || !near(qRadiansToDegrees(frame.pose.pitch), 4)) return 7;
    target.cmd = 0x19;
    trajectory.setFollow(target, reference);
    if (!trajectory.evaluateAt(0, &frame, &error) || frame.hasPose
        || !near(frame.lengths[0], geometry.homeLegLengths()[0] + 5)
        || !near(frame.lengths[3], ForwardKinematics::legLengthsFor(geometry, reference)[3])) return 8;
    target.cmd = 0x20;
    target.values = {2, 3, 4, 5, 6, 7};
    trajectory.setFollow(target, reference);
    if (!trajectory.evaluateAt(0, &frame, &error) || !frame.hasPose
        || !near(frame.pose.x, 6) || !near(frame.pose.y, 7)
        || !near(frame.pose.z, 697)) return 9;
    target.cmd = 0x21;
    trajectory.setFollow(target, reference);
    if (!trajectory.evaluateAt(0, &frame, &error) || frame.hasPose
        || !near(frame.lengths[5], geometry.homeLegLengths()[5] + 7)) return 10;
    sine[0] = 10; sine[1] = 4;
    trajectory.setSine(sine);
    trajectory.stop();
    CommandTrajectory::Frame stoppedFirst, stoppedSecond;
    if (!trajectory.evaluate(&stoppedFirst, &error)
        || !trajectory.evaluate(&stoppedSecond, &error)
        || !near(stoppedFirst.pose.z, stoppedSecond.pose.z)) return 12;
    std::puts("Command trajectory tests passed");
    return 0;
}
