#include "CommandTrajectory.h"

#include <QtMath>
#include <algorithm>
#include <cmath>

namespace stewart {
namespace {
constexpr double kTwoPi = 6.2831853071795864769;
}

CommandTrajectory::CommandTrajectory(const StewartGeometry& geometry)
    : m_geometry(geometry)
{
    m_reference.z = StewartGeometry::homeHeightMm;
}

void CommandTrajectory::setFollow(const TargetSample& target, const Pose6& reference)
{
    if (target.cmd == 0x17) {
        if (!m_hasGyroOrigin) {
            for (int i = 0; i < 3; ++i) m_gyroOrigin[i] = target.values[i];
            m_hasGyroOrigin = true;
        }
    } else {
        m_hasGyroOrigin = false;
    }
    m_target = target;
    m_reference = reference;
    m_referenceLengths = ForwardKinematics::legLengthsFor(m_geometry, reference);
    m_sine.clear();
    m_stoppedSeconds = -1.0;
    m_hasCommand = true;
    m_clock.restart();
}

void CommandTrajectory::setSine(const QVector<float>& parameters)
{
    m_sine = parameters;
    m_target.cmd = 0x16;
    m_hasGyroOrigin = false;
    m_stoppedSeconds = -1.0;
    m_hasCommand = true;
    m_clock.restart();
}

void CommandTrajectory::stop()
{
    if (m_hasCommand && m_stoppedSeconds < 0.0) {
        m_stoppedSeconds = m_clock.isValid() ? m_clock.elapsed() / 1000.0 : 0.0;
    }
    m_hasGyroOrigin = false;
}

bool CommandTrajectory::evaluate(Frame* frame, QString* error) const
{
    const double elapsed = m_stoppedSeconds >= 0.0 ? m_stoppedSeconds
        : (m_clock.isValid() ? m_clock.elapsed() / 1000.0 : 0.0);
    return evaluateAt(elapsed, frame, error);
}

bool CommandTrajectory::evaluateAt(double elapsedSeconds, Frame* frame, QString* error) const
{
    if (!frame || !m_hasCommand) {
        if (error) *error = QString::fromUtf8("等待随动指令");
        return false;
    }
    *frame = Frame{};
    frame->pose = m_reference;
    const auto& v = m_target.values;
    switch (m_target.cmd) {
    case 0x16: {
        if (m_sine.size() != 25 || !std::isfinite(elapsedSeconds)) {
            if (error) *error = QString::fromUtf8("简谐参数无效");
            return false;
        }
        std::array<double, 6> values{};
        const double time = std::max(0.0, elapsedSeconds) + m_sine[24];
        for (int axis = 0; axis < 6; ++axis) {
            const double amplitude = m_sine[4 * axis];
            const double period = m_sine[4 * axis + 1];
            const double phase = m_sine[4 * axis + 2];
            const double offset = m_sine[4 * axis + 3];
            if (!std::isfinite(amplitude) || !std::isfinite(period)
                || !std::isfinite(phase) || !std::isfinite(offset)
                || !std::isfinite(time) || (amplitude != 0.0 && period <= 0.0)) {
                if (error) *error = QString::fromUtf8("简谐参数无效：非零幅值要求周期大于零");
                return false;
            }
            values[axis] = amplitude == 0.0 ? offset
                : amplitude * std::sin(kTwoPi * time / period + qDegreesToRadians(phase)) + offset;
        }
        frame->pose.z = StewartGeometry::homeHeightMm + values[0];
        frame->pose.roll = qDegreesToRadians(values[1]);
        frame->pose.pitch = qDegreesToRadians(values[2]);
        frame->pose.yaw = qDegreesToRadians(values[3]);
        frame->pose.x = values[4];
        frame->pose.y = values[5];
        frame->hasPose = true;
        frame->description = QString::fromUtf8("简谐指令轨迹（周期秒，相位度）");
        break;
    }
    case 0x17:
    case 0x18: {
        const double z = v[0] - (m_target.cmd == 0x17 ? m_gyroOrigin[0] : 0.0);
        const double a = v[1] - (m_target.cmd == 0x17 ? m_gyroOrigin[1] : 0.0);
        const double b = v[2] - (m_target.cmd == 0x17 ? m_gyroOrigin[2] : 0.0);
        frame->pose.z = StewartGeometry::homeHeightMm + z;
        frame->pose.roll = qDegreesToRadians(a);
        frame->pose.pitch = qDegreesToRadians(b);
        frame->hasPose = true;
        frame->description = m_target.cmd == 0x17
            ? QString::fromUtf8("陀螺仪随动（首帧相对）")
            : QString::fromUtf8("三轴姿态随动");
        break;
    }
    case 0x19: {
        frame->lengths = m_referenceLengths;
        const auto home = m_geometry.homeLegLengths();
        for (int i = 0; i < 3; ++i) frame->lengths[i] = home[i] + v[i];
        frame->description = QString::fromUtf8("三轴电缸随动（L4-L6 保持切换前长度）");
        break;
    }
    case 0x20:
        frame->pose.x = v[4]; frame->pose.y = v[5];
        frame->pose.z = StewartGeometry::homeHeightMm + v[0];
        frame->pose.roll = qDegreesToRadians(double(v[1]));
        frame->pose.pitch = qDegreesToRadians(double(v[2]));
        frame->pose.yaw = qDegreesToRadians(double(v[3]));
        frame->hasPose = true;
        frame->description = QString::fromUtf8("六轴位姿随动");
        break;
    case 0x21:
        frame->lengths = m_geometry.homeLegLengths();
        for (int i = 0; i < 6; ++i) frame->lengths[i] += v[i];
        frame->description = QString::fromUtf8("六轴电缸随动");
        break;
    default:
        if (error) *error = QString::fromUtf8("暂不支持的指令");
        return false;
    }
    if (frame->hasPose) {
        frame->lengths = ForwardKinematics::legLengthsFor(m_geometry, frame->pose);
    }
    if (m_stoppedSeconds >= 0.0) frame->description += QString::fromUtf8(" · 已停止");
    return true;
}
}
