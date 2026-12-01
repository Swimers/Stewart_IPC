#include "StewartGeometry.h"

#include <cmath>

namespace stewart {
namespace {

// 下平台参数.xlsx, Sheet1!B3:G4 (matches the first-floor configuration).
constexpr StewartGeometry::JointArray kBaseJoints{{
    {-593.719659, 458.254259, 0}, {593.719659, 458.254259, 0},
    {693.719659, 285.049178, 0}, {100, -743.303437, 0},
    {-100, -743.303437, 0}, {-693.719659, 285.049178, 0},
}};

// 副本万里学院平台参数配置表.xlsx, Sheet1!C6:H7.
constexpr StewartGeometry::JointArray kPlatformJoints{{
    {-100, 489.897949, 0}, {100, 489.897949, 0},
    {474.264069, -158.346434, 0}, {374.264069, -331.551515, 0},
    {-374.264069, -331.551515, 0}, {-474.264069, -158.346434, 0},
}};

} // namespace

StewartGeometry::StewartGeometry()
    : StewartGeometry(kBaseJoints, kPlatformJoints)
{
}

StewartGeometry::StewartGeometry(const JointArray& base, const JointArray& platform)
    : m_base(base), m_platform(platform)
{
}

const StewartGeometry::JointArray& StewartGeometry::baseJoints() const
{
    return m_base;
}

const StewartGeometry::JointArray& StewartGeometry::platformJoints() const
{
    return m_platform;
}

QVector<double> StewartGeometry::homeLegLengths() const
{
    const auto& base = baseJoints();
    const auto& platform = platformJoints();

    QVector<double> lengths;
    lengths.reserve(6);
    for (int i = 0; i < 6; ++i) {
        const double dx = platform[i][0] - base[i][0];
        const double dy = platform[i][1] - base[i][1];
        const double dz = homeHeightMm + platform[i][2] - base[i][2];
        lengths.append(std::sqrt(dx * dx + dy * dy + dz * dz));
    }
    return lengths;
}

bool StewartGeometry::validate(QString* error) const
{
    const auto lengths = homeLegLengths();
    for (int leg = 0; leg < lengths.size(); ++leg) {
        if (!std::isfinite(lengths[leg]) || lengths[leg] <= 0.0) {
            if (error) {
                *error = QString::fromUtf8("第 %1 腿的零位铰点间距无效").arg(leg + 1);
            }
            return false;
        }
    }

    return true;
}

} // namespace stewart
