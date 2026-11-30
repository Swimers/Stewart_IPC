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

const StewartGeometry::JointArray& StewartGeometry::baseJoints() const
{
    return kBaseJoints;
}

const StewartGeometry::JointArray& StewartGeometry::platformJoints() const
{
    return kPlatformJoints;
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
        lengths.append(std::sqrt(dx * dx + dy * dy + homeHeightMm * homeHeightMm));
    }
    return lengths;
}

bool StewartGeometry::validate(QString* error) const
{
    auto fail = [&](const QString& msg) {
        if (error != nullptr) {
            *error = msg;
        }
        return false;
    };

    if (lowerRadiusMm <= 0.0) {
        return fail("\u4E0B\u5E73\u53F0\u94F0\u70B9\u5706\u534A\u5F84\u5FC5\u987B\u5927\u4E8E 0");
    }
    if (upperRadiusMm <= 0.0) {
        return fail("\u4E0A\u5E73\u53F0\u94F0\u70B9\u5706\u534A\u5F84\u5FC5\u987B\u5927\u4E8E 0");
    }
    if (homeHeightMm <= 0.0) {
        return fail("\u521D\u59CB\u9AD8\u5EA6\u5FC5\u987B\u5927\u4E8E 0");
    }
    if (legMinMm <= 0.0 || legMaxMm <= legMinMm) {
        return fail("\u817F\u957F\u8303\u56F4\u975E\u6CD5\uFF08\u8981\u6C42 0 < legMin < legMax\uFF09");
    }

    const auto homeLengths = homeLegLengths();
    for (double l : homeLengths) {
        if (l < legMinMm || l > legMaxMm) {
            return fail(QString::fromUtf8("\xE5\x88\x9D\xE5\xA7\x8B\xE5\xA7\xBF\xE6\x80\x81\xE4\xB8\x8B\xE8\x85\xBF\xE9\x95\xBF %1 mm \xE8\xB6\x8A\xE7\x95\x8C [%2, %3]")
                            .arg(l, 0, 'f', 2)
                            .arg(legMinMm)
                            .arg(legMaxMm));
        }
    }

    return true;
}

} // namespace stewart
