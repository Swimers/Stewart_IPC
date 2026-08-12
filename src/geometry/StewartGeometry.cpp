#include "StewartGeometry.h"

#include <QtMath>

#include <cmath>

namespace stewart {
namespace {

constexpr double kDeg2Rad = M_PI / 180.0;

// Index pairing for the classic 6-2-1 Stewart layout.
// baseJoints[i] is the lower attachment of leg i, platformJoints[i] is its
// upper attachment in the platform-local frame. Consecutive legs alternate
// between the +phase and -phase side of each 120°-spaced pivot, and the upper
// plate is rotated by upperRotationDeg so each pair of upper joints sits
// between two adjacent lower pivots.
//
// Hub k = 0..2 sits at 120°·k. Within each hub the two adjacent joints land at
//   pivot + phase   (offset 0)
//   pivot - phase   (offset 1, taken from the next hub on the upper plate)
// This produces a layout that is uniform under 60° relabelling — every leg has
// the same home length, which the self-test relies on.
double legAngleDeg(int legIndex, double phaseDeg, double rotationDeg)
{
    const int hub = (legIndex + 1) / 2;          // 0,0,1,1,2,2 for i=0..5 after shift
    const bool plusSide = (legIndex % 2) == 1;   // alternating
    const double sign = plusSide ? +1.0 : -1.0;
    return 120.0 * hub + sign * phaseDeg + rotationDeg;
}

} // namespace

std::array<QVector3D, 6> StewartGeometry::baseJoints() const
{
    std::array<QVector3D, 6> joints{};
    for (int i = 0; i < 6; ++i) {
        const double rad = legAngleDeg(i, lowerPhaseDeg, 0.0) * kDeg2Rad;
        joints[i] = QVector3D(
            static_cast<float>(lowerRadiusMm * std::cos(rad)),
            static_cast<float>(lowerRadiusMm * std::sin(rad)),
            0.0f);
    }
    return joints;
}

std::array<QVector3D, 6> StewartGeometry::platformJoints() const
{
    std::array<QVector3D, 6> joints{};
    for (int i = 0; i < 6; ++i) {
        const double rad = legAngleDeg(i, upperPhaseDeg, upperRotationDeg) * kDeg2Rad;
        joints[i] = QVector3D(
            static_cast<float>(upperRadiusMm * std::cos(rad)),
            static_cast<float>(upperRadiusMm * std::sin(rad)),
            0.0f);
    }
    return joints;
}

QVector<double> StewartGeometry::homeLegLengths() const
{
    const auto base = baseJoints();
    const auto platform = platformJoints();
    const QVector3D home(0.0f, 0.0f, static_cast<float>(homeHeightMm));

    QVector<double> lengths;
    lengths.reserve(6);
    for (int i = 0; i < 6; ++i) {
        const QVector3D top = platform[i] + home;
        lengths.append(static_cast<double>((top - base[i]).length()));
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
    if (lowerPhaseDeg < 0.0 || lowerPhaseDeg >= 60.0) {
        return fail("\u4E0B\u5E73\u53F0\u76F8\u4F4D\u89D2\u5E94\u5728 [0, 60) \u5EA6\u4E4B\u95F4");
    }
    if (upperPhaseDeg < 0.0 || upperPhaseDeg >= 60.0) {
        return fail("\u4E0A\u5E73\u53F0\u76F8\u4F4D\u89D2\u5E94\u5728 [0, 60) \u5EA6\u4E4B\u95F4");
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
