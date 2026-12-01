#pragma once

#include <QString>
#include <QVector>

#include <array>

namespace stewart {

// Lower Stewart assembly. The origin is in the fixed hinge-center plane.
// All lengths in millimetres, all angles in degrees on the user-facing API.
struct StewartGeometry {
    using Joint = std::array<double, 3>;
    using JointArray = std::array<Joint, 6>;

    static constexpr double lowerRadiusMm = 750.0;
    static constexpr double upperRadiusMm = 500.0;
    static constexpr double homeHeightMm = 695.0;
    // Visual stroke reference: 300 mm centered on the nominal hinge distance.
    // The data sheet does not give a retracted pin-to-pin length.
    static constexpr double legMinMm = 703.103;
    static constexpr double legMaxMm = 1003.103;

    StewartGeometry();
    StewartGeometry(const JointArray& base, const JointArray& platform);

    // The ith leg connects b[i] to p[i], with both arrays in sheet order.
    const JointArray& baseJoints() const;

    // Upper hinges in the moving platform's local frame.
    // Apply the platform pose (R, t) to map into the world frame.
    const JointArray& platformJoints() const;

    // Leg lengths when the platform sits at the home pose (0,0,h0,0,0,0).
    // Used both for FK seeding and the startup self-test.
    QVector<double> homeLegLengths() const;

    bool validate(QString* error = nullptr) const;

private:
    JointArray m_base;
    JointArray m_platform;
};

} // namespace stewart
