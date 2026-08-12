#pragma once

#include <QString>
#include <QVector>
#include <QVector3D>

#include <array>

namespace stewart {

// Stewart 6-2-1 platform geometry parameters.
// World frame: Z up, origin at the center of the lower (base) plate.
// All lengths in millimetres, all angles in degrees on the user-facing API.
struct StewartGeometry {
    double lowerRadiusMm    = 300.0;
    double upperRadiusMm    = 200.0;
    double lowerPhaseDeg    = 15.0;
    double upperPhaseDeg    = 15.0;
    double upperRotationDeg = 30.0;
    double homeHeightMm     = 400.0;
    double legMinMm         = 250.0;
    double legMaxMm         = 550.0;

    // Lower-plate joints in world coordinates (Z up, plate at z=0).
    std::array<QVector3D, 6> baseJoints() const;

    // Upper-plate joints in platform-local coordinates (plate at local z=0).
    // Apply the platform pose (R, t) to map into the world frame.
    std::array<QVector3D, 6> platformJoints() const;

    // Leg lengths when the platform sits at the home pose (0,0,h0,0,0,0).
    // Used both for FK seeding and the startup self-test.
    QVector<double> homeLegLengths() const;

    bool validate(QString* error = nullptr) const;
};

} // namespace stewart
