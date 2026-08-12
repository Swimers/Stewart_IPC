#pragma once

#include "geometry/StewartGeometry.h"

#include <QVector>

namespace stewart {

struct Pose6 {
    double x = 0.0;        // mm
    double y = 0.0;
    double z = 0.0;
    double roll = 0.0;     // rad (about world X)
    double pitch = 0.0;    // rad (about world Y)
    double yaw = 0.0;      // rad (about world Z)

    bool   converged = false;
    int    iterations = 0;
    double residualMm = 0.0;
};

// Forward kinematics solver: given six measured leg lengths, find the platform
// pose (x, y, z, roll, pitch, yaw). Uses Newton-Raphson with Levenberg-Marquardt
// damping and a numerical (central-difference) Jacobian. Each call seeds the
// search with the previous solved pose so steady-state motion converges in a
// handful of iterations.
//
// Rotation convention: world-frame ZYX Tait-Bryan. The platform body frame is
// transformed by R = Rz(yaw) * Ry(pitch) * Rx(roll), then translated by (x,y,z).
//
// Coordinate frame: Z up. The geometry module produces all anchor points in
// this frame.
class ForwardKinematics {
public:
    explicit ForwardKinematics(const StewartGeometry& g);

    void setGeometry(const StewartGeometry& g);     // resets seed
    void resetSeed();                               // back to home pose
    void setSeed(const Pose6& seed);

    Pose6 solve(const QVector<double>& legLengthsMm);

    void setMaxIterations(int n)        { m_maxIters = n; }
    void setResidualTolMm(double t)     { m_tolMm = t; }
    void setInitialLambda(double lambda){ m_lambda0 = lambda; }

    const StewartGeometry& geometry() const { return m_geom; }

    // Inverse kinematics helper. Given a target pose, returns the six leg
    // lengths it would require. Used by the FK self-test and by TargetState
    // when the user issues a "follow electric-cylinder" command.
    static QVector<double> legLengthsFor(const StewartGeometry& g,
                                         const Pose6& pose);

private:
    void evaluateResiduals(const double q[6],
                           const QVector<double>& meas,
                           double r[6]) const;
    double residualNorm(const double r[6]) const;
    void numericJacobian(const double q[6],
                         const QVector<double>& meas,
                         double J[6][6]) const;
    // Solves (A + lambda*I) x = b in place. A is 6x6 symmetric positive-definite.
    // Uses Gauss elimination with partial pivoting. Returns false on singular.
    static bool solveDamped(double A[6][6], const double b[6],
                            double lambda, double xOut[6]);

    StewartGeometry m_geom;
    Pose6  m_seed;
    bool   m_hasSeed   = false;
    int    m_maxIters  = 20;
    double m_tolMm     = 0.05;
    double m_lambda0   = 1.0e-3;
    double m_maxStepPosMm = 10.0;
    double m_maxStepRotRad = 5.0 * 3.14159265358979323846 / 180.0;
};

} // namespace stewart
