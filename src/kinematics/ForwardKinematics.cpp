#include "ForwardKinematics.h"

#include <QtMath>

#include <algorithm>
#include <cmath>

namespace stewart {
namespace {

constexpr double kRotStepRad = 1.0e-5;
constexpr double kPosStepMm  = 1.0e-4;

// Build the 3x3 ZYX rotation matrix as a flat row-major array.
void rotZYX(double roll, double pitch, double yaw, double R[9])
{
    const double cr = std::cos(roll),  sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw),   sy = std::sin(yaw);

    R[0] = cy * cp;
    R[1] = cy * sp * sr - sy * cr;
    R[2] = cy * sp * cr + sy * sr;
    R[3] = sy * cp;
    R[4] = sy * sp * sr + cy * cr;
    R[5] = sy * sp * cr - cy * sr;
    R[6] = -sp;
    R[7] = cp * sr;
    R[8] = cp * cr;
}

double legLengthFromPose(const StewartGeometry& g, int i, const double q[6], const double R[9])
{
    const auto& base = g.baseJoints()[i];
    const auto& platform = g.platformJoints()[i];
    const double px = platform[0];
    const double py = platform[1];
    const double pz = platform[2];

    const double topX = R[0] * px + R[1] * py + R[2] * pz + q[0];
    const double topY = R[3] * px + R[4] * py + R[5] * pz + q[1];
    const double topZ = R[6] * px + R[7] * py + R[8] * pz + q[2];

    const double dx = topX - base[0];
    const double dy = topY - base[1];
    const double dz = topZ - base[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

} // namespace

ForwardKinematics::ForwardKinematics(const StewartGeometry& g)
    : m_geom(g)
{
    resetSeed();
}

void ForwardKinematics::setGeometry(const StewartGeometry& g)
{
    m_geom = g;
    resetSeed();
}

void ForwardKinematics::resetSeed()
{
    m_seed = Pose6{};
    m_seed.z = m_geom.homeHeightMm;
    m_hasSeed = true;
}

void ForwardKinematics::setSeed(const Pose6& seed)
{
    m_seed = seed;
    m_hasSeed = true;
}

QVector<double> ForwardKinematics::legLengthsFor(const StewartGeometry& g,
                                                 const Pose6& pose)
{
    const double q[6] = { pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw };
    double R[9];
    rotZYX(q[3], q[4], q[5], R);
    QVector<double> lengths;
    lengths.reserve(6);
    for (int i = 0; i < 6; ++i) {
        lengths.append(legLengthFromPose(g, i, q, R));
    }
    return lengths;
}

void ForwardKinematics::evaluateResiduals(const double q[6],
                                          const QVector<double>& meas,
                                          double r[6]) const
{
    double R[9];
    rotZYX(q[3], q[4], q[5], R);
    for (int i = 0; i < 6; ++i) {
        r[i] = legLengthFromPose(m_geom, i, q, R) - meas[i];
    }
}

double ForwardKinematics::residualNorm(const double r[6]) const
{
    double sum = 0.0;
    for (int i = 0; i < 6; ++i) {
        sum += r[i] * r[i];
    }
    return std::sqrt(sum);
}

void ForwardKinematics::numericJacobian(const double q[6],
                                        const QVector<double>& meas,
                                        double J[6][6]) const
{
    double qp[6];
    double qm[6];
    double rp[6];
    double rm[6];

    for (int j = 0; j < 6; ++j) {
        std::copy_n(q, 6, qp);
        std::copy_n(q, 6, qm);

        const double h = (j < 3) ? kPosStepMm : kRotStepRad;
        qp[j] += h;
        qm[j] -= h;

        evaluateResiduals(qp, meas, rp);
        evaluateResiduals(qm, meas, rm);

        const double inv2h = 1.0 / (2.0 * h);
        for (int i = 0; i < 6; ++i) {
            J[i][j] = (rp[i] - rm[i]) * inv2h;
        }
    }
}

bool ForwardKinematics::solveDamped(double A[6][6], const double b[6],
                                    double lambda, double xOut[6])
{
    double M[6][7];
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            M[i][j] = A[i][j];
        }
        M[i][i] += lambda;
        M[i][6] = b[i];
    }

    for (int col = 0; col < 6; ++col) {
        int pivot = col;
        double best = std::fabs(M[col][col]);
        for (int row = col + 1; row < 6; ++row) {
            if (std::fabs(M[row][col]) > best) {
                best = std::fabs(M[row][col]);
                pivot = row;
            }
        }
        if (best < 1.0e-12) {
            return false;
        }
        if (pivot != col) {
            for (int k = col; k < 7; ++k) {
                std::swap(M[col][k], M[pivot][k]);
            }
        }
        for (int row = col + 1; row < 6; ++row) {
            const double factor = M[row][col] / M[col][col];
            for (int k = col; k < 7; ++k) {
                M[row][k] -= factor * M[col][k];
            }
        }
    }

    for (int i = 5; i >= 0; --i) {
        double s = M[i][6];
        for (int k = i + 1; k < 6; ++k) {
            s -= M[i][k] * xOut[k];
        }
        xOut[i] = s / M[i][i];
    }
    return true;
}

Pose6 ForwardKinematics::solve(const QVector<double>& legLengthsMm)
{
    if (legLengthsMm.size() != 6 || std::any_of(legLengthsMm.cbegin(), legLengthsMm.cend(),
            [](double length) { return !std::isfinite(length) || length <= 0.0; })) {
        return {};
    }

    double q[6] = {
        m_seed.x, m_seed.y, m_seed.z,
        m_seed.roll, m_seed.pitch, m_seed.yaw
    };

    double r[6];
    evaluateResiduals(q, legLengthsMm, r);
    double currentNorm = residualNorm(r);

    double lambda = m_lambda0;
    Pose6 result{};
    int iter = 0;

    for (; iter < m_maxIters; ++iter) {
        if (currentNorm < m_tolMm) {
            break;
        }

        double J[6][6];
        numericJacobian(q, legLengthsMm, J);

        double JtJ[6][6] = {};
        double Jtr[6] = {};
        for (int i = 0; i < 6; ++i) {
            for (int j = 0; j < 6; ++j) {
                double s = 0.0;
                for (int k = 0; k < 6; ++k) {
                    s += J[k][i] * J[k][j];
                }
                JtJ[i][j] = s;
            }
            double s = 0.0;
            for (int k = 0; k < 6; ++k) {
                s += J[k][i] * r[k];
            }
            Jtr[i] = s;
        }

        bool accepted = false;
        for (int trial = 0; trial < 5 && !accepted; ++trial) {
            double delta[6];
            if (!solveDamped(JtJ, Jtr, lambda, delta)) {
                lambda *= 10.0;
                continue;
            }

            for (int k = 0; k < 3; ++k) {
                if (delta[k] > m_maxStepPosMm) delta[k] = m_maxStepPosMm;
                if (delta[k] < -m_maxStepPosMm) delta[k] = -m_maxStepPosMm;
            }
            for (int k = 3; k < 6; ++k) {
                if (delta[k] > m_maxStepRotRad) delta[k] = m_maxStepRotRad;
                if (delta[k] < -m_maxStepRotRad) delta[k] = -m_maxStepRotRad;
            }

            double qTrial[6];
            for (int k = 0; k < 6; ++k) {
                qTrial[k] = q[k] - delta[k];
            }

            double rTrial[6];
            evaluateResiduals(qTrial, legLengthsMm, rTrial);
            const double trialNorm = residualNorm(rTrial);

            if (trialNorm < currentNorm) {
                std::copy_n(qTrial, 6, q);
                std::copy_n(rTrial, 6, r);
                currentNorm = trialNorm;
                lambda = std::max(lambda * 0.5, 1.0e-6);
                accepted = true;
            } else {
                lambda = std::min(lambda * 10.0, 1.0e3);
            }
        }

        if (!accepted) {
            break;
        }
    }

    result.x = q[0];
    result.y = q[1];
    result.z = q[2];
    result.roll = q[3];
    result.pitch = q[4];
    result.yaw = q[5];
    result.iterations = iter;
    result.residualMm = currentNorm;
    result.converged = currentNorm < m_tolMm;

    if (result.converged) {
        m_seed = result;
    }
    return result;
}

} // namespace stewart
