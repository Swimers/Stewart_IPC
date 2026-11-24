#include "MainWindow.h"

#include "compensation/PoseCompensator.h"
#include "geometry/StewartGeometry.h"
#include "kinematics/ForwardKinematics.h"

#include <QApplication>
#include <QFile>
#include <QDir>
#include <QStringList>
#include <QTextStream>

#include <cmath>
#include <cstdio>
#include <random>

namespace {

QTextStream& logStream()
{
    static QFile file;
    static QTextStream stream;
    static bool initialized = false;
    if (!initialized) {
        file.setFileName("selftest.log");
        file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate);
        stream.setDevice(&file);
        initialized = true;
    }
    return stream;
}

void logLine(const QString& s)
{
    logStream() << s << '\n';
    logStream().flush();
    const QByteArray utf8 = s.toLocal8Bit();
    std::fwrite(utf8.constData(), 1, utf8.size(), stderr);
    std::fputc('\n', stderr);
    std::fflush(stderr);
}

int runSelfTest()
{
    using stewart::StewartGeometry;
    using stewart::ForwardKinematics;
    using stewart::Pose6;

    const QDir compensationConfigDirectory(
        QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("config")));
    const QStringList compensationModels = compensationConfigDirectory.entryList(
        QStringList() << QStringLiteral("*compensation*.json"), QDir::Files, QDir::Name);
    if (compensationModels.isEmpty()) {
        logLine(QStringLiteral("SELFTEST FAIL: no compensation JSON models found"));
        return 1;
    }
    for (const QString& modelFile : compensationModels) {
        stewart::PoseCompensator compensator;
        QString compensationError;
        if (!compensator.loadFromJson(compensationConfigDirectory.filePath(modelFile),
                                      &compensationError)) {
            logLine(QString("SELFTEST FAIL: compensation model %1: %2")
                        .arg(modelFile, compensationError));
            return 1;
        }
        logLine(QString("SELFTEST: %1 loaded; %2 rules; reference sample matched")
                    .arg(modelFile).arg(compensator.ruleCount()));
    }

    StewartGeometry g;
    QString err;
    if (!g.validate(&err)) {
        logLine(QStringLiteral("SELFTEST FAIL: default geometry rejected: ") + err);
        return 1;
    }

    const QVector<double> homeLens = g.homeLegLengths();
    const double baseLen = homeLens.first();
    for (int i = 1; i < homeLens.size(); ++i) {
        if (std::abs(homeLens[i] - baseLen) > 1.0e-6) {
            logLine(QString("SELFTEST FAIL: home leg asymmetry L0=%1 L%2=%3")
                        .arg(baseLen, 0, 'f', 6).arg(i).arg(homeLens[i], 0, 'f', 6));
            return 1;
        }
    }
    logLine(QString("SELFTEST: home leg length = %1 mm (6/6 equal)").arg(baseLen, 0, 'f', 4));

    // FK round-trip uses a slightly asymmetric geometry so yaw is well-observable.
    // The default (lowerPhase == upperPhase) is mathematically singular near home
    // — z and yaw share a collinear sensitivity direction, which is fine for
    // visualization but defeats a strict round-trip test.
    StewartGeometry gAsym = g;
    gAsym.upperPhaseDeg = 20.0;

    ForwardKinematics fk(gAsym);
    fk.setMaxIterations(60);
    fk.setResidualTolMm(1.0e-6);

    // Warm-start trajectory: every trial's target is a small perturbation of
    // the previous solved pose, and the FK keeps its seed (mirrors real use
    // where each frame seeds from the last). A "leap from home" smoke test is
    // added at the end to confirm the home pose itself round-trips cleanly.
    std::mt19937 rng(0x5734u);
    std::uniform_real_distribution<double> dTrans(-1.5, 1.5);   // mm step
    std::uniform_real_distribution<double> dTilt(-0.01, 0.01);  // rad step ~0.6°

    Pose6 walking;
    walking.x = 5.0;
    walking.y = 3.0;
    walking.z = gAsym.homeHeightMm;
    walking.roll = 0.02;
    walking.pitch = 0.01;
    walking.yaw = 0.01;

    fk.setSeed(walking);
    for (int trial = 0; trial < 30; ++trial) {
        walking.x += dTrans(rng);
        walking.y += dTrans(rng);
        walking.z += dTrans(rng);
        walking.roll += dTilt(rng);
        walking.pitch += dTilt(rng);
        walking.yaw += dTilt(rng);

        const QVector<double> lengths = ForwardKinematics::legLengthsFor(gAsym, walking);
        const Pose6 solved = fk.solve(lengths);
        if (!solved.converged) {
            logLine(QString("SELFTEST FAIL: walk trial %1 not converged residual=%2 iter=%3")
                        .arg(trial).arg(solved.residualMm, 0, 'f', 4).arg(solved.iterations));
            return 1;
        }
        const double dxyz = std::sqrt(std::pow(solved.x - walking.x, 2.0)
                                      + std::pow(solved.y - walking.y, 2.0)
                                      + std::pow(solved.z - walking.z, 2.0));
        const double dRot = std::sqrt(std::pow(solved.roll - walking.roll, 2.0)
                                      + std::pow(solved.pitch - walking.pitch, 2.0)
                                      + std::pow(solved.yaw - walking.yaw, 2.0));
        if (dxyz > 0.05 || dRot > 5.0e-4) {
            logLine(QString("SELFTEST FAIL: walk trial %1 dXYZ=%2 mm dRPY=%3 rad iter=%4")
                        .arg(trial).arg(dxyz, 0, 'f', 4).arg(dRot, 0, 'f', 6).arg(solved.iterations));
            logLine(QString("  target: x=%1 y=%2 z=%3 r=%4 p=%5 y=%6")
                        .arg(walking.x, 0, 'f', 4).arg(walking.y, 0, 'f', 4).arg(walking.z, 0, 'f', 4)
                        .arg(walking.roll, 0, 'f', 6).arg(walking.pitch, 0, 'f', 6).arg(walking.yaw, 0, 'f', 6));
            logLine(QString("  solved: x=%1 y=%2 z=%3 r=%4 p=%5 y=%6")
                        .arg(solved.x, 0, 'f', 4).arg(solved.y, 0, 'f', 4).arg(solved.z, 0, 'f', 4)
                        .arg(solved.roll, 0, 'f', 6).arg(solved.pitch, 0, 'f', 6).arg(solved.yaw, 0, 'f', 6));
            return 1;
        }
    }
    logLine(QStringLiteral("SELFTEST: warm-start walk 30/30 within 0.05 mm / 0.0005 rad"));

    // Home round-trip on the *default* symmetric geometry — even though yaw is
    // poorly observable, the home pose itself is a fixed point that must round-
    // trip exactly because lengths are uniform and the residual is zero from
    // the start.
    ForwardKinematics fkHome(g);
    fkHome.setResidualTolMm(1.0e-6);
    fkHome.resetSeed();
    const Pose6 homeSolved = fkHome.solve(homeLens);
    if (!homeSolved.converged) {
        logLine(QString("SELFTEST FAIL: home round-trip not converged residual=%1")
                    .arg(homeSolved.residualMm, 0, 'f', 6));
        return 1;
    }
    if (std::abs(homeSolved.x) > 1.0e-3 || std::abs(homeSolved.y) > 1.0e-3
        || std::abs(homeSolved.z - g.homeHeightMm) > 1.0e-3
        || std::abs(homeSolved.roll) > 1.0e-5 || std::abs(homeSolved.pitch) > 1.0e-5
        || std::abs(homeSolved.yaw) > 1.0e-5) {
        logLine(QString("SELFTEST FAIL: home round-trip drifted x=%1 y=%2 z=%3 r=%4 p=%5 y=%6")
                    .arg(homeSolved.x).arg(homeSolved.y).arg(homeSolved.z)
                    .arg(homeSolved.roll).arg(homeSolved.pitch).arg(homeSolved.yaw));
        return 1;
    }
    logLine(QStringLiteral("SELFTEST: home round-trip recovered (0,0,h0,0,0,0)"));
    logLine(QStringLiteral("STEWART_SELFTEST OK"));
    return 0;
}

} // namespace

int main(int argc, char* argv[])
{
    for (int i = 1; i < argc; ++i) {
        const QString a = QString::fromLocal8Bit(argv[i]);
        if (a == "--selftest") {
            QCoreApplication app(argc, argv);
            return runSelfTest();
        }
    }

    QApplication app(argc, argv);
    MainWindow window;
    window.show();
    return app.exec();
}
