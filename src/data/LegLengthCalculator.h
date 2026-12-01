#pragma once

#include <QString>
#include <QVector>

#include <array>

struct LegLengthParameters {
    double leadMm = 5.0;
    double reductionRatio = 1.5;
    double pulsesPerTurn = 262144.0;
    double offsetMm = 10.0;
    double lowerScale = 1.0;
    int lowerDirection = 1;
};

class LegLengthCalculator {
public:
    // Geometry L1-L6 are wired to P4-P6, P1-P3 on the lower platform.
    static constexpr std::array<int, 6> lowerMotorForLeg{{3, 4, 5, 0, 1, 2}};

    static bool validate(const LegLengthParameters& parameters, QString* error = nullptr);
    static QVector<double> calculate(const QVector<qint32>& motorPositions, const LegLengthParameters& parameters);
    static QVector<double> calculateLowerIncrements(const QVector<qint32>& motorPositions,
                                                    const QVector<double>& homeCounts,
                                                    const LegLengthParameters& parameters);
};
