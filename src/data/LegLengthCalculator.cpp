#include "LegLengthCalculator.h"

bool LegLengthCalculator::validate(const LegLengthParameters& parameters, QString* error)
{
    if (parameters.leadMm <= 0.0) {
        if (error != nullptr) {
            *error = "\u5BFC\u7A0B D \u5FC5\u987B\u5927\u4E8E 0";
        }
        return false;
    }
    if (parameters.reductionRatio <= 0.0) {
        if (error != nullptr) {
            *error = "\u51CF\u901F\u6BD4 S \u5FC5\u987B\u5927\u4E8E 0";
        }
        return false;
    }
    if (parameters.pulsesPerTurn <= 0.0) {
        if (error != nullptr) {
            *error = "\u6BCF\u5708\u8109\u51B2\u6570 N \u5FC5\u987B\u5927\u4E8E 0";
        }
        return false;
    }
    return true;
}

QVector<double> LegLengthCalculator::calculate(const QVector<qint32>& motorPositions, const LegLengthParameters& parameters)
{
    QVector<double> lengths;
    lengths.reserve(motorPositions.size());
    for (qint32 position : motorPositions) {
        const double length = static_cast<double>(position) / parameters.pulsesPerTurn / parameters.reductionRatio * parameters.leadMm
            - parameters.offsetMm;
        lengths.append(length);
    }
    return lengths;
}

QVector<double> LegLengthCalculator::calculateLowerIncrements(const QVector<qint32>& motorPositions,
                                                             const QVector<double>& homeCounts,
                                                             const LegLengthParameters& parameters)
{
    constexpr int legCount = static_cast<int>(lowerMotorForLeg.size());
    if (motorPositions.size() != legCount || homeCounts.size() != legCount) {
        return {};
    }

    const double mmPerCount = parameters.lowerScale * parameters.lowerDirection * parameters.leadMm
                           / parameters.reductionRatio / parameters.pulsesPerTurn;
    QVector<double> increments;
    increments.reserve(legCount);
    for (int motor : lowerMotorForLeg) {
        increments.append((static_cast<double>(motorPositions[motor]) - homeCounts[motor]) * mmPerCount);
    }
    return increments;
}
