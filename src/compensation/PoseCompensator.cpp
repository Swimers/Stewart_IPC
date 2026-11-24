#include "PoseCompensator.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>

#include <algorithm>
#include <cmath>
#include <limits>

namespace stewart {
namespace {

constexpr int kPoseDimension = 6;

bool fail(QString* error, const QString& message)
{
    if (error) {
        *error = message;
    }
    return false;
}

bool readNumberVector(const QJsonValue& value, int expectedSize,
                      std::vector<double>* output, QString* error,
                      const QString& fieldName)
{
    const QJsonArray array = value.toArray();
    if (array.size() != expectedSize) {
        return fail(error, QString::fromUtf8("字段 %1 应包含 %2 个数值")
                               .arg(fieldName).arg(expectedSize));
    }
    output->clear();
    output->reserve(expectedSize);
    for (int index = 0; index < array.size(); ++index) {
        if (!array[index].isDouble() || !std::isfinite(array[index].toDouble())) {
            return fail(error, QString::fromUtf8("字段 %1[%2] 不是有限数值")
                                   .arg(fieldName).arg(index));
        }
        output->push_back(array[index].toDouble());
    }
    return true;
}

bool readPose(const QJsonValue& value, PoseCompensator::Pose* output,
              QString* error, const QString& fieldName)
{
    std::vector<double> values;
    if (!readNumberVector(value, kPoseDimension, &values, error, fieldName)) {
        return false;
    }
    std::copy(values.begin(), values.end(), output->begin());
    return true;
}

bool readBoolPose(const QJsonValue& value, std::array<bool, 6>* output,
                  QString* error, const QString& fieldName)
{
    const QJsonArray array = value.toArray();
    if (array.size() != kPoseDimension) {
        return fail(error, QString::fromUtf8("字段 %1 应包含 6 个布尔值").arg(fieldName));
    }
    for (int index = 0; index < kPoseDimension; ++index) {
        if (!array[index].isBool()) {
            return fail(error, QString::fromUtf8("字段 %1[%2] 不是布尔值")
                                   .arg(fieldName).arg(index));
        }
        (*output)[index] = array[index].toBool();
    }
    return true;
}

bool isExpectedPoseOrder(const QJsonArray& order)
{
    static const std::array<QString, 6> expected = {
        QStringLiteral("x_mm"), QStringLiteral("y_mm"), QStringLiteral("z_mm"),
        QStringLiteral("roll_deg"), QStringLiteral("pitch_deg"), QStringLiteral("yaw_deg"),
    };
    if (order.size() != kPoseDimension) {
        return false;
    }
    for (int index = 0; index < kPoseDimension; ++index) {
        if (order[index].toString() != expected[index]) {
            return false;
        }
    }
    return true;
}

} // namespace

void PoseCompensator::clear()
{
    m_loaded = false;
    m_normalized = false;
    m_clipNormalizedInput = false;
    m_ruleCount = 0;
    m_modelPath.clear();
    m_centersByRule.clear();
    m_widthsByRule.clear();
    for (auto& weights : m_weights) {
        weights.clear();
    }
    m_inputScaler = Scaler{};
    m_outputScaler = Scaler{};
}

bool PoseCompensator::loadFromJson(const QString& filePath, QString* error)
{
    clear();
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        return fail(error, QString::fromUtf8("无法读取模型文件: %1").arg(filePath));
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        return fail(error, QString::fromUtf8("模型 JSON 无效: %1").arg(parseError.errorString()));
    }

    const QJsonObject root = document.object();
    if (root.value(QStringLiteral("schemaVersion")).toInt() != 1
        || root.value(QStringLiteral("modelType")).toString() != QStringLiteral("AQPSO-SOFNN")
        || root.value(QStringLiteral("inputDimension")).toInt() != kPoseDimension
        || root.value(QStringLiteral("outputDimension")).toInt() != kPoseDimension
        || !isExpectedPoseOrder(root.value(QStringLiteral("inputOrder")).toArray())
        || !isExpectedPoseOrder(root.value(QStringLiteral("outputOrder")).toArray())
        || root.value(QStringLiteral("compensationOperation")).toString()
               != QStringLiteral("command_minus_predicted_residual")) {
        return fail(error, QString::fromUtf8("模型类型、维度、位姿顺序或补偿定义不兼容"));
    }

    m_ruleCount = root.value(QStringLiteral("ruleCount")).toInt();
    if (m_ruleCount <= 0) {
        return fail(error, QString::fromUtf8("ruleCount 必须大于 0"));
    }
    m_normalized = root.value(QStringLiteral("normalized")).toBool(false);
    m_clipNormalizedInput = root.value(QStringLiteral("clipNormalizedInput")).toBool(false);

    const QJsonArray centers = root.value(QStringLiteral("center")).toArray();
    const QJsonArray widths = root.value(QStringLiteral("width")).toArray();
    if (centers.size() != kPoseDimension || widths.size() != kPoseDimension) {
        return fail(error, QString::fromUtf8("center/width 必须是 6 x ruleCount 矩阵"));
    }
    m_centersByRule.assign(m_ruleCount, Pose{});
    m_widthsByRule.assign(m_ruleCount, Pose{});
    for (int input = 0; input < kPoseDimension; ++input) {
        std::vector<double> centerRow;
        std::vector<double> widthRow;
        if (!readNumberVector(centers[input], m_ruleCount, &centerRow, error,
                              QStringLiteral("center[%1]").arg(input))
            || !readNumberVector(widths[input], m_ruleCount, &widthRow, error,
                                 QStringLiteral("width[%1]").arg(input))) {
            clear();
            return false;
        }
        for (int rule = 0; rule < m_ruleCount; ++rule) {
            if (widthRow[rule] <= 0.0) {
                clear();
                return fail(error, QString::fromUtf8("width 必须全部大于 0"));
            }
            m_centersByRule[rule][input] = centerRow[rule];
            m_widthsByRule[rule][input] = widthRow[rule];
        }
    }

    const int regressorSize = m_ruleCount * (kPoseDimension + 1);
    const QJsonArray weights = root.value(QStringLiteral("weights")).toArray();
    if (weights.size() != kPoseDimension) {
        clear();
        return fail(error, QString::fromUtf8("weights 必须有 6 行"));
    }
    for (int output = 0; output < kPoseDimension; ++output) {
        if (!readNumberVector(weights[output], regressorSize, &m_weights[output], error,
                              QStringLiteral("weights[%1]").arg(output))) {
            clear();
            return false;
        }
    }

    const auto readScaler = [error](const QJsonObject& object, Scaler* scaler,
                                    const QString& name) {
        if (!readPose(object.value(QStringLiteral("minimum")), &scaler->minimum,
                      error, name + QStringLiteral(".minimum"))
            || !readPose(object.value(QStringLiteral("range")), &scaler->range,
                         error, name + QStringLiteral(".range"))
            || !readBoolPose(object.value(QStringLiteral("constantMask")), &scaler->constantMask,
                             error, name + QStringLiteral(".constantMask"))) {
            return false;
        }
        for (double range : scaler->range) {
            if (!(range > 0.0) || !std::isfinite(range)) {
                return fail(error, name + QString::fromUtf8(".range 必须全部大于 0"));
            }
        }
        return true;
    };
    if (!readScaler(root.value(QStringLiteral("inputScaler")).toObject(),
                    &m_inputScaler, QStringLiteral("inputScaler"))
        || !readScaler(root.value(QStringLiteral("outputScaler")).toObject(),
                       &m_outputScaler, QStringLiteral("outputScaler"))) {
        clear();
        return false;
    }

    m_loaded = true;
    m_modelPath = filePath;

    const QJsonObject selfTest = root.value(QStringLiteral("selfTest")).toObject();
    if (!selfTest.isEmpty()) {
        Pose command{};
        Pose expected{};
        Pose actual{};
        Pose compensated{};
        if (!readPose(selfTest.value(QStringLiteral("command")), &command,
                      error, QStringLiteral("selfTest.command"))
            || !readPose(selfTest.value(QStringLiteral("expectedResidual")), &expected,
                         error, QStringLiteral("selfTest.expectedResidual"))) {
            clear();
            return false;
        }
        const double tolerance = selfTest.value(QStringLiteral("absoluteTolerance")).toDouble(1.0e-9);
        QString predictionError;
        if (!(tolerance > 0.0) || !predict(command, &actual, &compensated, nullptr, &predictionError)) {
            clear();
            return fail(error, QString::fromUtf8("模型自检无法执行: %1").arg(predictionError));
        }
        for (int axis = 0; axis < kPoseDimension; ++axis) {
            if (std::abs(actual[axis] - expected[axis]) > tolerance) {
                const double difference = std::abs(actual[axis] - expected[axis]);
                clear();
                return fail(error, QString::fromUtf8("模型自检失败: 轴 %1 偏差 %2 超过容差 %3")
                                       .arg(axis + 1).arg(difference, 0, 'g', 16)
                                       .arg(tolerance, 0, 'g', 16));
            }
        }
    }
    return true;
}

bool PoseCompensator::predict(const Pose& command, Pose* residual,
                              Pose* compensatedCommand, bool* outsideTrainingRange,
                              QString* error) const
{
    if (!m_loaded) {
        return fail(error, QString::fromUtf8("补偿模型尚未加载"));
    }
    if (!residual || !compensatedCommand) {
        return fail(error, QString::fromUtf8("推理输出指针为空"));
    }

    Pose scaledInput{};
    bool outside = false;
    for (int input = 0; input < kPoseDimension; ++input) {
        if (!std::isfinite(command[input])) {
            return fail(error, QString::fromUtf8("输入位姿包含非有限数值"));
        }
        if (m_inputScaler.constantMask[input]) {
            scaledInput[input] = 0.0;
            outside = outside || std::abs(command[input] - m_inputScaler.minimum[input]) > 1.0e-12;
        } else {
            scaledInput[input] = m_normalized
                ? (command[input] - m_inputScaler.minimum[input]) / m_inputScaler.range[input]
                : command[input];
            const double upper = m_inputScaler.minimum[input] + m_inputScaler.range[input];
            outside = outside || command[input] < m_inputScaler.minimum[input] || command[input] > upper;
            if (m_normalized && m_clipNormalizedInput) {
                scaledInput[input] = std::max(0.0, std::min(1.0, scaledInput[input]));
            }
        }
    }

    std::vector<double> activation(m_ruleCount, 0.0);
    double activationSum = 0.0;
    for (int rule = 0; rule < m_ruleCount; ++rule) {
        double exponent = 0.0;
        for (int input = 0; input < kPoseDimension; ++input) {
            const double difference = (scaledInput[input] - m_centersByRule[rule][input])
                / m_widthsByRule[rule][input];
            exponent += difference * difference;
        }
        activation[rule] = std::exp(-exponent);
        activationSum += activation[rule];
    }
    const double denominator = std::max(activationSum, std::numeric_limits<double>::min());
    for (double& value : activation) {
        value /= denominator;
    }

    std::vector<double> regressor(m_ruleCount * (kPoseDimension + 1), 0.0);
    for (int rule = 0; rule < m_ruleCount; ++rule) {
        regressor[rule] = activation[rule];
    }
    for (int input = 0; input < kPoseDimension; ++input) {
        for (int rule = 0; rule < m_ruleCount; ++rule) {
            regressor[(input + 1) * m_ruleCount + rule] = scaledInput[input] * activation[rule];
        }
    }

    for (int output = 0; output < kPoseDimension; ++output) {
        double prediction = 0.0;
        for (int term = 0; term < static_cast<int>(regressor.size()); ++term) {
            prediction += m_weights[output][term] * regressor[term];
        }
        (*residual)[output] = m_normalized
            ? prediction * m_outputScaler.range[output] + m_outputScaler.minimum[output]
            : prediction;
        if (!std::isfinite((*residual)[output])) {
            return fail(error, QString::fromUtf8("模型推理产生非有限输出"));
        }
        if (output >= 3) {
            (*residual)[output] = wrapDegrees((*residual)[output]);
        }
        (*compensatedCommand)[output] = command[output] - (*residual)[output];
        if (output >= 3) {
            (*compensatedCommand)[output] = wrapDegrees((*compensatedCommand)[output]);
        }
    }

    if (outsideTrainingRange) {
        *outsideTrainingRange = outside;
    }
    return true;
}

double PoseCompensator::wrapDegrees(double value)
{
    double wrapped = std::fmod(value + 180.0, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    return wrapped - 180.0;
}

} // namespace stewart
