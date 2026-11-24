#pragma once

#include <QString>

#include <array>
#include <vector>

namespace stewart {

class PoseCompensator {
public:
    using Pose = std::array<double, 6>;

    bool loadFromJson(const QString& filePath, QString* error = nullptr);
    bool predict(const Pose& command,
                 Pose* residual,
                 Pose* compensatedCommand,
                 bool* outsideTrainingRange = nullptr,
                 QString* error = nullptr) const;

    bool isLoaded() const { return m_loaded; }
    QString modelPath() const { return m_modelPath; }
    int ruleCount() const { return m_ruleCount; }

private:
    struct Scaler {
        Pose minimum{};
        Pose range{};
        std::array<bool, 6> constantMask{};
    };

    static double wrapDegrees(double value);
    void clear();

    bool m_loaded = false;
    bool m_normalized = false;
    bool m_clipNormalizedInput = false;
    int m_ruleCount = 0;
    QString m_modelPath;
    std::vector<Pose> m_centersByRule;
    std::vector<Pose> m_widthsByRule;
    std::array<std::vector<double>, 6> m_weights;
    Scaler m_inputScaler;
    Scaler m_outputScaler;
};

} // namespace stewart
