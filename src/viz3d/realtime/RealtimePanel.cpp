#include "RealtimePanel.h"

#include "viz3d/StewartView3D.h"

#include <QComboBox>
#include <QCheckBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QQuaternion>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QtMath>

#include <cmath>
#include <algorithm>

namespace stewart {

RealtimePanel::RealtimePanel(QWidget* parent)
    : QWidget(parent), m_solver(m_geometry), m_command(m_geometry)
{
    m_lastValidPose.z = StewartGeometry::homeHeightMm;
    setMinimumWidth(245);
    auto* layout = new QVBoxLayout(this);
    auto* form = new QFormLayout;
    m_source = new QComboBox(this);
    m_source->addItem(QString::fromUtf8("实时采样"));
    m_source->addItem(QString::fromUtf8("随动指令"));
    m_mode = new QComboBox(this);
    m_mode->addItem(QString::fromUtf8("腿长解算"));
    m_mode->addItem(QString::fromUtf8("位姿渲染"));
    form->addRow(QString::fromUtf8("数据来源"), m_source);
    form->addRow(QString::fromUtf8("渲染模式"), m_mode);
    m_mode->setEnabled(false);
    layout->addLayout(form);
    auto* sineHint = new QLabel(QString::fromUtf8(
        "简谐轨迹按 T 为周期（秒）、相位为度计算，时间参数作为起始时间。"), this);
    sineHint->setWordWrap(true);
    layout->addWidget(sineHint);
    m_showAxes = new QCheckBox(QString::fromUtf8("显示动平台坐标轴"), this);
    m_showPosition = new QCheckBox(QString::fromUtf8("显示中心位置"), this);
    m_showAttitude = new QCheckBox(QString::fromUtf8("显示姿态角"), this);
    for (QCheckBox* option : {m_showAxes, m_showPosition, m_showAttitude}) {
        option->setChecked(true);
        layout->addWidget(option);
    }
    connect(m_showAxes, &QCheckBox::toggled, this, [this](bool checked) {
        if (m_view) m_view->setAxesVisible(checked);
    });
    connect(m_showPosition, &QCheckBox::toggled, this, [this](bool checked) {
        if (m_view) m_view->setPositionVisible(checked);
    });
    connect(m_showAttitude, &QCheckBox::toggled, this, [this](bool checked) {
        if (m_view) m_view->setAttitudeVisible(checked);
    });
    m_status = new QLabel(QString::fromUtf8("等待数据"), this);
    m_status->setWordWrap(true);
    layout->addWidget(m_status);
    m_values = new QTableWidget(12, 2, this);
    m_values->setHorizontalHeaderLabels({QString::fromUtf8("项目"), QString::fromUtf8("当前值")});
    m_values->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    m_values->verticalHeader()->hide();
    m_values->setEditTriggers(QAbstractItemView::NoEditTriggers);
    const QStringList names = {QStringLiteral("L1 (mm)"), QStringLiteral("L2 (mm)"),
        QStringLiteral("L3 (mm)"), QStringLiteral("L4 (mm)"), QStringLiteral("L5 (mm)"),
        QStringLiteral("L6 (mm)"), QStringLiteral("X (mm)"), QStringLiteral("Y (mm)"),
        QString::fromUtf8("Z 相对零位 (mm)"), QStringLiteral("Roll (°)"), QStringLiteral("Pitch (°)"),
        QStringLiteral("Yaw (°)")};
    for (int row = 0; row < names.size(); ++row) {
        m_values->setItem(row, 0, new QTableWidgetItem(names[row]));
        m_values->setItem(row, 1, new QTableWidgetItem(QStringLiteral("-")));
    }
    layout->addWidget(m_values);
    m_solver.setMaxIterations(60);
    m_solver.setResidualTolMm(0.05);
    m_timer.setTimerType(Qt::PreciseTimer);
    m_timer.setInterval(33);
    connect(&m_timer, &QTimer::timeout, this, [this]() {
        refresh();
        m_framePhase = (m_framePhase + 1) % 3;
        m_timer.setInterval(m_framePhase == 2 ? 34 : 33);
    });
    connect(m_source, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
        m_mode->setEnabled(index != 0);
        m_solver.resetSeed();
        showStatus(QString::fromUtf8("等待所选数据"));
    });
    connect(m_mode, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        m_solver.resetSeed();
        showStatus(QString::fromUtf8("等待解算"));
    });
    m_timer.start();
}

void RealtimePanel::setView(StewartView3D* view)
{
    m_view = view;
    if (m_view) {
        m_view->setAxesVisible(m_showAxes->isChecked());
        m_view->setPositionVisible(m_showPosition->isChecked());
        m_view->setAttitudeVisible(m_showAttitude->isChecked());
    }
}

void RealtimePanel::setSampleEnabled(bool enabled)
{
    m_sampleEnabled = enabled;
    clearSample();
}

void RealtimePanel::setSample(const QVector<double>& absoluteLengths, const Pose6& pose)
{
    m_sample = absoluteLengths;
    m_samplePose = pose;
    m_sampleAge.restart();
}

void RealtimePanel::clearSample()
{
    m_sample.clear();
    m_sampleAge.invalidate();
}

void RealtimePanel::setTarget(const TargetSample& target)
{
    m_command.setFollow(target, m_lastValidPose);
}

void RealtimePanel::setSineCommand(const QVector<float>& parameters)
{
    m_command.setSine(parameters);
}

void RealtimePanel::stopCommand()
{
    m_command.stop();
}

void RealtimePanel::showStatus(const QString& status)
{
    m_status->setText(status);
    if (m_view) m_view->setPoseCurrent(false);
    for (int row = 0; row < 12; ++row) m_values->item(row, 1)->setText(QStringLiteral("-"));
}

bool RealtimePanel::acceptable(const Pose6& pose, const QVector<double>& lengths, QString* reason) const
{
    if (lengths.size() != 6 || !std::isfinite(pose.x) || !std::isfinite(pose.y)
        || !std::isfinite(pose.z) || !std::isfinite(pose.roll)
        || !std::isfinite(pose.pitch) || !std::isfinite(pose.yaw) || pose.z < 150.0) {
        *reason = QString::fromUtf8("位姿无效或平台间距过小");
        return false;
    }
    for (double length : lengths) {
        if (!std::isfinite(length) || length <= 580.0) {
            *reason = QString::fromUtf8("腿长无效或缸体发生干涉");
            return false;
        }
    }
    const QQuaternion rotation =
        QQuaternion::fromAxisAndAngle(QVector3D(0, 0, 1), qRadiansToDegrees(pose.yaw))
        * QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0), qRadiansToDegrees(pose.pitch))
        * QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), qRadiansToDegrees(pose.roll));
    const QVector3D translation(pose.x, pose.y, pose.z);
    const QVector3D upperNormal = rotation.rotatedVector(QVector3D(0, 0, 1));
    std::array<QVector3D, 6> bases, spans;
    for (int i = 0; i < 6; ++i) {
        const auto& b = m_geometry.baseJoints()[i];
        const auto& p = m_geometry.platformJoints()[i];
        bases[i] = QVector3D(b[0], b[1], b[2]);
        const QVector3D local(p[0], p[1], p[2]);
        spans[i] = translation + rotation.rotatedVector(local) - bases[i];
        const QVector3D direction = spans[i].normalized();
        const QVector3D basePin = QVector3D::crossProduct(QVector3D(0, 0, 1), bases[i]).normalized();
        const QVector3D upperPin = rotation.rotatedVector(
            QVector3D::crossProduct(QVector3D(0, 0, 1), local).normalized());
        if (direction.z() <= 0.15f || QVector3D::dotProduct(direction, upperNormal) <= 0.15f
            || std::abs(QVector3D::dotProduct(direction, basePin)) > 0.95f
            || std::abs(QVector3D::dotProduct(direction, upperPin)) > 0.95f) {
            *reason = QString::fromUtf8("铰接方向超出可渲染范围");
            return false;
        }
    }
    // Conservative clearance between the visible 520 mm actuator bodies.
    for (int i = 0; i < 6; ++i) {
        for (int j = i + 1; j < 6; ++j) {
            const QVector3D u = spans[i].normalized() * 520.0f;
            const QVector3D v = spans[j].normalized() * 520.0f;
            const QVector3D w = bases[i] - bases[j];
            const float a = QVector3D::dotProduct(u, u), b = QVector3D::dotProduct(u, v);
            const float c = QVector3D::dotProduct(v, v), d = QVector3D::dotProduct(u, w);
            const float e = QVector3D::dotProduct(v, w), denom = a * c - b * b;
            float s = denom > 1e-4f ? std::clamp((b * e - c * d) / denom, 0.0f, 1.0f) : 0.0f;
            float t = std::clamp((b * s + e) / c, 0.0f, 1.0f);
            s = std::clamp((b * t - d) / a, 0.0f, 1.0f);
            if ((w + s * u - t * v).length() < 106.0f) {
                *reason = QString::fromUtf8("支腿缸体相互干涉");
                return false;
            }
        }
    }
    return true;
}

QVector<double> RealtimePanel::commandLengths() const
{
    CommandTrajectory::Frame frame;
    return m_command.evaluate(&frame, nullptr) ? frame.lengths : QVector<double>{};
}

void RealtimePanel::refresh()
{
    if (!m_view || !isVisible()) return;
    const bool sampled = m_source->currentIndex() == 0;
    const bool legMode = m_mode->currentIndex() == 0;
    QVector<double> lengths;
    Pose6 pose;
    bool directPose = false;
    QString commandDescription;
    if (sampled) {
        if (!m_sampleEnabled) {
            showStatus(QString::fromUtf8("请在腿长采集页启用下平台正解"));
            return;
        }
        if (!m_sampleAge.isValid() || m_sampleAge.elapsed() > 1000) {
            showStatus(QString::fromUtf8("等待下平台采样，需先完成编码器归零"));
            return;
        }
        if (!m_samplePose.converged) {
            showStatus(QString::fromUtf8("正运动学未收敛，保持上次画面"));
            return;
        }
        lengths = m_sample;
        pose = m_samplePose;
        directPose = true;
    } else {
        CommandTrajectory::Frame frame;
        QString commandError;
        if (!m_command.evaluate(&frame, &commandError)) {
            showStatus(commandError);
            return;
        }
        pose = frame.pose;
        lengths = frame.lengths;
        directPose = frame.hasPose && !legMode;
        commandDescription = frame.description;
    }
    if (!directPose) {
        for (double length : lengths) {
            if (!std::isfinite(length) || length <= 0.0) {
                showStatus(QString::fromUtf8("腿长数据无效"));
                return;
            }
        }
        pose = m_solver.solve(lengths);
        if (!pose.converged) {
            m_solver.setSeed(m_lastValidPose);
            showStatus(QString::fromUtf8("正运动学未收敛，保持上次画面"));
            return;
        }
    }
    QString reason;
    if (!acceptable(pose, lengths, &reason)) {
        if (!sampled) m_solver.setSeed(m_lastValidPose);
        showStatus(reason + QString::fromUtf8("，保持上次画面"));
        return;
    }
    if (!sampled) m_solver.setSeed(pose);
    m_lastValidPose = pose;
    m_view->updatePose(pose, lengths, std::nullopt);
    m_view->setPoseCurrent(true);
    m_status->setText(sampled ? QString::fromUtf8("下平台正解 · 30 Hz 渲染")
                              : commandDescription + QString::fromUtf8(" · 30 Hz"));
    const double values[] = {lengths[0], lengths[1], lengths[2], lengths[3], lengths[4], lengths[5],
        pose.x, pose.y, pose.z - StewartGeometry::homeHeightMm,
        qRadiansToDegrees(pose.roll), qRadiansToDegrees(pose.pitch), qRadiansToDegrees(pose.yaw)};
    for (int row = 0; row < 12; ++row) {
        m_values->item(row, 1)->setText(QString::number(values[row], 'f', 3));
    }
}
}
