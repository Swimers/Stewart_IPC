#pragma once

#include <QElapsedTimer>
#include <QMainWindow>
#include <QTableWidgetItem>
#include <QTimer>
#include <QString>
#include <QVector>

#include <array>
#include <memory>

#include "chart/TimeSeriesChart.h"
#include "compensation/PoseCompensator.h"
#include "data/CsvRecorder.h"
#include "data/LegLengthCalculator.h"
#include "data/TargetState.h"
#include "device/ImuSerialClient.h"
#include "device/UdpClient.h"
#include "geometry/StewartGeometry.h"
#include "kinematics/ForwardKinematics.h"

QT_BEGIN_NAMESPACE
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTableWidget;
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

private slots:
    void bindUdp();
    void closeUdp();
    void startCollect();
    void stopCollect();
    void onDatagramReceived(const QByteArray& packet, const QHostAddress& sender, quint16 senderPort);
    void updateImuUi();
    void onGeometryChanged(const stewart::StewartGeometry& g);
    void onChartWindowChanged();

private:
    static constexpr int kPlatformCount = 2;
    enum PlatformIndex {
        LowerPlatform = 0,
        UpperPlatform = 1,
    };

    void setupConnections();
    void setupImuUi();
    void setupLegTable();
    void setupCompensationUi();
    void loadCompensationModelList();
    void setupVisualization();
    void loadSineMotionPresets();
    void applySineMotionPreset(int comboIndex);
    bool ensureUdpBound();
    bool targetEndpoint(QHostAddress* host, quint16* port);
    int platformForSender(const QHostAddress& sender, quint16 senderPort) const;
    QString platformName(int platform) const;
    void chooseCsvPath(int platform);
    void updateCollectStatus(int platform, const QString& text);
    void insertCollectionSeparator(const QString& label);
    void sendPacket(const QByteArray& packet, const QString& label);
    void sendCustomPacket();
    void sendFollow3();
    void sendFollow6();
    void browseCompensationModel();
    void loadCompensationModel();
    bool previewCompensation(bool showErrorDialog = false);
    void sendCompensatedPose();
    void sendSineMotion();
    void sendRealtimeAxis();
    void sendRealtimePose();
    void refreshImuPorts();
    void openImu(int channel);
    void closeImu(int channel);
    void closeAllImus();
    void configureImu(int channel);
    void sendImuPayload(int channel, const QByteArray& payload, const QString& label);
    imu::ImuProtocol currentImuProtocol(int channel) const;
    QVector<CsvRecorder::ImuSnapshot> currentImuSnapshots() const;
    void onImuSampleUpdated(int channel, const imu::ImuSample& sample);
    void appendLog(const QString& direction, const QString& message);
    void updateFeedbackView(const rwcontrol::Feedback& feedback, const QHostAddress& sender, quint16 senderPort);
    void handlePeriodicFeedback(const rwcontrol::Feedback& feedback, bool updateUi, int platform);
    void updateLegTable(int platform, const rwcontrol::Feedback& feedback, const QVector<double>& lengths);
    LegLengthParameters currentLegParameters() const;
    QString defaultCsvPath(int platform) const;
    quint8 currentCommandFromCombo(const QString& text) const;
    bool shouldUpdatePeriodicUi(int platform);

    Ui::MainWindow* ui = nullptr;
    UdpClient m_udp;
    static constexpr int kImuChannelCount = 4;
    struct ImuChannelWidgets {
        QComboBox* protocolCombo = nullptr;
        QComboBox* portCombo = nullptr;
        QPushButton* refreshButton = nullptr;
        QSpinBox* baudSpinBox = nullptr;
        QPushButton* openButton = nullptr;
        QPushButton* closeButton = nullptr;
        QPushButton* configButton = nullptr;
        QLabel* statusLabel = nullptr;
        QTableWidget* table = nullptr;
    };
    struct ImuChannelState {
        imu::ImuSample latestSample;
        bool hasSample = false;
        bool uiDirty = false;
        qint64 bytesReceived = 0;
        QByteArray lastChunk;
        QByteArray recentBytes;
        QString lastRejectReason;
        QByteArray lastRejectedFrame;
    };
    struct SineMotionPreset {
        QString name;
        QVector<float> values;
    };
    std::array<std::unique_ptr<imu::ImuSerialClient>, kImuChannelCount> m_imus;
    std::array<ImuChannelWidgets, kImuChannelCount> m_imuWidgets;
    std::array<ImuChannelState, kImuChannelCount> m_imuStates;
    QVector<SineMotionPreset> m_sineMotionPresets;
    std::array<CsvRecorder, kPlatformCount> m_recorders;
    stewart::TargetState m_targetState;
    stewart::StewartGeometry m_geometry;
    std::unique_ptr<stewart::ForwardKinematics> m_fk;
    QElapsedTimer m_periodicUiClock;
    std::array<QElapsedTimer, kPlatformCount> m_collectStatusClocks;
    std::array<qint64, kPlatformCount> m_lastPeriodicUiMs{{-1, -1}};
    QTimer m_imuUiTimer;
    stewart::PoseCompensator m_poseCompensator;
    stewart::PoseCompensator::Pose m_compensationOutput{};
    bool m_compensationOutsideRange = false;
    bool m_updatingCompensationTable = false;
};
