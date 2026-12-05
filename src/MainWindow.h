#pragma once

#include <QElapsedTimer>
#include <QFile>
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
#include "data/EncoderZero.h"
#include "data/ScriptSequence.h"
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
    void onChartWindowChanged();

private:
    static constexpr int kPlatformCount = 2;
    enum PlatformIndex {
        LowerPlatform = 0,
        UpperPlatform = 1,
    };

    void setupConnections();
    void setupWorkspace();
    void setupImuUi();
    void setupLegTable();
    void setupCompensationUi();
    void loadCompensationModelList();
    void loadSineMotionPresets();
    void applySineMotionPreset(int comboIndex);
    bool ensureUdpBound();
    bool targetEndpoint(QHostAddress* host, quint16* port);
    int platformForSender(const QHostAddress& sender, quint16 senderPort) const;
    QString platformName(int platform) const;
    void updateCollectStatus(int platform, const QString& text);
    void insertCollectionSeparator(const QString& label);
    bool sendPacket(const QByteArray& packet, const QString& label, bool tracksTrajectory = false);
    void sendCustomPacket();
    void sendFollow3();
    void sendFollow6();
    void loadMotionScript();
    void startMotionScript();
    void advanceMotionScript();
    void stopMotionScript(const QString& reason);
    QVector<float> motionScriptCommand(int index) const;
    bool saveScriptPoint();
    void sampleScriptFeedback(const rwcontrol::Feedback& feedback);
    void sampleScriptImu(const imu::ImuSample& sample);
    void browseCompensationModel();
    void loadCompensationModel();
    bool previewCompensation(bool showErrorDialog = false);
    void sendCompensatedPose();
    static QVector<float> followPoseProtocolValues(const stewart::PoseCompensator::Pose& pose);
    void sendSineMotion();
    void sendRealtimeAxis();
    void sendRealtimePose();
    void refreshImuPorts();
    void openImu(int channel);
    void closeImu(int channel);
    void closeAllImus();
    void startImuRecording(int channel);
    void stopImuRecording(int channel, const QString& failure = {});
    void configureImu(int channel);
    void sendImuPayload(int channel, const QByteArray& payload, const QString& label);
    imu::ImuProtocol currentImuProtocol(int channel) const;
    QVector<CsvRecorder::ImuSnapshot> currentImuSnapshots() const;
    void onImuSampleUpdated(int channel, const imu::ImuSample& sample);
    void appendLog(const QString& direction, const QString& message);
    void updateFeedbackView(const rwcontrol::Feedback& feedback, const QHostAddress& sender, quint16 senderPort);
    void startLowerEncoderZero();
    void finishLowerEncoderZero();
    void invalidateLowerEncoderZero();
    void setLowerFkEnabled(bool enabled);
    void editLowerFkGeometry();
    void processLowerFk(const QVector<double>& absoluteLengths, bool updateUi);
    void showLowerFkStatus(const QString& status);
    void handlePeriodicFeedback(const rwcontrol::Feedback& feedback, bool updateUi, int platform);
    void updateLegTable(int platform, const rwcontrol::Feedback& feedback,
                        const QVector<double>& increments, const QVector<double>& absoluteLengths);
    LegLengthParameters currentLegParameters() const;
    quint8 currentCommandFromCombo(const QString& text) const;
    bool shouldUpdatePeriodicUi(int platform);

    Ui::MainWindow* ui = nullptr;
    struct Endpoint { QHostAddress host; quint16 port; bool enabled; };
    std::array<Endpoint, kPlatformCount> m_sources{};
    LegLengthParameters m_legParameters;
    QString m_legError;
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
        QPushButton* recordStartButton = nullptr;
        QPushButton* recordStopButton = nullptr;
        QLabel* recordStatusLabel = nullptr;
    };
    struct ImuChannelState {
        imu::ImuSample latestSample;
        bool hasSample = false;
        bool uiDirty = false;
        qint64 lastSampleMs = -1;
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
    std::array<ImuCsvRecorder, kImuChannelCount> m_imuRecorders;
    QVector<SineMotionPreset> m_sineMotionPresets;
    std::array<CsvRecorder, kPlatformCount> m_recorders;
    stewart::TargetState m_targetState;
    QElapsedTimer m_periodicUiClock;
    std::array<QElapsedTimer, kPlatformCount> m_collectStatusClocks;
    std::array<qint64, kPlatformCount> m_lastPeriodicUiMs{{-1, -1}};
    QTimer m_imuUiTimer;
    QTimer m_lowerEncoderZeroTimer;
    struct ScriptPoint {
        stewart::PoseCompensator::Pose pose{};
        quint8 speed = 1;
    };
    QVector<ScriptPoint> m_scriptPoints;
    int m_scriptRounds = 1;
    QVector<QVector<float>> m_scriptCompensatedCommands;
    QTimer m_scriptTimer;
    QHostAddress m_scriptHost;
    quint16 m_scriptPort = 0;
    ScriptSequence m_scriptSequence;
    int m_scriptIntervalMs = 0;
    QFile m_scriptCsv;
    bool m_scriptSampling = false;
    int m_scriptWindowMs = 0;
    int m_scriptSampleCount = 0;
    qint64 m_scriptLastSampleMs = 0;
    std::array<double, 6> m_scriptLengthSums{};
    QElapsedTimer m_scriptPointClock;
    QVector<double> m_scriptHomeCounts;
    LegLengthParameters m_scriptLegParameters;
    std::unique_ptr<stewart::ForwardKinematics> m_scriptFk;
    int m_scriptImuChannel = -1;
    int m_scriptImuSamples = 0;
    qint64 m_scriptImuLastMs = -1;
    quint64 m_scriptImuLastFrameCount = 0;
    imu::ImuProtocol m_scriptImuProtocol = imu::ImuProtocol::Auto;
    std::array<double, 3> m_scriptImuSin{};
    std::array<double, 3> m_scriptImuCos{};
    EncoderZero m_encoderZero;
    void resetPoseSession();
    void displayPose(const QDateTime& timestamp, const stewart::Pose6& pose);
    stewart::StewartGeometry m_fkGeometry;
    std::shared_ptr<stewart::ForwardKinematics> m_poseSolver;
    quint64 m_poseGeneration = 0;
    CsvWriter m_lowerFkCsv;
    QHostAddress m_commandHost;
    quint16 m_commandPort = 0;
    stewart::PoseCompensator m_poseCompensator;
    stewart::PoseCompensator::Pose m_compensationOutput{};
    bool m_compensationOutsideRange = false;
    bool m_updatingCompensationTable = false;
};
