#include "MainWindow.h"
#include "AppPaths.h"
#include "data/PoseCsv.h"

#include "chart/ChartPanel.h"
#include "chart/TimeSeriesChart.h"
#include "protocol/RwProtocol.h"
#include "viz3d/StewartView3D.h"
#include "viz3d/realtime/RealtimePanel.h"
#include "ui_MainWindow.h"

#include <QCoreApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFile>
#include <QFileInfo>
#include <QGroupBox>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QStringList>
#include <QTableWidget>
#include <QUrl>
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace {

constexpr qint64 kPeriodicUiMinIntervalMs = 50;
constexpr int kImuUiIntervalMs = 50;
constexpr int kEncoderZeroWindowMs = 2000;
constexpr int kAnoDtDefaultBaud = 500000;
constexpr int kAnoV8DefaultBaud = 921600;
constexpr qint64 kAnoV8MaxAgeMs = 200;
constexpr int kHwt6033DefaultBaud = 2000000;

QString imuProtocolName(imu::ImuProtocol protocol)
{
    switch (protocol) {
    case imu::ImuProtocol::Hwt6033:
        return QStringLiteral("HWT6033");
    case imu::ImuProtocol::AnoDt:
        return QStringLiteral("ANO DT");
    case imu::ImuProtocol::AnoDtV8:
        return QStringLiteral("ANO DT V8.10");
    case imu::ImuProtocol::Auto:
    default:
        return QString::fromUtf8("自动");
    }
}

void addImuProtocolItems(QComboBox* combo)
{
    combo->addItem(QString::fromUtf8("自动"));
    combo->addItem(QString::fromUtf8("HWT6033 USB-CAN"));
    combo->addItem(QString::fromUtf8("ANO DT"));
    combo->addItem(QString::fromUtf8("ANO DT V8.10 原始数据"));
}

QTableWidget* createImuTable(QWidget* parent)
{
    auto* table = new QTableWidget(3, 4, parent);
    table->setVerticalHeaderLabels({
        QString::fromUtf8("加速度 g"),
        QString::fromUtf8("角速度 °/s"),
        QString::fromUtf8("姿态角 °"),
    });
    table->setHorizontalHeaderLabels({
        QString::fromUtf8("X/Roll"),
        QString::fromUtf8("Y/Pitch"),
        QString::fromUtf8("Z/Yaw"),
        QString::fromUtf8("状态"),
    });
    return table;
}

} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
{
    ui->setupUi(this);
    setupWorkspace();
    ui->realtimePanel->setView(ui->stewartView3D);
    ui->logText->setMaximumBlockCount(2000);
    m_periodicUiClock.start();
    for (auto& imu : m_imus) {
        imu = std::make_unique<imu::ImuSerialClient>(this);
    }
    setupLegTable();
    resetPoseSession();
    setupImuUi();
    refreshImuPorts();
    setupCompensationUi();
    setupConnections();
    loadSineMotionPresets();
    loadCompensationModel();
    m_imuUiTimer.start(kImuUiIntervalMs);
}

MainWindow::~MainWindow()
{
    setLowerFkEnabled(false);
    stopCollect();
    closeAllImus();
    closeUdp();
    delete ui;
}

void MainWindow::setupCompensationUi()
{
    const QString defaultModelPath = AppPaths::models().filePath(QStringLiteral("pose_compensation_model.json"));
    ui->compensationModelPathLineEdit->setText(QDir::toNativeSeparators(defaultModelPath));
    loadCompensationModelList();
    ui->compensationEnableCheckBox->setChecked(false);
    ui->compensationEnableCheckBox->setEnabled(false);

    ui->compensationTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    ui->compensationTable->verticalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    for (int row = 0; row < 6; ++row) {
        for (int column = 0; column < 3; ++column) {
            auto* item = new QTableWidgetItem(column == 0 ? QStringLiteral("0") : QStringLiteral("-"));
            if (column != 0) {
                item->setFlags(item->flags() & ~Qt::ItemIsEditable);
            }
            item->setTextAlignment(Qt::AlignCenter);
            ui->compensationTable->setItem(row, column, item);
        }
    }
}

void MainWindow::loadCompensationModelList()
{
    ui->compensationModelCombo->clear();
    const auto configDirectory = AppPaths::models();
    const QStringList fileNames = configDirectory.entryList(
        QStringList() << QStringLiteral("*compensation*.json"), QDir::Files, QDir::Name);
    for (const QString& fileName : fileNames) {
        const QString filePath = configDirectory.absoluteFilePath(fileName);
        QFile file(filePath);
        if (!file.open(QIODevice::ReadOnly)) {
            continue;
        }
        QJsonParseError parseError;
        const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
        if (parseError.error != QJsonParseError::NoError || !document.isObject()
            || document.object().value(QStringLiteral("modelType")).toString()
                   != QStringLiteral("AQPSO-SOFNN")) {
            continue;
        }
        QString displayName = document.object().value(QStringLiteral("modelName")).toString().trimmed();
        if (displayName.isEmpty()) {
            displayName = QFileInfo(fileName).completeBaseName();
        }
        ui->compensationModelCombo->addItem(displayName, filePath);
    }

    const QString defaultPath = AppPaths::models().filePath(QStringLiteral("pose_compensation_model.json"));
    const int defaultIndex = ui->compensationModelCombo->findData(defaultPath);
    if (defaultIndex >= 0) {
        ui->compensationModelCombo->setCurrentIndex(defaultIndex);
    }
    if (ui->compensationModelCombo->currentIndex() >= 0) {
        ui->compensationModelPathLineEdit->setText(QDir::toNativeSeparators(
            ui->compensationModelCombo->currentData().toString()));
    }
}

void MainWindow::loadSineMotionPresets()
{
    ui->sinePresetCombo->clear();
    ui->sinePresetCombo->addItem(QString::fromUtf8("手动输入"));
    m_sineMotionPresets.clear();

    const QString filePath = QDir(QCoreApplication::applicationDirPath())
                                 .filePath(QStringLiteral("config/motion/sine_motion_presets.json"));
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        appendLog("SYS", QString::fromUtf8("未加载周期运动预制参数: %1").arg(filePath));
        return;
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        appendLog("ERR", QString::fromUtf8("周期运动预制参数 JSON 无效: %1").arg(parseError.errorString()));
        return;
    }

    const QJsonArray presets = document.object().value(QStringLiteral("presets")).toArray();
    for (const QJsonValue& presetValue : presets) {
        const QJsonObject presetObject = presetValue.toObject();
        const QString name = presetObject.value(QStringLiteral("name")).toString().trimmed();
        const QJsonArray values = presetObject.value(QStringLiteral("values")).toArray();
        if (name.isEmpty() || values.size() != 25) {
            appendLog("ERR", QString::fromUtf8("跳过无效周期运动预制项: 名称为空或参数数量不是 25"));
            continue;
        }

        SineMotionPreset preset;
        preset.name = name;
        preset.values.reserve(25);
        bool valid = true;
        for (const QJsonValue& value : values) {
            if (!value.isDouble()) {
                valid = false;
                break;
            }
            preset.values.append(static_cast<float>(value.toDouble()));
        }
        if (!valid) {
            appendLog("ERR", QString::fromUtf8("跳过无效周期运动预制项: %1").arg(name));
            continue;
        }
        m_sineMotionPresets.append(preset);
        ui->sinePresetCombo->addItem(name);
    }

    appendLog("SYS", QString::fromUtf8("已加载 %1 个周期运动预制参数").arg(m_sineMotionPresets.size()));
}

void MainWindow::applySineMotionPreset(int comboIndex)
{
    if (comboIndex <= 0 || comboIndex > m_sineMotionPresets.size()) {
        return;
    }

    const QVector<float>& values = m_sineMotionPresets[comboIndex - 1].values;
    const std::array<QDoubleSpinBox*, 6> amplitude = {
        ui->sineZAmplitudeSpinBox, ui->sineAAmplitudeSpinBox, ui->sineBAmplitudeSpinBox,
        ui->sineCAmplitudeSpinBox, ui->sineXAmplitudeSpinBox, ui->sineYAmplitudeSpinBox,
    };
    const std::array<QDoubleSpinBox*, 6> periodOrFrequency = {
        ui->sineZPeriodSpinBox, ui->sineAPeriodSpinBox, ui->sineBPeriodSpinBox,
        ui->sineCPeriodSpinBox, ui->sineXPeriodSpinBox, ui->sineYPeriodSpinBox,
    };
    const std::array<QDoubleSpinBox*, 6> phase = {
        ui->sineZPhaseSpinBox, ui->sineAPhaseSpinBox, ui->sineBPhaseSpinBox,
        ui->sineCPhaseSpinBox, ui->sineXPhaseSpinBox, ui->sineYPhaseSpinBox,
    };
    const std::array<QDoubleSpinBox*, 6> offset = {
        ui->sineZOffsetSpinBox, ui->sineAOffsetSpinBox, ui->sineBOffsetSpinBox,
        ui->sineCOffsetSpinBox, ui->sineXOffsetSpinBox, ui->sineYOffsetSpinBox,
    };
    for (int axis = 0; axis < 6; ++axis) {
        amplitude[axis]->setValue(values[axis * 4]);
        periodOrFrequency[axis]->setValue(values[axis * 4 + 1]);
        phase[axis]->setValue(values[axis * 4 + 2]);
        offset[axis]->setValue(values[axis * 4 + 3]);
    }
    ui->sineTimeSpinBox->setValue(values[24]);
    appendLog("SYS", QString::fromUtf8("已应用周期运动预制参数: %1")
                         .arg(m_sineMotionPresets[comboIndex - 1].name));
}

void MainWindow::setupImuUi()
{
    m_imuWidgets[0] = {
        ui->imuProtocolCombo,
        ui->imuPortCombo,
        ui->imuRefreshButton,
        ui->imuBaudSpinBox,
        ui->imuOpenButton,
        ui->imuCloseButton,
        ui->imuConfigButton,
        ui->imuStatusLabel,
        ui->imuTable,
    };

    ui->imuConnectionGroup->setTitle(QString::fromUtf8("IMU1  ANO DT"));
    ui->imuProtocolCombo->setCurrentIndex(2);
    ui->imuBaudSpinBox->setValue(kAnoDtDefaultBaud);
    ui->imuConfigButton->setEnabled(false);

    for (int channel = 1; channel < kImuChannelCount; ++channel) {
        auto* group = new QGroupBox(ui->imuTab);
        group->setTitle(channel == 1
                            ? QString::fromUtf8("IMU%1  ANO DT").arg(channel + 1)
                            : QString::fromUtf8("IMU%1  HWT6033 USB-CAN").arg(channel + 1));
        auto* outerLayout = new QVBoxLayout(group);
        auto* connectionLayout = new QHBoxLayout();
        auto* protocolLabel = new QLabel(QString::fromUtf8("协议"), group);
        auto* protocolCombo = new QComboBox(group);
        addImuProtocolItems(protocolCombo);
        protocolCombo->setCurrentIndex(channel == 1 ? 2 : 1);
        auto* portLabel = new QLabel(QString::fromUtf8("串口"), group);
        auto* portCombo = new QComboBox(group);
        auto* refreshButton = new QPushButton(QString::fromUtf8("刷新"), group);
        auto* baudLabel = new QLabel(QString::fromUtf8("波特率"), group);
        auto* baudSpinBox = new QSpinBox(group);
        baudSpinBox->setMinimum(1200);
        baudSpinBox->setMaximum(4000000);
        baudSpinBox->setValue(channel == 1 ? kAnoDtDefaultBaud : kHwt6033DefaultBaud);
        auto* openButton = new QPushButton(QString::fromUtf8("打开 IMU"), group);
        auto* closeButton = new QPushButton(QString::fromUtf8("关闭"), group);
        auto* configButton = new QPushButton(QString::fromUtf8("配置 100Hz"), group);
        configButton->setEnabled(channel != 1);
        auto* statusLabel = new QLabel(QString::fromUtf8("未连接"), group);
        statusLabel->setMinimumWidth(220);
        statusLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);

        connectionLayout->addWidget(protocolLabel);
        connectionLayout->addWidget(protocolCombo);
        connectionLayout->addWidget(portLabel);
        connectionLayout->addWidget(portCombo, 1);
        connectionLayout->addWidget(refreshButton);
        connectionLayout->addWidget(baudLabel);
        connectionLayout->addWidget(baudSpinBox);
        connectionLayout->addWidget(openButton);
        connectionLayout->addWidget(closeButton);
        connectionLayout->addWidget(configButton);
        connectionLayout->addWidget(statusLabel, 2);

        auto* table = createImuTable(group);
        outerLayout->addLayout(connectionLayout);
        outerLayout->addWidget(table);

        ui->imuLayout->insertWidget(ui->imuLayout->count() - 1, group);
        m_imuWidgets[channel] = {
            protocolCombo,
            portCombo,
            refreshButton,
            baudSpinBox,
            openButton,
            closeButton,
            configButton,
            statusLabel,
            table,
        };
    }

    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        auto& widgets = m_imuWidgets[channel];
        auto* table = widgets.table;
        auto* recordingLayout = new QHBoxLayout;
        widgets.recordStartButton = new QPushButton(QString::fromUtf8("开始保存"));
        widgets.recordStopButton = new QPushButton(QString::fromUtf8("停止保存"));
        widgets.recordStatusLabel = new QLabel(QString::fromUtf8("未录制"));
        widgets.recordStartButton->setEnabled(false);
        widgets.recordStopButton->setEnabled(false);
        widgets.recordStatusLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
        recordingLayout->addWidget(widgets.recordStartButton);
        recordingLayout->addWidget(widgets.recordStopButton);
        recordingLayout->addWidget(widgets.recordStatusLabel, 1);
        auto* layout = qobject_cast<QVBoxLayout*>(table->parentWidget()->layout());
        layout->insertLayout(layout->indexOf(table), recordingLayout);

        table->setRowCount(8);
        table->setVerticalHeaderLabels({
            QString::fromUtf8("加速度 g"), QString::fromUtf8("角速度 °/s"),
            QString::fromUtf8("姿态角 °"), QString::fromUtf8("SCH16T 角速度 rad/s"),
            QString::fromUtf8("ADXL355 H1 加速度 g"), QString::fromUtf8("ADXL355 H2 加速度 g"),
            QString::fromUtf8("ADXL355 H4 加速度 g"), QString::fromUtf8("ADXL355 H3 加速度 g"),
        });
        for (int row = 0; row < table->rowCount(); ++row) {
            for (int col = 0; col < table->columnCount(); ++col) {
                table->setItem(row, col, new QTableWidgetItem("-"));
            }
        }
        for (int row = 3; row < table->rowCount(); ++row) table->hideRow(row);
        table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        table->verticalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table->setMinimumHeight(132);
    }
}

void MainWindow::setupConnections()
{
    m_scriptTimer.setSingleShot(true);
    m_scriptTimer.setTimerType(Qt::PreciseTimer);
    connect(&m_scriptTimer, &QTimer::timeout, this, &MainWindow::advanceMotionScript);
    connect(ui->scriptLoadButton, &QPushButton::clicked, this, &MainWindow::loadMotionScript);
    connect(ui->scriptStartButton, &QPushButton::clicked, this, &MainWindow::startMotionScript);
    connect(ui->scriptStopButton, &QPushButton::clicked, this, [this]() { stopMotionScript(QString::fromUtf8("已停止脚本；平台运动未自动停止")); });
    connect(&m_targetState, &stewart::TargetState::targetUpdated,
            ui->realtimePanel, &stewart::RealtimePanel::setTarget);
    connect(ui->bindButton, &QPushButton::clicked, this, &MainWindow::bindUdp);
    connect(ui->closeButton, &QPushButton::clicked, this, &MainWindow::closeUdp);
    const auto connectOutputFolder = [this](QPushButton* button, AppPaths::Recording kind) {
        const QDir directory = AppPaths::recordingDirectory(kind);
        button->setToolTip(QDir::toNativeSeparators(directory.absolutePath()));
        connect(button, &QPushButton::clicked, this, [this, directory]() {
            QString error;
            if (!AppPaths::ensureRecordingDirectory(directory, &error)
                || !QDesktopServices::openUrl(QUrl::fromLocalFile(directory.absolutePath()))) {
                QMessageBox::warning(this, QString::fromUtf8("打开采集目录失败"),
                    error.isEmpty() ? directory.absolutePath() : error);
            }
        });
    };
    connectOutputFolder(ui->browseLowerCsvButton, AppPaths::Recording::LowerLeg);
    connectOutputFolder(ui->browseUpperCsvButton, AppPaths::Recording::UpperLeg);
    connectOutputFolder(ui->lowerFkBrowseButton, AppPaths::Recording::LowerPose);
    connectOutputFolder(ui->scriptOutputButton, AppPaths::Recording::ScriptStatic);
    connectOutputFolder(ui->imuOutputButton, AppPaths::Recording::Imu);
    connect(ui->startCollectButton, &QPushButton::clicked, this, &MainWindow::startCollect);
    connect(ui->stopCollectButton, &QPushButton::clicked, this, &MainWindow::stopCollect);
    connect(ui->lowerFkEnabledCheckBox, &QCheckBox::toggled, this, &MainWindow::setLowerFkEnabled);
    connect(ui->lowerFkGeometryButton, &QPushButton::clicked, this, &MainWindow::editLowerFkGeometry);
    connect(ui->clearLogButton, &QPushButton::clicked, ui->logText, &QPlainTextEdit::clear);
    m_lowerEncoderZeroTimer.setSingleShot(true);
    m_lowerEncoderZeroTimer.setTimerType(Qt::PreciseTimer);
    connect(ui->lowerEncoderZeroButton, &QPushButton::clicked, this, &MainWindow::startLowerEncoderZero);
    connect(&m_lowerEncoderZeroTimer, &QTimer::timeout, this, &MainWindow::finishLowerEncoderZero);
    connect(ui->lowerPlatformIpLineEdit, &QLineEdit::textChanged, this, &MainWindow::invalidateLowerEncoderZero);
    connect(ui->lowerPlatformPortSpinBox, QOverload<int>::of(&QSpinBox::valueChanged),
            this, &MainWindow::invalidateLowerEncoderZero);
    connect(ui->lowerPlatformEnabledCheckBox, &QCheckBox::toggled, this, &MainWindow::invalidateLowerEncoderZero);

    const auto refreshSources = [this]() {
        m_sources[LowerPlatform] = {QHostAddress(ui->lowerPlatformIpLineEdit->text().trimmed()),
            quint16(ui->lowerPlatformPortSpinBox->value()), ui->lowerPlatformEnabledCheckBox->isChecked()};
        m_sources[UpperPlatform] = {QHostAddress(ui->upperPlatformIpLineEdit->text().trimmed()),
            quint16(ui->upperPlatformPortSpinBox->value()), ui->upperPlatformEnabledCheckBox->isChecked()};
    };
    for (auto* edit : {ui->lowerPlatformIpLineEdit, ui->upperPlatformIpLineEdit})
        connect(edit, &QLineEdit::textChanged, this, refreshSources);
    for (auto* spin : {ui->lowerPlatformPortSpinBox, ui->upperPlatformPortSpinBox})
        connect(spin, QOverload<int>::of(&QSpinBox::valueChanged), this, refreshSources);
    for (auto* box : {ui->lowerPlatformEnabledCheckBox, ui->upperPlatformEnabledCheckBox})
        connect(box, &QCheckBox::toggled, this, refreshSources);
    refreshSources();
    const auto refreshLegParameters = [this] {
        m_legParameters = currentLegParameters();
        m_legError.clear();
        LegLengthCalculator::validate(m_legParameters, &m_legError);
    };
    for (auto* spin : {ui->leadSpinBox, ui->reductionSpinBox, ui->pulsesSpinBox,
                       ui->offsetSpinBox, ui->lowerLegScaleSpinBox})
        connect(spin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, refreshLegParameters);
    connect(ui->lowerLegDirectionCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, refreshLegParameters);
    refreshLegParameters();


    connect(&m_udp, &UdpClient::bound, this, [this](quint16 port) {
        ui->statusLabel->setText(QString::fromUtf8("\xE5\xB7\xB2\xE7\xBB\x91\xE5\xAE\x9A 0.0.0.0:%1").arg(port));
        appendLog("SYS", QString::fromUtf8("UDP \xE5\xB7\xB2\xE6\x89\x93\xE5\xBC\x80\xEF\xBC\x8C\xE6\x9C\xAC\xE5\x9C\xB0\xE7\xAB\xAF\xE5\x8F\xA3 %1").arg(port));
    });
    connect(&m_udp, &UdpClient::closed, this, [this]() {
        invalidateLowerEncoderZero();
        ui->statusLabel->setText("\u672A\u7ED1\u5B9A");
        appendLog("SYS", "UDP \u5DF2\u5173\u95ED");
    });
    connect(&m_udp, &UdpClient::socketError, this, [this](const QString& message) {
        appendLog("ERR", message);
    });
    connect(&m_udp, &UdpClient::datagramReceived, this, &MainWindow::onDatagramReceived);

    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        const auto& widgets = m_imuWidgets[channel];
        auto* client = m_imus[channel].get();
        connect(widgets.refreshButton, &QPushButton::clicked, this, &MainWindow::refreshImuPorts);
        connect(widgets.openButton, &QPushButton::clicked, this, [this, channel]() { openImu(channel); });
        connect(widgets.closeButton, &QPushButton::clicked, this, [this, channel]() { closeImu(channel); });
        connect(widgets.recordStartButton, &QPushButton::clicked, this, [this, channel]() { startImuRecording(channel); });
        connect(widgets.recordStopButton, &QPushButton::clicked, this, [this, channel]() { stopImuRecording(channel); });
        connect(widgets.configButton, &QPushButton::clicked, this, [this, channel]() { configureImu(channel); });
        connect(widgets.protocolCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, channel](int) {
            if (m_scriptSequence.running() && channel == m_scriptImuChannel) stopMotionScript(QString::fromUtf8("IMU 协议已更改，脚本已停止"));
            stopImuRecording(channel);
            const imu::ImuProtocol protocol = currentImuProtocol(channel);
            m_imus[channel]->setProtocol(protocol);
            m_imuStates[channel] = ImuChannelState{};
            m_imuStates[channel].uiDirty = true;
            m_imuWidgets[channel].configButton->setEnabled(
                protocol != imu::ImuProtocol::AnoDt && protocol != imu::ImuProtocol::AnoDtV8);
            const int baud = protocol == imu::ImuProtocol::AnoDtV8 ? kAnoV8DefaultBaud
                : protocol == imu::ImuProtocol::AnoDt ? kAnoDtDefaultBaud : kHwt6033DefaultBaud;
            m_imuWidgets[channel].baudSpinBox->setValue(baud);
        });
        connect(client, &imu::ImuSerialClient::opened, this, [this, channel](const QString& portName, qint32 baudRate) {
            m_imuWidgets[channel].recordStartButton->setEnabled(true);
            m_imuWidgets[channel].statusLabel->setText(QString::fromUtf8("已打开 %1 @ %2").arg(portName).arg(baudRate));
            appendLog(QString::fromUtf8("IMU%1").arg(channel + 1),
                      QString::fromUtf8("串口已打开: %1 @ %2").arg(portName).arg(baudRate));
        });
        connect(client, &imu::ImuSerialClient::closed, this, [this, channel]() {
            if (m_scriptSequence.running() && channel == m_scriptImuChannel) stopMotionScript(QString::fromUtf8("IMU 已断开，脚本已停止"));
            m_imuStates[channel] = ImuChannelState{};
            m_imuStates[channel].uiDirty = true;
            stopImuRecording(channel);
            m_imuWidgets[channel].recordStartButton->setEnabled(false);
            m_imuWidgets[channel].statusLabel->setText(QString::fromUtf8("未连接"));
            appendLog(QString::fromUtf8("IMU%1").arg(channel + 1), QString::fromUtf8("串口已关闭"));
        });
        connect(client, &imu::ImuSerialClient::bytesReceived, this, [this, channel](qint64 totalBytes, const QByteArray& chunk) {
            auto& state = m_imuStates[channel];
            state.bytesReceived = totalBytes;
            state.recentBytes.append(chunk);
            if (state.recentBytes.size() > 128) {
                state.recentBytes = state.recentBytes.right(128);
            }
            state.lastChunk = state.recentBytes.right(64);
            state.uiDirty = true;
        });
        connect(client, &imu::ImuSerialClient::frameRejected, this, [this, channel](const QString& reason, const QByteArray& frame) {
            auto& state = m_imuStates[channel];
            state.lastRejectReason = reason;
            state.lastRejectedFrame = frame;
            state.uiDirty = true;
        });
        connect(client, &imu::ImuSerialClient::serialError, this, [this, channel](const QString& message) {
            m_imuWidgets[channel].statusLabel->setText(message);
            appendLog("ERR", QString::fromUtf8("IMU%1: %2").arg(channel + 1).arg(message));
        });
        connect(client, &imu::ImuSerialClient::sampleUpdated, this, [this, channel](const imu::ImuSample& sample) {
            onImuSampleUpdated(channel, sample);
        });
        connect(client, &imu::ImuSerialClient::measurementDecoded, this,
                [this, channel](const imu::ImuSample& sample, quint8 frameId) {
            m_imuRecorders[channel].appendSample(sample, frameId);
        });
    }
    connect(&m_imuUiTimer, &QTimer::timeout, this, &MainWindow::updateImuUi);

    connect(ui->getInfoButton, &QPushButton::clicked, this, [this]() { sendPacket(rwcontrol::buildGetInfo(), "\u67E5\u8BE2\u5E73\u53F0\u4FE1\u606F"); });
    connect(ui->resetButton, &QPushButton::clicked, this, [this]() { sendPacket(rwcontrol::buildPlatformReset(), "\u5E73\u53F0\u590D\u4F4D"); });
    connect(ui->middleButton, &QPushButton::clicked, this, [this]() { sendPacket(rwcontrol::buildPlatformToMiddle(), "\u5E73\u53F0\u5230\u4E2D\u4F4D"); });
    connect(ui->topButton, &QPushButton::clicked, this, [this]() { sendPacket(rwcontrol::buildPlatformToTop(), "\u5E73\u53F0\u5230\u9876"); });
    connect(ui->stopButton, &QPushButton::clicked, this, [this]() {
        stopMotionScript(QString::fromUtf8("平台停止指令触发，脚本已停止"));
        if (sendPacket(rwcontrol::buildPlatformStop(), "\u505C\u6B62\u8FD0\u52A8")) {
            ui->realtimePanel->stopCommand();
        }
    });
    connect(ui->safetyEnableButton, &QPushButton::clicked, this, [this]() { sendPacket(rwcontrol::buildSafetyGrating(true), "\u4F7F\u80FD\u5B89\u5168\u5149\u6805"); });
    connect(ui->safetyDisableButton, &QPushButton::clicked, this, [this]() { sendPacket(rwcontrol::buildSafetyGrating(false), "\u5931\u80FD\u5B89\u5168\u5149\u6805"); });

    connect(ui->axisJogButton, &QPushButton::clicked, this, [this]() {
        sendPacket(
            rwcontrol::buildAxisJog(
                static_cast<quint8>(ui->axisSpinBox->value()),
                static_cast<quint8>(ui->axisIncrementSpinBox->value()),
                ui->axisDirectionCombo->currentIndex() == 0),
            "\u8F74\u70B9\u52A8");
    });
    connect(ui->poseJogButton, &QPushButton::clicked, this, [this]() {
        sendPacket(
            rwcontrol::buildPoseJog(
                static_cast<quint8>(ui->poseAxisSpinBox->value()),
                static_cast<quint8>(ui->posePositionIncrementSpinBox->value()),
                static_cast<quint8>(ui->poseAttitudeIncrementSpinBox->value()),
                ui->poseDirectionCombo->currentIndex() == 0),
            "\u4F4D\u59FF\u70B9\u52A8");
    });
    connect(ui->f3SendButton, &QPushButton::clicked, this, &MainWindow::sendFollow3);
    connect(ui->f6SendButton, &QPushButton::clicked, this, &MainWindow::sendFollow6);
    connect(ui->compensationBrowseButton, &QPushButton::clicked,
            this, &MainWindow::browseCompensationModel);
    connect(ui->compensationLoadButton, &QPushButton::clicked,
            this, &MainWindow::loadCompensationModel);
    connect(ui->compensationModelCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int index) {
                if (index < 0) {
                    return;
                }
                ui->compensationModelPathLineEdit->setText(
                    QDir::toNativeSeparators(ui->compensationModelCombo->itemData(index).toString()));
                loadCompensationModel();
            });
    connect(ui->compensationPreviewButton, &QPushButton::clicked,
            this, [this]() { previewCompensation(true); });
    connect(ui->compensationSendButton, &QPushButton::clicked,
            this, &MainWindow::sendCompensatedPose);
    connect(ui->compensationEnableCheckBox, &QCheckBox::toggled,
            this, [this]() { previewCompensation(false); });
    connect(ui->compensationTable, &QTableWidget::itemChanged,
            this, [this](QTableWidgetItem* item) {
                if (!m_updatingCompensationTable && item && item->column() == 0) {
                    previewCompensation(false);
                }
            });
    connect(ui->sineMotionSendButton, &QPushButton::clicked, this, &MainWindow::sendSineMotion);
    connect(ui->realtimeAxisSendButton, &QPushButton::clicked, this, &MainWindow::sendRealtimeAxis);
    connect(ui->realtimePoseSendButton, &QPushButton::clicked, this, &MainWindow::sendRealtimePose);
    connect(ui->sinePresetCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::applySineMotionPreset);
    connect(ui->sendCustomButton, &QPushButton::clicked, this, &MainWindow::sendCustomPacket);

    connect(ui->chartWindowSamplesRadio, &QRadioButton::toggled, this, &MainWindow::onChartWindowChanged);
    connect(ui->chartWindowSecondsRadio, &QRadioButton::toggled, this, &MainWindow::onChartWindowChanged);
    connect(ui->chartWindowSamplesSpin, QOverload<int>::of(&QSpinBox::valueChanged),
            this, [this](int){ onChartWindowChanged(); });
    connect(ui->chartWindowSecondsSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, [this](double){ onChartWindowChanged(); });
    connect(ui->chartClearButton, &QPushButton::clicked, this, [this]() {
        ui->chartPanel->clearAll();
    });
    onChartWindowChanged();
}

void MainWindow::onChartWindowChanged()
{
    const auto mode = ui->chartWindowSamplesRadio->isChecked()
                          ? stewart::TimeSeriesChart::WindowMode::LastNSamples
                          : stewart::TimeSeriesChart::WindowMode::LastTSeconds;
    ui->chartPanel->setWindowMode(mode,
                                   ui->chartWindowSamplesSpin->value(),
                                   ui->chartWindowSecondsSpin->value());
}

bool MainWindow::shouldUpdatePeriodicUi(int platform)
{
    if (!m_periodicUiClock.isValid()) {
        m_periodicUiClock.start();
        m_lastPeriodicUiMs.fill(-1);
    }

    const qint64 nowMs = m_periodicUiClock.elapsed();
    if (m_lastPeriodicUiMs[platform] < 0 || nowMs - m_lastPeriodicUiMs[platform] >= kPeriodicUiMinIntervalMs) {
        m_lastPeriodicUiMs[platform] = nowMs;
        return true;
    }
    return false;
}

void MainWindow::setupLegTable()
{
    const std::array<QTableWidget*, kPlatformCount> tables = {ui->lowerLegTable, ui->upperLegTable};
    for (QTableWidget* table : tables) {
        table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        table->verticalHeader()->setVisible(false);
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table->setSelectionBehavior(QAbstractItemView::SelectRows);

        for (int row = 0; row < 6; ++row) {
            table->setItem(row, 0, new QTableWidgetItem(QString("L%1").arg(row + 1)));
            for (int column = 1; column < table->columnCount(); ++column) {
                table->setItem(row, column, new QTableWidgetItem("-"));
            }
            if (table == ui->lowerLegTable) {
                const int motor = LegLengthCalculator::lowerMotorForLeg[row] + 1;
                table->item(row, 1)->setToolTip(QStringLiteral("P%1").arg(motor));
                table->item(row, 2)->setToolTip(QStringLiteral("T%1").arg(motor));
            }
        }
    }
}

void MainWindow::bindUdp()
{
    QString error;
    if (!m_udp.bind(static_cast<quint16>(ui->localPortSpinBox->value()), &error)) {
        QMessageBox::warning(this, "UDP \u6253\u5F00\u5931\u8D25", error);
    }
}

void MainWindow::closeUdp()
{
    stopMotionScript(QString::fromUtf8("UDP 已关闭，脚本已停止"));
    m_udp.close();
}

void MainWindow::refreshImuPorts()
{
    std::array<QString, kImuChannelCount> currentPorts;
    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        auto* combo = m_imuWidgets[channel].portCombo;
        currentPorts[channel] = combo->currentData().toString();
        if (currentPorts[channel].isEmpty()) {
            currentPorts[channel] = combo->currentText().section(' ', 0, 0);
        }
        combo->clear();
    }

    const QList<QSerialPortInfo> ports = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo& port : ports) {
        const QString description = port.description().isEmpty()
                                        ? port.portName()
                                        : QString("%1  %2").arg(port.portName(), port.description());
        for (int channel = 0; channel < kImuChannelCount; ++channel) {
            m_imuWidgets[channel].portCombo->addItem(description, port.portName());
        }
    }

    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        auto* combo = m_imuWidgets[channel].portCombo;
        const int index = combo->findData(currentPorts[channel]);
        if (index >= 0) {
            combo->setCurrentIndex(index);
        } else if (combo->count() > channel) {
            combo->setCurrentIndex(channel);
        }
    }
}

void MainWindow::openImu(int channel)
{
    if (channel < 0 || channel >= kImuChannelCount) {
        return;
    }

    auto& state = m_imuStates[channel];
    state = ImuChannelState{};
    m_imus[channel]->setProtocol(currentImuProtocol(channel));

    const auto& widgets = m_imuWidgets[channel];
    QString portName = widgets.portCombo->currentData().toString();
    if (portName.isEmpty()) {
        portName = widgets.portCombo->currentText().section(' ', 0, 0);
    }
    if (portName.isEmpty()) {
        QMessageBox::warning(this, QString::fromUtf8("IMU%1 串口错误").arg(channel + 1), QString::fromUtf8("未找到可用串口"));
        return;
    }

    QString error;
    if (!m_imus[channel]->open(portName, widgets.baudSpinBox->value(), &error)) {
        QMessageBox::warning(this, QString::fromUtf8("IMU%1 打开失败").arg(channel + 1), error);
    }
}

void MainWindow::closeImu(int channel)
{
    if (channel < 0 || channel >= kImuChannelCount) {
        return;
    }

    m_imus[channel]->close();
}

void MainWindow::closeAllImus()
{
    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        closeImu(channel);
    }
}

void MainWindow::startImuRecording(int channel)
{
    auto& recorder = m_imuRecorders[channel];
    if (!m_imus[channel]->isOpen() || recorder.sessionOpen()) return;

    auto& widgets = m_imuWidgets[channel];
    QString error;
    const QString path = AppPaths::recordingPath(AppPaths::Recording::Imu, {}, &error,
                                                QStringLiteral("imu%1").arg(channel + 1));
    if (path.isEmpty() || !recorder.start(path, channel, &error)) {
        recorder.stop();
        recorder.takeError();
        widgets.recordStatusLabel->setText(QString::fromUtf8("无法开始保存（%1）").arg(error));
        widgets.recordStatusLabel->setToolTip({});
        appendLog("ERR", QString::fromUtf8("IMU%1 保存失败 %2").arg(channel + 1).arg(error));
        return;
    }
    widgets.recordStartButton->setEnabled(false);
    widgets.recordStopButton->setEnabled(true);
    widgets.recordStatusLabel->setText(QString::fromUtf8("正在保存 %1").arg(QFileInfo(path).fileName()));
    widgets.recordStatusLabel->setToolTip(QDir::toNativeSeparators(path));
    appendLog("SYS", QString::fromUtf8("IMU%1 独立保存至 %2").arg(channel + 1).arg(QDir::toNativeSeparators(path)));
}

void MainWindow::stopImuRecording(int channel, const QString& failure)
{
    auto& recorder = m_imuRecorders[channel];
    auto& widgets = m_imuWidgets[channel];
    if (!recorder.sessionOpen()) return;

    recorder.stop();
    const QString writeError = recorder.takeError();
    const QString error = failure.isEmpty() ? writeError : failure;
    const int rows = recorder.writtenRows();
    widgets.recordStopButton->setEnabled(false);
    widgets.recordStartButton->setEnabled(m_imus[channel]->isOpen());
    const QString summary = QString::fromUtf8("%1，已保存 %2 行")
        .arg(QFileInfo(recorder.filePath()).fileName()).arg(rows);
    widgets.recordStatusLabel->setText(error.isEmpty() ? summary
        : QString::fromUtf8("保存失败（%1） · %2").arg(error, summary));
    if (!error.isEmpty()) {
        appendLog("ERR", QString::fromUtf8("IMU%1 独立保存失败 %2").arg(channel + 1).arg(error));
    }
}

void MainWindow::configureImu(int channel)
{
    if (channel < 0 || channel >= kImuChannelCount) {
        return;
    }

    const auto protocol = currentImuProtocol(channel);
    if (protocol == imu::ImuProtocol::AnoDt || protocol == imu::ImuProtocol::AnoDtV8
        || m_imuStates[channel].latestSample.protocol == imu::ImuProtocol::AnoDtV8) {
        appendLog(QString::fromUtf8("IMU%1").arg(channel + 1),
                  QString::fromUtf8("ANO DT 使用自身输出协议，无需发送 HWT6033 配置帧"));
        return;
    }
    sendImuPayload(channel, QByteArray::fromHex("FFAA6988B5000000"), QString::fromUtf8("解锁"));
    sendImuPayload(channel, QByteArray::fromHex("FFAA020E00000000"), QString::fromUtf8("输出 ACC+GYRO+ANGLE"));
    sendImuPayload(channel, QByteArray::fromHex("FFAA030900000000"), QString::fromUtf8("100Hz"));
    sendImuPayload(channel, QByteArray::fromHex("FFAA000000000000"), QString::fromUtf8("保存"));
}

void MainWindow::sendImuPayload(int channel, const QByteArray& payload, const QString& label)
{
    if (channel < 0 || channel >= kImuChannelCount) {
        return;
    }

    QString error;
    if (!m_imus[channel]->sendPayload(payload, &error)) {
        QMessageBox::warning(this, QString::fromUtf8("IMU%1 发送失败").arg(channel + 1), error);
        return;
    }
    appendLog(QString::fromUtf8("IMU%1 TX").arg(channel + 1), QString("%1  %2").arg(label, rwcontrol::toHex(payload)));
}

imu::ImuProtocol MainWindow::currentImuProtocol(int channel) const
{
    if (channel < 0 || channel >= kImuChannelCount) {
        return imu::ImuProtocol::Auto;
    }

    switch (m_imuWidgets[channel].protocolCombo->currentIndex()) {
    case 1:
        return imu::ImuProtocol::Hwt6033;
    case 2:
        return imu::ImuProtocol::AnoDt;
    case 3:
        return imu::ImuProtocol::AnoDtV8;
    case 0:
    default:
        return imu::ImuProtocol::Auto;
    }
}

QVector<CsvRecorder::ImuSnapshot> MainWindow::currentImuSnapshots() const
{
    QVector<CsvRecorder::ImuSnapshot> snapshots;
    snapshots.reserve(kImuChannelCount);
    const qint64 now = m_periodicUiClock.elapsed();
    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        const auto& state = m_imuStates[channel];
        CsvRecorder::ImuSnapshot snapshot;
        snapshot.valid = m_imus[channel]->isOpen() && state.hasSample
            && (state.latestSample.protocol != imu::ImuProtocol::AnoDtV8 || now - state.lastSampleMs <= kAnoV8MaxAgeMs);
        if (snapshot.valid) {
            snapshot.sample = state.latestSample;
        }
        snapshots.append(snapshot);
    }
    return snapshots;
}

bool MainWindow::ensureUdpBound()
{
    if (m_udp.isBound()) {
        return true;
    }
    bindUdp();
    return m_udp.isBound();
}

bool MainWindow::targetEndpoint(QHostAddress* host, quint16* port)
{
    const QHostAddress address(ui->targetIpLineEdit->text().trimmed());
    if (address.isNull()) {
        QMessageBox::warning(this, "\u76EE\u6807\u5730\u5740\u9519\u8BEF", "\u63A7\u5236\u677F IP \u5730\u5740\u683C\u5F0F\u4E0D\u6B63\u786E");
        return false;
    }
    *host = address;
    *port = static_cast<quint16>(ui->targetPortSpinBox->value());
    return true;
}

bool MainWindow::sendPacket(const QByteArray& packet, const QString& label, bool tracksTrajectory)
{
    if (!ensureUdpBound()) {
        return false;
    }

    QHostAddress host;
    quint16 port = 0;
    if (!targetEndpoint(&host, &port)) {
        return false;
    }

    QString error;
    if (!m_udp.send(packet, host, port, &error)) {
        QMessageBox::warning(this, "\u53D1\u9001\u5931\u8D25", error);
        return false;
    }

    if (tracksTrajectory) {
        m_commandHost = host;
        m_commandPort = port;
    } else if (host == m_commandHost && port == m_commandPort
               && packet != rwcontrol::buildGetInfo()) {
        m_commandHost.clear();
    }
    appendLog("TX", QString("%1 -> %2:%3  %4").arg(label, host.toString()).arg(port).arg(rwcontrol::toHex(packet)));
    return true;
}

void MainWindow::sendCustomPacket()
{
    QString error;
    const QByteArray packet = rwcontrol::fromHexString(ui->customHexEdit->toPlainText(), &error);
    if (packet.isEmpty()) {
        QMessageBox::warning(this, "\u5341\u516D\u8FDB\u5236\u9519\u8BEF", error);
        return;
    }
    sendPacket(packet, "\u81EA\u5B9A\u4E49\u62A5\u6587");
}

void MainWindow::sendFollow3()
{
    const quint8 cmd = currentCommandFromCombo(ui->follow3ModeCombo->currentText());
    const float v1 = static_cast<float>(ui->f3Value1SpinBox->value());
    const float v2 = static_cast<float>(ui->f3Value2SpinBox->value());
    const float v3 = static_cast<float>(ui->f3Value3SpinBox->value());
    const quint8 speed = static_cast<quint8>(ui->f3SpeedSpinBox->value());
    const QByteArray packet = rwcontrol::buildFollow3(cmd, v1, v2, v3, speed);
    if (sendPacket(packet, rwcontrol::commandName(cmd), true)) {
        m_targetState.captureFollow3(cmd, v1, v2, v3, speed);
    }
    insertCollectionSeparator(QString("FOLLOW3 %1 v1=%2 v2=%3 v3=%4").arg(rwcontrol::commandName(cmd)).arg(v1).arg(v2).arg(v3));
}

void MainWindow::sendFollow6()
{
    const quint8 cmd = currentCommandFromCombo(ui->follow6ModeCombo->currentText());
    const QVector<float> values = {
        static_cast<float>(ui->f6Value1SpinBox->value()),
        static_cast<float>(ui->f6Value2SpinBox->value()),
        static_cast<float>(ui->f6Value3SpinBox->value()),
        static_cast<float>(ui->f6Value4SpinBox->value()),
        static_cast<float>(ui->f6Value5SpinBox->value()),
        static_cast<float>(ui->f6Value6SpinBox->value()),
    };
    const quint8 speed = static_cast<quint8>(ui->f6SpeedSpinBox->value());
    if (sendPacket(rwcontrol::buildFollow6(cmd, values, speed), rwcontrol::commandName(cmd), true)) {
        m_targetState.captureFollow6(cmd, values, speed);
    }
    insertCollectionSeparator(QString("FOLLOW6 %1 v1=%2 v2=%3 v3=%4 v4=%5 v5=%6 v6=%7")
                                   .arg(rwcontrol::commandName(cmd))
                                   .arg(values[0]).arg(values[1]).arg(values[2])
                                   .arg(values[3]).arg(values[4]).arg(values[5]));
}

void MainWindow::browseCompensationModel()
{
    const QString selected = QFileDialog::getOpenFileName(
        this, QString::fromUtf8("选择位姿补偿模型"),
        QFileInfo(ui->compensationModelPathLineEdit->text()).absolutePath(),
        QString::fromUtf8("JSON 模型 (*.json);;所有文件 (*.*)"));
    if (!selected.isEmpty()) {
        ui->compensationModelPathLineEdit->setText(QDir::toNativeSeparators(selected));
        loadCompensationModel();
    }
}

void MainWindow::loadCompensationModel()
{
    const QString path = QDir::fromNativeSeparators(
        ui->compensationModelPathLineEdit->text().trimmed());
    QString error;
    if (!m_poseCompensator.loadFromJson(path, &error)) {
        ui->compensationEnableCheckBox->setChecked(false);
        ui->compensationEnableCheckBox->setEnabled(false);
        ui->compensationModelStatusLabel->setText(QString::fromUtf8("模型无效：%1").arg(error));
        ui->compensationModelStatusLabel->setStyleSheet(QStringLiteral("color: #b00020;"));
        appendLog("ERR", QString::fromUtf8("位姿补偿模型加载失败: %1").arg(error));
        previewCompensation(false);
        return;
    }

    ui->compensationEnableCheckBox->setEnabled(true);
    ui->compensationModelStatusLabel->setText(
        QString::fromUtf8("模型已加载并通过自检（%1 条规则）").arg(m_poseCompensator.ruleCount()));
    ui->compensationModelStatusLabel->setStyleSheet(QStringLiteral("color: #137333;"));
    appendLog("SYS", QString::fromUtf8("位姿补偿模型已加载并通过自检: %1").arg(path));
    previewCompensation(false);
}

bool MainWindow::previewCompensation(bool showErrorDialog)
{
    stewart::PoseCompensator::Pose command{};
    for (int axis = 0; axis < 6; ++axis) {
        bool ok = false;
        const QString text = ui->compensationTable->item(axis, 0)->text().trimmed();
        command[axis] = text.toDouble(&ok);
        if (!ok || !std::isfinite(command[axis]) || std::abs(command[axis]) > 100000.0) {
            const QString error = QString::fromUtf8("%1 的原始指令不是有效数值")
                                      .arg(ui->compensationTable->verticalHeaderItem(axis)->text());
            m_compensationOutsideRange = false;
            m_updatingCompensationTable = true;
            for (int row = 0; row < 6; ++row) {
                ui->compensationTable->item(row, 1)->setText(QStringLiteral("-"));
                ui->compensationTable->item(row, 2)->setText(QStringLiteral("-"));
            }
            m_updatingCompensationTable = false;
            ui->compensationRangeLabel->setText(error);
            ui->compensationRangeLabel->setStyleSheet(QStringLiteral("color: #b00020;"));
            if (showErrorDialog) {
                QMessageBox::warning(this, QString::fromUtf8("补偿输入错误"), error);
            }
            return false;
        }
    }

    if (!m_poseCompensator.isLoaded()) {
        m_compensationOutput = command;
        m_compensationOutsideRange = false;
        m_updatingCompensationTable = true;
        for (int axis = 0; axis < 6; ++axis) {
            ui->compensationTable->item(axis, 1)->setText(QStringLiteral("-"));
            ui->compensationTable->item(axis, 2)->setText(QString::number(command[axis], 'f', 6));
        }
        m_updatingCompensationTable = false;
        ui->compensationRangeLabel->setText(QString::fromUtf8("请先加载有效模型"));
        ui->compensationRangeLabel->setStyleSheet(QStringLiteral("color: #b00020;"));
        return !ui->compensationEnableCheckBox->isChecked();
    }

    QString error;
    stewart::PoseCompensator::Pose residual{};
    stewart::PoseCompensator::Pose compensated{};
    bool outsideRange = false;
    if (!m_poseCompensator.predict(command, &residual, &compensated, &outsideRange, &error)) {
        ui->compensationRangeLabel->setText(QString::fromUtf8("推理失败：%1").arg(error));
        ui->compensationRangeLabel->setStyleSheet(QStringLiteral("color: #b00020;"));
        if (showErrorDialog) {
            QMessageBox::warning(this, QString::fromUtf8("模型推理失败"), error);
        }
        return false;
    }

    m_compensationOutput = ui->compensationEnableCheckBox->isChecked() ? compensated : command;
    m_compensationOutsideRange = outsideRange;

    m_updatingCompensationTable = true;
    for (int axis = 0; axis < 6; ++axis) {
        ui->compensationTable->item(axis, 1)->setText(QString::number(residual[axis], 'f', 6));
        ui->compensationTable->item(axis, 2)->setText(QString::number(m_compensationOutput[axis], 'f', 6));
    }
    m_updatingCompensationTable = false;

    if (outsideRange) {
        ui->compensationRangeLabel->setText(
            QString::fromUtf8("警告：输入超出训练范围，禁止带补偿发送"));
        ui->compensationRangeLabel->setStyleSheet(QStringLiteral("color: #b06000;"));
    } else if (ui->compensationEnableCheckBox->isChecked()) {
        ui->compensationRangeLabel->setText(QString::fromUtf8("输入位于训练范围内；发送列已应用补偿"));
        ui->compensationRangeLabel->setStyleSheet(QStringLiteral("color: #137333;"));
    } else {
        ui->compensationRangeLabel->setText(QString::fromUtf8("补偿未启用；发送列等于原始指令"));
        ui->compensationRangeLabel->setStyleSheet(QString());
    }
    return true;
}

void MainWindow::sendCompensatedPose()
{
    if (!previewCompensation(true)) {
        return;
    }
    if (ui->compensationEnableCheckBox->isChecked() && m_compensationOutsideRange) {
        QMessageBox::warning(this, QString::fromUtf8("禁止外推补偿"),
                             QString::fromUtf8("输入超出模型训练范围。请修改指令，或关闭补偿后原样发送。"));
        return;
    }

    const QVector<float> protocolValues = followPoseProtocolValues(m_compensationOutput);
    const quint8 speed = static_cast<quint8>(ui->compensationSpeedSpinBox->value());
    if (sendPacket(rwcontrol::buildFollow6(0x20, protocolValues, speed),
               ui->compensationEnableCheckBox->isChecked()
                   ? QString::fromUtf8("六轴位姿补偿随动")
                   : QString::fromUtf8("六轴位姿随动（未补偿）"), true)) {
        m_targetState.captureFollow6(0x20, protocolValues, speed);
    }
    insertCollectionSeparator(
        QString("FOLLOW6_COMP enabled=%1 X=%2 Y=%3 Z=%4 R=%5 P=%6 Yaw=%7")
            .arg(ui->compensationEnableCheckBox->isChecked() ? 1 : 0)
            .arg(m_compensationOutput[0]).arg(m_compensationOutput[1])
            .arg(m_compensationOutput[2]).arg(m_compensationOutput[3])
            .arg(m_compensationOutput[4]).arg(m_compensationOutput[5]));
}

QVector<float> MainWindow::followPoseProtocolValues(const stewart::PoseCompensator::Pose& pose)
{
    // X,Y,Z,Roll,Pitch,Yaw -> Z,A,B,C,X,Y (CMD 0x20).
    return {static_cast<float>(pose[2]), static_cast<float>(pose[3]),
            static_cast<float>(pose[4]), static_cast<float>(pose[5]),
            static_cast<float>(pose[0]), static_cast<float>(pose[1])};
}

void MainWindow::sendSineMotion()
{
    const std::array<QDoubleSpinBox*, 6> amplitude = {
        ui->sineZAmplitudeSpinBox, ui->sineAAmplitudeSpinBox, ui->sineBAmplitudeSpinBox,
        ui->sineCAmplitudeSpinBox, ui->sineXAmplitudeSpinBox, ui->sineYAmplitudeSpinBox,
    };
    const std::array<QDoubleSpinBox*, 6> periodOrFrequency = {
        ui->sineZPeriodSpinBox, ui->sineAPeriodSpinBox, ui->sineBPeriodSpinBox,
        ui->sineCPeriodSpinBox, ui->sineXPeriodSpinBox, ui->sineYPeriodSpinBox,
    };
    const std::array<QDoubleSpinBox*, 6> phase = {
        ui->sineZPhaseSpinBox, ui->sineAPhaseSpinBox, ui->sineBPhaseSpinBox,
        ui->sineCPhaseSpinBox, ui->sineXPhaseSpinBox, ui->sineYPhaseSpinBox,
    };
    const std::array<QDoubleSpinBox*, 6> offset = {
        ui->sineZOffsetSpinBox, ui->sineAOffsetSpinBox, ui->sineBOffsetSpinBox,
        ui->sineCOffsetSpinBox, ui->sineXOffsetSpinBox, ui->sineYOffsetSpinBox,
    };
    QVector<float> parameters;
    parameters.reserve(25);
    for (int axis = 0; axis < 6; ++axis) {
        parameters << static_cast<float>(amplitude[axis]->value())
                   << static_cast<float>(periodOrFrequency[axis]->value())
                   << static_cast<float>(phase[axis]->value())
                   << static_cast<float>(offset[axis]->value());
    }
    parameters << static_cast<float>(ui->sineTimeSpinBox->value());
    if (sendPacket(rwcontrol::buildSineMotion(parameters), QStringLiteral("SINE_MOTION CMD=0x16"), true)) {
        ui->realtimePanel->setSineCommand(parameters);
    }
    insertCollectionSeparator(QStringLiteral("SINE_MOTION CMD=0x16"));
}

void MainWindow::sendRealtimeAxis()
{
    const QVector<qint16> increments = {
        static_cast<qint16>(ui->realtimeAxis1SpinBox->value()),
        static_cast<qint16>(ui->realtimeAxis2SpinBox->value()),
        static_cast<qint16>(ui->realtimeAxis3SpinBox->value()),
        static_cast<qint16>(ui->realtimeAxis4SpinBox->value()),
        static_cast<qint16>(ui->realtimeAxis5SpinBox->value()),
        static_cast<qint16>(ui->realtimeAxis6SpinBox->value()),
    };
    sendPacket(rwcontrol::buildRealtimeAxis(increments), QStringLiteral("REALTIME_AXIS CMD=0x12"));
}

void MainWindow::sendRealtimePose()
{
    const QVector<qint16> increments = {
        static_cast<qint16>(ui->realtimePoseXSpinBox->value()),
        static_cast<qint16>(ui->realtimePoseYSpinBox->value()),
        static_cast<qint16>(ui->realtimePoseZSpinBox->value()),
        static_cast<qint16>(ui->realtimePoseASpinBox->value()),
        static_cast<qint16>(ui->realtimePoseBSpinBox->value()),
        static_cast<qint16>(ui->realtimePoseCSpinBox->value()),
    };
    sendPacket(rwcontrol::buildRealtimePose(increments), QStringLiteral("REALTIME_POSE CMD=0x13"));
}

QString MainWindow::platformName(int platform) const
{
    return platform == LowerPlatform ? QString::fromUtf8("下平台") : QString::fromUtf8("上平台");
}

int MainWindow::platformForSender(const QHostAddress& sender, quint16 senderPort) const
{
    for (int platform = 0; platform < kPlatformCount; ++platform) {
        const auto& endpoint = m_sources[platform];
        if (endpoint.enabled && endpoint.host == sender && endpoint.port == senderPort) return platform;
    }
    return -1;
}

void MainWindow::updateCollectStatus(int platform, const QString& text)
{
    (platform == LowerPlatform ? ui->lowerCollectStatusLabel : ui->upperCollectStatusLabel)
        ->setText(QString::fromUtf8("%1：%2").arg(platformName(platform), text));
}

void MainWindow::insertCollectionSeparator(const QString& label)
{
    for (CsvRecorder& recorder : m_recorders) {
        recorder.insertSeparator(label);
    }
}

void MainWindow::startCollect()
{
    QString error;
    if (!LegLengthCalculator::validate(currentLegParameters(), &error)) {
        QMessageBox::warning(this, "腿长参数错误", error);
        return;
    }

    const std::array<bool, kPlatformCount> enabled = {
        ui->lowerPlatformEnabledCheckBox->isChecked(), ui->upperPlatformEnabledCheckBox->isChecked(),
    };
    if (!enabled[LowerPlatform] && !enabled[UpperPlatform]) {
        QMessageBox::warning(this, "未选择数据源", "请至少启用一个平台数据源。");
        return;
    }

    for (int platform = 0; platform < kPlatformCount; ++platform) {
        if (!enabled[platform]) {
            continue;
        }
        const QString ipText = (platform == LowerPlatform ? ui->lowerPlatformIpLineEdit : ui->upperPlatformIpLineEdit)->text().trimmed();
        if (QHostAddress(ipText).isNull()) {
            QMessageBox::warning(this, "数据源地址错误", QString("%1 IP 地址格式不正确。").arg(platformName(platform)));
            return;
        }
    }

    if (enabled[LowerPlatform] && enabled[UpperPlatform]
        && QHostAddress(ui->lowerPlatformIpLineEdit->text().trimmed())
               == QHostAddress(ui->upperPlatformIpLineEdit->text().trimmed())
        && ui->lowerPlatformPortSpinBox->value() == ui->upperPlatformPortSpinBox->value()) {
        QMessageBox::warning(this, "数据源重复", "上下平台不能配置为相同的来源 IP 和端口。");
        return;
    }

    std::array<QString, kPlatformCount> paths;
    for (int platform = 0; platform < kPlatformCount; ++platform) {
        if (!enabled[platform]) continue;
        const auto* fileNameEdit = platform == LowerPlatform ? ui->lowerCsvPathLineEdit : ui->upperCsvPathLineEdit;
        const auto kind = platform == LowerPlatform ? AppPaths::Recording::LowerLeg : AppPaths::Recording::UpperLeg;
        paths[platform] = AppPaths::recordingPath(kind, fileNameEdit->text(), &error);
        if (paths[platform].isEmpty()) {
            QMessageBox::warning(this, QString::fromUtf8("CSV 路径错误"), error);
            return;
        }
    }

    for (int platform = 0; platform < kPlatformCount; ++platform) {
        if (!enabled[platform]) {
            m_recorders[platform].stop();
            updateCollectStatus(platform, "未启用");
        }
    }

    for (int platform = 0; platform < kPlatformCount; ++platform) {
        if (!enabled[platform]) {
            continue;
        }
        const QString& path = paths[platform];
        if (!m_recorders[platform].start(path, platform == LowerPlatform, &error)) {
            for (CsvRecorder& recorder : m_recorders) {
                recorder.stop();
            }
            QMessageBox::warning(this, "CSV 打开失败", error);
            return;
        }
        m_collectStatusClocks[platform].restart();
        updateCollectStatus(platform, QString("采集中: 0 条 -> %1").arg(path));
        appendLog("SYS", QString("开始采集%1 CSV: %2").arg(platformName(platform), path));
    }
}

void MainWindow::stopCollect()
{
    for (int platform = 0; platform < kPlatformCount; ++platform) {
        if (!m_recorders[platform].isRecording()) {
            continue;
        }
        const int count = m_recorders[platform].sampleCount();
        m_recorders[platform].stop();
        const auto error = m_recorders[platform].takeError();
        if (!error.isEmpty()) {
            updateCollectStatus(platform, error);
            appendLog("ERR", error);
            continue;
        }
        updateCollectStatus(platform, QString("已停止，累计 %1 条").arg(count));
        appendLog("SYS", QString("停止采集%1，累计 %2 条").arg(platformName(platform)).arg(count));
    }
}

void MainWindow::onDatagramReceived(const QByteArray& packet, const QHostAddress& sender, quint16 senderPort)
{
    const int platform = platformForSender(sender, senderPort);
    if (platform < 0) {
        appendLog("DROP", QString::fromUtf8("忽略未配置来源 %1:%2  %3")
                            .arg(sender.toString()).arg(senderPort).arg(rwcontrol::toHex(packet)));
        return;
    }

    const auto feedback = rwcontrol::parseFeedback(packet);
    if (!feedback.has_value()) {
        appendLog("RX", QString("%1:%2  %3").arg(sender.toString()).arg(senderPort).arg(rwcontrol::toHex(packet)));
        return;
    }

    if (!feedback->crcOk) {
        appendLog("DROP", QString::fromUtf8("忽略 CRC 错误帧 %1:%2  %3")
                            .arg(sender.toString()).arg(senderPort).arg(rwcontrol::toHex(packet)));
        return;
    }

    if (feedback->kind == rwcontrol::FeedbackKind::Periodic) {
        if (platform == LowerPlatform && m_scriptSampling && sender == m_scriptHost && senderPort == m_scriptPort)
            sampleScriptFeedback(*feedback);
        if (platform == LowerPlatform && m_lowerEncoderZeroTimer.isActive()
            && feedback->errorCode == 0) {
            m_encoderZero.add(feedback->motorPositions);
        }
        const bool updateUi = shouldUpdatePeriodicUi(platform);
        if (platform == LowerPlatform || updateUi || m_recorders[platform].isRecording()) {
            handlePeriodicFeedback(*feedback, updateUi, platform);
        }
        if (!ui->logPeriodicCheckBox->isChecked() || !updateUi) {
            return;
        }
    }

    updateFeedbackView(*feedback, sender, senderPort);
}

void MainWindow::onImuSampleUpdated(int channel, const imu::ImuSample& sample)
{
    if (channel < 0 || channel >= kImuChannelCount) {
        return;
    }

    if (m_scriptSampling && channel == m_scriptImuChannel)
        sampleScriptImu(sample);

    auto& state = m_imuStates[channel];
    state.latestSample = sample;
    state.hasSample = true;
    state.uiDirty = true;
    state.lastSampleMs = m_periodicUiClock.elapsed();
}

void MainWindow::updateImuUi()
{
    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        const QString error = m_imuRecorders[channel].takeError();
        if (!error.isEmpty()) stopImuRecording(channel, error);
    }
    for (int i = 0; i < kPlatformCount; ++i) {
        const auto error = m_recorders[i].takeError();
        if (!error.isEmpty()) {
            m_recorders[i].stop();
            const auto status = QString::fromUtf8("%1，已刷盘 %2 行").arg(error).arg(m_recorders[i].writtenRows());
            updateCollectStatus(i, status);
            appendLog("ERR", status);
        }
    }
    if (ui->lowerFkEnabledCheckBox->isChecked() && !m_lowerFkCsv.active()) {
        const auto error = m_lowerFkCsv.takeError();
        ui->lowerFkEnabledCheckBox->setChecked(false);
        showLowerFkStatus(error);
        appendLog("ERR", error);
    }

    bool hasDirty = false;
    const qint64 now = m_periodicUiClock.elapsed();
    for (auto& state : m_imuStates) {
        if (state.hasSample && state.latestSample.protocol == imu::ImuProtocol::AnoDtV8
            && now - state.lastSampleMs > kAnoV8MaxAgeMs) {
            state.hasSample = false;
            state.uiDirty = true;
        }
        hasDirty = hasDirty || state.uiDirty;
    }
    if (!hasDirty) {
        return;
    }

    auto frameHex = [](const QByteArray& frame) {
        return frame.isEmpty() ? QStringLiteral("-") : rwcontrol::toHex(frame);
    };
    auto rawText = [](const std::array<qint16, 3>& raw) {
        return QString("%1,%2,%3").arg(raw[0]).arg(raw[1]).arg(raw[2]);
    };
    const auto setRow = [](QTableWidget* table, int row, const std::array<double, 3>& values,
                           bool valid, bool v8, const QString& status) {
        for (int col = 0; col < 3; ++col) {
            table->item(row, col)->setText(valid ? QString::number(values[col], 'f', v8 ? 6 : 4)
                                               : v8 ? QStringLiteral("0") : QStringLiteral("-"));
        }
        table->item(row, 3)->setText(valid ? status : QString::fromUtf8("无数据"));
    };
    const auto legacyStatus = [&frameHex, &rawText](quint64 count, const auto& raw, const QByteArray& frame) {
        return QStringLiteral("#%1 raw=%2 hex=%3").arg(count).arg(rawText(raw), frameHex(frame));
    };

    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        auto& state = m_imuStates[channel];
        if (!state.uiDirty) {
            continue;
        }
        state.uiDirty = false;

        auto* table = m_imuWidgets[channel].table;
        const auto& sample = state.latestSample;
        const bool v8 = sample.protocol == imu::ImuProtocol::AnoDtV8
            || currentImuProtocol(channel) == imu::ImuProtocol::AnoDtV8;
        if (table->isRowHidden(3) == v8) {
            for (int row = 3; row < table->rowCount(); ++row) table->setRowHidden(row, !v8);
            table->setMinimumHeight(v8 ? 254 : 132);
        }
        const QString f1Status = QStringLiteral("SCH16T F1  %1").arg(frameHex(sample.lastAccelerationFrame));
        setRow(table, 0, sample.accelerationG, state.hasSample && sample.hasAcceleration, v8,
               v8 ? f1Status : legacyStatus(sample.accelerationFrameCount, sample.accelerationRaw, sample.lastAccelerationFrame));
        setRow(table, 1, sample.gyroDps, state.hasSample && sample.hasGyro, v8,
               v8 ? f1Status : legacyStatus(sample.gyroFrameCount, sample.gyroRaw, sample.lastGyroFrame));
        setRow(table, 2, sample.angleDeg, state.hasSample && sample.hasAngle, v8,
               legacyStatus(sample.angleFrameCount, sample.angleRaw, sample.lastAngleFrame));
        if (v8) {
            setRow(table, 3, sample.gyroRadps, state.hasSample && sample.hasGyro, true, QStringLiteral("SCH16T F1"));
            for (int i = 0; i < 4; ++i) {
                setRow(table, i + 4, sample.anoV8.adxlG[i], state.hasSample && (sample.anoV8.validMask & (2 << i)),
                       true, QStringLiteral("F%1").arg(i + 2));
            }
        }

        if (!m_imus[channel]->isOpen()) {
            m_imuWidgets[channel].statusLabel->setText(QString::fromUtf8("未连接"));
        } else if (v8 && state.hasSample) {
            m_imuWidgets[channel].statusLabel->setText(
                QString::fromUtf8("ANO DT V8.10  轮次=%1  MCU=%2 ms  有效掩码=0x%3")
                    .arg(sample.anoV8.sequence).arg(sample.anoV8.readMs)
                    .arg(sample.anoV8.validMask, 2, 16, QLatin1Char('0')));
        } else if (state.hasSample && sample.hasAngle) {
            m_imuWidgets[channel].statusLabel->setText(
                QString::fromUtf8("%1  Roll=%2 Pitch=%3 Yaw=%4°  raw=%5  %6")
                    .arg(imuProtocolName(sample.protocol))
                    .arg(sample.angleDeg[0], 0, 'f', 2)
                    .arg(sample.angleDeg[1], 0, 'f', 2)
                    .arg(sample.angleDeg[2], 0, 'f', 2)
                    .arg(rawText(sample.angleRaw))
                    .arg(frameHex(sample.lastAngleFrame)));
        } else {
            const QString reject = state.lastRejectReason.isEmpty()
                                       ? QString()
                                       : QString::fromUtf8("  reject=%1 %2")
                                             .arg(state.lastRejectReason, frameHex(state.lastRejectedFrame));
            m_imuWidgets[channel].statusLabel->setText(
                QString::fromUtf8("RX=%1 bytes  last=%2%3")
                    .arg(state.bytesReceived)
                    .arg(frameHex(state.lastChunk))
                    .arg(reject));
        }
    }
}

void MainWindow::updateFeedbackView(const rwcontrol::Feedback& feedback, const QHostAddress& sender, quint16 senderPort)
{
    QString kind = "\u672A\u77E5\u53CD\u9988";
    if (feedback.kind == rwcontrol::FeedbackKind::Command) {
        kind = "\u547D\u4EE4\u53CD\u9988";
    } else if (feedback.kind == rwcontrol::FeedbackKind::Periodic) {
        kind = "\u5468\u671F\u53CD\u9988";
    }

    QString message = QString::fromUtf8("%1:%2  %3 %4 %5 \xE5\xB8\xA7\xE5\xA4\xB4=%6 CRC=%7 \xE9\x94\x99\xE8\xAF\xAF\xE7\xA0\x81=0x%8\n    \xE5\x8E\x9F\xE5\xA7\x8B: %9")
                          .arg(sender.toString())
                          .arg(senderPort)
                          .arg(kind)
                          .arg(rwcontrol::commandName(feedback.cmd))
                          .arg(QString("CMD=0x%1").arg(static_cast<int>(feedback.cmd), 2, 16, QLatin1Char('0')).toUpper())
                          .arg(feedback.header)
                          .arg(feedback.crcOk ? "OK" : "ERR")
                          .arg(static_cast<int>(feedback.errorCode), 2, 16, QLatin1Char('0'))
                          .arg(rwcontrol::toHex(feedback.raw))
                          .toUpper();
    appendLog("RX", message);
}

void MainWindow::startLowerEncoderZero()
{
    if (!ui->lowerPlatformEnabledCheckBox->isChecked()
        || QHostAddress(ui->lowerPlatformIpLineEdit->text().trimmed()).isNull()
        || ui->lowerPlatformPortSpinBox->value() == 0) {
        ui->lowerEncoderZeroStatusLabel->setText(QString::fromUtf8("请启用下平台并配置反馈 IP 和端口"));
        return;
    }
    if (!ensureUdpBound()) {
        return;
    }
    m_encoderZero.begin();
    ui->lowerEncoderZeroButton->setEnabled(false);
    ui->lowerEncoderZeroStatusLabel->setText(QString::fromUtf8("正在采样，请保持平台停在零位"));
    appendLog("SYS", QString::fromUtf8("开始采集下平台归位计数，采样时长 %1 s").arg(kEncoderZeroWindowMs / 1000.0));
    m_lowerEncoderZeroTimer.start(kEncoderZeroWindowMs);
}

void MainWindow::finishLowerEncoderZero()
{
    ui->lowerEncoderZeroButton->setEnabled(true);
    if (!m_encoderZero.finish()) {
        const QString result = m_encoderZero.home().isEmpty()
            ? QString::fromUtf8("尚未归零") : QString::fromUtf8("继续使用上次零位");
        const QString message = QString::fromUtf8("下平台归零失败，有效样本 %1 帧（至少 %2 帧），%3")
            .arg(m_encoderZero.sampleCount()).arg(EncoderZero::minSamples).arg(result);
        ui->lowerEncoderZeroStatusLabel->setText(message);
        appendLog("ERR", message);
        return;
    }
    QStringList counts;
    for (int motor = 0; motor < 6; ++motor) {
        const double mean = m_encoderZero.home()[motor];
        counts << QStringLiteral("P%1=%2").arg(motor + 1).arg(mean, 0, 'f', 6);
    }
    resetPoseSession();
    ui->realtimePanel->clearSample();
    if (m_lowerFkCsv.active()) showLowerFkStatus(QString::fromUtf8("已归零，等待下平台反馈"));
    ui->lowerEncoderZeroStatusLabel->setText(
        QString::fromUtf8("归零完成（%1 帧均值）").arg(m_encoderZero.sampleCount()));
    appendLog("SYS", QString::fromUtf8("下平台归位计数（%1 帧均值，count） %2")
                         .arg(m_encoderZero.sampleCount()).arg(counts.join(QStringLiteral("  "))));
}

void MainWindow::invalidateLowerEncoderZero()
{
    m_commandHost.clear();
    ui->chartPanel->clearAll();
    if (m_scriptSequence.running() && m_scriptCsv.isOpen()) stopMotionScript(QString::fromUtf8("下平台来源或连接已变化，静态采样停止"));
    ui->realtimePanel->clearSample();
    resetPoseSession();
    if (m_lowerFkCsv.active()) showLowerFkStatus(QString::fromUtf8("等待下平台编码器归零"));
    if (m_lowerEncoderZeroTimer.isActive() || !m_encoderZero.home().isEmpty()) {
        appendLog("SYS", QString::fromUtf8("下平台反馈来源或连接已变化，归位计数已清除"));
    }
    m_lowerEncoderZeroTimer.stop();
    m_encoderZero.invalidate();
    ui->lowerEncoderZeroButton->setEnabled(true);
    ui->lowerEncoderZeroStatusLabel->setText(QString::fromUtf8("尚未归零"));
    for (int leg = 0; leg < ui->lowerLegTable->rowCount(); ++leg) {
        ui->lowerLegTable->item(leg, 3)->setText(QStringLiteral("-"));
        ui->lowerLegTable->item(leg, 4)->setText(QStringLiteral("-"));
    }
}

void MainWindow::showLowerFkStatus(const QString& status)
{
    ui->lowerFkStatusLabel->setText(status);
    ui->lowerFkPositionLabel->setText(QStringLiteral("X: -   Y: -   Z: -  mm"));
    ui->lowerFkAttitudeLabel->setText(QStringLiteral("Roll: -   Pitch: -   Yaw: -  deg"));
}

void MainWindow::setLowerFkEnabled(bool enabled)
{
    if (!enabled) {
        ++m_poseGeneration;
        m_lowerFkCsv.stop();
        const QString error = m_lowerFkCsv.takeError();
        if (!error.isEmpty()) appendLog("ERR", error);
        ui->realtimePanel->setSampleEnabled(false);
        ui->lowerFkGeometryButton->setEnabled(true);
        ui->lowerFkCsvPathLineEdit->setEnabled(true);
        showLowerFkStatus(QString::fromUtf8("正解未启用"));
        return;
    }

    const auto reject = [this](const QString& reason) {
        ui->lowerFkEnabledCheckBox->setChecked(false);
        showLowerFkStatus(reason);
        appendLog("ERR", reason);
    };
    QString error;
    const QString path = AppPaths::recordingPath(AppPaths::Recording::LowerPose, ui->lowerFkCsvPathLineEdit->text(), &error);
    if (path.isEmpty()) {
        reject(error);
        return;
    }

    const QByteArray header("timestamp,x_mm,y_mm,z_mm,z_relative_mm,roll_deg,pitch_deg,yaw_deg,"
                            "converged,iterations,residual_norm_mm\n");
    if (!m_lowerFkCsv.start(path, QIODevice::WriteOnly | QIODevice::Text | QIODevice::NewOnly, header, &error)) {
        reject(QString::fromUtf8("无法创建正解 CSV %1").arg(error));
        return;
    }
    resetPoseSession();
    ui->lowerFkGeometryButton->setEnabled(false);
    ui->lowerFkCsvPathLineEdit->setEnabled(false);
    ui->lowerFkStatusLabel->setToolTip(m_lowerFkCsv.fileName());
    ui->realtimePanel->setSampleEnabled(true);
    showLowerFkStatus(m_encoderZero.home().isEmpty()
        ? QString::fromUtf8("等待下平台编码器归零") : QString::fromUtf8("等待下平台反馈"));
    appendLog("SYS", QString::fromUtf8("开始下平台正解采集 %1").arg(m_lowerFkCsv.fileName()));
}

void MainWindow::editLowerFkGeometry()
{
    QDialog dialog(this);
    dialog.setWindowTitle(QString::fromUtf8("下平台正解铰点坐标（mm）"));
    dialog.resize(780, 395);
    auto* layout = new QVBoxLayout(&dialog);
    auto* hint = new QLabel(QString::fromUtf8("B 为底座坐标，P 为动平台局部坐标。每行的 Bᵢ 和 Pᵢ 对应同一条几何腿。"), &dialog);
    layout->addWidget(hint);
    auto* table = new QTableWidget(6, 6, &dialog);
    table->setHorizontalHeaderLabels({"B X", "B Y", "B Z", "P X", "P Y", "P Z"});
    table->setVerticalHeaderLabels({"L1", "L2", "L3", "L4", "L5", "L6"});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    std::array<std::array<QDoubleSpinBox*, 6>, 6> values{};
    for (int leg = 0; leg < 6; ++leg) {
        for (int column = 0; column < 6; ++column) {
            auto* field = new QDoubleSpinBox(table);
            field->setDecimals(6);
            field->setRange(-100000.0, 100000.0);
            field->setSingleStep(0.1);
            values[leg][column] = field;
            table->setCellWidget(leg, column, field);
        }
    }
    const auto fill = [&values](const stewart::StewartGeometry& geometry) {
        for (int leg = 0; leg < 6; ++leg) {
            for (int axis = 0; axis < 3; ++axis) {
                values[leg][axis]->setValue(geometry.baseJoints()[leg][axis]);
                values[leg][axis + 3]->setValue(geometry.platformJoints()[leg][axis]);
            }
        }
    };
    fill(m_fkGeometry);
    layout->addWidget(table);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    auto* restore = buttons->addButton(QString::fromUtf8("恢复标称坐标"), QDialogButtonBox::ResetRole);
    connect(restore, &QPushButton::clicked, &dialog, [&fill]() { fill(stewart::StewartGeometry{}); });
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    if (dialog.exec() != QDialog::Accepted) return;

    stewart::StewartGeometry::JointArray base{}, platform{};
    for (int leg = 0; leg < 6; ++leg) {
        for (int axis = 0; axis < 3; ++axis) {
            base[leg][axis] = values[leg][axis]->value();
            platform[leg][axis] = values[leg][axis + 3]->value();
        }
    }
    const stewart::StewartGeometry edited(base, platform);
    QString error;
    if (!edited.validate(&error)) {
        QMessageBox::warning(this, QString::fromUtf8("铰点坐标无效"), error);
        return;
    }
    m_fkGeometry = edited;
    resetPoseSession();
    appendLog("SYS", QString::fromUtf8("已更新下平台正解铰点坐标"));
}

void MainWindow::processLowerFk(const QVector<double>& absoluteLengths, bool updateUi)
{
    if (absoluteLengths.size() != 6 || std::any_of(absoluteLengths.cbegin(), absoluteLengths.cend(),
            [](double length) { return !std::isfinite(length) || length <= 0.0; })) {
        ui->realtimePanel->clearSample();
        if (updateUi) showLowerFkStatus(absoluteLengths.isEmpty()
            ? QString::fromUtf8("等待下平台编码器归零") : QString::fromUtf8("绝对腿长无效"));
        return;
    }

    const auto timestamp = QDateTime::currentDateTime();
    const auto solver = m_poseSolver;
    const auto generation = m_poseGeneration;
    const auto received = m_periodicUiClock.elapsed();
    m_lowerFkCsv.append([this, solver, generation, received, timestamp, absoluteLengths, updateUi] {
        const auto pose = solver->solve(absoluteLengths);
        if (updateUi) {
            QMetaObject::invokeMethod(this, [this, generation, received, absoluteLengths, timestamp, pose] {
                if (generation != m_poseGeneration || !m_lowerFkCsv.active()
                    || m_periodicUiClock.elapsed() - received > 1000) return;
                ui->realtimePanel->setSample(absoluteLengths, pose);
                if (pose.converged && ui->chartPanel->isVisible())
                    ui->chartPanel->appendPose(received, pose);
                displayPose(timestamp, pose);
            }, Qt::QueuedConnection);
        }
        return poseCsvRow(timestamp, pose);
    });
}

void MainWindow::resetPoseSession()
{
    ++m_poseGeneration;
    m_poseSolver = std::make_shared<stewart::ForwardKinematics>(m_fkGeometry);
    m_poseSolver->setMaxIterations(60);
}

void MainWindow::displayPose(const QDateTime& timestamp, const stewart::Pose6& pose)
{
    const auto details = QString::fromUtf8("%1  ·  残差范数 %2 mm  ·  %3 次迭代")
        .arg(timestamp.time().toString("HH:mm:ss.zzz")).arg(pose.residualMm, 0, 'f', 4).arg(pose.iterations);
    if (!pose.converged) {
        showLowerFkStatus(QString::fromUtf8("未收敛  ·  ") + details);
        return;
    }
    ui->lowerFkStatusLabel->setText(QString::fromUtf8("已收敛  ·  ") + details);
    ui->lowerFkPositionLabel->setText(QStringLiteral("X: %1   Y: %2   Z: %3  mm")
        .arg(pose.x, 0, 'f', 3).arg(pose.y, 0, 'f', 3).arg(pose.z, 0, 'f', 3));
    ui->lowerFkAttitudeLabel->setText(QStringLiteral("Roll: %1   Pitch: %2   Yaw: %3  deg")
        .arg(qRadiansToDegrees(pose.roll), 0, 'f', 3)
        .arg(qRadiansToDegrees(pose.pitch), 0, 'f', 3)
        .arg(qRadiansToDegrees(pose.yaw), 0, 'f', 3));
}

void MainWindow::handlePeriodicFeedback(const rwcontrol::Feedback& feedback, bool updateUi, int platform)
{
    QString error;
    const auto& parameters = m_legParameters;
    if (!m_legError.isEmpty()) {
        if (updateUi) updateCollectStatus(platform, m_legError);
        return;
    }

    const QVector<double> increments = platform == LowerPlatform
        ? LegLengthCalculator::calculateLowerIncrements(feedback.motorPositions, m_encoderZero.home(), parameters)
        : LegLengthCalculator::calculate(feedback.motorPositions, parameters);
    QVector<double> absoluteLengths;
    if (platform == LowerPlatform) {
        // Use the same per-leg home geometry as the lower platform's 3D model.
        static const auto homeLengths = stewart::StewartGeometry{}.homeLegLengths();
        if (increments.size() == homeLengths.size()) {
            absoluteLengths.reserve(increments.size());
            for (int i = 0; i < increments.size(); ++i) {
                absoluteLengths.append(homeLengths[i] + increments[i]);
            }
        }
        if (m_lowerFkCsv.active()) {
            if (feedback.errorCode == 0) {
                processLowerFk(absoluteLengths, updateUi);
            } else {
                ++m_poseGeneration;
                ui->realtimePanel->clearSample();
                if (updateUi) showLowerFkStatus(QString::fromUtf8("下平台故障，暂停正解"));
            }
        }
    }
    if (updateUi) {
        updateLegTable(platform, feedback, increments, absoluteLengths);
        if (platform == LowerPlatform && ui->chartPanel->isVisible()) {
            const auto time = m_periodicUiClock.elapsed();
            ui->chartPanel->appendLegs(time, increments);
            ui->chartPanel->appendTorques(time, feedback.motorTorques);
            if (absoluteLengths.size() == 6 && ui->chartPanel->showingComparison()) {
                const bool samePlatform = platformForSender(m_commandHost, m_commandPort) == LowerPlatform;
                ui->chartPanel->appendTargetVsMeasured(time, absoluteLengths,
                    samePlatform ? ui->realtimePanel->commandLengths() : QVector<double>{});
            }
        }
    }

    if (m_recorders[platform].isRecording()) {
        if (!m_recorders[platform].appendSample(feedback, increments, absoluteLengths,
                                                currentImuSnapshots(), &error)) {
            appendLog("ERR", error);
            return;
        }
        if (!m_collectStatusClocks[platform].isValid() || m_collectStatusClocks[platform].elapsed() >= 500) {
            updateCollectStatus(platform, QString::fromUtf8("采集中: %1 条 -> %2")
                                             .arg(m_recorders[platform].sampleCount())
                                             .arg(m_recorders[platform].filePath()));
            m_collectStatusClocks[platform].restart();
        }
    }
}

void MainWindow::updateLegTable(int platform, const rwcontrol::Feedback& feedback,
                                const QVector<double>& increments, const QVector<double>& absoluteLengths)
{
    QTableWidget* table = platform == LowerPlatform ? ui->lowerLegTable : ui->upperLegTable;
    for (int row = 0; row < 6; ++row) {
        const int motor = platform == LowerPlatform ? LegLengthCalculator::lowerMotorForLeg[row] : row;
        const qint32 position = motor < feedback.motorPositions.size() ? feedback.motorPositions[motor] : 0;
        const qint32 torque = motor < feedback.motorTorques.size() ? feedback.motorTorques[motor] : 0;

        table->item(row, 1)->setText(QString::number(position));
        table->item(row, 2)->setText(QString::number(torque));
        table->item(row, 3)->setText(row < increments.size()
            ? QString::number(increments[row], 'f', 3) : QStringLiteral("-"));
        if (platform == LowerPlatform) {
            table->item(row, 4)->setText(row < absoluteLengths.size()
                ? QString::number(absoluteLengths[row], 'f', 3) : QStringLiteral("-"));
        }
    }
}

LegLengthParameters MainWindow::currentLegParameters() const
{
    LegLengthParameters parameters;
    parameters.leadMm = ui->leadSpinBox->value();
    parameters.reductionRatio = ui->reductionSpinBox->value();
    parameters.pulsesPerTurn = ui->pulsesSpinBox->value();
    parameters.offsetMm = ui->offsetSpinBox->value();
    parameters.lowerScale = ui->lowerLegScaleSpinBox->value();
    parameters.lowerDirection = ui->lowerLegDirectionCombo->currentIndex() == 0 ? 1 : -1;
    return parameters;
}

quint8 MainWindow::currentCommandFromCombo(const QString& text) const
{
    bool ok = false;
    QString token = text.section(' ', 0, 0);
    token.remove("0x", Qt::CaseInsensitive);
    const quint32 value = token.toUInt(&ok, 16);
    return ok ? static_cast<quint8>(value) : 0;
}

void MainWindow::appendLog(const QString& direction, const QString& message)
{
    ui->logText->appendPlainText(QString("[%1] %2 %3")
                                     .arg(QDateTime::currentDateTime().toString("HH:mm:ss.zzz"))
                                     .arg(direction)
                                     .arg(message));
}
