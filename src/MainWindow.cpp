#include "MainWindow.h"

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
#include <QVBoxLayout>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace {

constexpr qint64 kPeriodicUiMinIntervalMs = 50;
constexpr int kImuUiIntervalMs = 50;
constexpr int kEncoderZeroWindowMs = 2000;
constexpr int kEncoderZeroMinSamples = 5;
constexpr int kAnoDtDefaultBaud = 500000;
constexpr int kHwt6033DefaultBaud = 2000000;

bool sameCsvPath(const QString& first, const QString& second)
{
    if (first.isEmpty() || second.isEmpty()) return false;
    const auto normalized = [](const QString& path) {
        const QFileInfo info(path);
        const QString canonical = info.canonicalFilePath();
        return canonical.isEmpty() ? QDir::cleanPath(info.absoluteFilePath()) : canonical;
    };
#ifdef Q_OS_WIN
    return normalized(first).compare(normalized(second), Qt::CaseInsensitive) == 0;
#else
    return normalized(first) == normalized(second);
#endif
}

QString imuProtocolName(imu::ImuProtocol protocol)
{
    switch (protocol) {
    case imu::ImuProtocol::Hwt6033:
        return QStringLiteral("HWT6033");
    case imu::ImuProtocol::AnoDt:
        return QStringLiteral("ANO DT");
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
    ui->realtimePanel->setView(ui->stewartView3D);
    ui->logText->setMaximumBlockCount(2000);
    m_periodicUiClock.start();
    for (auto& imu : m_imus) {
        imu = std::make_unique<imu::ImuSerialClient>(this);
    }
    setupLegTable();
    m_lowerFk.setMaxIterations(60);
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
    const QString defaultModelPath = QDir(QCoreApplication::applicationDirPath())
                                         .filePath(QStringLiteral("config/fnn/pose_compensation_model.json"));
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
    const QDir configDirectory(QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("config/fnn")));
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

    const QString defaultPath = QDir(QCoreApplication::applicationDirPath())
                                    .filePath(QStringLiteral("config/fnn/pose_compensation_model.json"));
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
        auto* table = m_imuWidgets[channel].table;
        for (int row = 0; row < table->rowCount(); ++row) {
            for (int col = 0; col < table->columnCount(); ++col) {
                table->setItem(row, col, new QTableWidgetItem("-"));
            }
        }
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
    connect(ui->browseLowerCsvButton, &QPushButton::clicked, this, [this]() { chooseCsvPath(LowerPlatform); });
    connect(ui->browseUpperCsvButton, &QPushButton::clicked, this, [this]() { chooseCsvPath(UpperPlatform); });
    connect(ui->startCollectButton, &QPushButton::clicked, this, &MainWindow::startCollect);
    connect(ui->stopCollectButton, &QPushButton::clicked, this, &MainWindow::stopCollect);
    connect(ui->lowerFkEnabledCheckBox, &QCheckBox::toggled, this, &MainWindow::setLowerFkEnabled);
    connect(ui->lowerFkGeometryButton, &QPushButton::clicked, this, &MainWindow::editLowerFkGeometry);
    connect(ui->lowerFkBrowseButton, &QPushButton::clicked, this, [this]() {
        const QString path = QFileDialog::getSaveFileName(
            this, QString::fromUtf8("选择下平台正解 CSV"), ui->lowerFkCsvPathLineEdit->text(),
            QStringLiteral("CSV (*.csv)"));
        if (!path.isEmpty()) ui->lowerFkCsvPathLineEdit->setText(path);
    });
    connect(ui->clearLogButton, &QPushButton::clicked, ui->logText, &QPlainTextEdit::clear);
    m_lowerEncoderZeroTimer.setSingleShot(true);
    m_lowerEncoderZeroTimer.setTimerType(Qt::PreciseTimer);
    connect(ui->lowerEncoderZeroButton, &QPushButton::clicked, this, &MainWindow::startLowerEncoderZero);
    connect(&m_lowerEncoderZeroTimer, &QTimer::timeout, this, &MainWindow::finishLowerEncoderZero);
    connect(ui->lowerPlatformIpLineEdit, &QLineEdit::textChanged, this, &MainWindow::invalidateLowerEncoderZero);
    connect(ui->lowerPlatformPortSpinBox, QOverload<int>::of(&QSpinBox::valueChanged),
            this, &MainWindow::invalidateLowerEncoderZero);
    connect(ui->lowerPlatformEnabledCheckBox, &QCheckBox::toggled, this, &MainWindow::invalidateLowerEncoderZero);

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
        connect(widgets.configButton, &QPushButton::clicked, this, [this, channel]() { configureImu(channel); });
        connect(widgets.protocolCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, channel](int) {
            if (m_scriptRunning && channel == m_scriptImuChannel) stopMotionScript(QString::fromUtf8("IMU 协议已更改，脚本已停止"));
            const imu::ImuProtocol protocol = currentImuProtocol(channel);
            m_imus[channel]->setProtocol(protocol);
            m_imuWidgets[channel].configButton->setEnabled(protocol != imu::ImuProtocol::AnoDt);
            m_imuWidgets[channel].baudSpinBox->setValue(protocol == imu::ImuProtocol::AnoDt ? kAnoDtDefaultBaud : kHwt6033DefaultBaud);
        });
        connect(client, &imu::ImuSerialClient::opened, this, [this, channel](const QString& portName, qint32 baudRate) {
            m_imuWidgets[channel].statusLabel->setText(QString::fromUtf8("已打开 %1 @ %2").arg(portName).arg(baudRate));
            appendLog(QString::fromUtf8("IMU%1").arg(channel + 1),
                      QString::fromUtf8("串口已打开: %1 @ %2").arg(portName).arg(baudRate));
        });
        connect(client, &imu::ImuSerialClient::closed, this, [this, channel]() {
            if (m_scriptRunning && channel == m_scriptImuChannel) stopMotionScript(QString::fromUtf8("IMU 已断开，脚本已停止"));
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
    m_imuStates[channel] = ImuChannelState{};
}

void MainWindow::closeAllImus()
{
    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        closeImu(channel);
    }
}

void MainWindow::configureImu(int channel)
{
    if (channel < 0 || channel >= kImuChannelCount) {
        return;
    }

    if (currentImuProtocol(channel) == imu::ImuProtocol::AnoDt) {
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
    case 0:
    default:
        return imu::ImuProtocol::Auto;
    }
}

QVector<CsvRecorder::ImuSnapshot> MainWindow::currentImuSnapshots() const
{
    QVector<CsvRecorder::ImuSnapshot> snapshots;
    snapshots.reserve(kImuChannelCount);
    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        CsvRecorder::ImuSnapshot snapshot;
        snapshot.valid = m_imuStates[channel].hasSample;
        if (snapshot.valid) {
            snapshot.sample = m_imuStates[channel].latestSample;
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

bool MainWindow::sendPacket(const QByteArray& packet, const QString& label)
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
    if (sendPacket(packet, rwcontrol::commandName(cmd))) {
        m_targetState.captureFollow3(cmd, v1, v2, v3, speed);
    }
    insertCollectionSeparator(QString("FOLLOW3 %1 v1=%2 v2=%3 v3=%4").arg(rwcontrol::commandName(cmd)).arg(v1).arg(v2).arg(v3));
}

void MainWindow::loadMotionScript()
{
    if (m_scriptRunning) return;
    const QString directory = QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("config/motion"));
    const QString path = QFileDialog::getOpenFileName(this, QString::fromUtf8("选择运动脚本"), directory, QString::fromUtf8("JSON 文件 (*.json)"));
    if (path.isEmpty()) return;
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        QMessageBox::warning(this, QString::fromUtf8("脚本加载失败"), file.errorString());
        return;
    }
    const QByteArray raw = file.readAll();
    QJsonParseError error;
    const QJsonDocument doc = QJsonDocument::fromJson(raw, &error);
    QVector<ScriptPoint> points;
    const QJsonValue list = doc.object().value(QStringLiteral("points"));
    if (error.error != QJsonParseError::NoError || !doc.isObject() || !list.isArray() || list.toArray().isEmpty()) {
        QMessageBox::warning(this, QString::fromUtf8("脚本格式错误"), QString::fromUtf8("需要包含非空 points 数组的 JSON 对象。"));
        return;
    }
    const QStringList names = {QStringLiteral("z"), QStringLiteral("a"), QStringLiteral("b"), QStringLiteral("c"), QStringLiteral("x"), QStringLiteral("y")};
    int line = 0;
    for (const QJsonValue& item : list.toArray()) {
        ++line;
        const QJsonObject obj = item.toObject();
        ScriptPoint point;
        bool valid = item.isObject();
        for (const QString& name : names) {
            const QJsonValue v = obj.value(name);
            const double d = v.toDouble();
            valid = valid && v.isDouble() && std::isfinite(d) && std::abs(d) <= 100000.0;
            point.values.append(static_cast<float>(d));
        }
        const QJsonValue speed = obj.value(QStringLiteral("speed"));
        const double s = speed.toDouble();
        valid = valid && speed.isDouble() && s >= 1 && s <= 255 && std::floor(s) == s;
        if (!valid) {
            QMessageBox::warning(this, QString::fromUtf8("脚本格式错误"), QString::fromUtf8("第 %1 点需要数值 z/a/b/c/x/y（绝对值不大于 100000）及整数速度 speed（1～255）。").arg(line));
            return;
        }
        point.speed = static_cast<quint8>(s);
        points.append(point);
    }
    m_scriptPoints = points;
    ui->scriptPathEdit->setText(path);
    ui->scriptPreview->setPlainText(QString::fromUtf8(raw));
    ui->scriptStatusLabel->setText(QString::fromUtf8("已加载 %1 个点").arg(points.size()));
}

void MainWindow::startMotionScript()
{
    if (m_scriptRunning) return;
    if (m_scriptPoints.isEmpty()) {
        QMessageBox::warning(this, QString::fromUtf8("脚本为空"), QString::fromUtf8("请先加载脚本。"));
        return;
    }
    if (!ui->scriptSaveCheck->isChecked() && ui->scriptImuCombo->currentIndex() != 0) {
        QMessageBox::warning(this, QString::fromUtf8("未启用保存"), QString::fromUtf8("保存 IMU 姿态前请勾选保存下平台静态点。"));
        return;
    }
    if (!ensureUdpBound() || !targetEndpoint(&m_scriptHost, &m_scriptPort)) return;
    if (ui->scriptSaveCheck->isChecked()) {
        QString error;
        m_scriptImuChannel = ui->scriptImuCombo->currentIndex() - 1;
        if (m_scriptImuChannel >= 0 && !m_imus[m_scriptImuChannel]->isOpen()) {
            QMessageBox::warning(this, QString::fromUtf8("IMU 未连接"), QString::fromUtf8("请先打开所选 IMU 通道。"));
            return;
        }
        if (m_scriptHost != QHostAddress(QStringLiteral("192.168.31.88")) || m_scriptPort != 8080
            || platformForSender(QHostAddress(QStringLiteral("192.168.31.88")), 8080) != LowerPlatform
            || m_lowerEncoderHomeCounts.size() != 6 || m_lowerEncoderZeroTimer.isActive()
            || !LegLengthCalculator::validate(currentLegParameters(), &error)) {
            QMessageBox::warning(this, QString::fromUtf8("无法开始静态采样"), QString::fromUtf8("目标和下平台反馈须为 192.168.31.88:8080，且须先完成编码器归零并配置有效腿长参数。%1").arg(error));
            return;
        }
        if (ui->scriptWindowSpin->value() > ui->scriptIntervalSpin->value()) {
            QMessageBox::warning(this, QString::fromUtf8("窗口错误"), QString::fromUtf8("均值窗口不能大于目标等待时间。"));
            return;
        }
        const QString path = QFileDialog::getSaveFileName(this, QString::fromUtf8("保存脚本静态点"), QStringLiteral("script_static.csv"), QStringLiteral("CSV (*.csv)"));
        if (path.isEmpty()) return;
        m_scriptCsv.setFileName(path);
        if (!m_scriptCsv.open(QIODevice::WriteOnly | QIODevice::NewOnly)) {
            QMessageBox::warning(this, QString::fromUtf8("无法创建文件"), m_scriptCsv.errorString());
            return;
        }
        const QByteArray header("index,z_cmd_mm,a_cmd_deg,b_cmd_deg,c_cmd_deg,x_cmd_mm,y_cmd_mm,speed,L1_mm,L2_mm,L3_mm,L4_mm,L5_mm,L6_mm,x_mm,y_mm,z_mm,roll_deg,pitch_deg,yaw_deg,imu_roll_deg,imu_pitch_deg,imu_yaw_deg,samples\n");
        if (m_scriptCsv.write(header) != header.size() || !m_scriptCsv.flush()) {
            const QString errorText = m_scriptCsv.errorString(); m_scriptCsv.close();
            QMessageBox::warning(this, QString::fromUtf8("写入失败"), errorText); return;
        }
        m_scriptHomeCounts = m_lowerEncoderHomeCounts;
        m_scriptLegParameters = currentLegParameters();
        m_scriptFk.reset(new stewart::ForwardKinematics(m_lowerFk.geometry()));
        m_scriptFk->setMaxIterations(60);
        m_scriptWindowMs = qRound(ui->scriptWindowSpin->value() * 1000.0);
        m_scriptImuProtocol = imu::ImuProtocol::Auto;
    } else {
        m_scriptImuChannel = -1;
    }
    m_scriptIndex = 0;
    m_scriptIntervalMs = qRound(ui->scriptIntervalSpin->value() * 1000.0);
    m_scriptReturnHome = ui->scriptHomeCheck->isChecked();
    m_scriptHomePhase = false;
    m_scriptRunning = true;
    ui->scriptLoadButton->setEnabled(false);
    ui->scriptStartButton->setEnabled(false);
    ui->scriptIntervalSpin->setEnabled(false);
    ui->scriptHomeCheck->setEnabled(false);
    ui->scriptSaveCheck->setEnabled(false);
    ui->scriptWindowSpin->setEnabled(false);
    ui->scriptImuCombo->setEnabled(false);
    advanceMotionScript();
}

void MainWindow::stopMotionScript(const QString& reason)
{
    if (!m_scriptRunning) return;
    m_scriptTimer.stop();
    m_scriptRunning = false;
    m_scriptSampling = false;
    if (m_scriptCsv.isOpen()) m_scriptCsv.close();
    m_scriptFk.reset();
    ui->scriptLoadButton->setEnabled(true);
    ui->scriptStartButton->setEnabled(true);
    ui->scriptIntervalSpin->setEnabled(true);
    ui->scriptHomeCheck->setEnabled(true);
    ui->scriptSaveCheck->setEnabled(true);
    ui->scriptWindowSpin->setEnabled(true);
    ui->scriptImuCombo->setEnabled(true);
    ui->scriptStatusLabel->setText(reason);
    appendLog("SYS", reason);
}

void MainWindow::advanceMotionScript()
{
    if (!m_scriptRunning) return;
    if (!m_udp.isBound()) { stopMotionScript(QString::fromUtf8("UDP 未绑定，脚本已停止")); return; }
    if (m_scriptSampling && !saveScriptPoint()) return;
    if (!m_scriptHomePhase && m_scriptIndex >= m_scriptPoints.size()) {
        stopMotionScript(QString::fromUtf8("脚本执行完成"));
        return;
    }
    const bool home = m_scriptHomePhase;
    const ScriptPoint point = m_scriptPoints[qMin(m_scriptIndex, m_scriptPoints.size() - 1)];
    const QByteArray packet = home ? rwcontrol::buildPlatformToMiddle() : rwcontrol::buildFollow6(0x20, point.values, point.speed);
    QString error;
    if (!m_udp.send(packet, m_scriptHost, m_scriptPort, &error)) {
        stopMotionScript(QString::fromUtf8("发送失败，脚本已停止：%1").arg(error));
        return;
    }
    const QString label = home ? QString::fromUtf8("脚本到中位 0x78") : QString::fromUtf8("脚本目标 %1/%2 0x20").arg(m_scriptIndex + 1).arg(m_scriptPoints.size());
    appendLog("TX", QString("%1 -> %2:%3  %4").arg(label, m_scriptHost.toString()).arg(m_scriptPort).arg(rwcontrol::toHex(packet)));
    insertCollectionSeparator(label);
    if (!home) {
        m_targetState.captureFollow6(0x20, point.values, point.speed);
        ++m_scriptIndex;
        m_scriptHomePhase = m_scriptReturnHome;
        if (m_scriptCsv.isOpen()) {
            m_scriptLengthSums.fill(0.0);
            m_scriptSampleCount = 0;
            m_scriptLastSampleMs = -1;
            m_scriptImuSamples = 0;
            m_scriptImuLastMs = -1;
            m_scriptImuSin.fill(0.0);
            m_scriptImuCos.fill(0.0);
            if (m_scriptImuChannel >= 0) m_scriptImuLastFrameCount = m_imus[m_scriptImuChannel]->latest().angleFrameCount;
            m_scriptSampling = true;
            m_scriptPointClock.restart();
        }
    } else {
        m_scriptHomePhase = false;
    }
    ui->scriptStatusLabel->setText(label + QString::fromUtf8("；等待计时中"));
    m_scriptTimer.start(m_scriptIntervalMs);
}

bool MainWindow::saveScriptPoint()
{
    m_scriptSampling = false;
    if (m_scriptSampleCount < 5 || m_scriptLastSampleMs < 0 || m_scriptPointClock.elapsed() - m_scriptLastSampleMs > 1000) {
        stopMotionScript(QString::fromUtf8("静态采样失败：样本不足或反馈中断，未写入当前点"));
        return false;
    }
    if (m_scriptImuChannel >= 0 && (!m_imus[m_scriptImuChannel]->isOpen() || m_scriptImuSamples < 5 || m_scriptImuLastMs < 0 || m_scriptPointClock.elapsed() - m_scriptImuLastMs > 1000)) {
        stopMotionScript(QString::fromUtf8("IMU 姿态采样不足或反馈中断，未写入当前点"));
        return false;
    }
    QVector<double> lengths;
    for (double sum : m_scriptLengthSums) lengths.append(sum / m_scriptSampleCount);
    const auto pose = m_scriptFk->solve(lengths);
    if (!pose.converged) {
        stopMotionScript(QString::fromUtf8("静态采样失败：正解未收敛，未写入当前点"));
        return false;
    }
    const ScriptPoint& point = m_scriptPoints[m_scriptIndex - 1];
    QStringList fields{QString::number(m_scriptIndex)};
    for (float value : point.values) fields << QString::number(value, 'g', 9);
    fields << QString::number(point.speed);
    for (double value : lengths) fields << QString::number(value, 'f', 6);
    for (double value : {pose.x, pose.y, pose.z, qRadiansToDegrees(pose.roll), qRadiansToDegrees(pose.pitch), qRadiansToDegrees(pose.yaw)}) fields << QString::number(value, 'f', 6);
    for (int axis = 0; axis < 3; ++axis) {
        if (m_scriptImuChannel < 0) { fields << QString(); continue; }
        if (std::hypot(m_scriptImuSin[axis], m_scriptImuCos[axis]) < 1e-6 * m_scriptImuSamples) {
            stopMotionScript(QString::fromUtf8("IMU 角度均值不确定，未写入当前点"));
            return false;
        }
        fields << QString::number(qRadiansToDegrees(std::atan2(m_scriptImuSin[axis], m_scriptImuCos[axis])), 'f', 6);
    }
    fields << QString::number(m_scriptSampleCount);
    const QByteArray row = (fields.join(QLatin1Char(',')) + QLatin1Char('\n')).toUtf8();
    if (m_scriptCsv.write(row) != row.size() || !m_scriptCsv.flush()) {
        stopMotionScript(QString::fromUtf8("静态采样文件写入失败：%1").arg(m_scriptCsv.errorString()));
        return false;
    }
    appendLog("SYS", QString::fromUtf8("已保存脚本点 %1，样本 %2 帧").arg(m_scriptIndex).arg(m_scriptSampleCount));
    return true;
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
    if (sendPacket(rwcontrol::buildFollow6(cmd, values, speed), rwcontrol::commandName(cmd))) {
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

    // Model/UI order: X,Y,Z,Roll,Pitch,Yaw.  Protocol 0x20 order: Z,A,B,C,X,Y.
    const QVector<float> protocolValues = {
        static_cast<float>(m_compensationOutput[2]),
        static_cast<float>(m_compensationOutput[3]),
        static_cast<float>(m_compensationOutput[4]),
        static_cast<float>(m_compensationOutput[5]),
        static_cast<float>(m_compensationOutput[0]),
        static_cast<float>(m_compensationOutput[1]),
    };
    const quint8 speed = static_cast<quint8>(ui->compensationSpeedSpinBox->value());
    if (sendPacket(rwcontrol::buildFollow6(0x20, protocolValues, speed),
               ui->compensationEnableCheckBox->isChecked()
                   ? QString::fromUtf8("六轴位姿补偿随动")
                   : QString::fromUtf8("六轴位姿随动（未补偿）"))) {
        m_targetState.captureFollow6(0x20, protocolValues, speed);
    }
    insertCollectionSeparator(
        QString("FOLLOW6_COMP enabled=%1 X=%2 Y=%3 Z=%4 R=%5 P=%6 Yaw=%7")
            .arg(ui->compensationEnableCheckBox->isChecked() ? 1 : 0)
            .arg(m_compensationOutput[0]).arg(m_compensationOutput[1])
            .arg(m_compensationOutput[2]).arg(m_compensationOutput[3])
            .arg(m_compensationOutput[4]).arg(m_compensationOutput[5]));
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
    if (sendPacket(rwcontrol::buildSineMotion(parameters), QStringLiteral("SINE_MOTION CMD=0x16"))) {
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
        const bool enabled = platform == LowerPlatform
                                 ? ui->lowerPlatformEnabledCheckBox->isChecked()
                                 : ui->upperPlatformEnabledCheckBox->isChecked();
        const QString ipText = platform == LowerPlatform
                                   ? ui->lowerPlatformIpLineEdit->text().trimmed()
                                   : ui->upperPlatformIpLineEdit->text().trimmed();
        const quint16 port = static_cast<quint16>(platform == LowerPlatform
                                                      ? ui->lowerPlatformPortSpinBox->value()
                                                      : ui->upperPlatformPortSpinBox->value());
        if (enabled && sender == QHostAddress(ipText) && senderPort == port) {
            return platform;
        }
    }
    return -1;
}

void MainWindow::chooseCsvPath(int platform)
{
    const QString path = QFileDialog::getSaveFileName(this,
                                                       QString::fromUtf8("选择%1腿长采集 CSV").arg(platformName(platform)),
                                                       defaultCsvPath(platform),
                                                       "CSV 文件 (*.csv);;所有文件 (*.*)");
    if (!path.isEmpty()) {
        (platform == LowerPlatform ? ui->lowerCsvPathLineEdit : ui->upperCsvPathLineEdit)->setText(path);
    }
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

    const QString lowerPath = ui->lowerCsvPathLineEdit->text().trimmed();
    const QString upperPath = ui->upperCsvPathLineEdit->text().trimmed();
    if (m_lowerFkCsv.isOpen()
        && ((enabled[LowerPlatform] && sameCsvPath(lowerPath, m_lowerFkCsv.fileName()))
            || (enabled[UpperPlatform] && sameCsvPath(upperPath, m_lowerFkCsv.fileName())))) {
        QMessageBox::warning(this, "CSV 路径重复", "腿长 CSV 不能使用正在写入的正解 CSV 路径。");
        return;
    }
    if (enabled[LowerPlatform] && enabled[UpperPlatform] && !lowerPath.isEmpty() && lowerPath == upperPath) {
        QMessageBox::warning(this, "CSV 路径重复", "上下平台必须使用不同的 CSV 文件。");
        return;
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
        auto* pathEdit = platform == LowerPlatform ? ui->lowerCsvPathLineEdit : ui->upperCsvPathLineEdit;
        QString path = pathEdit->text().trimmed();
        if (path.isEmpty()) {
            path = defaultCsvPath(platform);
            pathEdit->setText(path);
        }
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
        if (m_scriptSampling && sender == QHostAddress(QStringLiteral("192.168.31.88")) && senderPort == 8080) {
            if (feedback->errorCode != 0) {
                stopMotionScript(QString::fromUtf8("下平台反馈故障，脚本静态采样已停止"));
            } else if (m_scriptPointClock.elapsed() >= m_scriptIntervalMs - m_scriptWindowMs
                       && m_scriptPointClock.elapsed() <= m_scriptIntervalMs) {
                const auto increments = LegLengthCalculator::calculateLowerIncrements(feedback->motorPositions, m_scriptHomeCounts, m_scriptLegParameters);
                const auto homeLengths = m_scriptFk->geometry().homeLegLengths();
                if (increments.size() == 6 && homeLengths.size() == 6) {
                    bool valid = true;
                    std::array<double, 6> lengths{};
                    for (int i = 0; i < 6; ++i) {
                        lengths[i] = increments[i] + homeLengths[i];
                        valid = valid && std::isfinite(lengths[i]) && lengths[i] > 0;
                    }
                    if (valid) {
                        for (int i = 0; i < 6; ++i) m_scriptLengthSums[i] += lengths[i];
                        ++m_scriptSampleCount;
                        m_scriptLastSampleMs = m_scriptPointClock.elapsed();
                    }
                }
            }
        }
        if (platform == LowerPlatform && m_lowerEncoderZeroTimer.isActive()
            && feedback->errorCode == 0
            && feedback->motorPositions.size() == static_cast<int>(m_lowerEncoderSums.size())) {
            for (int motor = 0; motor < feedback->motorPositions.size(); ++motor) {
                m_lowerEncoderSums[motor] += feedback->motorPositions[motor];
            }
            ++m_lowerEncoderSamples;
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

    if (m_scriptSampling && channel == m_scriptImuChannel && sample.hasAngle
        && sample.angleFrameCount != m_scriptImuLastFrameCount) {
        m_scriptImuLastFrameCount = sample.angleFrameCount;
        if (sample.protocol == imu::ImuProtocol::Hwt6033 || sample.protocol == imu::ImuProtocol::AnoDt) {
            if (m_scriptImuProtocol != imu::ImuProtocol::Auto && m_scriptImuProtocol != sample.protocol) {
                stopMotionScript(QString::fromUtf8("IMU 数据协议发生变化，脚本已停止"));
            } else {
                m_scriptImuProtocol = sample.protocol;
                const qint64 elapsed = m_scriptPointClock.elapsed();
                bool valid = elapsed >= m_scriptIntervalMs - m_scriptWindowMs && elapsed <= m_scriptIntervalMs;
                for (double angle : sample.angleDeg) valid = valid && std::isfinite(angle);
                if (valid) {
                    for (int axis = 0; axis < 3; ++axis) {
                        const double radians = qDegreesToRadians(sample.angleDeg[axis]);
                        m_scriptImuSin[axis] += std::sin(radians);
                        m_scriptImuCos[axis] += std::cos(radians);
                    }
                    ++m_scriptImuSamples;
                    m_scriptImuLastMs = elapsed;
                }
            }
        }
    }

    auto& state = m_imuStates[channel];
    state.latestSample = sample;
    state.hasSample = true;
    state.uiDirty = true;
}

void MainWindow::updateImuUi()
{
    bool hasDirty = false;
    for (const auto& state : m_imuStates) {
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
    auto setRow = [&frameHex, &rawText](QTableWidget* table,
                         int row,
                         const std::array<double, 3>& values,
                         bool valid,
                         quint64 count,
                         const std::array<qint16, 3>& raw,
                         const QByteArray& frame) {
        for (int col = 0; col < 3; ++col) {
            table->item(row, col)->setText(valid ? QString::number(values[col], 'f', 4) : QStringLiteral("-"));
        }
        table->item(row, 3)->setText(valid
                                         ? QString::fromUtf8("#%1 raw=%2 hex=%3")
                                               .arg(count)
                                               .arg(rawText(raw))
                                               .arg(frameHex(frame))
                                         : QString::fromUtf8("等待"));
    };

    for (int channel = 0; channel < kImuChannelCount; ++channel) {
        auto& state = m_imuStates[channel];
        if (!state.uiDirty) {
            continue;
        }
        state.uiDirty = false;

        auto* table = m_imuWidgets[channel].table;
        if (state.hasSample) {
            const imu::ImuSample& sample = state.latestSample;
            setRow(table,
                   0,
                   sample.accelerationG,
                   sample.hasAcceleration,
                   sample.accelerationFrameCount,
                   sample.accelerationRaw,
                   sample.lastAccelerationFrame);
            setRow(table,
                   1,
                   sample.gyroDps,
                   sample.hasGyro,
                   sample.gyroFrameCount,
                   sample.gyroRaw,
                   sample.lastGyroFrame);
            setRow(table,
                   2,
                   sample.angleDeg,
                   sample.hasAngle,
                   sample.angleFrameCount,
                   sample.angleRaw,
                   sample.lastAngleFrame);
        }

        if (state.hasSample && state.latestSample.hasAngle) {
            const imu::ImuSample& sample = state.latestSample;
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
    m_lowerEncoderSums.fill(0);
    m_lowerEncoderSamples = 0;
    ui->lowerEncoderZeroButton->setEnabled(false);
    ui->lowerEncoderZeroStatusLabel->setText(QString::fromUtf8("正在采样，请保持平台停在零位"));
    appendLog("SYS", QString::fromUtf8("开始采集下平台归位计数，采样时长 %1 s").arg(kEncoderZeroWindowMs / 1000.0));
    m_lowerEncoderZeroTimer.start(kEncoderZeroWindowMs);
}

void MainWindow::finishLowerEncoderZero()
{
    ui->lowerEncoderZeroButton->setEnabled(true);
    if (m_lowerEncoderSamples < kEncoderZeroMinSamples) {
        const QString result = m_lowerEncoderHomeCounts.isEmpty()
            ? QString::fromUtf8("尚未归零") : QString::fromUtf8("继续使用上次零位");
        const QString message = QString::fromUtf8("下平台归零失败，有效样本 %1 帧（至少 %2 帧），%3")
            .arg(m_lowerEncoderSamples).arg(kEncoderZeroMinSamples).arg(result);
        ui->lowerEncoderZeroStatusLabel->setText(message);
        appendLog("ERR", message);
        return;
    }
    m_lowerEncoderHomeCounts.clear();
    QStringList counts;
    for (int motor = 0; motor < static_cast<int>(m_lowerEncoderSums.size()); ++motor) {
        const double mean = static_cast<double>(m_lowerEncoderSums[motor]) / m_lowerEncoderSamples;
        m_lowerEncoderHomeCounts.append(mean);
        counts << QStringLiteral("P%1=%2").arg(motor + 1).arg(mean, 0, 'f', 6);
    }
    m_lowerFk.resetSeed();
    ui->realtimePanel->clearSample();
    if (m_lowerFkCsv.isOpen()) showLowerFkStatus(QString::fromUtf8("已归零，等待下平台反馈"));
    ui->lowerEncoderZeroStatusLabel->setText(
        QString::fromUtf8("归零完成（%1 帧均值）").arg(m_lowerEncoderSamples));
    appendLog("SYS", QString::fromUtf8("下平台归位计数（%1 帧均值，count） %2")
                         .arg(m_lowerEncoderSamples).arg(counts.join(QStringLiteral("  "))));
}

void MainWindow::invalidateLowerEncoderZero()
{
    ui->realtimePanel->clearSample();
    m_lowerFk.resetSeed();
    if (m_lowerFkCsv.isOpen()) showLowerFkStatus(QString::fromUtf8("等待下平台编码器归零"));
    if (m_lowerEncoderZeroTimer.isActive() || !m_lowerEncoderHomeCounts.isEmpty()) {
        appendLog("SYS", QString::fromUtf8("下平台反馈来源或连接已变化，归位计数已清除"));
    }
    m_lowerEncoderZeroTimer.stop();
    m_lowerEncoderHomeCounts.clear();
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
        if (m_lowerFkCsv.isOpen()) {
            if (!m_lowerFkCsv.flush()) appendLog("ERR", m_lowerFkCsv.errorString());
            m_lowerFkCsv.close();
            appendLog("SYS", QString::fromUtf8("已停止下平台正解采集"));
        }
        ui->realtimePanel->setSampleEnabled(false);
        ui->lowerFkGeometryButton->setEnabled(true);
        ui->lowerFkCsvPathLineEdit->setEnabled(true);
        ui->lowerFkBrowseButton->setEnabled(true);
        showLowerFkStatus(QString::fromUtf8("正解未启用"));
        return;
    }

    QString path = ui->lowerFkCsvPathLineEdit->text().trimmed();
    if (path.isEmpty()) {
        path = QDir(QCoreApplication::applicationDirPath()).filePath(
            QStringLiteral("pose_lower_%1.csv").arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz")));
    }
    const auto reject = [this](const QString& reason) {
        ui->lowerFkEnabledCheckBox->setChecked(false);
        showLowerFkStatus(reason);
        appendLog("ERR", reason);
    };
    if (sameCsvPath(path, ui->lowerCsvPathLineEdit->text().trimmed())
        || sameCsvPath(path, ui->upperCsvPathLineEdit->text().trimmed())) {
        reject(QString::fromUtf8("正解 CSV 必须使用独立文件路径"));
        return;
    }

    m_lowerFkCsv.setFileName(QFileInfo(path).absoluteFilePath());
    if (!m_lowerFkCsv.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::NewOnly)) {
        reject(QString::fromUtf8("无法创建正解 CSV（请选择新文件） %1").arg(m_lowerFkCsv.errorString()));
        return;
    }
    const QByteArray header("timestamp,x_mm,y_mm,z_mm,z_relative_mm,roll_deg,pitch_deg,yaw_deg,"
                            "converged,iterations,residual_norm_mm\n");
    if (m_lowerFkCsv.write(header) != header.size() || !m_lowerFkCsv.flush()) {
        reject(QString::fromUtf8("正解 CSV 表头写入失败 %1").arg(m_lowerFkCsv.errorString()));
        return;
    }

    m_lowerFk.resetSeed();
    m_lowerFkFlushClock.start();
    ui->lowerFkGeometryButton->setEnabled(false);
    ui->lowerFkCsvPathLineEdit->setEnabled(false);
    ui->lowerFkBrowseButton->setEnabled(false);
    ui->lowerFkStatusLabel->setToolTip(m_lowerFkCsv.fileName());
    ui->realtimePanel->setSampleEnabled(true);
    showLowerFkStatus(m_lowerEncoderHomeCounts.isEmpty()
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
    fill(m_lowerFk.geometry());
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
    m_lowerFk.setGeometry(edited);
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
    const auto pose = m_lowerFk.solve(absoluteLengths);
    ui->realtimePanel->setSample(absoluteLengths, pose);
    const auto number = [](double value) { return QString::number(value, 'f', 6); };
    QStringList cells{timestamp.toString(Qt::ISODateWithMs)};
    if (pose.converged) {
        cells << number(pose.x) << number(pose.y) << number(pose.z)
              << number(pose.z - stewart::StewartGeometry::homeHeightMm)
              << number(qRadiansToDegrees(pose.roll)) << number(qRadiansToDegrees(pose.pitch))
              << number(qRadiansToDegrees(pose.yaw));
    } else {
        for (int i = 0; i < 7; ++i) cells.append(QString());
    }
    cells << (pose.converged ? "1" : "0") << QString::number(pose.iterations) << number(pose.residualMm);
    const QByteArray row = (cells.join(QLatin1Char(',')) + QLatin1Char('\n')).toUtf8();
    const bool flush = m_lowerFkFlushClock.elapsed() >= 1000;
    if (m_lowerFkCsv.write(row) != row.size() || (flush && !m_lowerFkCsv.flush())) {
        const auto error = m_lowerFkCsv.errorString();
        ui->lowerFkEnabledCheckBox->setChecked(false);
        const auto message = QString::fromUtf8("正解 CSV 写入失败，已停止采集 %1").arg(error);
        showLowerFkStatus(message);
        appendLog("ERR", message);
        return;
    }
    if (flush) m_lowerFkFlushClock.restart();

    if (!updateUi) return;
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
    const LegLengthParameters parameters = currentLegParameters();
    if (!LegLengthCalculator::validate(parameters, &error)) {
        updateCollectStatus(platform, error);
        return;
    }

    const QVector<double> increments = platform == LowerPlatform
        ? LegLengthCalculator::calculateLowerIncrements(feedback.motorPositions, m_lowerEncoderHomeCounts, parameters)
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
        if (m_lowerFkCsv.isOpen()) {
            if (feedback.errorCode == 0) {
                processLowerFk(absoluteLengths, updateUi);
            } else {
                ui->realtimePanel->clearSample();
                if (updateUi) showLowerFkStatus(QString::fromUtf8("下平台故障，暂停正解"));
            }
        }
    }
    if (updateUi) {
        updateLegTable(platform, feedback, increments, absoluteLengths);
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

        table->item(row, 0)->setText(QString("L%1").arg(row + 1));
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

QString MainWindow::defaultCsvPath(int platform) const
{
    const QString fileName = QString("leg_length_%1_%2.csv")
                                 .arg(platform == LowerPlatform ? QStringLiteral("lower") : QStringLiteral("upper"))
                                 .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
    return QDir(QCoreApplication::applicationDirPath()).filePath(fileName);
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
