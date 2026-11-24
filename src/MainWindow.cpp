#include "MainWindow.h"

#include "chart/ChartPanel.h"
#include "chart/TimeSeriesChart.h"
#include "protocol/RwProtocol.h"
#include "viz3d/StewartView3D.h"
#include "widgets/GeometryParamsWidget.h"
#include "ui_MainWindow.h"

#include <QCoreApplication>
#include <QComboBox>
#include <QCheckBox>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFile>
#include <QFileInfo>
#include <QGroupBox>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSerialPortInfo>
#include <QSpinBox>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QtMath>

#include <cmath>

namespace {

constexpr qint64 kPeriodicUiMinIntervalMs = 50;
constexpr int kImuUiIntervalMs = 50;
constexpr int kAnoDtDefaultBaud = 500000;
constexpr int kHwt6033DefaultBaud = 2000000;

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
    ui->logText->setMaximumBlockCount(2000);
    m_periodicUiClock.start();
    for (auto& imu : m_imus) {
        imu = std::make_unique<imu::ImuSerialClient>(this);
    }
    setupLegTable();
    setupImuUi();
    refreshImuPorts();
    setupVisualization();
    setupCompensationUi();
    setupConnections();
    loadSineMotionPresets();
    loadCompensationModel();
    m_imuUiTimer.start(kImuUiIntervalMs);
}

MainWindow::~MainWindow()
{
    stopCollect();
    closeAllImus();
    closeUdp();
    delete ui;
}

void MainWindow::setupVisualization()
{
    m_geometry = ui->geometryParamsWidget->currentValue();
    m_fk = std::make_unique<stewart::ForwardKinematics>(m_geometry);
    ui->stewartView3D->setPlatformGeometry(m_geometry);
}

void MainWindow::setupCompensationUi()
{
    const QString defaultModelPath = QDir(QCoreApplication::applicationDirPath())
                                         .filePath(QStringLiteral("config/pose_compensation_model.json"));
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
    const QDir configDirectory(QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("config")));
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
                                    .filePath(QStringLiteral("config/pose_compensation_model.json"));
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
                                 .filePath(QStringLiteral("config/sine_motion_presets.json"));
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
    connect(ui->bindButton, &QPushButton::clicked, this, &MainWindow::bindUdp);
    connect(ui->closeButton, &QPushButton::clicked, this, &MainWindow::closeUdp);
    connect(ui->browseLowerCsvButton, &QPushButton::clicked, this, [this]() { chooseCsvPath(LowerPlatform); });
    connect(ui->browseUpperCsvButton, &QPushButton::clicked, this, [this]() { chooseCsvPath(UpperPlatform); });
    connect(ui->startCollectButton, &QPushButton::clicked, this, &MainWindow::startCollect);
    connect(ui->stopCollectButton, &QPushButton::clicked, this, &MainWindow::stopCollect);
    connect(ui->clearLogButton, &QPushButton::clicked, ui->logText, &QPlainTextEdit::clear);

    connect(&m_udp, &UdpClient::bound, this, [this](quint16 port) {
        ui->statusLabel->setText(QString::fromUtf8("\xE5\xB7\xB2\xE7\xBB\x91\xE5\xAE\x9A 0.0.0.0:%1").arg(port));
        appendLog("SYS", QString::fromUtf8("UDP \xE5\xB7\xB2\xE6\x89\x93\xE5\xBC\x80\xEF\xBC\x8C\xE6\x9C\xAC\xE5\x9C\xB0\xE7\xAB\xAF\xE5\x8F\xA3 %1").arg(port));
    });
    connect(&m_udp, &UdpClient::closed, this, [this]() {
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
    connect(ui->stopButton, &QPushButton::clicked, this, [this]() { sendPacket(rwcontrol::buildPlatformStop(), "\u505C\u6B62\u8FD0\u52A8"); });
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

    connect(ui->geometryParamsWidget, &stewart::GeometryParamsWidget::geometryChanged,
            this, &MainWindow::onGeometryChanged);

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

void MainWindow::onGeometryChanged(const stewart::StewartGeometry& g)
{
    QString error;
    if (!g.validate(&error)) {
        ui->viz3dStatusLabel->setText(QString::fromUtf8("\xE5\x87\xA0\xE4\xBD\x95\xE5\x8F\x82\xE6\x95\xB0\xE9\x9D\x9E\xE6\xB3\x95: ") + error);
        return;
    }
    m_geometry = g;
    if (m_fk) {
        m_fk->setGeometry(g);
    }
    ui->stewartView3D->setPlatformGeometry(g);
    ui->viz3dStatusLabel->setText(QString::fromUtf8("\xE5\x87\xA0\xE4\xBD\x95\xE5\x8F\x82\xE6\x95\xB0\xE5\xB7\xB2\xE6\x9B\xB4\xE6\x96\xB0, FK \xE7\xA7\x8D\xE5\xAD\x90\xE5\xB7\xB2\xE9\x87\x8D\xE7\xBD\xAE"));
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
            table->setItem(row, 1, new QTableWidgetItem("-"));
            table->setItem(row, 2, new QTableWidgetItem("-"));
            table->setItem(row, 3, new QTableWidgetItem("-"));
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

void MainWindow::sendPacket(const QByteArray& packet, const QString& label)
{
    if (!ensureUdpBound()) {
        return;
    }

    QHostAddress host;
    quint16 port = 0;
    if (!targetEndpoint(&host, &port)) {
        return;
    }

    QString error;
    if (!m_udp.send(packet, host, port, &error)) {
        QMessageBox::warning(this, "\u53D1\u9001\u5931\u8D25", error);
        return;
    }

    appendLog("TX", QString("%1 -> %2:%3  %4").arg(label, host.toString()).arg(port).arg(rwcontrol::toHex(packet)));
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
    m_targetState.captureFollow3(cmd, v1, v2, v3, speed);
    const QByteArray packet = rwcontrol::buildFollow3(cmd, v1, v2, v3, speed);
    sendPacket(packet, rwcontrol::commandName(cmd));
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
    m_targetState.captureFollow6(cmd, values, speed);
    sendPacket(rwcontrol::buildFollow6(cmd, values, speed), rwcontrol::commandName(cmd));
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
    m_targetState.captureFollow6(0x20, protocolValues, speed);
    sendPacket(rwcontrol::buildFollow6(0x20, protocolValues, speed),
               ui->compensationEnableCheckBox->isChecked()
                   ? QString::fromUtf8("六轴位姿补偿随动")
                   : QString::fromUtf8("六轴位姿随动（未补偿）"));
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
    sendPacket(rwcontrol::buildSineMotion(parameters), QStringLiteral("SINE_MOTION CMD=0x16"));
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
        if (!m_recorders[platform].start(path, &error)) {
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
        const bool updateUi = shouldUpdatePeriodicUi(platform);
        if (updateUi || m_recorders[platform].isRecording()) {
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

void MainWindow::handlePeriodicFeedback(const rwcontrol::Feedback& feedback, bool updateUi, int platform)
{
    QString error;
    const LegLengthParameters parameters = currentLegParameters();
    if (!LegLengthCalculator::validate(parameters, &error)) {
        updateCollectStatus(platform, error);
        return;
    }

    const QVector<double> lengths = LegLengthCalculator::calculate(feedback.motorPositions, parameters);
    stewart::Pose6 pose;
    // FK temporarily disabled
    // if (m_fk) {
    //     pose = m_fk->solve(lengths);
    // }

    if (updateUi) {
        updateLegTable(platform, feedback, lengths);
        // Charts and 3D temporarily disabled for debugging
        // const std::optional<stewart::Pose6> ghostOpt = m_targetState.toTargetPose(m_geometry, pose);
        // const qint64 tMs = ui->chartPanel->elapsedMs();
        // ui->stewartView3D->updatePose(pose, lengths, ghostOpt);
        // ui->chartPanel->appendLegs(tMs, lengths);
        // ui->chartPanel->appendTorques(tMs, feedback.motorTorques);
        // ui->chartPanel->appendPose(tMs, pose);
        // ui->chartPanel->appendTargetVsMeasured(tMs, m_targetState.latest(), pose, lengths);
        // ui->viz3dStatusLabel->setText(
        //     QString::fromUtf8("FK %1  iter=%2  \xE2\x80\x96r\xE2\x80\x96=%3 mm")
        //         .arg(pose.converged ? QStringLiteral("OK") : QStringLiteral("DIV"))
        //         .arg(pose.iterations)
        //         .arg(pose.residualMm, 0, 'f', 4));
    }

    if (m_recorders[platform].isRecording()) {
        if (!m_recorders[platform].appendSample(feedback, lengths, pose, currentImuSnapshots(), &error)) {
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

void MainWindow::updateLegTable(int platform, const rwcontrol::Feedback& feedback, const QVector<double>& lengths)
{
    QTableWidget* table = platform == LowerPlatform ? ui->lowerLegTable : ui->upperLegTable;
    for (int row = 0; row < 6; ++row) {
        const qint32 position = row < feedback.motorPositions.size() ? feedback.motorPositions[row] : 0;
        const qint32 torque = row < feedback.motorTorques.size() ? feedback.motorTorques[row] : 0;
        const double length = row < lengths.size() ? lengths[row] : 0.0;

        table->item(row, 0)->setText(QString("L%1").arg(row + 1));
        table->item(row, 1)->setText(QString::number(position));
        table->item(row, 2)->setText(QString::number(torque));
        table->item(row, 3)->setText(QString::number(length, 'f', 3));
    }
}

LegLengthParameters MainWindow::currentLegParameters() const
{
    LegLengthParameters parameters;
    parameters.leadMm = ui->leadSpinBox->value();
    parameters.reductionRatio = ui->reductionSpinBox->value();
    parameters.pulsesPerTurn = ui->pulsesSpinBox->value();
    parameters.offsetMm = ui->offsetSpinBox->value();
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
