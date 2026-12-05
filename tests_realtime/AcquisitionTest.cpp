#include "MainWindow.h"
#include "chart/ChartPanel.h"

#include <QApplication>
#include <QCheckBox>
#include <QDir>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFile>
#include <QFileDialog>
#include <QLabel>
#include <QLineEdit>
#include <QNetworkDatagram>
#include <QPushButton>
#include <QSpinBox>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QUdpSocket>
#include <QUuid>
#include <QtEndian>
#include <algorithm>
#include <cstdio>
#include <cstdlib>

namespace {
void require(bool condition, const char* reason)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL %s\n", reason);
        std::exit(1);
    }
}

QByteArray periodic(qint32 base, int sequence)
{
    QByteArray frame(52, 0);
    frame[0] = char(0xa5);
    frame[1] = char(0x55);
    for (int i = 0; i < 6; ++i) {
        qToLittleEndian<qint32>(base + i, reinterpret_cast<uchar*>(frame.data() + 4 + 4*i));
        qToLittleEndian<qint32>(sequence, reinterpret_cast<uchar*>(frame.data() + 28 + 4*i));
    }
    return rwcontrol::appendCrc(frame);
}

void verifyCsv(const QString& path, int count, bool lower)
{
    QFile file(path);
    require(file.open(QIODevice::ReadOnly), "open output");
    auto header = file.readLine().trimmed().split(',');
    const int lengthCol = header.indexOf("L1_abs_mm");
    require((lengthCol >= 0) == lower, "platform schema");
    for (int i = 0; i < count; ++i) {
        auto row = file.readLine().trimmed().split(',');
        require(row.size() == header.size(), "CSV width");
        require(row[4].toInt() == (lower ? 10000000 : 50000000), "source isolation");
        require(row[10].toInt() == i, "sequence / CRC / unexpected source");
        if (lower) require(std::abs(row[lengthCol].toDouble() - 853.103408) < 1e-5, "home length");
    }
    require(file.atEnd(), "unexpected rows");
}

void verifyScriptCompensation()
{
    MainWindow window;
    QUdpSocket receiver, local;
    for (auto* socket : {&receiver, &local})
        require(socket->bind(QHostAddress(QHostAddress::LocalHost), quint16(0)), "script loopback bind");
    window.findChild<QSpinBox*>("localPortSpinBox")->setValue(local.localPort());
    local.close();
    window.findChild<QLineEdit*>("targetIpLineEdit")->setText("127.0.0.1");
    window.findChild<QSpinBox*>("targetPortSpinBox")->setValue(receiver.localPort());
    window.findChild<QDoubleSpinBox*>("scriptIntervalSpin")->setValue(0.1);

    const QDir appDir(QCoreApplication::applicationDirPath());
    QTemporaryDir files(appDir.filePath("script-compensation-test-XXXXXX"));
    require(files.isValid(), "script test directory");
    auto loadScript = [&](const QByteArray& points) {
        const auto path = files.filePath("test.json");
        QFile file(path);
        const QByteArray script = "{\"points\":[" + points + "]}";
        require(file.open(QIODevice::WriteOnly) && file.write(script) == script.size(), "write test script");
        file.close();
        QTimer::singleShot(0, [&window, path] {
            auto* dialog = window.findChild<QFileDialog*>();
            require(dialog != nullptr, "script file dialog");
            dialog->selectFile(path);
            QMetaObject::invokeMethod(dialog, "accept");
        });
        window.findChild<QPushButton*>("scriptLoadButton")->click();
        require(window.findChild<QLineEdit*>("scriptPathEdit")->text() == path, "script loaded");
    };
    auto nextPacket = [&] {
        if (!receiver.hasPendingDatagrams()) {
            QEventLoop wait;
            QObject::connect(&receiver, &QUdpSocket::readyRead, &wait, &QEventLoop::quit);
            QTimer::singleShot(1000, &wait, &QEventLoop::quit);
            wait.exec();
        }
        require(receiver.hasPendingDatagrams(), "script packet received");
        return receiver.receiveDatagram().data();
    };

    auto* modelPath = window.findChild<QLineEdit*>("compensationModelPathLineEdit");
    auto* loadModel = window.findChild<QPushButton*>("compensationLoadButton");
    modelPath->setText(appDir.filePath("config/fnn/aqpso_sofnn_attitude_compensation_model.json"));
    loadModel->click();
    auto* compensate = window.findChild<QCheckBox*>("scriptCompensationCheck");
    auto* start = window.findChild<QPushButton*>("scriptStartButton");
    auto* stop = window.findChild<QPushButton*>("scriptStopButton");
    auto* status = window.findChild<QLabel*>("scriptStatusLabel");
    const QByteArray reference = R"({"x":40,"y":0,"z":0,"a":0,"b":0,"c":0,"speed":7})";
    loadScript(reference);
    require(!compensate->isChecked(), "script compensation defaults off");
    start->click();
    require(nextPacket() == rwcontrol::buildFollow6(0x20, {0, 0, 0, 0, 40, 0}, 7), "uncompensated packet");
    stop->click();

    compensate->setChecked(true);
    const QByteArray outOfRange = R"({"x":40,"y":0,"z":0,"a":0,"b":4,"c":0,"speed":7})";
    loadScript(reference + ',' + outOfRange);
    start->click();
    require(start->isEnabled() && status->text().contains(QString::fromUtf8("第 2 点"))
            && !receiver.hasPendingDatagrams(), "preflight rejects a later out-of-range point");

    loadScript(reference + ',' + reference);
    window.findChild<QCheckBox*>("scriptHomeCheck")->setChecked(true);
    start->click();
    const auto expected = rwcontrol::buildFollow6(0x20,
        {0, -0.007107219950725718f, -0.007035188597609265f, -0.42237398077761434f, 40, 0}, 7);
    require(!compensate->isEnabled() && nextPacket() == expected, "compensated reference packet");
    modelPath->setText(files.filePath("missing-model.json"));
    loadModel->click();
    const auto zeroPose = rwcontrol::buildFollow6(0x20, {0, 0, 0, 0, 0, 0}, 1);
    require(nextPacket() == zeroPose, "return to zero pose packet bypasses compensation");
    require(nextPacket() == expected, "running script retains its prepared commands");
    require(nextPacket() == zeroPose, "last point returns to zero pose");
    stop->click();
    start->click();
    require(start->isEnabled() && status->text().contains(QString::fromUtf8("加载有效模型"))
            && !receiver.hasPendingDatagrams(), "missing model rejects the next run");
}
}

int main(int argc, char** argv)
{
    const bool scriptTest = argc > 1 && QByteArray(argv[1]) == "--script-compensation";
    if (scriptTest) QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QApplication app(argc, argv);
    if (scriptTest) {
        verifyScriptCompensation();
        return 0;
    }
    const int count = argc > 1 ? std::max(1, QByteArray(argv[1]).toInt()) : 100;
    const QDir output(QDir(QCoreApplication::applicationDirPath()).filePath("output"));
    const QString fileName = QStringLiteral("acquisition_test_%1.csv").arg(QUuid::createUuid().toString(QUuid::WithoutBraces));
    const QString lowerPath = output.filePath("leg_length_lower/" + fileName);
    const QString upperPath = output.filePath("leg_length_upper/" + fileName);
    const QString posePath = output.filePath("pose_lower/" + fileName);
    MainWindow window;
    window.setAttribute(Qt::WA_DontShowOnScreen);
    // This acquisition test needs the charts, but no native 3D surface.
    auto* scene = window.findChild<QDockWidget*>("viz3dTabDock");
    auto* charts = window.findChild<QDockWidget*>("chartsTabDock");
    require(scene && charts, "workspace docks");
    scene->hide();
    charts->show();
    charts->raise();
    auto* chartTabs = window.findChild<stewart::ChartPanel*>()->findChild<QTabWidget*>();
    window.show();
    QUdpSocket lower, upper, unknown, local;
    for (auto* socket : {&lower, &upper, &unknown, &local})
        require(socket->bind(QHostAddress(QHostAddress::LocalHost), quint16(0)), "loopback bind");
    const auto port = local.localPort();
    local.close();
    auto button = [&](const char* name) { window.findChild<QPushButton*>(name)->click(); };
    auto check = [&](const char* name) { window.findChild<QCheckBox*>(name)->setChecked(true); };
    auto edit = [&](const char* name, const QString& text) { window.findChild<QLineEdit*>(name)->setText(text); };
    auto spin = [&](const char* name, int n) { window.findChild<QSpinBox*>(name)->setValue(n); };
    spin("localPortSpinBox", port);
    spin("lowerPlatformPortSpinBox", lower.localPort());
    spin("upperPlatformPortSpinBox", upper.localPort());
    edit("lowerPlatformIpLineEdit", "127.0.0.1");
    edit("upperPlatformIpLineEdit", "127.0.0.1");
    check("lowerPlatformEnabledCheckBox");
    check("upperPlatformEnabledCheckBox");
    edit("lowerCsvPathLineEdit", fileName);
    edit("upperCsvPathLineEdit", fileName);
    edit("lowerFkCsvPathLineEdit", fileName);
    button("bindButton");
    button("lowerEncoderZeroButton");
    auto send = [&](QUdpSocket& socket, const QByteArray& bytes) {
        require(socket.writeDatagram(bytes, QHostAddress::LocalHost, port) == bytes.size(), "send");
    };
    for (int i = 0; i < 10; ++i) send(lower, periodic(10000000, i));
    QTimer timer;
    timer.setTimerType(Qt::PreciseTimer);
    int sequence = 0;
    QElapsedTimer elapsed;
    QVector<qint64> intervals;
    qint64 previous = 0;
    QObject::connect(&timer, &QTimer::timeout, [&] {
        const auto now = elapsed.elapsed();
        intervals.append(now - previous);
        previous = now;
        chartTabs->setCurrentIndex(std::min(3, sequence * 4 / count));
        send(lower, periodic(10000000, sequence));
        send(upper, periodic(50000000, sequence));
        if (sequence % 50 == 0) {
            auto bad = periodic(42, sequence);
            send(unknown, bad);
            bad[4] = char(bad[4] ^ 1);
            send(lower, bad);
        }
        if (++sequence == count) {
            timer.stop();
            QTimer::singleShot(250, &app, &QCoreApplication::quit);
        }
    });
    QTimer::singleShot(2300, [&] {
        require(window.findChild<QLabel*>("lowerEncoderZeroStatusLabel")->text().contains("10"), "encoder zero");
        edit("targetIpLineEdit", "127.0.0.1");
        spin("targetPortSpinBox", lower.localPort());
        button("f6SendButton");
        button("startCollectButton");
        check("lowerFkEnabledCheckBox");
        elapsed.start();
        timer.start(10);
    });
    app.exec();
    button("stopCollectButton");
    window.findChild<QCheckBox*>("lowerFkEnabledCheckBox")->setChecked(false);
    for (int tab = 0; tab < 4; ++tab) {
        auto* view = chartTabs->widget(tab)->findChild<QChartView*>();
        const auto series = view->chart()->series();
        for (auto* line : series)
            require(static_cast<QLineSeries*>(line)->count() > 0, "chart series received samples");
    }
    verifyCsv(lowerPath, count, true);
    verifyCsv(upperPath, count, false);
    QFile pose(posePath);
    require(pose.open(QIODevice::ReadOnly), "open pose");
    pose.readLine();
    for (int i = 0; i < count; ++i) {
        const auto row = pose.readLine().trimmed().split(',');
        require(row.size() == 11 && row[8] == "1" && std::abs(row[3].toDouble()-695) < 1e-4, "pose rows");
    }
    require(pose.atEnd(), "extra pose rows");
    pose.close();
    for (const QString& path : {lowerPath, upperPath, posePath}) {
        require(QFile::remove(path), "remove generated test CSV");
    }
    std::sort(intervals.begin(), intervals.end());
    const auto result = QString("samples/platform=%1 pose=%1 elapsed_ms=%2 timer_interval_p99_ms=%3")
        .arg(count).arg(previous).arg(intervals[(count-1)*99/100]).toUtf8();
    std::fprintf(stderr, "%s\n", result.constData());
    if (argc > 2) {
        QFile report(QString::fromLocal8Bit(argv[2]));
        require(report.open(QIODevice::WriteOnly) && report.write(result) == result.size(), "test report");
    }
    return 0;
}
