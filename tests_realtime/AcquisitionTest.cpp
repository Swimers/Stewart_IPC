#include "MainWindow.h"
#include "chart/ChartPanel.h"

#include <QApplication>
#include <QCheckBox>
#include <QDir>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QUdpSocket>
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
}

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    const int count = argc > 1 ? std::max(1, QByteArray(argv[1]).toInt()) : 100;
    QTemporaryDir output;
    require(output.isValid(), "temp directory");
    MainWindow window;
    window.setAttribute(Qt::WA_DontShowOnScreen);
    auto* tabs = window.findChild<QTabWidget*>("tabWidget");
    tabs->setCurrentWidget(window.findChild<QWidget*>("chartsTab"));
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
    edit("lowerCsvPathLineEdit", output.filePath("lower.csv"));
    edit("upperCsvPathLineEdit", output.filePath("upper.csv"));
    edit("lowerFkCsvPathLineEdit", output.filePath("pose.csv"));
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
    verifyCsv(output.filePath("lower.csv"), count, true);
    verifyCsv(output.filePath("upper.csv"), count, false);
    QFile pose(output.filePath("pose.csv"));
    require(pose.open(QIODevice::ReadOnly), "open pose");
    pose.readLine();
    for (int i = 0; i < count; ++i) {
        const auto row = pose.readLine().trimmed().split(',');
        require(row.size() == 11 && row[8] == "1" && std::abs(row[3].toDouble()-695) < 1e-4, "pose rows");
    }
    require(pose.atEnd(), "extra pose rows");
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
