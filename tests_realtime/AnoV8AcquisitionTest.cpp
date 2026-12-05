#include "data/CsvRecorder.h"
#include "device/ImuSerialClient.h"

#include <QCoreApplication>
#include <QFile>
#include <QTemporaryDir>
#include <QtEndian>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace {
void require(bool ok, const char* message)
{
    if (!ok) {
        std::fprintf(stderr, "%s\n", message);
        std::exit(1);
    }
}

QByteArray frame(quint8 id, const QByteArray& payload)
{
    QByteArray bytes = QByteArray::fromHex("ab42fe");
    bytes += char(id);
    bytes += char(payload.size() & 0xff);
    bytes += char(payload.size() >> 8);
    bytes += payload;
    quint8 sc = 0;
    quint8 ac = 0;
    for (char b : bytes) {
        sc += static_cast<quint8>(b);
        ac += sc;
    }
    bytes += char(sc);
    bytes += char(ac);
    return bytes;
}

QByteArray floats(std::initializer_list<float> values)
{
    QByteArray payload;
    for (float value : values) {
        quint32 bits;
        std::memcpy(&bits, &value, sizeof(bits));
        uchar encoded[4];
        qToLittleEndian(bits, encoded);
        payload.append(reinterpret_cast<const char*>(encoded), sizeof(encoded));
    }
    return payload;
}

QByteArray status(quint8 seq, quint8 validMask)
{
    QByteArray payload = QByteArray::fromHex("00000000e80300001f0000");
    payload[0] = char(seq);
    payload[9] = char(validMask);
    return frame(0xf8, payload);
}

void feed(imu::ImuSerialClient& client, const QByteArray& bytes)
{
    require(QMetaObject::invokeMethod(&client, "processBytes", Qt::DirectConnection,
                                    Q_ARG(QByteArray, bytes)), "serial ingestion slot");
}
} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    imu::ImuSerialClient client;
    client.setProtocol(imu::ImuProtocol::AnoDtV8);
    int updates = 0;
    QObject::connect(&client, &imu::ImuSerialClient::sampleUpdated,
                     [&updates](const imu::ImuSample&) { ++updates; });
    const auto f2 = QByteArray::fromHex("ab42fef20c000000803f000000bf000000006710");
    const auto f8 = QByteArray::fromHex("ab42fef80b0001000000e8030000020200defb");
    for (const char byte : f2) feed(client, QByteArray(1, byte));
    require(updates == 0, "do not publish an incomplete round");
    feed(client, f8.left(3));
    feed(client, f8.mid(3));
    const auto partial = client.latest();
    require(updates == 1 && partial.protocol == imu::ImuProtocol::AnoDtV8
            && partial.anoV8.sequence == 1 && partial.anoV8.readMs == 1000
            && partial.anoV8.validMask == 2 && partial.anoV8.adxlG[0][0] == 1
            && partial.anoV8.adxlG[0][1] == -0.5 && !partial.hasGyro, "firmware example");

    const auto f1 = frame(0xf1, floats({1, -2, 3, 0.125f, -0.25f, 0.5f}));
    const auto f3 = frame(0xf3, floats({4, 5, 6}));
    const auto f4 = frame(0xf4, floats({7, 8, 9}));
    const auto f5 = frame(0xf5, floats({10, 11, 1e-7f}));
    feed(client, f1 + f2 + f3 + f4 + f5 + status(2, 0x1f));
    const auto full = client.latest();
    require(updates == 2 && full.anoV8.validMask == 0x1f && full.hasAcceleration && full.hasGyro
            && !full.hasAngle && full.accelerationG[1] == -2 && full.gyroRadps[2] == 0.5
            && std::abs(full.gyroDps[0] - 7.161972439) < 1e-8
            && full.anoV8.adxlG[2][0] == 7 && full.anoV8.adxlG[3][0] == 10, "decode complete V8 round");

    QByteArray invalidStatus = status(3, 0x03);
    invalidStatus.chop(1);
    invalidStatus += char(status(3, 0x03).back() ^ 1);
    feed(client, f1 + invalidStatus + f2 + status(4, 0x03));
    require(updates == 3 && client.latest().anoV8.sequence == 4 && client.latest().anoV8.validMask == 2
            && !client.latest().hasAcceleration && client.latest().anoV8.adxlG[2][0] == 0,
            "recover from bad F8 and discard the incomplete round");
    const auto nonFinite = frame(0xf2, floats({std::numeric_limits<float>::quiet_NaN(), 1, 2}));
    feed(client, nonFinite + f3 + status(5, 2));
    require(updates == 4 && client.latest().anoV8.validMask == 0 && client.latest().anoV8.adxlG[1][0] == 0,
            "reject non-finite data and honor firmware validity mask");

    client.setProtocol(imu::ImuProtocol::AnoDt);
    const auto legacy = QByteArray::fromHex("aafff10c000000000020000000000000c63baaff0409102700000000000000ede4");
    feed(client, legacy.left(1));
    feed(client, legacy.mid(1));
    require(client.latest().protocol == imu::ImuProtocol::AnoDt && client.latest().hasAngle
            && client.latest().accelerationG[2] == 1, "legacy ANO attitude and acceleration");
    client.setProtocol(imu::ImuProtocol::Auto);
    feed(client, QByteArray::fromHex("5553000000000000"));
    require(client.latest().protocol == imu::ImuProtocol::Hwt6033 && client.latest().hasAngle, "legacy HWT");
    feed(client, f2 + f8);
    require(!client.latest().hasAngle && client.latest().anoV8.validMask == 2, "auto switch clears legacy angles");

    QTemporaryDir output;
    require(output.isValid(), "temporary output directory");
    CsvRecorder recorder;
    QString error;
    const auto path = output.filePath("legs.csv");
    require(recorder.start(path, true, &error), "start recorder");
    rwcontrol::Feedback feedback;
    const QVector<CsvRecorder::ImuSnapshot> snapshots{{true, full}, {true, partial}};
    require(recorder.appendSample(feedback, {}, QVector<double>(6, 853.0), snapshots, &error), "save snapshot");
    recorder.stop();
    require(recorder.takeError().isEmpty(), "recorder flush");
    QFile readback(path);
    require(readback.open(QIODevice::ReadOnly), "open CSV");
    const auto header = readback.readLine().trimmed().split(',');
    const auto row = readback.readLine().trimmed().split(',');
    require(row.size() == header.size() && header.indexOf("L1_abs_mm") == 89, "CSV width and original column order");
    const auto cell = [&](const char* name) {
        const int column = header.indexOf(name);
        require(column >= 0, name);
        return row[column];
    };
    require(cell("imu1_protocol") == "ANO_DT_V8" && cell("imu1_acc_y_g").toDouble() == -2
            && cell("imu1_ano_v8_gyro_z_radps").toDouble() == 0.5
            && cell("imu1_ano_v8_adxl355_h4_acc_x_g").toDouble() == 7
            && cell("imu1_ano_v8_adxl355_h3_acc_x_g").toDouble() == 10
            && cell("imu1_ano_v8_adxl355_h3_acc_z_g").toFloat() == 1e-7f
            && cell("imu2_ano_v8_adxl355_h1_acc_y_g").toDouble() == -0.5
            && cell("imu2_ano_v8_valid_mask") == "2"
            && cell("imu2_gyro_x_dps") == "0" && cell("imu1_yaw_deg") == "0"
            && cell("imu3_valid") == "0" && cell("imu3_ano_v8_adxl355_h1_acc_x_g") == "0",
            "CSV mapping and zero filling");

    ImuCsvRecorder first, second;
    imu::ImuSerialClient other;
    other.setProtocol(imu::ImuProtocol::Hwt6033);
    QObject::connect(&client, &imu::ImuSerialClient::measurementDecoded,
                     [&first](const imu::ImuSample& sample, quint8 id) { first.appendSample(sample, id); });
    QObject::connect(&other, &imu::ImuSerialClient::measurementDecoded,
                     [&second](const imu::ImuSample& sample, quint8 id) { second.appendSample(sample, id); });
    const auto path1 = output.filePath("imu1.csv");
    const auto path2 = output.filePath("imu2.csv");
    require(first.start(path1, 0, &error) && second.start(path2, 1, &error), "start two IMU recordings");
    feed(client, f2 + status(10, 2) + f1 + status(11, 1));
    feed(other, QByteArray::fromHex("55510000000000085552010002000300"));
    first.stop();
    feed(client, f2 + status(12, 2));
    feed(other, QByteArray::fromHex("5553000000000000"));
    second.stop();
    require(!first.sessionOpen() && !second.sessionOpen() && first.writtenRows() == 2 && second.writtenRows() == 3
            && first.takeError().isEmpty() && second.takeError().isEmpty(),
            "each decoded frame or round is recorded until its own channel stops");
    QFile imu1(path1), imu2(path2);
    require(imu1.open(QIODevice::ReadOnly) && imu2.open(QIODevice::ReadOnly), "open independent CSVs");
    const auto header1 = imu1.readLine().trimmed().split(',');
    const auto header2 = imu2.readLine().trimmed().split(',');
    const int seqColumn = header1.indexOf("imu1_ano_v8_sequence");
    require(seqColumn > 0 && header2.contains("imu2_acc_z_g") && !header2.contains("imu1_acc_z_g"),
            "each file has its own channel columns");
    for (const char* seq : {"10", "11"}) {
        const auto fields = imu1.readLine().trimmed().split(',');
        require(fields.size() == header1.size() && fields[0] == "0XF8" && fields[seqColumn] == seq,
                "record every V8 round from the same read in order");
    }
    for (const char* id : {"0X51", "0X52", "0X53"}) {
        const auto fields = imu2.readLine().trimmed().split(',');
        require(fields.size() == header2.size() && fields[0] == id, "record legacy frames independently");
    }
    require(imu1.atEnd() && imu2.atEnd(), "no cross-channel or post-stop samples");
}
