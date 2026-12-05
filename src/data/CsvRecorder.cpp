#include "CsvRecorder.h"

#include <QDateTime>
#include <QLocale>
#include <QStringList>

#include <limits>

namespace {

QString csvCell(const QString& value)
{
    QString escaped = value;
    escaped.replace('"', "\"\"");
    if (escaped.contains(',') || escaped.contains('"') || escaped.contains('\n')) {
        return '"' + escaped + '"';
    }
    return escaped;
}

QString csvLine(const QStringList& cells)
{
    QString line;
    for (int index = 0; index < cells.size(); ++index) {
        if (index > 0) {
            line += ',';
        }
        line += csvCell(cells[index]);
    }
    line += '\n';
    return line;
}

QString number(double value)
{
    return QLocale::c().toString(value, 'f', 6);
}

QString rawFloat(double value)
{
    return QLocale::c().toString(value, 'g', std::numeric_limits<float>::max_digits10);
}

QString imuProtocolName(imu::ImuProtocol protocol)
{
    switch (protocol) {
    case imu::ImuProtocol::Hwt6033:
        return "HWT6033";
    case imu::ImuProtocol::AnoDt:
        return "ANO_DT";
    case imu::ImuProtocol::AnoDtV8:
        return "ANO_DT_V8";
    case imu::ImuProtocol::Auto:
    default:
        return "AUTO";
    }
}

void appendImuHeaders(QStringList& cells, int channel)
{
    const QString prefix = QString("imu%1_").arg(channel + 1);
    cells << prefix + "valid"
          << prefix + "protocol"
          << prefix + "timestamp_ms"
          << prefix + "acc_x_g"
          << prefix + "acc_y_g"
          << prefix + "acc_z_g"
          << prefix + "gyro_x_dps"
          << prefix + "gyro_y_dps"
          << prefix + "gyro_z_dps"
          << prefix + "roll_deg"
          << prefix + "pitch_deg"
          << prefix + "yaw_deg"
          << prefix + "acc_frame_count"
          << prefix + "gyro_frame_count"
          << prefix + "angle_frame_count";
}

void appendEmptyImuCells(QStringList& cells)
{
    for (int index = 0; index < 15; ++index) {
        cells << QStringLiteral("0");
    }
}

void appendImuCells(QStringList& cells, const CsvRecorder::ImuSnapshot& snapshot)
{
    if (!snapshot.valid) {
        appendEmptyImuCells(cells);
        return;
    }

    const imu::ImuSample& sample = snapshot.sample;
    cells << "1"
          << imuProtocolName(sample.protocol)
          << QString::number(sample.timestampMs);

    const bool anoV8 = sample.protocol == imu::ImuProtocol::AnoDtV8;
    for (double value : sample.accelerationG) {
        cells << (sample.hasAcceleration ? (anoV8 ? rawFloat(value) : number(value)) : QStringLiteral("0"));
    }
    for (int axis = 0; axis < 3; ++axis) {
        cells << (sample.hasGyro ? number(sample.gyroDps[axis]) : QStringLiteral("0"));
    }
    for (int axis = 0; axis < 3; ++axis) {
        cells << (sample.hasAngle ? number(sample.angleDeg[axis]) : QStringLiteral("0"));
    }

    cells << QString::number(sample.accelerationFrameCount)
          << QString::number(sample.gyroFrameCount)
          << QString::number(sample.angleFrameCount);
}

void appendAnoV8Headers(QStringList& cells, int channel)
{
    const QString prefix = QStringLiteral("imu%1_ano_v8_").arg(channel + 1);
    cells << prefix + "sequence" << prefix + "read_ms" << prefix + "init_mask" << prefix + "valid_mask";
    for (const char* axis : {"x", "y", "z"}) cells << prefix + "gyro_" + axis + "_radps";
    // F2 through F5 correspond to H1, H2, H4, H3 on the board.
    for (int sensor : {1, 2, 4, 3}) {
        for (const char* axis : {"x", "y", "z"}) {
            cells << prefix + QStringLiteral("adxl355_h%1_acc_%2_g").arg(sensor).arg(QLatin1String(axis));
        }
    }
}

void appendAnoV8Cells(QStringList& cells, const CsvRecorder::ImuSnapshot& snapshot)
{
    const bool valid = snapshot.valid && snapshot.sample.protocol == imu::ImuProtocol::AnoDtV8;
    const imu::AnoV8Round empty;
    const auto& round = valid ? snapshot.sample.anoV8 : empty;
    cells << QString::number(round.sequence) << QString::number(round.readMs)
          << QString::number(round.initMask) << QString::number(round.validMask);
    for (int axis = 0; axis < 3; ++axis) {
        cells << ((round.validMask & 1) ? rawFloat(snapshot.sample.gyroRadps[axis]) : QStringLiteral("0"));
    }
    for (int i = 0; i < static_cast<int>(round.adxlG.size()); ++i) {
        for (double value : round.adxlG[i]) {
            cells << ((round.validMask & (2 << i)) ? rawFloat(value) : QStringLiteral("0"));
        }
    }
}

} // namespace

CsvRecorder::~CsvRecorder()
{
    stop();
}

bool CsvRecorder::start(const QString& filePath, bool includeAbsoluteLengths, QString* error)
{
    stop();

    QStringList headers = {
        "timestamp",
        "cmd",
        "crc_ok",
        "error_code",
        "P1",
        "P2",
        "P3",
        "P4",
        "P5",
        "P6",
        "T1",
        "T2",
        "T3",
        "T4",
        "T5",
        "T6",
        "L1_mm",
        "L2_mm",
        "L3_mm",
        "L4_mm",
        "L5_mm",
        "L6_mm",
        "pose_x_mm",
        "pose_y_mm",
        "pose_z_mm",
        "pose_roll_deg",
        "pose_pitch_deg",
        "pose_yaw_deg",
        "pose_converged",
    };
    for (int channel = 0; channel < 4; ++channel) {
        appendImuHeaders(headers, channel);
    }
    if (includeAbsoluteLengths) {
        for (int leg = 1; leg <= 6; ++leg) {
            headers << QStringLiteral("L%1_abs_mm").arg(leg);
        }
    }
    for (int channel = 0; channel < 4; ++channel) appendAnoV8Headers(headers, channel);
    m_includeAbsoluteLengths = includeAbsoluteLengths;
    m_sampleCount = 0;
    return m_writer.start(filePath, QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text,
                          QByteArray::fromHex("efbbbf") + csvLine(headers).toUtf8(), error);
}

void CsvRecorder::stop() { m_writer.stop(); }
bool CsvRecorder::isRecording() const { return m_writer.active(); }
int CsvRecorder::sampleCount() const { return m_sampleCount; }
QString CsvRecorder::filePath() const { return m_writer.fileName(); }

bool CsvRecorder::appendSample(const rwcontrol::Feedback& feedback,
                                const QVector<double>& increments,
                                const QVector<double>& absoluteLengths,
                                const QVector<ImuSnapshot>& imuSnapshots,
                                QString* error)
{
    const auto timestamp = QDateTime::currentDateTime();
    const bool includeAbsoluteLengths = m_includeAbsoluteLengths;
    const bool accepted = m_writer.append([feedback, increments, absoluteLengths, imuSnapshots,
                                           timestamp, includeAbsoluteLengths]() {
        QStringList cells;
        cells << timestamp.toString(Qt::ISODateWithMs)
              << QString("0x%1").arg(static_cast<int>(feedback.cmd), 2, 16, QLatin1Char('0')).toUpper()
              << (feedback.crcOk ? "1" : "0")
              << QString("0x%1").arg(static_cast<int>(feedback.errorCode), 2, 16, QLatin1Char('0')).toUpper();

        for (int index = 0; index < 6; ++index) {
            cells << QString::number(index < feedback.motorPositions.size() ? feedback.motorPositions[index] : 0);
        }
        for (int index = 0; index < 6; ++index) {
            cells << QString::number(index < feedback.motorTorques.size() ? feedback.motorTorques[index] : 0);
        }
        for (int index = 0; index < 6; ++index) {
            cells << (index < increments.size() ? number(increments[index]) : QString());
        }

        // Keep legacy column positions. Solved poses are written to their own file.
        for (int index = 0; index < 7; ++index) cells.append(QString());

        for (int channel = 0; channel < 4; ++channel) {
            if (channel < imuSnapshots.size()) {
                appendImuCells(cells, imuSnapshots[channel]);
            } else {
                appendEmptyImuCells(cells);
            }
        }
        if (includeAbsoluteLengths) {
            for (int index = 0; index < 6; ++index) {
                cells << (index < absoluteLengths.size() ? number(absoluteLengths[index]) : QString());
            }
        }
        const ImuSnapshot empty;
        for (int channel = 0; channel < 4; ++channel) {
            appendAnoV8Cells(cells, channel < imuSnapshots.size() ? imuSnapshots[channel] : empty);
        }

        return csvLine(cells).toUtf8();
    });
    if (accepted) ++m_sampleCount;
    else if (error) *error = QString::fromUtf8("记录已停止接收样本");
    return accepted;
}

bool CsvRecorder::insertSeparator(const QString& label)
{
    const auto timestamp = QDateTime::currentDateTime();
    return m_writer.append([timestamp, label] {
        return QString("%1,>>> %2 <<<\n").arg(timestamp.toString(Qt::ISODateWithMs), label).toUtf8();
    });
}

bool ImuCsvRecorder::start(const QString& path, int channel, QString* error)
{
    QStringList header{QStringLiteral("frame_id")};
    appendImuHeaders(header, channel);
    appendAnoV8Headers(header, channel);
    m_sessionOpen = m_writer.start(path, QIODevice::WriteOnly | QIODevice::NewOnly | QIODevice::Text,
                                  QByteArray::fromHex("efbbbf") + csvLine(header).toUtf8(), error);
    return m_sessionOpen;
}

void ImuCsvRecorder::appendSample(const imu::ImuSample& sample, quint8 frameId)
{
    if (!m_writer.active()) return;
    m_writer.append([snapshot = CsvRecorder::ImuSnapshot{true, sample}, frameId] {
        QStringList cells{QStringLiteral("0x%1").arg(frameId, 2, 16, QLatin1Char('0')).toUpper()};
        appendImuCells(cells, snapshot);
        appendAnoV8Cells(cells, snapshot);
        return csvLine(cells).toUtf8();
    });
}
