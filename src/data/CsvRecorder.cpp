#include "CsvRecorder.h"

#include <QDateTime>
#include <QElapsedTimer>
#include <QFile>
#include <QIODevice>
#include <QLocale>
#include <QStringList>
#include <QTextStream>
#include <QtGlobal>
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
#include <QStringConverter>
#endif

#include <chrono>

namespace {

constexpr int kFlushIntervalMs = 1000;
constexpr int kFlushSampleInterval = 1000;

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

QString imuProtocolName(imu::ImuProtocol protocol)
{
    switch (protocol) {
    case imu::ImuProtocol::Hwt6033:
        return "HWT6033";
    case imu::ImuProtocol::AnoDt:
        return "ANO_DT";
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
        cells << QString();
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

    for (int axis = 0; axis < 3; ++axis) {
        cells << (sample.hasAcceleration ? number(sample.accelerationG[axis]) : QString());
    }
    for (int axis = 0; axis < 3; ++axis) {
        cells << (sample.hasGyro ? number(sample.gyroDps[axis]) : QString());
    }
    for (int axis = 0; axis < 3; ++axis) {
        cells << (sample.hasAngle ? number(sample.angleDeg[axis]) : QString());
    }

    cells << QString::number(sample.accelerationFrameCount)
          << QString::number(sample.gyroFrameCount)
          << QString::number(sample.angleFrameCount);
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
    const QString headerLine = csvLine(headers);

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_filePath = filePath;
        m_includeAbsoluteLengths = includeAbsoluteLengths;
        m_asyncError.clear();
        m_pendingRows.clear();
        m_sampleCount = 0;
        m_stopRequested = false;
        m_running = true;
    }

    std::mutex startupMutex;
    std::condition_variable startupReady;
    bool startupDone = false;
    bool startupOk = false;
    QString startupError;

    m_writerThread = std::thread([this, filePath, headerLine, &startupMutex, &startupReady, &startupDone, &startupOk, &startupError]() {
        QFile file(filePath);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::Truncate)) {
            {
                std::lock_guard<std::mutex> lock(startupMutex);
                startupError = file.errorString();
                startupDone = true;
                startupOk = false;
            }
            startupReady.notify_one();
            return;
        }

        QTextStream stream(&file);
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
        stream.setEncoding(QStringConverter::Utf8);
#else
        stream.setCodec("UTF-8");
#endif
        stream << QChar(0xFEFF);
        stream << headerLine;
        stream.flush();

        {
            std::lock_guard<std::mutex> lock(startupMutex);
            startupDone = true;
            startupOk = true;
        }
        startupReady.notify_one();

        QElapsedTimer flushClock;
        flushClock.start();
        int rowsSinceFlush = 0;

        while (true) {
            std::deque<QString> rows;
            bool shouldStop = false;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_queueReady.wait_for(lock, std::chrono::milliseconds(200), [this]() {
                    return m_stopRequested || !m_pendingRows.empty();
                });
                rows.swap(m_pendingRows);
                shouldStop = m_stopRequested;
            }

            for (const QString& row : rows) {
                stream << row;
            }
            rowsSinceFlush += static_cast<int>(rows.size());

            if (rowsSinceFlush >= kFlushSampleInterval || flushClock.elapsed() >= kFlushIntervalMs || shouldStop) {
                stream.flush();
                rowsSinceFlush = 0;
                flushClock.restart();
            }

            if (stream.status() != QTextStream::Ok) {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_asyncError = QString::fromUtf8("CSV 写入失败");
                m_running = false;
                break;
            }

            if (shouldStop && rows.empty()) {
                break;
            }
        }

        stream.flush();
        file.close();
    });

    {
        std::unique_lock<std::mutex> lock(startupMutex);
        startupReady.wait(lock, [&startupDone]() { return startupDone; });
    }

    if (!startupOk) {
        if (m_writerThread.joinable()) {
            m_writerThread.join();
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_running = false;
            m_stopRequested = false;
        }
        if (error != nullptr) {
            *error = startupError;
        }
        return false;
    }
    return true;
}

void CsvRecorder::stop()
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_running && !m_writerThread.joinable()) {
            m_sampleCount = 0;
            return;
        }
        m_stopRequested = true;
    }
    m_queueReady.notify_one();
    if (m_writerThread.joinable()) {
        m_writerThread.join();
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    m_pendingRows.clear();
    m_running = false;
    m_stopRequested = false;
    m_sampleCount = 0;
}

bool CsvRecorder::isRecording() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_running;
}

int CsvRecorder::sampleCount() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_sampleCount;
}

QString CsvRecorder::filePath() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_filePath;
}

bool CsvRecorder::appendSample(const rwcontrol::Feedback& feedback,
                                const QVector<double>& increments,
                                const QVector<double>& absoluteLengths,
                                const QVector<ImuSnapshot>& imuSnapshots,
                                QString* error)
{
    bool includeAbsoluteLengths;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_running) {
            if (error != nullptr) {
                *error = "CSV 文件未打开";
            }
            return false;
        }
        if (!m_asyncError.isEmpty()) {
            if (error != nullptr) {
                *error = m_asyncError;
            }
            return false;
        }
        includeAbsoluteLengths = m_includeAbsoluteLengths;
    }

    QStringList cells;
    cells << QDateTime::currentDateTime().toString(Qt::ISODateWithMs)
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

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_running) {
            if (error != nullptr) {
                *error = "CSV 文件未打开";
            }
            return false;
        }
        m_pendingRows.push_back(csvLine(cells));
        ++m_sampleCount;
    }
    m_queueReady.notify_one();
    return true;
}

bool CsvRecorder::insertSeparator(const QString& label)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_running) {
            return false;
        }
    }

    const QString ts = QDateTime::currentDateTime().toString(Qt::ISODateWithMs);
    const QString row = QString("%1,>>> %2 <<<\n").arg(ts, label);
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_running) {
            return false;
        }
        m_pendingRows.push_back(row);
    }
    m_queueReady.notify_one();
    return true;
}
