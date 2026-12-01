#pragma once

#include <QString>
#include <QVector>

#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

#include "device/ImuSerialClient.h"
#include "protocol/RwProtocol.h"

class CsvRecorder {
public:
    struct ImuSnapshot {
        bool valid = false;
        imu::ImuSample sample;
    };

    CsvRecorder() = default;
    ~CsvRecorder();

    bool start(const QString& filePath, bool includeAbsoluteLengths, QString* error = nullptr);
    void stop();
    bool isRecording() const;
    int sampleCount() const;
    QString filePath() const;

    bool appendSample(const rwcontrol::Feedback& feedback,
                      const QVector<double>& increments,
                      const QVector<double>& absoluteLengths,
                      const QVector<ImuSnapshot>& imuSnapshots,
                      QString* error = nullptr);
    bool insertSeparator(const QString& label);

private:
    mutable std::mutex m_mutex;
    std::condition_variable m_queueReady;
    std::thread m_writerThread;
    std::deque<QString> m_pendingRows;
    QString m_filePath;
    QString m_asyncError;
    bool m_includeAbsoluteLengths = false;
    bool m_running = false;
    bool m_stopRequested = false;
    int m_sampleCount = 0;
};
