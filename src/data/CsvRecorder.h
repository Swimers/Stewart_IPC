#pragma once

#include <QString>
#include <QVector>

#include "CsvWriter.h"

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
    QString takeError() { return m_writer.takeError(); }
    int writtenRows() const { return m_writer.written(); }

    bool appendSample(const rwcontrol::Feedback& feedback,
                      const QVector<double>& increments,
                      const QVector<double>& absoluteLengths,
                      const QVector<ImuSnapshot>& imuSnapshots,
                      QString* error = nullptr);
    bool insertSeparator(const QString& label);

private:
    CsvWriter m_writer;
    bool m_includeAbsoluteLengths = false;
    int m_sampleCount = 0;
};

class ImuCsvRecorder {
public:
    bool start(const QString& path, int channel, QString* error);
    void appendSample(const imu::ImuSample& sample, quint8 frameId);
    void stop() { m_writer.stop(); m_sessionOpen = false; }
    bool sessionOpen() const { return m_sessionOpen; }
    QString takeError() { return m_writer.takeError(); }
    int writtenRows() const { return m_writer.written(); }
    QString filePath() const { return m_writer.fileName(); }

private:
    CsvWriter m_writer;
    bool m_sessionOpen = false;
};
