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
