#pragma once

#include <QFile>
#include <QString>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

// One file per session. Jobs execute in submission order on the file-owning thread.
class CsvWriter {
public:
    using Row = std::function<QByteArray()>;
    ~CsvWriter();
    bool start(const QString& path, QIODevice::OpenMode mode, const QByteArray& header, QString* error);
    bool append(Row row);
    void stop();
    bool active() const;
    QString takeError();
    int written() const;
    QString fileName() const { return m_path; }
private:
    void writeRows(const QString& path, QIODevice::OpenMode mode, const QByteArray& header);
    mutable std::mutex m_mutex;
    std::condition_variable m_changed;
    std::thread m_thread;
    std::deque<Row> m_rows;
    QString m_path;
    QString m_error;
    bool m_opening = false;
    bool m_active = false;
    bool m_stop = false;
    int m_written = 0;
};
