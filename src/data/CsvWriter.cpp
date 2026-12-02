#include "CsvWriter.h"
#include <QElapsedTimer>
#include <chrono>

CsvWriter::~CsvWriter() { stop(); }

bool CsvWriter::start(const QString& path, QIODevice::OpenMode mode, const QByteArray& header, QString* error)
{
    stop();
    std::unique_lock<std::mutex> lock(m_mutex);
    m_path = path;
    m_error.clear();
    m_opening = true;
    m_stop = false;
    m_written = 0;
    m_thread = std::thread(&CsvWriter::writeRows, this, path, mode, header);
    m_changed.wait(lock, [this] { return !m_opening; });
    if (!m_active && error) *error = m_error;
    return m_active;
}

bool CsvWriter::append(Row row)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_active) return false;
    if (m_rows.size() >= 2048) {
        m_error = QString::fromUtf8("记录队列已满，已停止接收新行");
        m_active = false;
        m_stop = true;
    } else {
        m_rows.emplace_back(std::move(row));
    }
    m_changed.notify_one();
    return m_active;
}

void CsvWriter::stop()
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active = false;
        m_stop = true;
    }
    m_changed.notify_one();
    if (m_thread.joinable()) m_thread.join();
}

bool CsvWriter::active() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_active;
}

int CsvWriter::written() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_written;
}

QString CsvWriter::takeError()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    QString error;
    error.swap(m_error);
    return error;
}

void CsvWriter::writeRows(const QString& path, QIODevice::OpenMode mode, const QByteArray& header)
{
    QFile file(path);
    const bool opened = file.open(mode) && file.write(header) == header.size() && file.flush();
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_opening = false;
        m_active = opened;
        if (!opened) m_error = file.errorString();
    }
    m_changed.notify_all();
    if (!opened) return;

    QElapsedTimer clock;
    clock.start();
    int unflushed = 0;
    for (;;) {
        std::deque<Row> batch;
        bool stopping;
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_changed.wait_for(lock, std::chrono::milliseconds(200),
                [this] { return m_stop || !m_rows.empty(); });
            batch.swap(m_rows);
            stopping = m_stop;
        }
        bool ok = true;
        for (auto& makeRow : batch) {
            const QByteArray bytes = makeRow();
            if (file.write(bytes) != bytes.size()) { ok = false; break; }
            ++unflushed;
        }
        if (ok && unflushed && (clock.elapsed() >= 1000 || unflushed >= 1000 || stopping)) {
            ok = file.flush();
            if (ok) {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_written += unflushed;
                unflushed = 0;
                clock.restart();
            }
        }
        if (!ok) {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_error = file.errorString();
            m_active = false;
            m_rows.clear();
            return;
        }
        if (stopping) return;
    }
}
