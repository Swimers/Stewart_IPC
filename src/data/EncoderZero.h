#pragma once

#include <QVector>
#include <array>

// A failed sampling window preserves the previous calibration.
class EncoderZero {
public:
    static constexpr int minSamples = 5;

    void begin() {
        m_sums.fill(0);
        m_count = 0;
    }
    void add(const QVector<qint32>& positions) {
        if (positions.size() != 6) return;
        for (int i = 0; i < 6; ++i) m_sums[i] += positions[i];
        ++m_count;
    }
    bool finish() {
        if (m_count < minSamples) return false;
        m_home.resize(6);
        for (int i = 0; i < 6; ++i) m_home[i] = double(m_sums[i]) / m_count;
        return true;
    }
    void invalidate() { begin(); m_home.clear(); }
    int sampleCount() const { return m_count; }
    const QVector<double>& home() const { return m_home; }

private:
    std::array<qint64, 6> m_sums{};
    int m_count = 0;
    QVector<double> m_home;
};
