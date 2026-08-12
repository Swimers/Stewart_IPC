#pragma once

#include <QHash>
#include <QStringList>
#include <QVector>
#include <QWidget>

QT_BEGIN_NAMESPACE
namespace QtCharts {
class QChart;
class QChartView;
class QLineSeries;
class QValueAxis;
}
QT_END_NAMESPACE

namespace stewart {

// Rolling time-series chart wrapping QtCharts. Owns a single QChart with up to
// two Y axes (primary + optional secondary), each tracking several named line
// series. Samples come in via appendSample(); the chart trims itself to a
// caller-configured window (last N points OR last T seconds).
class TimeSeriesChart : public QWidget {
    Q_OBJECT
public:
    enum class WindowMode {
        LastNSamples,
        LastTSeconds,
    };

    explicit TimeSeriesChart(const QStringList& primaryNames,
                             const QString& primaryYTitle,
                             QWidget* parent = nullptr);

    void addSecondaryAxis(const QStringList& names, const QString& yTitle);
    void setSeriesDashed(const QString& name, bool dashed);
    void setSeriesColor(const QString& name, const QColor& color);
    void setTitle(const QString& title);

    void appendSample(qint64 elapsedMs,
                      const QVector<double>& primary,
                      const QVector<double>& secondary = {});
    void setWindow(WindowMode mode, int n, double seconds);
    void setLive(bool live);     // false = pause updates while hidden
    bool isLive() const { return m_live; }
    void clear();

private:
    void trim();
    void rescaleAxes();

    QtCharts::QChart*      m_chart = nullptr;
    QtCharts::QChartView*  m_view = nullptr;
    QtCharts::QValueAxis*  m_axisX = nullptr;
    QtCharts::QValueAxis*  m_axisYprim = nullptr;
    QtCharts::QValueAxis*  m_axisYsec = nullptr;
    QStringList            m_primaryNames;
    QStringList            m_secondaryNames;
    QHash<QString, QtCharts::QLineSeries*> m_series;

    WindowMode m_mode = WindowMode::LastNSamples;
    int        m_maxN = 1000;
    double     m_maxSeconds = 30.0;
    bool       m_live = true;
};

} // namespace stewart
