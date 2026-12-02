#include "TimeSeriesChart.h"

#include <QChart>
#include <QChartView>
#include <QLineSeries>
#include <QValueAxis>
#include <QPainter>
#include <QPen>
#include <QVBoxLayout>

#include <algorithm>
#include <limits>

namespace stewart {



namespace {

QColor paletteColor(int idx)
{
    static const QVector<QColor> kPalette = {
        QColor(  0, 120, 215),
        QColor(220,  80,  60),
        QColor( 60, 180,  90),
        QColor(220, 160,  40),
        QColor(150,  80, 200),
        QColor( 40, 180, 200),
    };
    return kPalette[idx % kPalette.size()];
}

} // namespace

TimeSeriesChart::TimeSeriesChart(const QStringList& primaryNames,
                                  const QString& primaryYTitle,
                                  QWidget* parent)
    : QWidget(parent)
    , m_chart(new QChart)
    , m_primaryNames(primaryNames)
{
    m_chart->setMargins(QMargins(4, 4, 4, 4));
    m_chart->legend()->setAlignment(Qt::AlignBottom);
    m_chart->setAnimationOptions(QChart::NoAnimation);

    m_axisX = new QValueAxis(m_chart);
    m_axisX->setTitleText(QString::fromUtf8("\xE6\x97\xB6\xE9\x97\xB4 s"));
    m_axisX->setLabelFormat("%.1f");
    m_axisX->setRange(0.0, m_maxSeconds);

    m_axisYprim = new QValueAxis(m_chart);
    m_axisYprim->setTitleText(primaryYTitle);
    m_axisYprim->setLabelFormat("%.2f");

    m_chart->addAxis(m_axisX, Qt::AlignBottom);
    m_chart->addAxis(m_axisYprim, Qt::AlignLeft);

    int idx = 0;
    for (const QString& name : primaryNames) {
        auto* s = new QLineSeries(m_chart);
        s->setName(name);
        QPen pen(paletteColor(idx));
        pen.setWidthF(1.5);
        s->setPen(pen);
        s->setUseOpenGL(false);
        m_chart->addSeries(s);
        s->attachAxis(m_axisX);
        s->attachAxis(m_axisYprim);
        m_series.insert(name, s);
        ++idx;
    }

    m_view = new QChartView(m_chart, this);
    m_view->setRenderHint(QPainter::Antialiasing, false);
    m_view->setRubberBand(QChartView::NoRubberBand);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(m_view);
}

void TimeSeriesChart::addSecondaryAxis(const QStringList& names, const QString& yTitle)
{
    if (m_axisYsec != nullptr) {
        return;
    }
    m_axisYsec = new QValueAxis(m_chart);
    m_axisYsec->setTitleText(yTitle);
    m_axisYsec->setLabelFormat("%.3f");
    m_chart->addAxis(m_axisYsec, Qt::AlignRight);

    m_secondaryNames = names;
    int idx = m_primaryNames.size();
    for (const QString& name : names) {
        auto* s = new QLineSeries(m_chart);
        s->setName(name);
        QPen pen(paletteColor(idx));
        pen.setWidthF(1.5);
        s->setPen(pen);
        m_chart->addSeries(s);
        s->attachAxis(m_axisX);
        s->attachAxis(m_axisYsec);
        m_series.insert(name, s);
        ++idx;
    }
}

void TimeSeriesChart::setSeriesDashed(const QString& name, bool dashed)
{
    if (!m_series.contains(name)) {
        return;
    }
    QLineSeries* s = m_series.value(name);
    QPen pen = s->pen();
    pen.setStyle(dashed ? Qt::DashLine : Qt::SolidLine);
    s->setPen(pen);
}

void TimeSeriesChart::setSeriesColor(const QString& name, const QColor& color)
{
    if (!m_series.contains(name)) {
        return;
    }
    QLineSeries* s = m_series.value(name);
    QPen pen = s->pen();
    pen.setColor(color);
    s->setPen(pen);
}

void TimeSeriesChart::setTitle(const QString& title)
{
    m_chart->setTitle(title);
}

void TimeSeriesChart::appendSample(qint64 elapsedMs,
                                    const QVector<double>& primary,
                                    const QVector<double>& secondary)
{
    if (!m_live) {
        return;
    }

    const qreal x = static_cast<qreal>(elapsedMs) / 1000.0;
    for (int i = 0; i < m_primaryNames.size() && i < primary.size(); ++i) {
        m_series.value(m_primaryNames[i])->append(x, primary[i]);
    }
    for (int i = primary.size(); i < m_primaryNames.size(); ++i) {
        auto* absent = m_series.value(m_primaryNames[i]);
        if (absent->count()) absent->clear();
    }
    for (int i = 0; i < m_secondaryNames.size() && i < secondary.size(); ++i) {
        m_series.value(m_secondaryNames[i])->append(x, secondary[i]);
    }
    trim();
    if (!m_axisClock.isValid() || m_axisClock.elapsed() >= 150) {
        rescaleAxes();
        m_axisClock.start();
    }
}

void TimeSeriesChart::setWindow(WindowMode mode, int n, double seconds)
{
    m_mode = mode;
    m_maxN = std::max(50, n);
    m_maxSeconds = std::max(1.0, seconds);
    trim();
    rescaleAxes();
}

void TimeSeriesChart::setLive(bool live)
{
    m_live = live;
}

void TimeSeriesChart::clear()
{
    for (QLineSeries* s : m_series) {
        s->clear();
    }
    m_axisX->setRange(0.0, m_maxSeconds);
    m_axisClock.invalidate();
}

void TimeSeriesChart::trim()
{
    if (m_mode == WindowMode::LastNSamples) {
        for (QLineSeries* s : m_series) {
            const int over = s->count() - m_maxN;
            if (over > 0) {
                s->removePoints(0, over);
            }
        }
        return;
    }

    // LastTSeconds
    qreal latestX = -std::numeric_limits<qreal>::infinity();
    for (QLineSeries* s : m_series) {
        if (s->count() > 0) {
            latestX = std::max(latestX, s->at(s->count() - 1).x());
        }
    }
    if (!std::isfinite(latestX)) {
        return;
    }
    const qreal cutoff = latestX - m_maxSeconds;
    for (QLineSeries* s : m_series) {
        int dropped = 0;
        while (dropped < s->count() && s->at(dropped).x() < cutoff) {
            ++dropped;
        }
        if (dropped > 0) {
            s->removePoints(0, dropped);
        }
    }
}

void TimeSeriesChart::rescaleAxes()
{
    qreal xMax = 0.0;
    qreal xMin = std::numeric_limits<qreal>::infinity();
    qreal yMinPrim = std::numeric_limits<qreal>::infinity();
    qreal yMaxPrim = -std::numeric_limits<qreal>::infinity();
    qreal yMinSec = std::numeric_limits<qreal>::infinity();
    qreal yMaxSec = -std::numeric_limits<qreal>::infinity();

    for (const QString& name : m_primaryNames) {
        QLineSeries* s = m_series.value(name);
        for (const QPointF& p : s->pointsVector()) {
            yMinPrim = std::min(yMinPrim, p.y());
            yMaxPrim = std::max(yMaxPrim, p.y());
            xMax = std::max(xMax, p.x());
            xMin = std::min(xMin, p.x());
        }
    }
    for (const QString& name : m_secondaryNames) {
        QLineSeries* s = m_series.value(name);
        for (const QPointF& p : s->pointsVector()) {
            yMinSec = std::min(yMinSec, p.y());
            yMaxSec = std::max(yMaxSec, p.y());
            xMax = std::max(xMax, p.x());
            xMin = std::min(xMin, p.x());
        }
    }

    if (m_mode == WindowMode::LastTSeconds) {
        xMin = std::max(0.0, xMax - m_maxSeconds);
        xMax = std::max(xMax, m_maxSeconds);
    } else if (!std::isfinite(xMin)) {
        xMin = 0;
        xMax = m_maxSeconds;
    }
    m_axisX->setRange(xMin, xMax + 0.001);

    if (std::isfinite(yMinPrim) && std::isfinite(yMaxPrim)) {
        if (qFuzzyCompare(yMinPrim, yMaxPrim)) {
            yMinPrim -= 1.0;
            yMaxPrim += 1.0;
        }
        const qreal pad = (yMaxPrim - yMinPrim) * 0.08;
        m_axisYprim->setRange(yMinPrim - pad, yMaxPrim + pad);
    }
    if (m_axisYsec != nullptr && std::isfinite(yMinSec) && std::isfinite(yMaxSec)) {
        if (qFuzzyCompare(yMinSec, yMaxSec)) {
            yMinSec -= 1.0;
            yMaxSec += 1.0;
        }
        const qreal pad = (yMaxSec - yMinSec) * 0.08;
        m_axisYsec->setRange(yMinSec - pad, yMaxSec + pad);
    }
}

} // namespace stewart
