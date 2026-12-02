#include "ChartPanel.h"

#include <QTabWidget>
#include <QVBoxLayout>
#include <QtMath>

namespace stewart {
namespace {

constexpr double kRad2Deg = 180.0 / M_PI;

QStringList legNames(const QString& prefix = QStringLiteral("L"))
{
    QStringList out;
    for (int i = 1; i <= 6; ++i) {
        out << QStringLiteral("%1%2").arg(prefix).arg(i);
    }
    return out;
}

QStringList torqueNames()
{
    QStringList out;
    for (int i = 1; i <= 6; ++i) {
        out << QStringLiteral("T%1").arg(i);
    }
    return out;
}

QStringList targetLegNames()
{
    QStringList out;
    for (int i = 1; i <= 6; ++i) {
        out << QString::fromUtf8("L%1 \xE5\xAE\x9E\xE6\xB5\x8B").arg(i);
    }
    for (int i = 1; i <= 6; ++i) {
        out << QString::fromUtf8("L%1 \xE7\x9B\xAE\xE6\xA0\x87").arg(i);
    }
    return out;
}

} // namespace

ChartPanel::ChartPanel(QWidget* parent)
    : QWidget(parent)
    , m_tabs(new QTabWidget(this))
{
    m_clock.start();

    m_legs = new TimeSeriesChart(legNames(), QString::fromUtf8("\xE8\x85\xBF\xE9\x95\xBF mm"));
    m_torques = new TimeSeriesChart(torqueNames(), QString::fromUtf8("\xE7\x94\xB5\xE6\x9C\xBA\xE8\xBD\xAC\xE7\x9F\xA9"));

    m_pose = new TimeSeriesChart(QStringList{QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")},
                                  QString::fromUtf8("\xE4\xBD\x8D\xE7\xBD\xAE mm"));
    m_pose->addSecondaryAxis(QStringList{QStringLiteral("Roll"), QStringLiteral("Pitch"), QStringLiteral("Yaw")},
                              QString::fromUtf8("\xE5\xA7\xBF\xE6\x80\x81 \xC2\xB0"));

    m_target = new TimeSeriesChart(targetLegNames(), QString::fromUtf8("\xE8\x85\xBF\xE9\x95\xBF mm"));
    for (int i = 0; i < 6; ++i) {
        m_target->setSeriesDashed(QString::fromUtf8("L%1 \xE7\x9B\xAE\xE6\xA0\x87").arg(i + 1), true);
    }

    m_tabs->addTab(m_legs, QString::fromUtf8("\xE8\x85\xBF\xE9\x95\xBF"));
    m_tabs->addTab(m_torques, QString::fromUtf8("\xE8\xBD\xAC\xE7\x9F\xA9"));
    m_tabs->addTab(m_pose, QString::fromUtf8("\xE4\xBD\x8D\xE5\xA7\xBF"));
    m_tabs->addTab(m_target, QString::fromUtf8("\xE7\x9B\xAE\xE6\xA0\x87 vs \xE5\xAE\x9E\xE6\xB5\x8B"));

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(m_tabs);

    connect(m_tabs, &QTabWidget::currentChanged, this, &ChartPanel::rewireLiveness);
    rewireLiveness(m_tabs->currentIndex());
}

void ChartPanel::rewireLiveness(int currentIndex)
{
    m_legs->setLive(currentIndex == 0);
    m_torques->setLive(currentIndex == 1);
    m_pose->setLive(currentIndex == 2);
    m_target->setLive(currentIndex == 3);
}

void ChartPanel::appendLegs(qint64 tMs, const QVector<double>& legsMm)
{
    if (legsMm.size() == 6) m_legs->appendSample(tMs, legsMm);
}

void ChartPanel::appendTorques(qint64 tMs, const QVector<qint32>& torques)
{
    if (!m_torques->isLive()) return;
    QVector<double> dbl;
    dbl.reserve(torques.size());
    for (qint32 v : torques) {
        dbl.append(static_cast<double>(v));
    }
    m_torques->appendSample(tMs, dbl);
}

void ChartPanel::appendPose(qint64 tMs, const Pose6& pose)
{
    if (!m_pose->isLive()) return;
    const QVector<double> pos = {pose.x, pose.y, pose.z};
    const QVector<double> rot = {
        pose.roll * kRad2Deg,
        pose.pitch * kRad2Deg,
        pose.yaw * kRad2Deg,
    };
    m_pose->appendSample(tMs, pos, rot);
}

void ChartPanel::appendTargetVsMeasured(qint64 time, const QVector<double>& measured,
                                        const QVector<double>& target)
{
    if (m_tabs->currentWidget() == m_target)
        m_target->appendSample(time, measured + target);
}

void ChartPanel::setWindowMode(TimeSeriesChart::WindowMode m, int n, double seconds)
{
    m_legs->setWindow(m, n, seconds);
    m_torques->setWindow(m, n, seconds);
    m_pose->setWindow(m, n, seconds);
    m_target->setWindow(m, n, seconds);
}

void ChartPanel::clearAll()
{
    m_legs->clear();
    m_torques->clear();
    m_pose->clear();
    m_target->clear();
}

} // namespace stewart
