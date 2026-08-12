#include "GeometryParamsWidget.h"

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>

namespace stewart {
namespace {

QDoubleSpinBox* makeBox(double min, double max, double step, double initial, int decimals = 2)
{
    auto* box = new QDoubleSpinBox;
    box->setRange(min, max);
    box->setSingleStep(step);
    box->setDecimals(decimals);
    box->setValue(initial);
    return box;
}

} // namespace

GeometryParamsWidget::GeometryParamsWidget(QWidget* parent)
    : QWidget(parent)
{
    StewartGeometry def{};
    m_lowerRadius   = makeBox(50.0, 2000.0, 5.0, def.lowerRadiusMm);
    m_upperRadius   = makeBox(50.0, 2000.0, 5.0, def.upperRadiusMm);
    m_lowerPhase    = makeBox(0.0, 59.9, 0.5, def.lowerPhaseDeg);
    m_upperPhase    = makeBox(0.0, 59.9, 0.5, def.upperPhaseDeg);
    m_upperRotation = makeBox(-180.0, 180.0, 1.0, def.upperRotationDeg);
    m_homeHeight    = makeBox(50.0, 3000.0, 5.0, def.homeHeightMm);
    m_legMin        = makeBox(10.0, 3000.0, 5.0, def.legMinMm);
    m_legMax        = makeBox(20.0, 4000.0, 5.0, def.legMaxMm);

    auto* group = new QGroupBox(QString::fromUtf8("Stewart \xE5\x87\xA0\xE4\xBD\x95\xE5\x8F\x82\xE6\x95\xB0"), this);
    auto* form = new QFormLayout(group);
    form->addRow(QString::fromUtf8("\xE4\xB8\x8B\xE5\xB9\xB3\xE5\x8F\xB0\xE9\x93\xB0\xE5\x9C\x86\xE5\x8D\x8A\xE5\xBE\x84 mm"), m_lowerRadius);
    form->addRow(QString::fromUtf8("\xE4\xB8\x8A\xE5\xB9\xB3\xE5\x8F\xB0\xE9\x93\xB0\xE5\x9C\x86\xE5\x8D\x8A\xE5\xBE\x84 mm"), m_upperRadius);
    form->addRow(QString::fromUtf8("\xE4\xB8\x8B\xE9\x93\xB0\xE7\x9B\xB8\xE4\xBD\x8D \xC2\xB0"),       m_lowerPhase);
    form->addRow(QString::fromUtf8("\xE4\xB8\x8A\xE9\x93\xB0\xE7\x9B\xB8\xE4\xBD\x8D \xC2\xB0"),       m_upperPhase);
    form->addRow(QString::fromUtf8("\xE4\xB8\x8A\xE5\xB9\xB3\xE5\x8F\xB0\xE6\x97\x8B\xE8\xBD\xAC \xC2\xB0"),     m_upperRotation);
    form->addRow(QString::fromUtf8("\xE5\x88\x9D\xE5\xA7\x8B\xE9\xAB\x98\xE5\xBA\xA6 mm"),     m_homeHeight);
    form->addRow(QString::fromUtf8("\xE8\x85\xBF\xE9\x95\xBF\xE4\xB8\x8B\xE9\x99\x90 mm"),     m_legMin);
    form->addRow(QString::fromUtf8("\xE8\x85\xBF\xE9\x95\xBF\xE4\xB8\x8A\xE9\x99\x90 mm"),     m_legMax);

    auto* outer = new QHBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->addWidget(group);

    for (QDoubleSpinBox* box : {m_lowerRadius, m_upperRadius, m_lowerPhase,
                                m_upperPhase, m_upperRotation, m_homeHeight,
                                m_legMin, m_legMax}) {
        connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                this, [this](double) { emitCurrent(); });
    }
}

StewartGeometry GeometryParamsWidget::currentValue() const
{
    StewartGeometry g;
    g.lowerRadiusMm    = m_lowerRadius->value();
    g.upperRadiusMm    = m_upperRadius->value();
    g.lowerPhaseDeg    = m_lowerPhase->value();
    g.upperPhaseDeg    = m_upperPhase->value();
    g.upperRotationDeg = m_upperRotation->value();
    g.homeHeightMm     = m_homeHeight->value();
    g.legMinMm         = m_legMin->value();
    g.legMaxMm         = m_legMax->value();
    return g;
}

void GeometryParamsWidget::setValue(const StewartGeometry& g)
{
    m_blockEmit = true;
    m_lowerRadius->setValue(g.lowerRadiusMm);
    m_upperRadius->setValue(g.upperRadiusMm);
    m_lowerPhase->setValue(g.lowerPhaseDeg);
    m_upperPhase->setValue(g.upperPhaseDeg);
    m_upperRotation->setValue(g.upperRotationDeg);
    m_homeHeight->setValue(g.homeHeightMm);
    m_legMin->setValue(g.legMinMm);
    m_legMax->setValue(g.legMaxMm);
    m_blockEmit = false;
    emitCurrent();
}

void GeometryParamsWidget::emitCurrent()
{
    if (m_blockEmit) {
        return;
    }
    emit geometryChanged(currentValue());
}

} // namespace stewart
