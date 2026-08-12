#pragma once

#include "geometry/StewartGeometry.h"

#include <QWidget>

QT_BEGIN_NAMESPACE
class QDoubleSpinBox;
QT_END_NAMESPACE

namespace stewart {

// Small panel exposing the seven StewartGeometry knobs as live spinboxes.
// Emits geometryChanged whenever any field changes; MainWindow re-seeds the FK
// and updates the 3D scene in response.
class GeometryParamsWidget : public QWidget {
    Q_OBJECT
public:
    explicit GeometryParamsWidget(QWidget* parent = nullptr);

    StewartGeometry currentValue() const;
    void setValue(const StewartGeometry& g);

signals:
    void geometryChanged(const stewart::StewartGeometry& g);

private:
    void emitCurrent();

    QDoubleSpinBox* m_lowerRadius;
    QDoubleSpinBox* m_upperRadius;
    QDoubleSpinBox* m_lowerPhase;
    QDoubleSpinBox* m_upperPhase;
    QDoubleSpinBox* m_upperRotation;
    QDoubleSpinBox* m_homeHeight;
    QDoubleSpinBox* m_legMin;
    QDoubleSpinBox* m_legMax;
    bool m_blockEmit = false;
};

} // namespace stewart
