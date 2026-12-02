#include "MainWindow.h"
#include "ui_MainWindow.h"
#include <QCoreApplication>
#include <QDir>
#include <QFileDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMessageBox>
#include <QtMath>
#include <cmath>

void MainWindow::loadMotionScript()
{
    if (m_scriptSequence.running()) return;
    const QString directory = QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("config/motion"));
    const QString path = QFileDialog::getOpenFileName(this, QString::fromUtf8("选择运动脚本"), directory, QString::fromUtf8("JSON 文件 (*.json)"));
    if (path.isEmpty()) return;
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) {
        QMessageBox::warning(this, QString::fromUtf8("脚本加载失败"), file.errorString());
        return;
    }
    const QByteArray raw = file.readAll();
    QJsonParseError error;
    const QJsonDocument doc = QJsonDocument::fromJson(raw, &error);
    QVector<ScriptPoint> points;
    const QJsonValue list = doc.object().value(QStringLiteral("points"));
    if (error.error != QJsonParseError::NoError || !doc.isObject() || !list.isArray() || list.toArray().isEmpty()) {
        QMessageBox::warning(this, QString::fromUtf8("脚本格式错误"), QString::fromUtf8("需要包含非空 points 数组的 JSON 对象。"));
        return;
    }
    const QStringList names = {QStringLiteral("z"), QStringLiteral("a"), QStringLiteral("b"), QStringLiteral("c"), QStringLiteral("x"), QStringLiteral("y")};
    int line = 0;
    for (const QJsonValue& item : list.toArray()) {
        ++line;
        const QJsonObject obj = item.toObject();
        ScriptPoint point;
        bool valid = item.isObject();
        for (const QString& name : names) {
            const QJsonValue v = obj.value(name);
            const double d = v.toDouble();
            valid = valid && v.isDouble() && std::isfinite(d) && std::abs(d) <= 100000.0;
            point.values.append(static_cast<float>(d));
        }
        const QJsonValue speed = obj.value(QStringLiteral("speed"));
        const double s = speed.toDouble();
        valid = valid && speed.isDouble() && s >= 1 && s <= 255 && std::floor(s) == s;
        if (!valid) {
            QMessageBox::warning(this, QString::fromUtf8("脚本格式错误"), QString::fromUtf8("第 %1 点需要数值 z/a/b/c/x/y（绝对值不大于 100000）及整数速度 speed（1～255）。").arg(line));
            return;
        }
        point.speed = static_cast<quint8>(s);
        points.append(point);
    }
    m_scriptPoints = points;
    ui->scriptPathEdit->setText(path);
    ui->scriptPreview->setPlainText(QString::fromUtf8(raw));
    ui->scriptStatusLabel->setText(QString::fromUtf8("已加载 %1 个点").arg(points.size()));
}

void MainWindow::startMotionScript()
{
    if (m_scriptSequence.running()) return;
    if (m_scriptPoints.isEmpty()) {
        QMessageBox::warning(this, QString::fromUtf8("脚本为空"), QString::fromUtf8("请先加载脚本。"));
        return;
    }
    if (!ui->scriptSaveCheck->isChecked() && ui->scriptImuCombo->currentIndex() != 0) {
        QMessageBox::warning(this, QString::fromUtf8("未启用保存"), QString::fromUtf8("保存 IMU 姿态前请勾选保存下平台静态点。"));
        return;
    }
    if (!ensureUdpBound() || !targetEndpoint(&m_scriptHost, &m_scriptPort)) return;
    if (ui->scriptSaveCheck->isChecked()) {
        QString error;
        m_scriptImuChannel = ui->scriptImuCombo->currentIndex() - 1;
        if (m_scriptImuChannel >= 0 && !m_imus[m_scriptImuChannel]->isOpen()) {
            QMessageBox::warning(this, QString::fromUtf8("IMU 未连接"), QString::fromUtf8("请先打开所选 IMU 通道。"));
            return;
        }
        if (platformForSender(m_scriptHost, m_scriptPort) != LowerPlatform
            || m_encoderZero.home().size() != 6 || m_lowerEncoderZeroTimer.isActive()
            || !LegLengthCalculator::validate(currentLegParameters(), &error)) {
            QMessageBox::warning(this, QString::fromUtf8("无法开始静态采样"), QString::fromUtf8("目标须与已配置的下平台反馈端点一致，且须先完成编码器归零并配置有效腿长参数。%1").arg(error));
            return;
        }
        if (ui->scriptWindowSpin->value() > ui->scriptIntervalSpin->value()) {
            QMessageBox::warning(this, QString::fromUtf8("窗口错误"), QString::fromUtf8("均值窗口不能大于目标等待时间。"));
            return;
        }
        const QString path = QFileDialog::getSaveFileName(this, QString::fromUtf8("保存脚本静态点"), QStringLiteral("script_static.csv"), QStringLiteral("CSV (*.csv)"));
        if (path.isEmpty()) return;
        m_scriptCsv.setFileName(path);
        if (!m_scriptCsv.open(QIODevice::WriteOnly | QIODevice::NewOnly)) {
            QMessageBox::warning(this, QString::fromUtf8("无法创建文件"), m_scriptCsv.errorString());
            return;
        }
        const QByteArray header("index,z_cmd_mm,a_cmd_deg,b_cmd_deg,c_cmd_deg,x_cmd_mm,y_cmd_mm,speed,L1_mm,L2_mm,L3_mm,L4_mm,L5_mm,L6_mm,x_mm,y_mm,z_mm,roll_deg,pitch_deg,yaw_deg,imu_roll_deg,imu_pitch_deg,imu_yaw_deg,samples\n");
        if (m_scriptCsv.write(header) != header.size() || !m_scriptCsv.flush()) {
            const QString errorText = m_scriptCsv.errorString(); m_scriptCsv.close();
            QMessageBox::warning(this, QString::fromUtf8("写入失败"), errorText); return;
        }
        m_scriptHomeCounts = m_encoderZero.home();
        m_scriptLegParameters = currentLegParameters();
        m_scriptFk.reset(new stewart::ForwardKinematics(m_fkGeometry));
        m_scriptFk->setMaxIterations(60);
        m_scriptWindowMs = qRound(ui->scriptWindowSpin->value() * 1000.0);
        m_scriptImuProtocol = imu::ImuProtocol::Auto;
    } else {
        m_scriptImuChannel = -1;
    }
    m_scriptIntervalMs = qRound(ui->scriptIntervalSpin->value() * 1000.0);
    m_scriptSequence.start(m_scriptPoints.size(), ui->scriptHomeCheck->isChecked());
    ui->scriptLoadButton->setEnabled(false);
    ui->scriptStartButton->setEnabled(false);
    ui->scriptIntervalSpin->setEnabled(false);
    ui->scriptHomeCheck->setEnabled(false);
    ui->scriptSaveCheck->setEnabled(false);
    ui->scriptWindowSpin->setEnabled(false);
    ui->scriptImuCombo->setEnabled(false);
    advanceMotionScript();
}

void MainWindow::stopMotionScript(const QString& reason)
{
    if (!m_scriptSequence.running()) return;
    m_scriptTimer.stop();
    m_scriptSequence.stop();
    m_scriptSampling = false;
    if (m_scriptCsv.isOpen()) m_scriptCsv.close();
    m_scriptFk.reset();
    ui->scriptLoadButton->setEnabled(true);
    ui->scriptStartButton->setEnabled(true);
    ui->scriptIntervalSpin->setEnabled(true);
    ui->scriptHomeCheck->setEnabled(true);
    ui->scriptSaveCheck->setEnabled(true);
    ui->scriptWindowSpin->setEnabled(true);
    ui->scriptImuCombo->setEnabled(true);
    ui->scriptStatusLabel->setText(reason);
    appendLog("SYS", reason);
}

void MainWindow::advanceMotionScript()
{
    if (!m_scriptSequence.running()) return;
    if (!m_udp.isBound()) { stopMotionScript(QString::fromUtf8("UDP 未绑定，脚本已停止")); return; }
    if (m_scriptSampling && !saveScriptPoint()) return;
    if (m_scriptSequence.next() == ScriptSequence::Next::Finish) {
        stopMotionScript(QString::fromUtf8("脚本执行完成"));
        return;
    }
    const bool home = m_scriptSequence.next() == ScriptSequence::Next::Home;
    const ScriptPoint point = m_scriptPoints[home ? m_scriptSequence.sentPoints() - 1 : m_scriptSequence.sentPoints()];
    const QByteArray packet = home ? rwcontrol::buildPlatformToMiddle() : rwcontrol::buildFollow6(0x20, point.values, point.speed);
    QString error;
    if (!m_udp.send(packet, m_scriptHost, m_scriptPort, &error)) {
        stopMotionScript(QString::fromUtf8("发送失败，脚本已停止：%1").arg(error));
        return;
    }
    m_commandHost = home ? QHostAddress{} : m_scriptHost;
    m_commandPort = m_scriptPort;
    const QString label = home ? QString::fromUtf8("脚本到中位 0x78") : QString::fromUtf8("脚本目标 %1/%2 0x20").arg(m_scriptSequence.sentPoints() + 1).arg(m_scriptPoints.size());
    appendLog("TX", QString("%1 -> %2:%3  %4").arg(label, m_scriptHost.toString()).arg(m_scriptPort).arg(rwcontrol::toHex(packet)));
    insertCollectionSeparator(label);
    if (!home) {
        m_targetState.captureFollow6(0x20, point.values, point.speed);
        if (m_scriptCsv.isOpen()) {
            m_scriptLengthSums.fill(0.0);
            m_scriptSampleCount = 0;
            m_scriptLastSampleMs = -1;
            m_scriptImuSamples = 0;
            m_scriptImuLastMs = -1;
            m_scriptImuSin.fill(0.0);
            m_scriptImuCos.fill(0.0);
            if (m_scriptImuChannel >= 0) m_scriptImuLastFrameCount = m_imus[m_scriptImuChannel]->latest().angleFrameCount;
            m_scriptSampling = true;
            m_scriptPointClock.restart();
        }
    }
    m_scriptSequence.sent();
    ui->scriptStatusLabel->setText(label + QString::fromUtf8("；等待计时中"));
    m_scriptTimer.start(m_scriptIntervalMs);
}

bool MainWindow::saveScriptPoint()
{
    m_scriptSampling = false;
    if (m_scriptSampleCount < 5 || m_scriptLastSampleMs < 0 || m_scriptPointClock.elapsed() - m_scriptLastSampleMs > 1000) {
        stopMotionScript(QString::fromUtf8("静态采样失败：样本不足或反馈中断，未写入当前点"));
        return false;
    }
    if (m_scriptImuChannel >= 0 && (!m_imus[m_scriptImuChannel]->isOpen() || m_scriptImuSamples < 5 || m_scriptImuLastMs < 0 || m_scriptPointClock.elapsed() - m_scriptImuLastMs > 1000)) {
        stopMotionScript(QString::fromUtf8("IMU 姿态采样不足或反馈中断，未写入当前点"));
        return false;
    }
    QVector<double> lengths;
    for (double sum : m_scriptLengthSums) lengths.append(sum / m_scriptSampleCount);
    const auto pose = m_scriptFk->solve(lengths);
    if (!pose.converged) {
        stopMotionScript(QString::fromUtf8("静态采样失败：正解未收敛，未写入当前点"));
        return false;
    }
    const ScriptPoint& point = m_scriptPoints[m_scriptSequence.sentPoints() - 1];
    QStringList fields{QString::number(m_scriptSequence.sentPoints())};
    for (float value : point.values) fields << QString::number(value, 'g', 9);
    fields << QString::number(point.speed);
    for (double value : lengths) fields << QString::number(value, 'f', 6);
    for (double value : {pose.x, pose.y, pose.z, qRadiansToDegrees(pose.roll), qRadiansToDegrees(pose.pitch), qRadiansToDegrees(pose.yaw)}) fields << QString::number(value, 'f', 6);
    for (int axis = 0; axis < 3; ++axis) {
        if (m_scriptImuChannel < 0) { fields << QString(); continue; }
        if (std::hypot(m_scriptImuSin[axis], m_scriptImuCos[axis]) < 1e-6 * m_scriptImuSamples) {
            stopMotionScript(QString::fromUtf8("IMU 角度均值不确定，未写入当前点"));
            return false;
        }
        fields << QString::number(qRadiansToDegrees(std::atan2(m_scriptImuSin[axis], m_scriptImuCos[axis])), 'f', 6);
    }
    fields << QString::number(m_scriptSampleCount);
    const QByteArray row = (fields.join(QLatin1Char(',')) + QLatin1Char('\n')).toUtf8();
    if (m_scriptCsv.write(row) != row.size() || !m_scriptCsv.flush()) {
        stopMotionScript(QString::fromUtf8("静态采样文件写入失败：%1").arg(m_scriptCsv.errorString()));
        return false;
    }
    appendLog("SYS", QString::fromUtf8("已保存脚本点 %1，样本 %2 帧").arg(m_scriptSequence.sentPoints()).arg(m_scriptSampleCount));
    return true;
}


void MainWindow::sampleScriptFeedback(const rwcontrol::Feedback& feedback)
{
    if (feedback.errorCode != 0) {
        stopMotionScript(QString::fromUtf8("下平台反馈故障，脚本静态采样已停止"));
    } else if (m_scriptPointClock.elapsed() >= m_scriptIntervalMs - m_scriptWindowMs
               && m_scriptPointClock.elapsed() <= m_scriptIntervalMs) {
        const auto increments = LegLengthCalculator::calculateLowerIncrements(feedback.motorPositions, m_scriptHomeCounts, m_scriptLegParameters);
        const auto homeLengths = m_scriptFk->geometry().homeLegLengths();
        if (increments.size() == 6 && homeLengths.size() == 6) {
            bool valid = true;
            std::array<double, 6> lengths{};
            for (int i = 0; i < 6; ++i) {
                lengths[i] = increments[i] + homeLengths[i];
                valid = valid && std::isfinite(lengths[i]) && lengths[i] > 0;
            }
            if (valid) {
                for (int i = 0; i < 6; ++i) m_scriptLengthSums[i] += lengths[i];
                ++m_scriptSampleCount;
                m_scriptLastSampleMs = m_scriptPointClock.elapsed();
            }
        }
    }
}

void MainWindow::sampleScriptImu(const imu::ImuSample& sample)
{
    if (sample.hasAngle
        && sample.angleFrameCount != m_scriptImuLastFrameCount) {
        m_scriptImuLastFrameCount = sample.angleFrameCount;
        if (sample.protocol == imu::ImuProtocol::Hwt6033 || sample.protocol == imu::ImuProtocol::AnoDt) {
            if (m_scriptImuProtocol != imu::ImuProtocol::Auto && m_scriptImuProtocol != sample.protocol) {
                stopMotionScript(QString::fromUtf8("IMU 数据协议发生变化，脚本已停止"));
            } else {
                m_scriptImuProtocol = sample.protocol;
                const qint64 elapsed = m_scriptPointClock.elapsed();
                bool valid = elapsed >= m_scriptIntervalMs - m_scriptWindowMs && elapsed <= m_scriptIntervalMs;
                for (double angle : sample.angleDeg) valid = valid && std::isfinite(angle);
                if (valid) {
                    for (int axis = 0; axis < 3; ++axis) {
                        const double radians = qDegreesToRadians(sample.angleDeg[axis]);
                        m_scriptImuSin[axis] += std::sin(radians);
                        m_scriptImuCos[axis] += std::cos(radians);
                    }
                    ++m_scriptImuSamples;
                    m_scriptImuLastMs = elapsed;
                }
            }
        }
    }
}
