#pragma once

#include <QByteArray>
#include <QString>
#include <QVector>

#include <optional>

namespace rwcontrol {

enum class FeedbackKind {
    Command,
    Periodic,
    Unknown,
};

struct Feedback {
    FeedbackKind kind = FeedbackKind::Unknown;
    quint8 cmd = 0;
    bool crcOk = false;
    QString header;
    QByteArray raw;
    quint8 errorCode = 0;
    QVector<qint32> motorPositions;
    QVector<qint32> motorTorques;
};

quint16 crc16Modbus(const QByteArray& data);
QByteArray appendCrc(const QByteArray& packetWithoutCrc);
bool verifyCrc(const QByteArray& packet);
QString toHex(const QByteArray& data);
QByteArray fromHexString(const QString& text, QString* error = nullptr);

QByteArray buildGetInfo();
QByteArray buildPlatformReset();
QByteArray buildPlatformToMiddle();
QByteArray buildPlatformToTop();
QByteArray buildPlatformStop();
QByteArray buildSafetyGrating(bool enabled);
QByteArray buildAxisJog(quint8 axis, quint8 incrementMm, bool positive);
QByteArray buildPoseJog(quint8 axis, quint8 positionIncrementMm, quint8 attitudeIncrementDeg, bool positive);

// CMD=0x12. Six INT16 big-endian axis increments in Axis1..Axis6 order; mm.
QByteArray buildRealtimeAxis(const QVector<qint16>& increments);
// CMD=0x13. Six INT16 big-endian pose increments in X,Y,Z,A,B,C order.
// X/Y/Z are mm; A/B/C are degrees.
QByteArray buildRealtimePose(const QVector<qint16>& increments);
QByteArray buildSineMotion(const QVector<float>& parameters);

QByteArray buildFollow3(quint8 cmd, float value1, float value2, float value3, quint8 speedLevel);
QByteArray buildFollow6(quint8 cmd, const QVector<float>& values, quint8 speedLevel);

std::optional<Feedback> parseFeedback(const QByteArray& packet);
QString commandName(quint8 cmd);

} // namespace rwcontrol
