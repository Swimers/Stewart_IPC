#include "RwProtocol.h"

#include <QRegularExpression>
#include <QStringList>
#include <QtEndian>

#include <cstring>

namespace rwcontrol {
namespace {

constexpr quint8 kFrameHead = 0xA5;

void appendU8(QByteArray& data, quint8 value)
{
    data.append(static_cast<char>(value));
}

void appendI16BE(QByteArray& data, qint16 value)
{
    uchar bytes[2];
    qToBigEndian<qint16>(value, bytes);
    data.append(reinterpret_cast<const char*>(bytes), 2);
}

void appendFloatLE(QByteArray& data, float value)
{
    quint32 bits = 0;
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(value));
    uchar bytes[4];
    qToLittleEndian<quint32>(bits, bytes);
    data.append(reinterpret_cast<const char*>(bytes), 4);
}

qint32 readInt32LE(const QByteArray& data, int offset)
{
    return qFromLittleEndian<qint32>(reinterpret_cast<const uchar*>(data.constData() + offset));
}

QByteArray buildBasic(quint8 cmd, const QVector<quint8>& payload = {0, 0, 0, 0})
{
    QByteArray packet;
    packet.reserve(8);
    appendU8(packet, kFrameHead);
    appendU8(packet, cmd);
    for (int index = 0; index < 4; ++index) {
        appendU8(packet, index < payload.size() ? payload[index] : 0);
    }
    return appendCrc(packet);
}

bool hasFeedbackHeader(const QByteArray& packet)
{
    if (packet.size() < 2) {
        return false;
    }
    const auto first = static_cast<quint8>(packet[0]);
    const auto second = static_cast<quint8>(packet[1]);
    return (first == 0xA5 && second == 0x55) || (first == 0xAA && second == 0x55);
}

} // namespace

quint16 crc16Modbus(const QByteArray& data)
{
    quint16 crc = 0xFFFF;
    for (char rawByte : data) {
        crc ^= static_cast<quint8>(rawByte);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x0001) != 0) {
                crc = static_cast<quint16>((crc >> 1) ^ 0xA001);
            } else {
                crc = static_cast<quint16>(crc >> 1);
            }
        }
    }
    return crc;
}

QByteArray appendCrc(const QByteArray& packetWithoutCrc)
{
    const quint16 crc = crc16Modbus(packetWithoutCrc);
    QByteArray packet = packetWithoutCrc;
    appendU8(packet, static_cast<quint8>((crc >> 8) & 0xFF));
    appendU8(packet, static_cast<quint8>(crc & 0xFF));
    return packet;
}

bool verifyCrc(const QByteArray& packet)
{
    if (packet.size() < 3) {
        return false;
    }
    const QByteArray body = packet.left(packet.size() - 2);
    const quint16 crc = crc16Modbus(body);
    return static_cast<quint8>(packet.at(packet.size() - 2)) == static_cast<quint8>((crc >> 8) & 0xFF)
        && static_cast<quint8>(packet.at(packet.size() - 1)) == static_cast<quint8>(crc & 0xFF);
}

QString toHex(const QByteArray& data)
{
    QStringList parts;
    parts.reserve(data.size());
    for (char byte : data) {
        parts.append(QString("%1").arg(static_cast<int>(static_cast<quint8>(byte)), 2, 16, QLatin1Char('0')).toUpper());
    }
    return parts.join(' ');
}

QByteArray fromHexString(const QString& text, QString* error)
{
    const QString cleaned = QString(text).replace(QRegularExpression("0[xX]"), " ");
    QRegularExpression regex("[0-9A-Fa-f]{1,2}");
    auto matches = regex.globalMatch(cleaned);

    QByteArray bytes;
    while (matches.hasNext()) {
        const auto match = matches.next();
        bool ok = false;
        const int value = match.captured(0).toInt(&ok, 16);
        if (!ok || value < 0 || value > 0xFF) {
            if (error != nullptr) {
                *error = "\u5341\u516D\u8FDB\u5236\u5B57\u8282\u683C\u5F0F\u9519\u8BEF";
            }
            return {};
        }
        appendU8(bytes, static_cast<quint8>(value));
    }

    if (bytes.isEmpty() && error != nullptr) {
        *error = "\u8BF7\u8F93\u5165\u5341\u516D\u8FDB\u5236\u5B57\u8282\uFF0C\u4F8B\u5982 A5 00 00 00 00 00 EE 18";
    }
    return bytes;
}

QByteArray buildGetInfo()
{
    return buildBasic(0x00);
}

QByteArray buildPlatformReset()
{
    return buildBasic(0x77);
}

QByteArray buildPlatformToMiddle()
{
    return buildBasic(0x78);
}

QByteArray buildPlatformToTop()
{
    return buildBasic(0x79);
}

QByteArray buildPlatformStop()
{
    return buildBasic(0x80);
}

QByteArray buildSafetyGrating(bool enabled)
{
    return buildBasic(0x81, {static_cast<quint8>(enabled ? 0xFF : 0x00), 0x00, 0x00, 0x00});
}

QByteArray buildAxisJog(quint8 axis, quint8 incrementMm, bool positive)
{
    const quint8 direction = positive ? 0x0E : 0x0F;
    return buildBasic(0x10, {axis, incrementMm, direction, 0x00});
}

QByteArray buildPoseJog(quint8 axis, quint8 positionIncrementMm, quint8 attitudeIncrementDeg, bool positive)
{
    const quint8 direction = positive ? 0x0E : 0x0F;
    return buildBasic(0x11, {axis, positionIncrementMm, attitudeIncrementDeg, direction});
}

QByteArray buildRealtimeAxis(const QVector<qint16>& increments)
{
    QByteArray packet;
    packet.reserve(16);
    appendU8(packet, kFrameHead);
    appendU8(packet, 0x13);
    for (int index = 0; index < 6; ++index) {
        appendI16BE(packet, index < increments.size() ? increments[index] : 0);
    }
    return appendCrc(packet);
}

QByteArray buildRealtimePose(const QVector<qint16>& increments)
{
    QByteArray packet;
    packet.reserve(16);
    appendU8(packet, kFrameHead);
    appendU8(packet, 0x12);
    for (int index = 0; index < 6; ++index) {
        appendI16BE(packet, index < increments.size() ? increments[index] : 0);
    }
    return appendCrc(packet);
}

QByteArray buildSineMotion(const QVector<float>& parameters)
{
    QByteArray packet;
    packet.reserve(104);
    appendU8(packet, kFrameHead);
    appendU8(packet, 0x16);
    for (int index = 0; index < 25; ++index) {
        appendFloatLE(packet, index < parameters.size() ? parameters[index] : 0.0F);
    }
    return appendCrc(packet);
}

QByteArray buildFollow3(quint8 cmd, float value1, float value2, float value3, quint8 speedLevel)
{
    QByteArray packet;
    packet.reserve(17);
    appendU8(packet, kFrameHead);
    appendU8(packet, cmd);
    appendFloatLE(packet, value1);
    appendFloatLE(packet, value2);
    appendFloatLE(packet, value3);
    appendU8(packet, speedLevel);
    return appendCrc(packet);
}

QByteArray buildFollow6(quint8 cmd, const QVector<float>& values, quint8 speedLevel)
{
    QByteArray packet;
    packet.reserve(29);
    appendU8(packet, kFrameHead);
    appendU8(packet, cmd);
    for (int index = 0; index < 6; ++index) {
        appendFloatLE(packet, index < values.size() ? values[index] : 0.0F);
    }
    appendU8(packet, speedLevel);
    return appendCrc(packet);
}

std::optional<Feedback> parseFeedback(const QByteArray& packet)
{
    if (packet.size() < 8 || !hasFeedbackHeader(packet)) {
        return std::nullopt;
    }

    Feedback feedback;
    feedback.raw = packet;
    feedback.header = QString("%1 %2")
                          .arg(static_cast<int>(static_cast<quint8>(packet[0])), 2, 16, QLatin1Char('0'))
                          .arg(static_cast<int>(static_cast<quint8>(packet[1])), 2, 16, QLatin1Char('0'))
                          .toUpper();
    feedback.cmd = static_cast<quint8>(packet[2]);
    feedback.crcOk = verifyCrc(packet);

    if (packet.size() == 8) {
        feedback.kind = FeedbackKind::Command;
        feedback.errorCode = static_cast<quint8>(packet[3]);
        return feedback;
    }

    if (packet.size() == 54) {
        feedback.kind = FeedbackKind::Periodic;
        feedback.errorCode = static_cast<quint8>(packet[3]);
        feedback.motorPositions.reserve(6);
        feedback.motorTorques.reserve(6);
        for (int offset = 4; offset < 28; offset += 4) {
            feedback.motorPositions.append(readInt32LE(packet, offset));
        }
        for (int offset = 28; offset < 52; offset += 4) {
            feedback.motorTorques.append(readInt32LE(packet, offset));
        }
        return feedback;
    }

    feedback.kind = FeedbackKind::Unknown;
    return feedback;
}

QString commandName(quint8 cmd)
{
    switch (cmd) {
    case 0x00:
        return "\u8FD4\u56DE\u5E73\u53F0\u4FE1\u606F";
    case 0x10:
        return "\u8F74\u70B9\u52A8\u63A7\u5236";
    case 0x11:
        return "\u4F4D\u59FF\u70B9\u52A8\u63A7\u5236";
    case 0x12:
        return "\u4F4D\u59FF\u5B9E\u65F6\u63A7\u5236";
    case 0x13:
        return "\u8F74\u5B9E\u65F6\u63A7\u5236";
    case 0x16:
        return "\u5468\u671F\u8FD0\u52A8\u63A7\u5236";
    case 0x17:
        return "\u9640\u87BA\u4EEA\u59FF\u6001\u968F\u52A8";
    case 0x18:
        return "\u4E09\u8F74\u59FF\u6001\u968F\u52A8";
    case 0x19:
        return "\u4E09\u8F74\u7535\u7F38\u968F\u52A8";
    case 0x20:
        return "\u516D\u8F74\u4F4D\u59FF\u968F\u52A8";
    case 0x21:
        return "\u516D\u8F74\u7535\u7F38\u968F\u52A8";
    case 0x77:
        return "\u5E73\u53F0\u590D\u4F4D";
    case 0x78:
        return "\u5E73\u53F0\u5230\u4E2D\u4F4D";
    case 0x79:
        return "\u5E73\u53F0\u5230\u9876";
    case 0x80:
        return "\u505C\u6B62\u8FD0\u52A8";
    case 0x81:
        return "\u5B89\u5168\u5149\u6805\u914D\u7F6E";
    default:
        return QString("CMD=0x%1").arg(static_cast<int>(cmd), 2, 16, QLatin1Char('0')).toUpper();
    }
}

} // namespace rwcontrol
