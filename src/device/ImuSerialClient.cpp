#include "ImuSerialClient.h"

#include <QDateTime>
#include <QtEndian>
#include <QtMath>

#include <climits>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

namespace imu {
namespace {

constexpr int kFrameSize = 8;
constexpr int kCanHeaderSize = 7; // "AT" + uint32 CAN id + uint8 DLC
constexpr int kCanTailSize = 2;   // CR LF
constexpr double kGravity = 9.80665;
constexpr quint8 kAnoHead = 0xAA;
constexpr quint8 kAnoIcm42688Id = 0xF1;
constexpr quint8 kAnoQuaternionId = 0x04;
constexpr quint8 kAnoV8Head = 0xAB;
constexpr int kAnoV8HeaderSize = 6;
constexpr quint8 kAnoV8StatusId = 0xF8;

int anoV8PayloadSize(quint8 id)
{
    switch (id) {
    case 0xF1: return 24;
    case 0xF2:
    case 0xF3:
    case 0xF4:
    case 0xF5: return 12;
    case kAnoV8StatusId: return 11;
    case 0xF9:
    case 0xFA: return 28;
    default: return -1;
    }
}

quint32 readUInt32LE(const QByteArray& data, int offset)
{
    return qFromLittleEndian<quint32>(reinterpret_cast<const uchar*>(data.constData() + offset));
}

std::array<double, 3> readFloat3LE(const QByteArray& data, int offset)
{
    std::array<double, 3> values{};
    for (int axis = 0; axis < 3; ++axis) {
        const quint32 bits = readUInt32LE(data, offset + 4 * axis);
        float value;
        static_assert(sizeof(value) == sizeof(bits));
        std::memcpy(&value, &bits, sizeof(value));
        values[axis] = value;
    }
    return values;
}

bool finiteVector(const std::array<double, 3>& values)
{
    return std::all_of(values.cbegin(), values.cend(), [](double value) { return std::isfinite(value); });
}

qint16 readInt16LE(const QByteArray& data, int offset)
{
    return qFromLittleEndian<qint16>(reinterpret_cast<const uchar*>(data.constData() + offset));
}

qint32 readInt32LE(const QByteArray& data, int offset)
{
    return qFromLittleEndian<qint32>(reinterpret_cast<const uchar*>(data.constData() + offset));
}

std::array<qint16, 3> readRaw3(const QByteArray& frame)
{
    return {
        readInt16LE(frame, 2),
        readInt16LE(frame, 4),
        readInt16LE(frame, 6),
    };
}

bool isKnownFrameType(quint8 type)
{
    return type == 0x51 || type == 0x52 || type == 0x53;
}

bool isImuPayload(const QByteArray& payload)
{
    return payload.size() == kFrameSize
        && static_cast<quint8>(payload.at(0)) == 0x55
        && isKnownFrameType(static_cast<quint8>(payload.at(1)));
}

bool verifyAnoChecksum(const QByteArray& frame)
{
    if (frame.size() < 6) {
        return false;
    }
    quint8 sum1 = 0;
    quint8 sum2 = 0;
    const int end = frame.size() - 2;
    for (int i = 0; i < end; ++i) {
        sum1 = static_cast<quint8>(sum1 + static_cast<quint8>(frame.at(i)));
        sum2 = static_cast<quint8>(sum2 + sum1);
    }
    return static_cast<quint8>(frame.at(end)) == sum1
        && static_cast<quint8>(frame.at(end + 1)) == sum2;
}

double clampUnit(double value)
{
    return qBound(-1.0, value, 1.0);
}

} // namespace

ImuSerialClient::ImuSerialClient(QObject* parent)
    : QObject(parent)
{
    connect(&m_serial, &QSerialPort::readyRead, this, &ImuSerialClient::readAvailable);
    connect(&m_serial, &QSerialPort::errorOccurred, this, &ImuSerialClient::onSerialError);
}

ImuSerialClient::~ImuSerialClient()
{
    close();
}

bool ImuSerialClient::open(const QString& portName, qint32 baudRate, QString* error)
{
    close();
    m_serial.setPortName(portName);
    m_serial.setBaudRate(baudRate);
    m_serial.setDataBits(QSerialPort::Data8);
    m_serial.setParity(QSerialPort::NoParity);
    m_serial.setStopBits(QSerialPort::OneStop);
    m_serial.setFlowControl(QSerialPort::NoFlowControl);

    if (!m_serial.open(QIODevice::ReadWrite)) {
        if (error != nullptr) {
            *error = m_serial.errorString();
        }
        return false;
    }

    m_buffer.clear();
    m_latest = ImuSample{};
    m_anoV8Pending = {};
    emit opened(portName, baudRate);
    return true;
}

void ImuSerialClient::close()
{
    if (m_serial.isOpen()) {
        m_serial.close();
        m_buffer.clear();
        m_anoV8Pending = {};
        emit closed();
    }
}

void ImuSerialClient::setProtocol(ImuProtocol protocol)
{
    if (m_protocol == protocol) {
        return;
    }
    m_protocol = protocol;
    m_buffer.clear();
    m_latest = ImuSample{};
    m_anoV8Pending = {};
    m_totalBytesReceived = 0;
}

ImuProtocol ImuSerialClient::protocol() const
{
    return m_protocol;
}

bool ImuSerialClient::isOpen() const
{
    return m_serial.isOpen();
}

QString ImuSerialClient::portName() const
{
    return m_serial.portName();
}

bool ImuSerialClient::sendPayload(const QByteArray& payload, QString* error)
{
    if (!m_serial.isOpen()) {
        if (error != nullptr) {
            *error = QString::fromUtf8("IMU 串口未打开");
        }
        return false;
    }
    const qint64 written = m_serial.write(payload);
    if (written != payload.size()) {
        if (error != nullptr) {
            *error = m_serial.errorString();
        }
        return false;
    }
    return true;
}

ImuSample ImuSerialClient::latest() const
{
    return m_latest;
}

void ImuSerialClient::readAvailable()
{
    processBytes(m_serial.readAll());
}

void ImuSerialClient::processBytes(const QByteArray& chunk)
{
    m_totalBytesReceived += chunk.size();
    emit bytesReceived(m_totalBytesReceived, chunk);

    m_buffer.append(chunk);
    if (parseBuffer()) {
        emit sampleUpdated(m_latest);
    }
}

void ImuSerialClient::onSerialError(QSerialPort::SerialPortError error)
{
    if (error == QSerialPort::NoError) {
        return;
    }
    emit serialError(m_serial.errorString());
    if (error == QSerialPort::ResourceError) close();
}

bool ImuSerialClient::parseBuffer()
{
    bool updated = false;
    while (true) {
        const bool allowHwt = m_protocol == ImuProtocol::Auto || m_protocol == ImuProtocol::Hwt6033;
        const bool allowAno = m_protocol == ImuProtocol::Auto || m_protocol == ImuProtocol::AnoDt;
        const bool allowAnoV8 = m_protocol == ImuProtocol::Auto || m_protocol == ImuProtocol::AnoDtV8;
        const int canHead = allowHwt ? m_buffer.indexOf("AT", 0) : -1;
        const int payloadHead = allowHwt ? m_buffer.indexOf(char(0x55)) : -1;
        const int anoHead = allowAno ? m_buffer.indexOf(char(kAnoHead)) : -1;
        const int anoV8Head = allowAnoV8 ? m_buffer.indexOf(char(kAnoV8Head)) : -1;
        if (canHead < 0 && payloadHead < 0 && anoHead < 0 && anoV8Head < 0) {
            // Retain a partial HWT CAN prefix across readyRead calls.
            m_buffer = allowHwt && m_buffer.endsWith('A') ? QByteArray("A") : QByteArray();
            return updated;
        }

        int nextHead = INT_MAX;
        for (int head : {canHead, payloadHead, anoHead, anoV8Head}) {
            if (head >= 0) nextHead = qMin(nextHead, head);
        }
        if (nextHead > 0) {
            m_buffer.remove(0, nextHead);
        }

        if (allowAnoV8 && static_cast<quint8>(m_buffer.at(0)) == kAnoV8Head) {
            constexpr char address[] = "\xAB\x42\xFE";
            if (!QByteArray(address, 3).startsWith(m_buffer.left(3))) {
                m_buffer.remove(0, 1);
                continue;
            }
            if (m_buffer.size() < kAnoV8HeaderSize) return updated;
            const quint8 id = static_cast<quint8>(m_buffer.at(3));
            const int payloadSize = qFromLittleEndian<quint16>(reinterpret_cast<const uchar*>(m_buffer.constData() + 4));
            if (payloadSize != anoV8PayloadSize(id)) {
                emit frameRejected(QString::fromUtf8("ANO V8 ID 或长度无效"), m_buffer.left(kAnoV8HeaderSize));
                m_anoV8Pending = {};
                m_buffer.remove(0, 1);
                continue;
            }
            const int frameSize = kAnoV8HeaderSize + payloadSize + 2;
            if (m_buffer.size() < frameSize) return updated;
            const QByteArray frame = m_buffer.left(frameSize);
            if (!verifyAnoChecksum(frame)) {
                emit frameRejected(QString::fromUtf8("ANO V8 校验失败"), frame);
                if (id == kAnoV8StatusId) m_anoV8Pending = {};
                m_buffer.remove(0, 1);
                continue;
            }
            m_buffer.remove(0, frameSize);
            updated = parseAnoV8Frame(id, frame) || updated;
            continue;
        }

        if (allowAno
            && static_cast<quint8>(m_buffer.at(0)) == kAnoHead) {
            if (m_buffer.size() < 4) {
                return updated;
            }

            const quint8 id = static_cast<quint8>(m_buffer.at(2));
            const int len = static_cast<quint8>(m_buffer.at(3));
            if (id != kAnoIcm42688Id && id != kAnoQuaternionId) {
                emit frameRejected(QString::fromUtf8("ANO ID 未识别"), m_buffer.left(qMin(m_buffer.size(), 16)));
                m_buffer.remove(0, 1);
                continue;
            }
            if ((id == kAnoIcm42688Id && len != 12) || (id == kAnoQuaternionId && len != 9)) {
                emit frameRejected(QString::fromUtf8("ANO LEN 不匹配"), m_buffer.left(qMin(m_buffer.size(), 16)));
                m_buffer.remove(0, 1);
                continue;
            }

            const int totalSize = 4 + len + 2;
            if (m_buffer.size() < totalSize) {
                return updated;
            }
            const QByteArray frame = m_buffer.left(totalSize);
            m_buffer.remove(0, totalSize);
            if (verifyAnoChecksum(frame)) {
                parseAnoFrame(frame);
                updated = true;
            } else {
                emit frameRejected(QString::fromUtf8("ANO 校验失败"), frame);
            }
            continue;
        }

        if (allowHwt && m_buffer.startsWith("AT")) {
            if (m_buffer.size() < kCanHeaderSize) {
                return updated;
            }

            const int dlc = static_cast<quint8>(m_buffer.at(6));
            if (dlc < 0 || dlc > 8) {
                m_buffer.remove(0, 1);
                continue;
            }

            const int totalSize = kCanHeaderSize + dlc + kCanTailSize;
            if (m_buffer.size() < totalSize) {
                return updated;
            }
            if (static_cast<quint8>(m_buffer.at(totalSize - 2)) != 0x0D
                || static_cast<quint8>(m_buffer.at(totalSize - 1)) != 0x0A) {
                m_buffer.remove(0, 1);
                continue;
            }

            const QByteArray payload = m_buffer.mid(kCanHeaderSize, dlc);
            m_buffer.remove(0, totalSize);
            if (isImuPayload(payload)) {
                parseHwtFrame(payload);
                updated = true;
            } else {
                emit frameRejected(QString::fromUtf8("HWT CAN payload 未识别"), payload);
            }
            continue;
        }

        if (m_buffer.size() < kFrameSize) {
            return updated;
        }

        const QByteArray frame = m_buffer.left(kFrameSize);
        if (!isImuPayload(frame)) {
            emit frameRejected(QString::fromUtf8("未知帧头"), frame);
            m_buffer.remove(0, 1);
            continue;
        }

        m_buffer.remove(0, kFrameSize);
        parseHwtFrame(frame);
        updated = true;
    }
}

void ImuSerialClient::parseHwtFrame(const QByteArray& frame)
{
    const quint8 type = static_cast<quint8>(frame.at(1));
    const std::array<qint16, 3> raw = readRaw3(frame);
    if (m_latest.protocol != ImuProtocol::Hwt6033) m_latest = {};
    m_latest.protocol = ImuProtocol::Hwt6033;

    switch (type) {
    case 0x51:
        m_latest.hasAcceleration = true;
        m_latest.accelerationRaw = raw;
        m_latest.lastAccelerationFrame = frame;
        ++m_latest.accelerationFrameCount;
        for (int i = 0; i < 3; ++i) {
            m_latest.accelerationG[i] = static_cast<double>(raw[i]) / 32768.0 * 16.0;
            m_latest.accelerationMs2[i] = m_latest.accelerationG[i] * kGravity;
        }
        break;
    case 0x52:
        m_latest.hasGyro = true;
        m_latest.gyroRaw = raw;
        m_latest.lastGyroFrame = frame;
        ++m_latest.gyroFrameCount;
        for (int i = 0; i < 3; ++i) {
            m_latest.gyroDps[i] = static_cast<double>(raw[i]) / 32768.0 * 2000.0;
            m_latest.gyroRadps[i] = qDegreesToRadians(m_latest.gyroDps[i]);
        }
        break;
    case 0x53:
        m_latest.hasAngle = true;
        m_latest.lastAngleFrame = frame;
        ++m_latest.angleFrameCount;

        if (static_cast<quint8>(frame.at(2)) >= 1
            && static_cast<quint8>(frame.at(2)) <= 3
            && static_cast<quint8>(frame.at(3)) == 0x00) {
            const int axis = static_cast<quint8>(frame.at(2)) - 1;
            const qint32 axisRaw = readInt32LE(frame, 4);
            m_latest.angleRaw[axis] = axisRaw;
            m_latest.angleDeg[axis] = static_cast<double>(axisRaw) / 1000.0;
        } else {
            m_latest.angleRaw = raw;
            for (int i = 0; i < 3; ++i) {
                m_latest.angleDeg[i] = static_cast<double>(raw[i]) / 32768.0 * 180.0;
            }
        }
        break;
    default:
        return;
    }

    m_latest.timestampMs = QDateTime::currentMSecsSinceEpoch();
    emit rawFrameReceived(type, frame);
    emit measurementDecoded(m_latest, type);
}

void ImuSerialClient::parseAnoFrame(const QByteArray& frame)
{
    const quint8 id = static_cast<quint8>(frame.at(2));
    const int len = static_cast<quint8>(frame.at(3));
    const int dataOffset = 4;
    if (m_latest.protocol != ImuProtocol::AnoDt) m_latest = {};
    m_latest.protocol = ImuProtocol::AnoDt;

    if (id == kAnoIcm42688Id && len == 12) {
        std::array<qint16, 3> accRaw{
            readInt16LE(frame, dataOffset),
            readInt16LE(frame, dataOffset + 2),
            readInt16LE(frame, dataOffset + 4),
        };
        std::array<qint16, 3> gyroRaw{
            readInt16LE(frame, dataOffset + 6),
            readInt16LE(frame, dataOffset + 8),
            readInt16LE(frame, dataOffset + 10),
        };

        m_latest.hasAcceleration = true;
        m_latest.hasGyro = true;
        m_latest.accelerationRaw = accRaw;
        m_latest.gyroRaw = gyroRaw;
        m_latest.lastAccelerationFrame = frame;
        m_latest.lastGyroFrame = frame;
        ++m_latest.accelerationFrameCount;
        ++m_latest.gyroFrameCount;
        for (int i = 0; i < 3; ++i) {
            m_latest.accelerationG[i] = static_cast<double>(accRaw[i]) / 8192.0;
            m_latest.accelerationMs2[i] = m_latest.accelerationG[i] * kGravity;
            m_latest.gyroRadps[i] = static_cast<double>(gyroRaw[i]) / 32.8 * M_PI / 180.0;
            m_latest.gyroDps[i] = qRadiansToDegrees(m_latest.gyroRadps[i]);
        }
    } else if (id == kAnoQuaternionId && len == 9) {
        const double qw = static_cast<double>(readInt16LE(frame, dataOffset)) / 10000.0;
        const double qx = static_cast<double>(readInt16LE(frame, dataOffset + 2)) / 10000.0;
        const double qy = static_cast<double>(readInt16LE(frame, dataOffset + 4)) / 10000.0;
        const double qz = static_cast<double>(readInt16LE(frame, dataOffset + 6)) / 10000.0;
        const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
        if (norm > 1.0e-9) {
            const double w = qw / norm;
            const double x = qx / norm;
            const double y = qy / norm;
            const double z = qz / norm;
            m_latest.quaternion = {w, x, y, z};
            m_latest.hasAngle = true;
            m_latest.lastAngleFrame = frame;
            m_latest.lastQuaternionFrame = frame;
            ++m_latest.angleFrameCount;
            ++m_latest.quaternionFrameCount;

            const double roll = std::atan2(2.0 * (w * x + y * z),
                                           1.0 - 2.0 * (x * x + y * y));
            const double pitch = std::asin(clampUnit(2.0 * (w * y - z * x)));
            const double yaw = std::atan2(2.0 * (w * z + x * y),
                                          1.0 - 2.0 * (y * y + z * z));
            m_latest.angleDeg = {
                qRadiansToDegrees(roll),
                qRadiansToDegrees(pitch),
                qRadiansToDegrees(yaw),
            };
            m_latest.angleRaw = {
                readInt16LE(frame, dataOffset),
                readInt16LE(frame, dataOffset + 2),
                readInt16LE(frame, dataOffset + 4),
            };
        } else {
            emit frameRejected(QString::fromUtf8("ANO 四元数无效"), frame);
            return;
        }
    } else {
        return;
    }

    m_latest.timestampMs = QDateTime::currentMSecsSinceEpoch();
    emit rawFrameReceived(id, frame);
    emit measurementDecoded(m_latest, id);
}

bool ImuSerialClient::parseAnoV8Frame(quint8 id, const QByteArray& frame)
{
    emit rawFrameReceived(id, frame);
    if (id == kAnoV8StatusId) {
        ImuSample next = std::move(m_anoV8Pending.sample);
        m_anoV8Pending = {};
        next.protocol = ImuProtocol::AnoDtV8;
        next.timestampMs = QDateTime::currentMSecsSinceEpoch();

        auto& round = next.anoV8;
        round.sequence = readUInt32LE(frame, 6);
        round.readMs = readUInt32LE(frame, 10);
        round.initMask = static_cast<quint8>(frame.at(14)) & 0x1F;
        round.validMask &= static_cast<quint8>(frame.at(15)) & 0x1F;
        next.hasAcceleration = next.hasGyro = (round.validMask & 1) != 0;
        if (!next.hasAcceleration) {
            next.accelerationG = {};
            next.accelerationMs2 = {};
            next.gyroRadps = {};
            next.gyroDps = {};
            next.lastAccelerationFrame.clear();
            next.lastGyroFrame.clear();
        }
        if (m_latest.protocol == ImuProtocol::AnoDtV8) {
            next.accelerationFrameCount = m_latest.accelerationFrameCount;
            next.gyroFrameCount = m_latest.gyroFrameCount;
        }
        if (next.hasAcceleration) {
            ++next.accelerationFrameCount;
            ++next.gyroFrameCount;
        }
        for (int i = 0; i < 4; ++i) {
            if (!(round.validMask & (2 << i))) round.adxlG[i] = {};
        }
        m_latest = std::move(next);
        emit measurementDecoded(m_latest, id);
        return true;
    }

    if (id < 0xF1 || id > 0xF5) return false; // F9/FA diagnostics
    if (id <= m_anoV8Pending.lastSensorId) m_anoV8Pending = {};
    m_anoV8Pending.lastSensorId = id;
    auto& sample = m_anoV8Pending.sample;
    const auto accelerationG = readFloat3LE(frame, kAnoV8HeaderSize);
    if (!finiteVector(accelerationG)) {
        emit frameRejected(QString::fromUtf8("ANO V8 加速度数据无效"), frame);
        return false;
    }
    if (id == 0xF1) {
        const auto gyroRadps = readFloat3LE(frame, kAnoV8HeaderSize + 12);
        if (!finiteVector(gyroRadps)) {
            emit frameRejected(QString::fromUtf8("ANO V8 角速度数据无效"), frame);
            return false;
        }
        sample.accelerationG = accelerationG;
        sample.gyroRadps = gyroRadps;
        for (int axis = 0; axis < 3; ++axis) {
            sample.accelerationMs2[axis] = accelerationG[axis] * kGravity;
            sample.gyroDps[axis] = qRadiansToDegrees(gyroRadps[axis]);
        }
        sample.lastAccelerationFrame = frame;
        sample.lastGyroFrame = frame;
    } else {
        sample.anoV8.adxlG[id - 0xF2] = accelerationG;
    }
    sample.anoV8.validMask |= static_cast<quint8>(1 << (id - 0xF1));
    return false;
}

} // namespace imu
