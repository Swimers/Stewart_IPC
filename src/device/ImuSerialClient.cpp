#include "ImuSerialClient.h"

#include <QDateTime>
#include <QtEndian>
#include <QtMath>

#include <climits>
#include <cmath>

namespace imu {
namespace {

constexpr int kFrameSize = 8;
constexpr int kCanHeaderSize = 7; // "AT" + uint32 CAN id + uint8 DLC
constexpr int kCanTailSize = 2;   // CR LF
constexpr double kGravity = 9.80665;
constexpr quint8 kAnoHead = 0xAA;
constexpr quint8 kAnoIcm42688Id = 0xF1;
constexpr quint8 kAnoQuaternionId = 0x04;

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
    const int len = static_cast<quint8>(frame.at(3));
    for (int i = 0; i < 4 + len; ++i) {
        sum1 = static_cast<quint8>(sum1 + static_cast<quint8>(frame.at(i)));
        sum2 = static_cast<quint8>(sum2 + sum1);
    }
    return static_cast<quint8>(frame.at(4 + len)) == sum1
        && static_cast<quint8>(frame.at(5 + len)) == sum2;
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
    emit opened(portName, baudRate);
    return true;
}

void ImuSerialClient::close()
{
    if (m_serial.isOpen()) {
        m_serial.close();
        m_buffer.clear();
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
    const QByteArray chunk = m_serial.readAll();
    m_totalBytesReceived += chunk.size();
    emit bytesReceived(m_totalBytesReceived, chunk);

    m_buffer.append(chunk);
    if (m_buffer.size() > 4096) {
        m_buffer = m_buffer.right(4096);
    }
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
}

bool ImuSerialClient::parseBuffer()
{
    bool updated = false;
    while (true) {
        const bool allowHwt = m_protocol == ImuProtocol::Auto || m_protocol == ImuProtocol::Hwt6033;
        const bool allowAno = m_protocol == ImuProtocol::Auto || m_protocol == ImuProtocol::AnoDt;
        const int canHead = allowHwt ? m_buffer.indexOf("AT", 0) : -1;
        const int payloadHead = allowHwt ? m_buffer.indexOf(char(0x55)) : -1;
        const int anoHead = allowAno ? m_buffer.indexOf(char(kAnoHead)) : -1;
        if (canHead < 0 && payloadHead < 0 && anoHead < 0) {
            m_buffer.clear();
            return updated;
        }

        const int nextHead = qMin(canHead >= 0 ? canHead : INT_MAX,
                                  qMin(payloadHead >= 0 ? payloadHead : INT_MAX,
                                       anoHead >= 0 ? anoHead : INT_MAX));
        if (nextHead > 0) {
            m_buffer.remove(0, nextHead);
        }

        if (allowAno && m_buffer.size() >= 2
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
}

void ImuSerialClient::parseAnoFrame(const QByteArray& frame)
{
    const quint8 id = static_cast<quint8>(frame.at(2));
    const int len = static_cast<quint8>(frame.at(3));
    const int dataOffset = 4;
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
        }
    } else {
        return;
    }

    m_latest.timestampMs = QDateTime::currentMSecsSinceEpoch();
    emit rawFrameReceived(id, frame);
}

} // namespace imu
