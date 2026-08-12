#pragma once

#include <QByteArray>
#include <QObject>
#include <QSerialPort>

#include <array>

namespace imu {

enum class ImuProtocol {
    Auto,
    Hwt6033,
    AnoDt,
};

struct ImuSample {
    bool hasAcceleration = false;
    bool hasGyro = false;
    bool hasAngle = false;
    std::array<double, 3> accelerationG{0.0, 0.0, 0.0};
    std::array<double, 3> accelerationMs2{0.0, 0.0, 0.0};
    std::array<double, 3> gyroDps{0.0, 0.0, 0.0};
    std::array<double, 3> gyroRadps{0.0, 0.0, 0.0};
    std::array<double, 3> angleDeg{0.0, 0.0, 0.0};
    std::array<qint16, 3> accelerationRaw{0, 0, 0};
    std::array<qint16, 3> gyroRaw{0, 0, 0};
    std::array<qint16, 3> angleRaw{0, 0, 0};
    QByteArray lastAccelerationFrame;
    QByteArray lastGyroFrame;
    QByteArray lastAngleFrame;
    QByteArray lastQuaternionFrame;
    std::array<double, 4> quaternion{1.0, 0.0, 0.0, 0.0};
    quint64 accelerationFrameCount = 0;
    quint64 gyroFrameCount = 0;
    quint64 angleFrameCount = 0;
    quint64 quaternionFrameCount = 0;
    ImuProtocol protocol = ImuProtocol::Auto;
    qint64 timestampMs = 0;
};

class ImuSerialClient : public QObject {
    Q_OBJECT

public:
    explicit ImuSerialClient(QObject* parent = nullptr);
    ~ImuSerialClient() override;

    bool open(const QString& portName, qint32 baudRate, QString* error = nullptr);
    void close();
    void setProtocol(ImuProtocol protocol);
    ImuProtocol protocol() const;
    bool isOpen() const;
    QString portName() const;
    bool sendPayload(const QByteArray& payload, QString* error = nullptr);
    ImuSample latest() const;

signals:
    void opened(const QString& portName, qint32 baudRate);
    void closed();
    void bytesReceived(qint64 totalBytes, const QByteArray& chunk);
    void sampleUpdated(const imu::ImuSample& sample);
    void rawFrameReceived(quint8 frameType, const QByteArray& frame);
    void frameRejected(const QString& reason, const QByteArray& frame);
    void serialError(const QString& message);

private slots:
    void readAvailable();
    void onSerialError(QSerialPort::SerialPortError error);

private:
    bool parseBuffer();
    void parseHwtFrame(const QByteArray& frame);
    void parseAnoFrame(const QByteArray& frame);

    QSerialPort m_serial;
    QByteArray m_buffer;
    ImuSample m_latest;
    ImuProtocol m_protocol = ImuProtocol::Auto;
    qint64 m_totalBytesReceived = 0;
};

} // namespace imu
