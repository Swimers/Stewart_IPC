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
    AnoDtV8,
};

struct AnoV8Round {
    quint32 sequence = 0;
    quint32 readMs = 0;
    quint8 initMask = 0;
    quint8 validMask = 0;
    std::array<std::array<double, 3>, 4> adxlG{}; // F2–F5 in wire order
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
    AnoV8Round anoV8;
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
    // One event per legacy measurement frame or completed ANO V8 round.
    void measurementDecoded(const imu::ImuSample& sample, quint8 frameId);
    void rawFrameReceived(quint8 frameType, const QByteArray& frame);
    void frameRejected(const QString& reason, const QByteArray& frame);
    void serialError(const QString& message);

private slots:
    void readAvailable();
    void processBytes(const QByteArray& chunk);
    void onSerialError(QSerialPort::SerialPortError error);

private:
    bool parseBuffer();
    void parseHwtFrame(const QByteArray& frame);
    void parseAnoFrame(const QByteArray& frame);
    bool parseAnoV8Frame(quint8 id, const QByteArray& frame);

    struct AnoV8Pending {
        ImuSample sample;
        quint8 lastSensorId = 0;
    };

    QSerialPort m_serial;
    QByteArray m_buffer;
    ImuSample m_latest;
    AnoV8Pending m_anoV8Pending;
    ImuProtocol m_protocol = ImuProtocol::Auto;
    qint64 m_totalBytesReceived = 0;
};

} // namespace imu
