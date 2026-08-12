#pragma once

#include <QByteArray>
#include <QHostAddress>
#include <QObject>
#include <QUdpSocket>

class UdpClient : public QObject {
    Q_OBJECT

public:
    explicit UdpClient(QObject* parent = nullptr);
    ~UdpClient() override;

    bool bind(quint16 localPort, QString* error = nullptr);
    void close();
    bool isBound() const;
    quint16 localPort() const;
    bool send(const QByteArray& packet, const QHostAddress& host, quint16 port, QString* error = nullptr);

signals:
    void bound(quint16 localPort);
    void closed();
    void datagramReceived(const QByteArray& packet, const QHostAddress& sender, quint16 senderPort);
    void socketError(const QString& message);

private slots:
    void readPendingDatagrams();
    void onSocketError(QAbstractSocket::SocketError error);

private:
    QUdpSocket m_socket;
};
