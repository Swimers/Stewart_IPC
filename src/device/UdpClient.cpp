#include "UdpClient.h"

UdpClient::UdpClient(QObject* parent)
    : QObject(parent)
{
    connect(&m_socket, &QUdpSocket::readyRead, this, &UdpClient::readPendingDatagrams);
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
    connect(&m_socket, &QUdpSocket::errorOccurred, this, &UdpClient::onSocketError);
#else
    connect(&m_socket, qOverload<QAbstractSocket::SocketError>(&QUdpSocket::error), this, &UdpClient::onSocketError);
#endif
}

UdpClient::~UdpClient()
{
    close();
}

bool UdpClient::bind(quint16 localPort, QString* error)
{
    close();
    const bool ok = m_socket.bind(QHostAddress::AnyIPv4, localPort, QUdpSocket::ShareAddress | QUdpSocket::ReuseAddressHint);
    if (!ok) {
        if (error != nullptr) {
            *error = m_socket.errorString();
        }
        return false;
    }
    emit bound(m_socket.localPort());
    return true;
}

void UdpClient::close()
{
    if (m_socket.state() != QAbstractSocket::UnconnectedState) {
        m_socket.close();
        emit closed();
    }
}

bool UdpClient::isBound() const
{
    return m_socket.state() == QAbstractSocket::BoundState;
}

quint16 UdpClient::localPort() const
{
    return m_socket.localPort();
}

bool UdpClient::send(const QByteArray& packet, const QHostAddress& host, quint16 port, QString* error)
{
    if (!isBound()) {
        if (error != nullptr) {
            *error = "UDP \u672A\u7ED1\u5B9A\uFF0C\u8BF7\u5148\u6253\u5F00\u672C\u5730\u7AEF\u53E3";
        }
        return false;
    }
    const qint64 written = m_socket.writeDatagram(packet, host, port);
    if (written != packet.size()) {
        if (error != nullptr) {
            *error = m_socket.errorString();
        }
        return false;
    }
    return true;
}

void UdpClient::readPendingDatagrams()
{
    while (m_socket.hasPendingDatagrams()) {
        QByteArray datagram;
        datagram.resize(static_cast<int>(m_socket.pendingDatagramSize()));
        QHostAddress sender;
        quint16 senderPort = 0;
        m_socket.readDatagram(datagram.data(), datagram.size(), &sender, &senderPort);
        emit datagramReceived(datagram, sender, senderPort);
    }
}

void UdpClient::onSocketError(QAbstractSocket::SocketError error)
{
    Q_UNUSED(error)
    emit socketError(m_socket.errorString());
}
