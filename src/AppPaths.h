#pragma once
#include <QCoreApplication>
#include <QDir>
#include <QStandardPaths>

namespace AppPaths {
inline QDir models() {
    return QDir(QCoreApplication::applicationDirPath() + QStringLiteral("/config/fnn"));
}
inline QString recording(const QString& name) {
    return QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath(name);
}
}
