#pragma once
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QRegularExpression>

namespace AppPaths {
inline QDir models() {
    return QDir(QCoreApplication::applicationDirPath() + QStringLiteral("/config/fnn"));
}
enum class Recording { LowerLeg, UpperLeg, LowerPose, ScriptStatic, Imu };

inline const char* recordingCategory(Recording kind)
{
    switch (kind) {
    case Recording::LowerLeg: return "leg_length_lower";
    case Recording::UpperLeg: return "leg_length_upper";
    case Recording::LowerPose: return "pose_lower";
    case Recording::ScriptStatic: return "script_static";
    case Recording::Imu: return "imu";
    }
    Q_UNREACHABLE();
    return "";
}

inline QDir recordingDirectory(Recording kind)
{
    const QDir appDirectory(QCoreApplication::applicationDirPath());
    return QDir(appDirectory.filePath(QStringLiteral("output/") + QLatin1String(recordingCategory(kind))));
}

inline bool ensureRecordingDirectory(const QDir& directory, QString* error)
{
    if (QDir().mkpath(directory.absolutePath())) return true;
    if (error) {
        *error = QString::fromUtf8("无法创建采集目录 %1").arg(QDir::toNativeSeparators(directory.absolutePath()));
    }
    return false;
}

inline QString recordingPath(Recording kind, QString name, QString* error, const QString& defaultPrefix = {})
{
    const QDir directory = recordingDirectory(kind);
    name = name.trimmed();
    if (!name.isEmpty()) {
        static const QRegularExpression invalid(QStringLiteral("[<>:\"/\\\\|?*\\x00-\\x1f]"));
        if (name.endsWith(QLatin1Char('.')) || name.contains(invalid)) {
            if (error) *error = QString::fromUtf8("请输入 CSV 文件名，目录由程序自动分配。");
            return {};
        }
        if (!name.endsWith(QStringLiteral(".csv"), Qt::CaseInsensitive)) name += QStringLiteral(".csv");
        if (directory.exists(name)) {
            if (error) *error = QString::fromUtf8("文件已存在 %1，请填写新文件名。").arg(directory.filePath(name));
            return {};
        }
    } else {
        const QString prefix = defaultPrefix.isEmpty() ? QString::fromLatin1(recordingCategory(kind)) : defaultPrefix;
        const QString stem = prefix + QLatin1Char('_')
            + QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss_zzz"));
        name = stem + QStringLiteral(".csv");
        for (int suffix = 1; directory.exists(name); ++suffix) {
            name = QStringLiteral("%1_%2.csv").arg(stem).arg(suffix);
        }
    }
    if (!ensureRecordingDirectory(directory, error)) return {};
    return directory.filePath(name);
}
}
