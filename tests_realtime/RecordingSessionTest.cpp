#include "AppPaths.h"
#include "data/CsvWriter.h"
#include "data/EncoderZero.h"
#include "data/ScriptSequence.h"
#include <QCoreApplication>
#include <QTemporaryDir>
#include <QUuid>
#include <future>

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    EncoderZero zero;
    zero.begin();
    for (int i = 0; i < 5; ++i) zero.add(QVector<qint32>(6, 100+i));
    if (!zero.finish() || zero.home() != QVector<double>(6,102)) return 1;
    zero.begin();
    zero.add({1,2});
    if (zero.finish() || zero.sampleCount() || zero.home()[0] != 102) return 2;
    zero.invalidate();
    if (!zero.home().isEmpty()) return 3;

    ScriptSequence script;
    using Next = ScriptSequence::Next;
    for (const bool returnHome : {false, true}) {
        script.start(2, returnHome);
        for (int point = 0; point < 2; ++point) {
            if (script.next() != Next::Target || script.sentPoints() != point) return 4;
            script.sent();
            if (returnHome) {
                if (script.next() != Next::Home) return 5;
                script.sent();
            }
        }
        if (script.next() != Next::Finish) return 6;
        script.stop();
        if (script.running()) return 7;
    }

    script.start(4 * 5, true, true);
    if (script.next() != Next::Home || script.sentPoints() != 0) return 20;
    script.sent();
    for (int sample = 1; sample <= 20; ++sample) {
        if (script.next() != Next::Target || script.sentPoints() != sample - 1) return 21;
        script.sent();
        if (script.next() != Next::Home || script.sentPoints() != sample) return 22;
        script.sent();
    }
    if (script.next() != Next::Finish) return 23;
    script.stop();

    QTemporaryDir files;
    CsvWriter writer;
    QString error;
    const QString path = files.filePath("test.csv");
    if (!writer.start(path, QIODevice::WriteOnly | QIODevice::NewOnly, "seq\n", &error)) return 8;
    std::promise<void> started, unblock;
    auto gate = unblock.get_future().share();
    writer.append([&started, gate] {
        started.set_value();
        gate.wait();
        return QByteArray("first\n");
    });
    started.get_future().wait();
    int accepted = 0;
    while (accepted < 10000 && writer.append([accepted] { return QByteArray::number(accepted) + '\n'; }))
        ++accepted;
    unblock.set_value();
    writer.stop();
    if (!accepted || accepted == 10000 || writer.written() != accepted+1 || writer.takeError().isEmpty()) return 9;
    QFile readback(path);
    if (!readback.open(QIODevice::ReadOnly) || readback.readLine() != "seq\n" || readback.readLine() != "first\n") return 10;
    for (int i = 0; i < accepted; ++i)
        if (readback.readLine() != QByteArray::number(i) + '\n') return 11;
    if (!readback.atEnd()) return 12;
    if (writer.start(path, QIODevice::WriteOnly | QIODevice::NewOnly, "overwritten", &error) || error.isEmpty()) return 13;
    if (!writer.start(files.filePath("next.csv"), QIODevice::WriteOnly | QIODevice::NewOnly, "seq\n", &error)) return 14;
    writer.stop();

    using Recording = AppPaths::Recording;
    const QDir output(QDir(QCoreApplication::applicationDirPath()).filePath("output"));
    const QString name = QStringLiteral("recording_test_%1").arg(QUuid::createUuid().toString(QUuid::WithoutBraces));
    const std::pair<Recording, QString> categories[] = {
        {Recording::LowerLeg, "leg_length_lower"},
        {Recording::UpperLeg, "leg_length_upper"},
        {Recording::LowerPose, "pose_lower"},
        {Recording::ScriptStatic, "script_static"},
    };
    for (const auto& category : categories) {
        const QString directory = output.filePath(category.second);
        const QString autoPath = AppPaths::recordingPath(category.first, {}, &error);
        if (!autoPath.startsWith(directory + '/' + category.second + '_') || !autoPath.endsWith(".csv")) return 15;
        const QString named = AppPaths::recordingPath(category.first, name, &error);
        if (named != directory + '/' + name + ".csv") return 16;
        if (!writer.start(named, QIODevice::WriteOnly | QIODevice::NewOnly, "seq\n", &error)) return 17;
        writer.stop();
        const bool duplicateRejected = AppPaths::recordingPath(category.first, name, &error).isEmpty();
        if (!QFile::remove(named) || !duplicateRejected) return 18;
    }
    if (!AppPaths::recordingPath(Recording::ScriptStatic, "../outside.csv", &error).isEmpty()
        || !AppPaths::recordingPath(Recording::ScriptStatic, "C:\\outside.csv", &error).isEmpty()) return 19;
    return 0;
}
