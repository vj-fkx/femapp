#include "cli_options.hpp"

namespace fem::app {

CliOptions parseCliOptions(const QStringList& args)
{
    CliOptions options;
    for (qsizetype i = 1; i < args.size(); ++i) {
        const QString& value = args.at(i);
        const auto endsWith = [&value](QLatin1StringView extension) {
            return value.size() > extension.size() &&
                   value.endsWith(extension, Qt::CaseInsensitive);
        };
        if (value == QLatin1StringView("--version")) {
            options.showVersion = true;
        } else if (value == QLatin1StringView("--smoke-test")) {
            options.smokeTest = true;
        } else if (!options.meshFile && endsWith(QLatin1StringView(".msh"))) {
            options.meshFile = value.toStdString();
        } else if (!options.projectFile && (endsWith(QLatin1StringView(".femapp")) ||
                                            endsWith(QLatin1StringView(".femapp.json")))) {
            options.projectFile = value;
        }
    }
    return options;
}

CliOptions parseCliOptions(std::span<const char* const> args)
{
    QStringList list;
    list.reserve(static_cast<qsizetype>(args.size()));
    for (const char* arg : args) {
        list.append(arg != nullptr ? QString::fromLocal8Bit(arg) : QString());
    }
    return parseCliOptions(list);
}

} // namespace fem::app
