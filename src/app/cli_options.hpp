#pragma once

#include <QString>
#include <QStringList>

#include <optional>
#include <span>
#include <string>

namespace fem::app {

// Options handled before the Qt application object exists.
struct CliOptions
{
    bool showVersion = false; // --version: print the version and exit
    bool smokeTest = false;   // --smoke-test: open the main window, then quit
    // REQ-004-03: a .msh file to import at start-up (the first argument ending
    // in ".msh", in any case).
    std::optional<std::string> meshFile;
    // REQ-014-11: a project to open at start-up (the first argument ending in
    // ".femapp" or ".femapp.json", in any case). It wins over a .msh.
    std::optional<QString> projectFile;
};

// Parses the process arguments (including the program's name). Unknown
// arguments are ignored so that Qt can still consume its own options.
[[nodiscard]] CliOptions parseCliOptions(const QStringList& args);
// The raw argv, before the Qt application exists (read as local 8-bit). Once
// it exists, QCoreApplication::arguments() keeps every character of a path.
[[nodiscard]] CliOptions parseCliOptions(std::span<const char* const> args);

} // namespace fem::app
