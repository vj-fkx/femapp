#include "cli_options.hpp"

#include <QString>
#include <QStringList>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <optional>
#include <span>
#include <string>

using fem::app::CliOptions;
using fem::app::parseCliOptions;

// REQ-001-14, REQ-001-15
TEST_CASE("command line flags are recognised", "[app][cli]")
{
    const std::array<const char*, 3> args = {"femapp", "--version", "--smoke-test"};
    const CliOptions options = parseCliOptions(args);
    CHECK(options.showVersion);
    CHECK(options.smokeTest);
    CHECK_FALSE(options.meshFile.has_value());
}

// REQ-004-03: the first .msh argument, in any case, is the mesh to import.
TEST_CASE("a mesh file on the command line is recognised", "[app][cli]")
{
    const std::array<const char*, 6> args = {
        "femapp", "-platform", "offscreen", "C:/Malhas/Viga.MSH", "other.msh", "--smoke-test"};
    const CliOptions options = parseCliOptions(args);
    CHECK(options.smokeTest);
    CHECK(options.meshFile == std::optional<std::string>("C:/Malhas/Viga.MSH"));

    const std::array<const char*, 3> none = {"femapp", ".msh", "notes.txt"};
    CHECK_FALSE(parseCliOptions(none).meshFile.has_value());

    CHECK_FALSE(parseCliOptions(std::span<const char* const>{}).meshFile.has_value());
}

// REQ-014-11: the first .femapp or .femapp.json, in any case, is the project
// to open.
TEST_CASE("a project file on the command line is recognised", "[app][cli][project]")
{
    const std::array<const char*, 4> binary = {"femapp", "C:/work/Frame.FEMAPP", "other.femapp",
                                               "--smoke-test"};
    const CliOptions fromBinary = parseCliOptions(binary);
    CHECK(fromBinary.projectFile == std::optional<QString>(QStringLiteral("C:/work/Frame.FEMAPP")));
    CHECK(fromBinary.smokeTest);
    CHECK_FALSE(fromBinary.meshFile.has_value());

    const std::array<const char*, 2> text = {"femapp", "frame.femapp.json"};
    CHECK(parseCliOptions(text).projectFile ==
          std::optional<QString>(QStringLiteral("frame.femapp.json")));

    // A mesh is not a project; a bare extension or another .json neither.
    const std::array<const char*, 5> others = {"femapp", "beam.msh", ".femapp", "data.json",
                                               "frame.femapp.txt"};
    const CliOptions fromOthers = parseCliOptions(others);
    CHECK_FALSE(fromOthers.projectFile.has_value());
    CHECK(fromOthers.meshFile == std::optional<std::string>("beam.msh"));

    // Both: each is found; main() opens the project and leaves the mesh.
    const std::array<const char*, 3> both = {"femapp", "beam.msh", "frame.femapp"};
    const CliOptions fromBoth = parseCliOptions(both);
    CHECK(fromBoth.projectFile == std::optional<QString>(QStringLiteral("frame.femapp")));
    CHECK(fromBoth.meshFile == std::optional<std::string>("beam.msh"));
}

// REQ-014-11: QCoreApplication::arguments() keeps every character of a path.
TEST_CASE("the arguments of the application keep the whole path", "[app][cli][project]")
{
    const QString path = QStringLiteral("C:/Projetos/P\u00f3rtico \u03c3.femapp");
    const CliOptions options =
        parseCliOptions(QStringList{QStringLiteral("femapp"), QStringLiteral("--version"), path});
    CHECK(options.showVersion);
    CHECK(options.projectFile == std::optional<QString>(path));
}
