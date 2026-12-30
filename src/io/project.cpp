#include "binary_format.hpp"
#include "blob_spill.hpp"
#include "json_codec.hpp"
#include "project_migration.hpp"
#include "project_model.hpp"
#include "project_results.hpp"
#include "text_format.hpp"

#include <fem/io/project.hpp>
#include <fem/setup/units.hpp>

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <ios>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace fem::io {

namespace {

using detail::CodecError;
using detail::Decoded;
using detail::Json;
using detail::JsonReader;

constexpr std::string_view kFormatName = "femapp-project";

ProjectError toProjectError(CodecError error)
{
    ProjectError::Kind kind = ProjectError::Kind::WrongType;
    switch (error.kind) {
    case CodecError::Kind::MissingField:
        kind = ProjectError::Kind::MissingField;
        break;
    case CodecError::Kind::WrongType:
        kind = ProjectError::Kind::WrongType;
        break;
    case CodecError::Kind::InvalidBlob:
        kind = ProjectError::Kind::InvalidBlob;
        break;
    case CodecError::Kind::Inconsistent:
        kind = ProjectError::Kind::Inconsistent;
        break;
    }
    return ProjectError{
        .kind = kind, .where = std::move(error.where), .detail = std::move(error.detail)};
}

static_assert(static_cast<std::uint32_t>(kProjectFormatVersion) == detail::kBinaryFormatVersion,
              "one version for both formats (REQ-014-09)");

constexpr std::string_view kUtf8Bom = "\xEF\xBB\xBF";

std::string writtenByOf(std::string_view appVersion)
{
    return "femapp " + std::string(appVersion);
}

// The tree of both formats; the text adds its header keys to it.
Json treeOf(const Project& project)
{
    // Each mesh once by pointer: those of the project, then any result mesh
    // missing from them.
    detail::MeshTable table;
    for (const ProjectMesh& mesh : project.meshes) {
        table.add(mesh.mesh, mesh.map);
    }
    std::vector<const ProjectResult*> results;
    results.reserve(project.results.size());
    for (const ProjectResult& result : project.results) {
        table.add(result.result->mesh, nullptr);
        results.push_back(&result);
    }
    std::ranges::sort(results, [](const ProjectResult* a, const ProjectResult* b) {
        return a->result->item < b->result->item;
    });

    Json meshes = Json::array();
    for (const detail::SavedMesh& mesh : table.meshes()) {
        meshes.push_back(detail::writeMesh(*mesh.mesh, mesh.map.get()));
    }
    Json current{{"generation", project.meshGeneration}, {"current", project.meshCurrent}};
    if (project.mesh) {
        // The index in the table: the project's meshes come first, but two
        // entries of them may be the same mesh.
        const auto index = table.find(project.meshes.at(*project.mesh).mesh.get());
        current["index"] = index.value_or(0);
    }
    Json resultValues = Json::array();
    for (const ProjectResult* result : results) {
        const auto index = table.find(result->result->mesh.get());
        Json value = detail::writeResult(*result->result, index.value_or(0));
        value["current"] = result->current;
        resultValues.push_back(std::move(value));
    }

    return Json{{"units", detail::writeEnum(project.document.units())},
                {"drawing", detail::writeDrawing(project.drawing)},
                {"document", detail::writeDocument(project.document)},
                {"meshes", std::move(meshes)},
                {"mesh", std::move(current)},
                {"results", std::move(resultValues)},
                {"view", project.view.is_object() ? project.view : Json::object()}};
}

ProjectError fromBinary(detail::BinaryError error)
{
    ProjectError::Kind kind = ProjectError::Kind::Corrupted;
    switch (error.kind) {
    case detail::BinaryError::Kind::UnknownFormat:
        kind = ProjectError::Kind::UnknownFormat;
        break;
    case detail::BinaryError::Kind::Corrupted:
        kind = ProjectError::Kind::Corrupted;
        break;
    case detail::BinaryError::Kind::NewerFormat:
        kind = ProjectError::Kind::NewerFormat;
        break;
    }
    return ProjectError{.kind = kind,
                        .where = std::move(error.where),
                        .detail = std::move(error.detail),
                        .version = static_cast<int>(std::min<std::uint32_t>(
                            error.version, std::numeric_limits<int>::max()))};
}

// The keys only the text has: what it is and its version, returned.
tl::expected<int, ProjectError> textVersionOf(const Json& tree)
{
    const JsonReader root(tree);
    if (!tree.is_object()) {
        return tl::unexpected(toProjectError(
            root.error(CodecError::Kind::WrongType, "the file is not a JSON object")));
    }
    const auto format = root.at("format").and_then([](const JsonReader& r) { return r.string(); });
    if (!format || *format != kFormatName) {
        return tl::unexpected(toProjectError(
            root.errorAt("format", CodecError::Kind::WrongType, "not a femapp project")));
    }
    const auto version =
        root.at("formatVersion").and_then([](const JsonReader& r) { return r.integer<int>(); });
    if (!version) {
        return tl::unexpected(toProjectError(version.error()));
    }
    if (*version > kProjectFormatVersion) {
        return tl::unexpected(ProjectError{.kind = ProjectError::Kind::NewerFormat,
                                           .where = "/formatVersion",
                                           .detail = "requires a newer femapp",
                                           .version = *version});
    }
    if (*version < 1) {
        return tl::unexpected(toProjectError(root.errorAt(
            "formatVersion", CodecError::Kind::WrongType, "an invalid format version")));
    }
    return *version;
}

Decoded<Project> readRoot(const JsonReader& root)
{
    Project project;

    FEM_IO_ASSIGN(unitsValue, root.at("units"));
    FEM_IO_ASSIGN(units, unitsValue.enumeration<setup::UnitSystem>());
    FEM_IO_ASSIGN(drawingValue, root.at("drawing"));
    FEM_IO_ASSIGN(drawing, detail::readDrawing(drawingValue));
    project.drawing = std::move(drawing);
    FEM_IO_ASSIGN(documentValue, root.at("document"));
    FEM_IO_ASSIGN(document, detail::readDocument(documentValue, units));
    project.document = std::move(document);

    FEM_IO_ASSIGN(meshesValue, root.at("meshes"));
    FEM_IO_ASSIGN(meshValues, meshesValue.elements());
    std::vector<detail::SavedMesh> saved;
    saved.reserve(meshValues.size());
    for (const JsonReader& meshValue : meshValues) {
        FEM_IO_ASSIGN(mesh, detail::readMesh(meshValue));
        project.meshes.push_back({.mesh = mesh.mesh, .map = mesh.map});
        saved.push_back(std::move(mesh));
    }

    FEM_IO_ASSIGN(current, root.at("mesh"));
    FEM_IO_ASSIGN(generation, current.at("generation").and_then([](const JsonReader& r) {
        return r.integer<std::uint64_t>();
    }));
    FEM_IO_ASSIGN(meshCurrent,
                  current.at("current").and_then([](const JsonReader& r) { return r.boolean(); }));
    project.meshGeneration = generation;
    project.meshCurrent = meshCurrent;
    if (current.has("index")) {
        FEM_IO_ASSIGN(index, current.at("index").and_then(
                                 [](const JsonReader& r) { return r.integer<std::uint64_t>(); }));
        if (index >= saved.size()) {
            return tl::unexpected(current.errorAt("index", CodecError::Kind::Inconsistent,
                                                  "no mesh with this index"));
        }
        project.mesh = static_cast<std::size_t>(index);
    }

    FEM_IO_ASSIGN(resultsValue, root.at("results"));
    FEM_IO_ASSIGN(resultValues, resultsValue.elements());
    for (const JsonReader& resultValue : resultValues) {
        FEM_IO_ASSIGN(result, detail::readResult(resultValue, saved));
        if (project.document.find(result.item) == nullptr) {
            return tl::unexpected(resultValue.errorAt("item", CodecError::Kind::Inconsistent,
                                                      "no item of the document with this id"));
        }
        const bool repeated =
            std::ranges::any_of(project.results, [&result](const ProjectResult& other) {
                return other.result->item == result.item;
            });
        if (repeated) {
            return tl::unexpected(
                resultValue.errorAt("item", CodecError::Kind::Inconsistent, "a second result"));
        }
        FEM_IO_ASSIGN(isCurrent, resultValue.at("current").and_then(
                                     [](const JsonReader& r) { return r.boolean(); }));
        // Not const: the program takes it over without a copy (design §12).
        project.results.push_back(
            {.result = std::make_shared<setup::AnalysisResult>(std::move(result)),
             .current = isCurrent});
    }

    FEM_IO_ASSIGN(view, root.at("view"));
    if (!view.value().is_object()) {
        return tl::unexpected(view.error(CodecError::Kind::WrongType, "expected an object"));
    }
    project.view = view.value();
    return project;
}

// A file's tree, before it is converted to the project.
struct FileTree
{
    Json tree;
    ProjectFormat format = ProjectFormat::Binary;
    int version = kProjectFormatVersion;
};

tl::expected<FileTree, ProjectError> fileTreeOf(std::string_view bytes)
{
    const std::optional<ProjectFormat> format = projectFormatOf(bytes);
    if (!format) {
        return tl::unexpected(ProjectError{.kind = ProjectError::Kind::UnknownFormat,
                                           .where = {},
                                           .detail = "neither a binary nor a text femapp project"});
    }
    if (*format == ProjectFormat::Binary) {
        auto decoded = detail::decodeBinary(bytes);
        if (!decoded) {
            return tl::unexpected(fromBinary(std::move(decoded).error()));
        }
        // Below the current one, as decodeBinary refuses a newer version.
        const auto version = static_cast<int>(decoded->version);
        return FileTree{.tree = std::move(decoded->tree), .format = *format, .version = version};
    }
    auto parsed = detail::readText(bytes);
    if (!parsed) {
        const detail::TextError& error = parsed.error();
        return tl::unexpected(ProjectError{.kind = ProjectError::Kind::InvalidJson,
                                           .where = "line " + std::to_string(error.line) +
                                                    ", column " + std::to_string(error.column),
                                           .detail = error.detail});
    }
    const auto version = textVersionOf(*parsed);
    if (!version) {
        return tl::unexpected(version.error());
    }
    return FileTree{.tree = std::move(*parsed), .format = *format, .version = *version};
}

// REQ-014-09: the older versions are converted first, the same in both
// formats.
tl::expected<Project, ProjectError> projectOf(FileTree file)
{
    detail::migrate(file.tree, file.version);
    auto project = readRoot(JsonReader(file.tree));
    if (!project) {
        return tl::unexpected(toProjectError(std::move(project).error()));
    }
    return std::move(*project);
}

// Why the last file operation failed, as the C library has it.
std::string lastSystemError()
{
    return std::generic_category().message(errno);
}

} // namespace

std::optional<ProjectFormat> projectFormatOf(std::string_view bytes)
{
    if (detail::hasBinarySignature(bytes)) {
        return ProjectFormat::Binary;
    }
    if (bytes.starts_with(kUtf8Bom)) {
        bytes.remove_prefix(kUtf8Bom.size());
    }
    const std::size_t first = bytes.find_first_not_of(" \t\r\n");
    if (first != std::string_view::npos && bytes[first] == '{') {
        return ProjectFormat::Text;
    }
    return std::nullopt;
}

std::string writeProject(const Project& project, std::string_view appVersion, ProjectFormat format)
{
    Json tree = treeOf(project);
    if (format == ProjectFormat::Binary) {
        return detail::encodeBinary(tree, writtenByOf(appVersion));
    }
    tree["format"] = kFormatName;
    tree["formatVersion"] = kProjectFormatVersion;
    tree["writtenBy"] = writtenByOf(appVersion);
    return detail::writeText(tree);
}

tl::expected<Project, ProjectError> readProject(std::string_view bytes)
{
    return fileTreeOf(bytes).and_then(projectOf);
}

tl::expected<LoadedProject, ProjectError> loadProject(const std::filesystem::path& path)
{
    const auto cannotOpen = [] {
        return tl::unexpected(ProjectError{
            .kind = ProjectError::Kind::CannotOpen, .where = {}, .detail = lastSystemError()});
    };
    std::string bytes;
    {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        if (!in) {
            return cannotOpen();
        }
        const std::streamoff size = in.tellg();
        if (size < 0 || !in.seekg(0)) {
            return cannotOpen();
        }
        bytes.resize(static_cast<std::size_t>(size));
        if (!in.read(bytes.data(), static_cast<std::streamsize>(size))) {
            return cannotOpen();
        }
    }

    auto file = fileTreeOf(bytes);
    bytes = std::string(); // design §10: the bytes go before the conversion
    if (!file) {
        return tl::unexpected(std::move(file).error());
    }
    const ProjectFormat format = file->format;
    auto project = projectOf(std::move(*file));
    if (!project) {
        return tl::unexpected(std::move(project).error());
    }
    return LoadedProject{.project = std::move(*project), .format = format};
}

tl::expected<void, ProjectError> saveProject(const Project& project,
                                             const std::filesystem::path& path,
                                             std::string_view appVersion, ProjectFormat format)
{
    const auto cannotWrite = [](std::string detail) {
        return tl::unexpected(ProjectError{
            .kind = ProjectError::Kind::CannotWrite, .where = {}, .detail = std::move(detail)});
    };
    std::filesystem::path temporary = path;
    temporary += ".tmp";
    // Only a .tmp this call made is removed.
    const auto removeTemporary = [&temporary] {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
    };
    // Writes what `fill` gives, and closes the file.
    const auto writeWith = [&](const auto& fill) -> tl::expected<void, ProjectError> {
        std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
        if (!out) {
            return cannotWrite("cannot create the temporary file: " + lastSystemError());
        }
        const bool whole = fill(out);
        out.flush();
        if (!out || !whole) {
            const std::string reason = lastSystemError();
            out.close();
            removeTemporary();
            return cannotWrite("cannot write the temporary file: " + reason);
        }
        out.close();
        if (out.fail()) {
            removeTemporary();
            return cannotWrite("cannot close the temporary file");
        }
        return {};
    };
    const auto put = [](std::ofstream& out, std::string_view bytes) {
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    };
    try {
        tl::expected<void, ProjectError> written;
        if (format == ProjectFormat::Binary) {
            // REQ-038-14: the large blobs through a file beside, never whole
            // in memory.
            std::filesystem::path beside = path;
            beside += ".blobs.tmp";
            detail::BlobSpill spill(beside);
            const Json tree = treeOf(project);
            written = writeWith([&](std::ofstream& out) {
                const std::string header =
                    detail::encodeBinary(tree, writtenByOf(appVersion),
                                         [&](std::string_view piece) { put(out, piece); });
                out.seekp(0);
                put(out, header);
                return !spill.failed();
            });
        } else {
            const std::string bytes = writeProject(project, appVersion, format);
            written = writeWith([&](std::ofstream& out) {
                put(out, bytes);
                return true;
            });
        }
        if (!written) {
            return written;
        }
    } catch (const UnsavableSolid& error) {
        // REQ-019b-25: nothing is written, the old file stays.
        return cannotWrite(error.what());
    }

    std::error_code error;
    std::filesystem::rename(temporary, path, error);
    if (error) {
        removeTemporary();
        return cannotWrite("cannot replace the file: " + error.message());
    }
    return {};
}

} // namespace fem::io
