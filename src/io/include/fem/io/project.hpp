#pragma once

// Feature 014 (design §4, §5.1; ADR 0012, 0013): the project file: the
// drawing, the model document, the meshes and the results, as one tree in
// either of two formats: the default binary `.femapp`, or the readable text
// `.femapp.json`.

#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/document.hpp>

#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace fem::io {

// One for both formats (REQ-014-09). 2: the curves, layers and colors of
// feature 016 (REQ-016-35); 3: the dimensions and their styles (REQ-018-29);
// 4: the regions, the UCS and the option of REGION (REQ-019-29); 5: the
// solids and their settings (REQ-019b-25); 6 and 7: the mesh options of
// the regions (021, 022); 8: the 2D elasticity items, actions and region
// edge targets, the region borders of the mesh map and the 2D results
// (REQ-024-22); 9: the 3D elasticity items, actions and face targets, the
// solver settings and the 3D results with the solver report (REQ-025-26);
// 10: the mesh options of the solids, the sweep of the regions, the solid
// face targets and the solid faces of the mesh map (REQ-026-26); 11: the
// surfaces and the mesh type of the solids (REQ-027-29); 12: the order of
// the elements of the drawing, the integration of the 2D and 3D assignments
// and the 2D and 3D results at every node of the elements (REQ-028-24);
// 13: the family of the quadratic elements of the drawing (REQ-029-17); 14
// and 15: the modal and the transient analyses (REQ-033-13, REQ-034-17); 16:
// the shells: their assignments, loads, edge targets, the surface edges of
// the mesh map and their results (REQ-035-14).
inline constexpr int kProjectFormatVersion = 16;

// REQ-014-04, 19: the default binary file and the readable text one.
enum class ProjectFormat : std::uint8_t { Binary, Text };

// One saved mesh: the current one, or one a result was analysed on.
struct ProjectMesh
{
    std::shared_ptr<const core::Mesh> mesh;
    std::shared_ptr<const mesher::LineMeshMap> map; // null: imported
};

struct ProjectResult
{
    // Shared, never null (design §12, item 8): a snapshot shares the
    // program's results, and a project opened holds the only reference.
    // result->mesh is one of Project::meshes.
    std::shared_ptr<const setup::AnalysisResult> result;
    bool current = false; // REQ-014-03
};

// REQ-014-02: what the program had.
// NOLINTNEXTLINE(bugprone-exception-escape): moving the drawing can only fail to allocate.
struct Project
{
    geom::Drawing drawing;
    setup::Document document;
    std::vector<ProjectMesh> meshes;  // each once, by pointer
    std::optional<std::size_t> mesh;  // the current one, in meshes
    std::uint64_t meshGeneration = 0; // REQ-010-13: picks stay valid
    bool meshCurrent = false;         // MESH of the drawing as it is
    std::vector<ProjectResult> results;
    nlohmann::json view = nlohmann::json::object(); // the app's (REQ-014-12)
};

// REQ-014-07: why a file could not be read or written; the app words the
// message.
struct ProjectError
{
    enum class Kind : std::uint8_t {
        CannotOpen,
        CannotWrite,
        UnknownFormat, // neither the binary signature nor a JSON object
        Corrupted,     // binary: truncated, a CRC mismatch, a malformed tree
        InvalidJson,   // text: a syntax error
        MissingField,
        WrongType,
        InvalidBlob,
        Inconsistent,
        NewerFormat
    };
    Kind kind = Kind::InvalidJson;
    // A pointer in the tree, "/results/2/data/beams", the same in both
    // formats; or "byte 1234" (binary) or "line 3, column 7" (text).
    std::string where;
    std::string detail; // English
    int version = 0;    // NewerFormat: the version needed
};

// NOLINTNEXTLINE(bugprone-exception-escape): moving the drawing can only fail to allocate.
struct LoadedProject
{
    Project project;
    ProjectFormat format = ProjectFormat::Binary; // Save keeps it (REQ-014-20)
};

// REQ-014-20: by the content, not the extension: the binary signature, or
// (after an optional UTF-8 BOM and white space) a '{'.
[[nodiscard]] std::optional<ProjectFormat> projectFormatOf(std::string_view bytes);

// REQ-019b-25: thrown by writeProject when a solid holds a geometry the
// format has no kind for (solidRecord: UnknownKind); saveProject gives
// CannotWrite instead.
class UnsavableSolid : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

// REQ-014-02, 04, 19: the whole project. Writing is total but for
// UnsavableSolid: a Project in memory is otherwise always valid. The keys are sorted and the items,
// entities and results go in the order of their ids, so the same project always gives the same file
// (AC-1), and a file converted to the other format and back gives the same file again (AC-12).
[[nodiscard]] std::string writeProject(const Project& project, std::string_view appVersion,
                                       ProjectFormat format = ProjectFormat::Binary);

// REQ-014-03, 07, 20: the format by the content; every field, size and
// index is checked.
[[nodiscard]] tl::expected<Project, ProjectError> readProject(std::string_view bytes);

// REQ-014-07, 09, 20: readProject on a file; an older version is converted
// in memory. The file's bytes are let go before the tree is converted.
[[nodiscard]] tl::expected<LoadedProject, ProjectError>
loadProject(const std::filesystem::path& path);

// REQ-014-08: written to "<path>.tmp" in the same folder, flushed, then
// renamed over <path>; on a failure the .tmp is removed and the old file is
// left as it was (CannotWrite).
[[nodiscard]] tl::expected<void, ProjectError> saveProject(const Project& project,
                                                           const std::filesystem::path& path,
                                                           std::string_view appVersion,
                                                           ProjectFormat format);

} // namespace fem::io
