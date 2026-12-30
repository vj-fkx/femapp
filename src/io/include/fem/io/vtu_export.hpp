#pragma once

// Feature 014 (design §5.6): the mesh and the results as VTK XML files for
// ParaView: one `.vtu` (UnstructuredGrid) per result, and per mode of a
// buckling or modal analysis (REQ-033-14) and per instant of a transient one
// (REQ-034-18), gathered by a `.pvd`; or the mesh alone in one `.vtu`.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/io/project.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/surface_groups.hpp>
#include <fem/setup/units.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace fem::io {

struct VtuExport
{
    const core::Mesh* mesh = nullptr;                  // no results: the mesh alone
    std::vector<const setup::AnalysisResult*> results; // with their own meshes
    std::vector<bool> current;                         // one per result
    std::vector<std::string> names;                    // the cases' and combinations'
    setup::UnitSystem units{};
    // REQ-026-27: the surface groups of each result's mesh (or, without
    // results, one list for the mesh); none when empty.
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<std::vector<setup::SurfaceGroup>> surfaces{};
};

// Orders above 2, and the quadratic pyramid of 14 nodes, which VTK has not
// (REQ-014-16).
struct VtuWarning
{
    std::string detail;
};

// REQ-014-15, 17: `<stem>.vtu` with the mesh alone when there is no result;
// otherwise `<stem>_<k>.vtu`, k from 0 over the results and the modes of
// each buckling or modal one (named with its frequency in the .pvd), and `<stem>.pvd`, where <stem>
// is `path` without its extension. Each file is written as "<name>.tmp", and they are renamed only
// once all are complete; on a failure no file of the chosen names is made
// or replaced (CannotWrite).
// REQ-034-18: a transient result takes one k and gives `<stem>_<k>_<i>.vtu`,
// i its instant from 0, with zeros in front so that the names sort. Its
// `timestep` in the .pvd is the time in seconds, and that of the others is k.
// The two do not share a time axis, and the instants of two transient results
// would hide each other: `<stem>.pvd` has the results that are not transient
// or, without any, the first transient one, and each other transient result
// has its own `<stem>_<k>.pvd`.
[[nodiscard]] tl::expected<std::vector<VtuWarning>, ProjectError>
exportVtu(const VtuExport& what, const std::filesystem::path& path);

namespace detail {

// A Gmsh type as a VTK cell (design §5.6): the VTK type and, for each VTK
// node, the index of the Gmsh node in the element. Orders above 2 are the
// linear cell of the vertices (`reduced`); the 14-node pyramid is VTK's
// Lagrange pyramid of order 2 (REQ-029-13).
struct VtkCell
{
    std::uint8_t type = 0;
    std::vector<int> nodes;
    bool reduced = false;
};
[[nodiscard]] VtkCell vtkCellOf(core::ElementType type);

} // namespace detail

} // namespace fem::io
