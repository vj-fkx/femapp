#include "json_codec.hpp"

#include <fem/core/beam_result.hpp>
#include <fem/core/mesh_surface.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/plane_fields.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/setup/surface_groups.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <ios>
#include <limits>
#include <numeric>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fem::io {

namespace detail {

namespace {

std::vector<int> firstNodes(int count)
{
    std::vector<int> nodes(static_cast<std::size_t>(count));
    std::iota(nodes.begin(), nodes.end(), 0);
    return nodes;
}

// The VTK cell types (vtkCellType.h).
constexpr std::uint8_t kVtkVertex = 1;
constexpr std::uint8_t kVtkLine = 3;
constexpr std::uint8_t kVtkTriangle = 5;
constexpr std::uint8_t kVtkQuad = 9;
constexpr std::uint8_t kVtkTetra = 10;
constexpr std::uint8_t kVtkHexahedron = 12;
constexpr std::uint8_t kVtkWedge = 13;
constexpr std::uint8_t kVtkPyramid = 14;
constexpr std::uint8_t kVtkQuadraticEdge = 21;
constexpr std::uint8_t kVtkQuadraticTriangle = 22;
constexpr std::uint8_t kVtkQuadraticQuad = 23;
constexpr std::uint8_t kVtkQuadraticTetra = 24;
constexpr std::uint8_t kVtkQuadraticHexahedron = 25;
constexpr std::uint8_t kVtkQuadraticWedge = 26;
constexpr std::uint8_t kVtkQuadraticPyramid = 27;
constexpr std::uint8_t kVtkBiquadraticQuad = 28;
constexpr std::uint8_t kVtkTriquadraticHexahedron = 29;
constexpr std::uint8_t kVtkBiquadraticQuadraticWedge = 32;
constexpr std::uint8_t kVtkLagrangePyramid = 74;

// For each VTK node, the Gmsh node. The vertices are the same in both; the
// nodes on the edges and faces follow each one's list of edges and faces.
// VTK edges (0,1) (1,2) (2,3) (3,0) (4,5) (5,6) (6,7) (7,4) (0,4) (1,5)
// (2,6) (3,7); Gmsh's (0,1) (0,3) (0,4) (1,2) (1,5) (2,3) (2,6) (3,7) (4,5)
// (4,7) (5,6) (6,7).
constexpr std::array<int, 20> kHex20{0,  1, 2,  3,  4,  5,  6,  7,  8,  11,
                                     13, 9, 16, 18, 19, 17, 10, 12, 14, 15};
// Then the faces: VTK x-, x+, y-, y+, z-, z+; Gmsh z-, y-, x-, x+, y+, z+.
constexpr std::array<int, 27> kHex27{0,  1,  2,  3,  4,  5,  6,  7,  8,  11, 13, 9,  16, 18,
                                     19, 17, 10, 12, 14, 15, 22, 23, 21, 24, 20, 25, 26};
// VTK edges (0,1) (1,2) (2,0) (3,4) (4,5) (5,3) (0,3) (1,4) (2,5); Gmsh's
// (0,1) (0,2) (0,3) (1,2) (1,4) (2,5) (3,4) (3,5) (4,5).
constexpr std::array<int, 15> kWedge15{0, 1, 2, 3, 4, 5, 6, 9, 7, 12, 14, 13, 8, 10, 11};
// Then the quadrilateral faces: VTK (0,1,4,3) (1,2,5,4) (2,0,3,5); Gmsh
// (0,1,4,3) (0,2,5,3) (1,2,5,4).
constexpr std::array<int, 18> kWedge18{0,  1,  2,  3, 4,  5,  6,  9,  7,
                                       12, 14, 13, 8, 10, 11, 15, 17, 16};
// VTK edges (0,1) (1,2) (2,3) (3,0) (0,4) (1,4) (2,4) (3,4); Gmsh's (0,1)
// (0,3) (0,4) (1,2) (1,4) (2,3) (2,4) (3,4).
constexpr std::array<int, 13> kPyramid13{0, 1, 2, 3, 4, 5, 8, 10, 6, 7, 9, 11, 12};
// REQ-029-13 (design 029 §5.6): VTK has no 14-node quadratic pyramid; the
// Lagrange pyramid of order 2 has the vertices, the edges in the order above,
// then the centre of the base (Gmsh's node 13).
constexpr std::array<int, 14> kPyramid14{0, 1, 2, 3, 4, 5, 8, 10, 6, 7, 9, 11, 12, 13};

template <std::size_t N>
std::vector<int> nodesOf(const std::array<int, N>& table)
{
    return {table.begin(), table.end()};
}

std::uint8_t linearCellOf(core::ElementFamily family)
{
    switch (family) {
    case core::ElementFamily::Point:
        return kVtkVertex;
    case core::ElementFamily::Line:
        return kVtkLine;
    case core::ElementFamily::Triangle:
        return kVtkTriangle;
    case core::ElementFamily::Quadrilateral:
        return kVtkQuad;
    case core::ElementFamily::Tetrahedron:
        return kVtkTetra;
    case core::ElementFamily::Hexahedron:
        return kVtkHexahedron;
    case core::ElementFamily::Wedge:
        return kVtkWedge;
    case core::ElementFamily::Pyramid:
        return kVtkPyramid;
    }
    return kVtkVertex;
}

} // namespace

VtkCell vtkCellOf(core::ElementType type)
{
    using T = core::ElementType;
    const core::ElementTypeInfo& info = core::elementTypeInfo(type);
    switch (type) {
    case T::Line3:
        return {.type = kVtkQuadraticEdge, .nodes = firstNodes(3), .reduced = false};
    case T::Tri6:
        return {.type = kVtkQuadraticTriangle, .nodes = firstNodes(6), .reduced = false};
    case T::Quad8:
        return {.type = kVtkQuadraticQuad, .nodes = firstNodes(8), .reduced = false};
    case T::Quad9:
        return {.type = kVtkBiquadraticQuad, .nodes = firstNodes(9), .reduced = false};
    case T::Tet10:
        // VTK's edges (1,3) and (2,3) are Gmsh's 9 and 8.
        return {
            .type = kVtkQuadraticTetra, .nodes = {0, 1, 2, 3, 4, 5, 6, 7, 9, 8}, .reduced = false};
    case T::Hex20:
        return {.type = kVtkQuadraticHexahedron, .nodes = nodesOf(kHex20), .reduced = false};
    case T::Hex27:
        return {.type = kVtkTriquadraticHexahedron, .nodes = nodesOf(kHex27), .reduced = false};
    case T::Wedge15:
        return {.type = kVtkQuadraticWedge, .nodes = nodesOf(kWedge15), .reduced = false};
    case T::Wedge18:
        return {
            .type = kVtkBiquadraticQuadraticWedge, .nodes = nodesOf(kWedge18), .reduced = false};
    case T::Pyramid13:
        return {.type = kVtkQuadraticPyramid, .nodes = nodesOf(kPyramid13), .reduced = false};
    case T::Pyramid14:
        return {.type = kVtkLagrangePyramid, .nodes = nodesOf(kPyramid14), .reduced = false};
    default:
        break;
    }
    // The linear types, and the vertices of those above order 2.
    return {.type = linearCellOf(info.family),
            .nodes = firstNodes(info.vertexCount),
            .reduced = info.order > 1};
}

} // namespace detail

namespace {

static_assert(std::endian::native == std::endian::little,
              "the DataArrays are written as the memory holds them");

// --- XML ------------------------------------------------------------------------

std::string escaped(std::string_view text)
{
    std::string out;
    out.reserve(text.size());
    for (const char c : text) {
        switch (c) {
        case '&':
            out += "&amp;";
            break;
        case '<':
            out += "&lt;";
            break;
        case '>':
            out += "&gt;";
            break;
        case '"':
            out += "&quot;";
            break;
        default:
            out += c;
        }
    }
    return out;
}

// A DataArray in format="binary": the base64 of a UInt64 with the number of
// bytes, then the bytes.
template <typename T>
void dataArray(std::string& xml, std::string_view type, std::string_view name, int components,
               std::span<const T> values)
{
    static_assert(std::is_arithmetic_v<T>);
    const std::uint64_t size = values.size_bytes();
    std::vector<std::uint8_t> bytes(sizeof size + values.size_bytes());
    std::memcpy(bytes.data(), &size, sizeof size);
    if (!values.empty()) {
        std::memcpy(bytes.data() + sizeof size, values.data(), values.size_bytes());
    }
    xml += "        <DataArray type=\"";
    xml += type;
    xml += "\" Name=\"";
    xml += escaped(name);
    xml += "\" NumberOfComponents=\"" + std::to_string(components) + "\" format=\"binary\">\n";
    xml += "          ";
    xml += detail::encodeBase64(bytes);
    xml += "\n        </DataArray>\n";
}

// Strings of the field data, in VTK's ascii form: the character codes of
// each and a 0.
void stringArray(std::string& xml, std::string_view name, std::span<const std::string> values)
{
    xml += R"(      <DataArray type="String" Name=")";
    xml += escaped(name);
    xml +=
        "\" NumberOfTuples=\"" + std::to_string(values.size()) + "\" format=\"ascii\">\n        ";
    for (std::size_t k = 0; k < values.size(); ++k) {
        for (const char c : values[k]) {
            xml += std::to_string(static_cast<unsigned char>(c));
            xml += ' ';
        }
        xml += k + 1 < values.size() ? "0 " : "0";
    }
    xml += "\n      </DataArray>\n";
}

void fieldNumber(std::string& xml, std::string_view type, std::string_view name, double value)
{
    xml += "      <DataArray type=\"";
    xml += type;
    xml += "\" Name=\"";
    xml += escaped(name);
    xml += "\" NumberOfTuples=\"1\" format=\"ascii\">\n        ";
    if (type == "Float64") {
        std::array<char, 32> text{};
        const auto written = std::snprintf(text.data(), text.size(), "%.17g", value);
        xml.append(text.data(), static_cast<std::size_t>(written));
    } else {
        xml += std::to_string(static_cast<long long>(value));
    }
    xml += "\n      </DataArray>\n";
}

// --- One file -------------------------------------------------------------------

// What a file shows; nothing but the mesh when `result` is false.
struct Fields
{
    bool result = false;
    std::span<const Eigen::Vector3d> displacements;
    std::span<const Eigen::Vector3d> rotations;
    std::span<const Eigen::Vector3d> reactions;
    std::span<const Eigen::Vector3d> reactionMoments;
    std::span<const std::optional<core::BeamResult>> beams;
    std::span<const double> axialForce; // the trusses' N
    std::optional<double> factor;       // of a buckling mode
    std::optional<double> frequency;    // of a vibration mode, Hz (REQ-033-14)
    bool current = true;
    std::string name;
    const core::PlaneTensors* planes = nullptr;    // REQ-024-21: per element; may be absent
    std::span<const Eigen::Vector3d> springForces; // REQ-024-14: per node; may be empty
    const core::SolidTensors* solids = nullptr;    // REQ-025-25: per element; may be absent
    // REQ-034-18: an instant of a transient analysis, in seconds.
    std::optional<double> time = std::nullopt;
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::span<const Eigen::Vector3d> velocities{}; // with `time`
    std::span<const Eigen::Vector3d> accelerations{};
    // NOLINTEND(readability-redundant-member-init)
    const core::StaticResult* shells = nullptr; // REQ-035-15: the one with them; may be absent
};

// REQ-024-21 (design 024 §5.7), REQ-025-25 (design 025 §5.6): the stress
// components and von Mises of the 2D and 3D elements, at the centroid (per
// cell, NaN on the cells without the component) and averaged at the nodes
// over the elements with the component touching each node (NaN at nodes
// without one). The 2D and 3D elements share the arrays: "stress xx, yy,
// xy, zz" and "von Mises" without 3D results (as in 024), "stress xx, yy,
// zz, xy, yz, zx" and "von Mises" with them (2D cells NaN in yz and zx).
// Averaging per assignment is what the result view does; one value per node
// here mixes them, as "nodal average".
struct StressColumns
{
    std::vector<std::string_view> names;
    std::vector<std::vector<double>> cells;
    std::vector<std::vector<double>> nodes;
};

constexpr std::array<std::string_view, 5> kPlaneNames{"stress xx", "stress yy", "stress xy",
                                                      "stress zz", "von Mises"};
constexpr std::array<std::string_view, 7> kSolidNames{
    "stress xx", "stress yy", "stress zz", "stress xy", "stress yz", "stress zx", "von Mises"};
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// The values of a tensor in the columns of `solidLayout`.
std::array<double, 7> componentsOf(const core::PlaneTensor& t, bool solidLayout)
{
    if (solidLayout) {
        return {t.xx, t.yy, t.zz, t.xy, kNaN, kNaN, core::vonMises(t)};
    }
    return {t.xx, t.yy, t.xy, t.zz, core::vonMises(t), kNaN, kNaN};
}

std::array<double, 7> componentsOf(const core::SolidTensor& t)
{
    return {t.xx, t.yy, t.zz, t.xy, t.yz, t.zx, core::vonMises(t)};
}

std::optional<StressColumns> stressColumnsOf(const core::Mesh& mesh,
                                             const core::PlaneTensors* planeTable,
                                             const core::SolidTensors* solidTable)
{
    const core::PlaneTensors none2d;
    const core::SolidTensors none3d;
    const core::PlaneTensors& planes = planeTable != nullptr ? *planeTable : none2d;
    const core::SolidTensors& solids = solidTable != nullptr ? *solidTable : none3d;
    const auto cells = static_cast<std::size_t>(mesh.elementCount());
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    const std::size_t planeCount = std::min(planes.elementCount(), cells);
    const std::size_t solidCount = std::min(solids.elementCount(), cells);
    const auto anyIn = [](const auto& table, std::size_t count) {
        for (std::size_t e = 0; e < count; ++e) {
            if (table.count(static_cast<core::ElementIndex>(e)) != 0) {
                return true;
            }
        }
        return false;
    };
    const bool anyPlane = anyIn(planes, planeCount);
    const bool anySolid = anyIn(solids, solidCount);
    if (!anyPlane && !anySolid) {
        return std::nullopt;
    }
    StressColumns columns;
    if (anySolid) {
        columns.names.assign(kSolidNames.begin(), kSolidNames.end());
    } else {
        columns.names.assign(kPlaneNames.begin(), kPlaneNames.end());
    }
    const std::size_t width = columns.names.size();
    columns.cells.assign(width, std::vector<double>(cells, kNaN));
    std::vector<std::vector<double>> sums(width, std::vector<double>(nodeCount, 0.0));
    std::vector<std::vector<int>> touching(width, std::vector<int>(nodeCount, 0));
    // Adds one element: its centroid values and those of its corners.
    // The columns a 2D element has no value for (yz and zx of the 3D layout).
    const auto planeHas = [anySolid](std::size_t k) { return !anySolid || (k != 4 && k != 5); };
    const auto solidHas = [](std::size_t /*k*/) { return true; };
    const auto add = [&](std::size_t e, const std::array<double, 7>& centroid, std::size_t corners,
                         const auto& has, const auto& cornerValues) {
        for (std::size_t k = 0; k < width; ++k) {
            columns.cells[k][e] = centroid.at(k);
        }
        const auto nodes = mesh.elementNodes(static_cast<core::ElementIndex>(e));
        const std::size_t count = std::min(corners, nodes.size());
        for (std::size_t c = 0; c < count; ++c) {
            const auto node = static_cast<std::size_t>(nodes[c]);
            const std::array<double, 7> values = cornerValues(c);
            for (std::size_t k = 0; k < width; ++k) {
                if (has(k)) {
                    sums[k][node] += values.at(k);
                    ++touching[k][node];
                }
            }
        }
    };
    for (std::size_t e = 0; e < planeCount; ++e) {
        const auto element = static_cast<core::ElementIndex>(e);
        const std::span<const core::PlaneTensor> stress = planes.stressOf(element);
        if (stress.empty()) {
            continue;
        }
        add(e, componentsOf(planes.centroidOf(element), anySolid), stress.size(), planeHas,
            [&](std::size_t c) { return componentsOf(stress[c], anySolid); });
    }
    for (std::size_t e = 0; e < solidCount; ++e) {
        const auto element = static_cast<core::ElementIndex>(e);
        const std::span<const core::SolidTensor> stress = solids.stressOf(element);
        if (stress.empty()) {
            continue;
        }
        add(e, componentsOf(solids.centroidOf(element)), stress.size(), solidHas,
            [&](std::size_t c) { return componentsOf(stress[c]); });
    }
    columns.nodes.assign(width, std::vector<double>(nodeCount, kNaN));
    for (std::size_t k = 0; k < width; ++k) {
        for (std::size_t n = 0; n < nodeCount; ++n) {
            if (touching[k][n] > 0) {
                columns.nodes[k][n] = sums[k][n] / touching[k][n];
            }
        }
    }
    return columns;
}

// REQ-035-15: a number per cell and per node of the shells.
struct ShellColumn
{
    std::string name; // with its unit
    std::vector<double> cells;
    std::vector<double> nodes;
};

struct ShellColumns
{
    std::vector<ShellColumn> numbers;
    // Per cell, 3 components; 0 on the cells that are not shells.
    std::vector<double> localX;
    std::vector<double> normal;
};

struct ShellForce
{
    std::string_view name;
    core::ResultQuantity quantity;
    double core::ShellTensor::* member;
};
constexpr std::array<ShellForce, 8> kShellForces{
    {{.name = "Nx", .quantity = core::ResultQuantity::Nxx, .member = &core::ShellTensor::nxx},
     {.name = "Ny", .quantity = core::ResultQuantity::Nyy, .member = &core::ShellTensor::nyy},
     {.name = "Nxy", .quantity = core::ResultQuantity::Nxy, .member = &core::ShellTensor::nxy},
     {.name = "Mx", .quantity = core::ResultQuantity::Mxx, .member = &core::ShellTensor::mxx},
     {.name = "My", .quantity = core::ResultQuantity::Myy, .member = &core::ShellTensor::myy},
     {.name = "Mxy", .quantity = core::ResultQuantity::Mxy, .member = &core::ShellTensor::mxy},
     {.name = "Vx", .quantity = core::ResultQuantity::Vxz, .member = &core::ShellTensor::vxz},
     {.name = "Vy", .quantity = core::ResultQuantity::Vyz, .member = &core::ShellTensor::vyz}}};

constexpr std::array<std::pair<std::string_view, core::ShellSide>, 3> kShellSides{
    {{"top", core::ShellSide::Top},
     {"middle", core::ShellSide::Middle},
     {"bottom", core::ShellSide::Bottom}}};

// In the order of shellStresses.
constexpr std::array<std::pair<std::string_view, core::ResultQuantity>, 7> kShellStresses{
    {{"stress xx", core::ResultQuantity::Sxx},
     {"stress yy", core::ResultQuantity::Syy},
     {"stress xy", core::ResultQuantity::Sxy},
     {"principal stress 1", core::ResultQuantity::S1},
     {"principal stress 2", core::ResultQuantity::S2},
     {"principal stress 3", core::ResultQuantity::S3},
     {"von Mises", core::ResultQuantity::VonMises}}};

std::array<double, 7> shellStresses(const core::PlaneTensor& t)
{
    const auto p = core::principal(t);
    return {t.xx, t.yy, t.xy, p.s1, p.s2, p.s3, core::vonMises(t)};
}

// The averages of core::planeField, which are per assignment and per side of
// a fold, as one value per node: that of the shells touching it, or NaN where
// they have more than one (the edge of two assignments, a fold: their axes
// and their faces are not the same, and a point has room for one value).
std::vector<double> shellNodes(const core::StaticResult& result, const core::PlaneCorners& corners,
                               core::ResultQuantity quantity, core::ShellSide side,
                               std::size_t nodeCount)
{
    const core::PlaneField field =
        core::planeField(result, corners, quantity, core::Averaging::Nodal, 0, side);
    std::vector<double> nodes(nodeCount, kNaN);
    std::vector<bool> severalValues(nodeCount, false);
    for (std::size_t i = 0; i < corners.elements.size(); ++i) {
        if (result.shells.count(corners.elements[i]) == 0) {
            continue; // a 2D element: in the columns of its own
        }
        for (std::size_t c = corners.offsets[i]; c < corners.offsets[i + 1]; ++c) {
            const auto value = static_cast<double>(field.values[c]);
            const auto node = static_cast<std::size_t>(corners.nodes[c]);
            if (std::isnan(value)) {
                continue;
            }
            if (std::isnan(nodes[node])) {
                nodes[node] = value;
            } else if (nodes[node] != value) {
                severalValues[node] = true;
            }
        }
    }
    for (std::size_t n = 0; n < nodeCount; ++n) {
        if (severalValues[n]) {
            nodes[n] = kNaN;
        }
    }
    return nodes;
}

// REQ-035-15: the forces per length and the stresses at the top, the middle
// and the bottom of the shells, in their local axes: at the centroid (per
// cell, NaN on the other cells) and averaged at the nodes (shellNodes); and
// the local x and the normal. No name is that of a column of the bars ("Vy
// start") or of the 2D and 3D elements ("stress xx").
std::optional<ShellColumns> shellColumnsOf(const core::Mesh& mesh, const core::StaticResult* result,
                                           setup::UnitSystem units)
{
    if (result == nullptr || !result->shells.any()) {
        return std::nullopt;
    }
    const auto cells = static_cast<std::size_t>(mesh.elementCount());
    const auto nodeCount = static_cast<std::size_t>(mesh.nodeCount());
    const core::PlaneCorners corners = core::planeCorners(*result);
    const std::string length = setup::unitLabel(units, setup::quantity::kLength);
    const std::string force =
        " [" + setup::unitLabel(units, setup::quantity::kForcePerLength) + "]";
    const std::string moment =
        " [" + setup::unitLabel(units, setup::quantity::kMoment) + "/" + length + "]";
    const std::string stress = " [" + setup::unitLabel(units, setup::quantity::kStress) + "]";

    std::vector<std::size_t> shells;
    for (std::size_t e = 0; e < cells; ++e) {
        if (result->shells.count(static_cast<core::ElementIndex>(e)) != 0) {
            shells.push_back(e);
        }
    }

    ShellColumns columns;
    for (std::size_t k = 0; k < kShellForces.size(); ++k) {
        const ShellForce& what = kShellForces.at(k);
        const bool isMoment = k >= 3 && k < 6;
        ShellColumn column{.name = std::string(what.name) + (isMoment ? moment : force),
                           .cells = std::vector<double>(cells, kNaN),
                           .nodes = shellNodes(*result, corners, what.quantity,
                                               core::ShellSide::Middle, nodeCount)};
        for (const std::size_t e : shells) {
            column.cells[e] =
                result->shells.centroidOf(static_cast<core::ElementIndex>(e)).*what.member;
        }
        columns.numbers.push_back(std::move(column));
    }
    for (const auto& [sideName, side] : kShellSides) {
        const std::size_t first = columns.numbers.size();
        for (const auto& [name, quantity] : kShellStresses) {
            columns.numbers.push_back(
                {.name = std::string(name) + " " + std::string(sideName) + stress,
                 .cells = std::vector<double>(cells, kNaN),
                 .nodes = shellNodes(*result, corners, quantity, side, nodeCount)});
        }
        for (const std::size_t e : shells) {
            if (e >= result->shellThickness.size()) {
                continue;
            }
            const std::array<double, 7> values = shellStresses(
                core::surfaceStress(result->shells.centroidOf(static_cast<core::ElementIndex>(e)),
                                    result->shellThickness[e], side));
            for (std::size_t k = 0; k < values.size(); ++k) {
                columns.numbers[first + k].cells[e] = values.at(k);
            }
        }
    }
    columns.localX.assign(3 * cells, 0.0);
    columns.normal.assign(3 * cells, 0.0);
    for (const std::size_t e : shells) {
        if (e >= result->shellFrames.size()) {
            continue;
        }
        const core::ShellFrame& frame = result->shellFrames[e];
        for (std::size_t k = 0; k < 3; ++k) {
            columns.localX[(3 * e) + k] = frame.x(static_cast<Eigen::Index>(k));
            columns.normal[(3 * e) + k] = frame.normal(static_cast<Eigen::Index>(k));
        }
    }
    return columns;
}

// Per node, 3 components; 0 where the vector is shorter than the mesh.
std::vector<double> vectorsOf(std::span<const Eigen::Vector3d> values, int nodeCount)
{
    std::vector<double> out(3 * static_cast<std::size_t>(nodeCount), 0.0);
    const std::size_t count = std::min(values.size(), static_cast<std::size_t>(nodeCount));
    for (std::size_t i = 0; i < count; ++i) {
        out[3 * i] = values[i].x();
        out[3 * i + 1] = values[i].y();
        out[3 * i + 2] = values[i].z();
    }
    return out;
}

// REQ-026-27: the faces of the surface groups, as 2D cells after the elements.
struct SurfaceCells
{
    std::vector<std::vector<core::NodeIndex>> nodes; // 3 or 4, outward
    std::vector<std::int32_t> group;                 // each cell's, after those of the mesh
};

SurfaceCells surfaceCellsOf(const core::Mesh& mesh, std::span<const setup::SurfaceGroup> surfaces)
{
    SurfaceCells cells;
    auto group = static_cast<std::int32_t>(mesh.groups().size());
    for (const setup::SurfaceGroup& surface : surfaces) {
        for (const core::FaceRef& face : surface.faces) {
            auto nodes = core::faceNodes(mesh, face);
            if (nodes.empty()) { // not a face of the mesh
                continue;
            }
            cells.nodes.push_back(std::move(nodes));
            cells.group.push_back(group);
        }
        ++group;
    }
    return cells;
}

// The cells of `surfaces` go after the elements: their number in "group"
// follows those of the mesh, "group_names" of the field data has the names of
// all, and the other arrays have in them what they have in an element without
// a value. Without surfaces, nothing of this is written.
std::string vtuOf(const core::Mesh& mesh, const Fields& fields, setup::UnitSystem units,
                  std::span<const setup::SurfaceGroup> surfaces)
{
    const SurfaceCells surfaceCells = surfaceCellsOf(mesh, surfaces);
    const std::size_t extra = surfaceCells.nodes.size();
    const int nodeCount = mesh.nodeCount();
    const int elementCount = mesh.elementCount();
    const std::string force = " [" + setup::unitLabel(units, setup::quantity::kForce) + "]";
    const std::string moment = " [" + setup::unitLabel(units, setup::quantity::kMoment) + "]";
    const std::string length = " [" + setup::unitLabel(units, setup::quantity::kLength) + "]";
    const std::string stress = " [" + setup::unitLabel(units, setup::quantity::kStress) + "]";
    const std::optional<StressColumns> stressColumns =
        fields.result ? stressColumnsOf(mesh, fields.planes, fields.solids) : std::nullopt;
    std::optional<ShellColumns> shellColumns =
        fields.result ? shellColumnsOf(mesh, fields.shells, units) : std::nullopt;

    std::string xml = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                      "<VTKFile type=\"UnstructuredGrid\" version=\"1.0\" "
                      "byte_order=\"LittleEndian\" header_type=\"UInt64\">\n"
                      "  <UnstructuredGrid>\n";
    if (fields.result || !surfaces.empty()) {
        xml += "    <FieldData>\n";
        if (fields.result) {
            stringArray(xml, "case", std::span(&fields.name, 1));
            fieldNumber(xml, "Int32", "current", fields.current ? 1.0 : 0.0);
            if (fields.factor) {
                fieldNumber(xml, "Float64", "factor", *fields.factor);
            }
            if (fields.frequency) {
                fieldNumber(xml, "Float64", "frequency [Hz]", *fields.frequency);
            }
            if (fields.time) { // the name VTK's readers take the time from
                fieldNumber(xml, "Float64", "TimeValue", *fields.time);
            }
        }
        if (!surfaces.empty()) {
            std::vector<std::string> names;
            for (const core::Group& meshGroup : mesh.groups()) {
                names.push_back(meshGroup.name);
            }
            for (const setup::SurfaceGroup& surface : surfaces) {
                names.push_back(surface.name);
            }
            stringArray(xml, "group_names", names);
        }
        xml += "    </FieldData>\n";
    }
    xml += "    <Piece NumberOfPoints=\"" + std::to_string(nodeCount) + "\" NumberOfCells=\"" +
           std::to_string(static_cast<std::size_t>(elementCount) + extra) + "\">\n";

    // The points' data.
    xml += "      <PointData>\n";
    std::vector<std::int64_t> nodeIds(static_cast<std::size_t>(nodeCount));
    for (int i = 0; i < nodeCount; ++i) {
        nodeIds[static_cast<std::size_t>(i)] = mesh.nodeId(i);
    }
    dataArray<std::int64_t>(xml, "Int64", "node id", 1, nodeIds);
    if (fields.result) {
        dataArray<double>(xml, "Float64", "displacement" + length, 3,
                          vectorsOf(fields.displacements, nodeCount));
        dataArray<double>(xml, "Float64", "rotation [rad]", 3,
                          vectorsOf(fields.rotations, nodeCount));
        if (fields.time) {
            constexpr setup::Quantity kVelocity{.length = 1, .time = -1};
            dataArray<double>(xml, "Float64",
                              "velocity [" + setup::unitLabel(units, kVelocity) + "]", 3,
                              vectorsOf(fields.velocities, nodeCount));
            dataArray<double>(xml, "Float64",
                              "acceleration [" +
                                  setup::unitLabel(units, setup::quantity::kAcceleration) + "]",
                              3, vectorsOf(fields.accelerations, nodeCount));
        }
        dataArray<double>(xml, "Float64", "reaction" + force, 3,
                          vectorsOf(fields.reactions, nodeCount));
        dataArray<double>(xml, "Float64", "reaction moment" + moment, 3,
                          vectorsOf(fields.reactionMoments, nodeCount));
        if (std::ranges::any_of(fields.springForces,
                                [](const Eigen::Vector3d& f) { return !f.isZero(0.0); })) {
            dataArray<double>(xml, "Float64", "spring force" + force, 3,
                              vectorsOf(fields.springForces, nodeCount));
        }
        if (stressColumns) {
            for (std::size_t k = 0; k < stressColumns->names.size(); ++k) {
                dataArray<double>(xml, "Float64",
                                  std::string(stressColumns->names[k]) + stress +
                                      " (nodal average)",
                                  1, stressColumns->nodes[k]);
            }
        }
        if (shellColumns) {
            for (const ShellColumn& column : shellColumns->numbers) {
                dataArray<double>(xml, "Float64", column.name + " (nodal average)", 1,
                                  column.nodes);
            }
        }
    }
    xml += "      </PointData>\n";

    // The cells' data: the first group, the id and the bars' end forces.
    xml += "      <CellData>\n";
    const auto cells = static_cast<std::size_t>(elementCount);
    std::vector<std::int32_t> group(cells, -1);
    const auto groups = mesh.groups();
    for (std::size_t g = 0; g < groups.size(); ++g) {
        for (const core::ElementIndex e : groups[g].elements) {
            auto& first = group[static_cast<std::size_t>(e)];
            if (first < 0) {
                first = static_cast<std::int32_t>(g);
            }
        }
    }
    group.insert(group.end(), surfaceCells.group.begin(), surfaceCells.group.end());
    dataArray<std::int32_t>(xml, "Int32", "group", 1, group);
    std::vector<std::int64_t> elementIds(cells + extra, 0); // 0: not an element
    for (std::size_t e = 0; e < cells; ++e) {
        elementIds[e] = mesh.elementId(static_cast<core::ElementIndex>(e));
    }
    dataArray<std::int64_t>(xml, "Int64", "element id", 1, elementIds);
    if (fields.result) {
        // Per element: N, Vy, Vz, T, My, Mz at the start, then at the end.
        std::vector<std::array<double, 12>> ends(cells, std::array<double, 12>{});
        for (std::size_t e = 0; e < cells; ++e) {
            // The optional read once, so that clang-tidy sees it checked.
            const core::BeamResult* beam = nullptr;
            if (e < fields.beams.size()) {
                const std::optional<core::BeamResult>& slot = fields.beams[e];
                beam = slot.has_value() ? &slot.value() : nullptr;
            }
            if (beam != nullptr) {
                const core::BeamForces& s = beam->start();
                const core::BeamForces& f = beam->end();
                ends[e] = {s.n, s.vy, s.vz, s.t, s.my, s.mz, f.n, f.vy, f.vz, f.t, f.my, f.mz};
            } else if (e < fields.axialForce.size() && std::isfinite(fields.axialForce[e])) {
                ends[e][0] = fields.axialForce[e];
                ends[e][6] = fields.axialForce[e];
            }
        }
        constexpr std::array<std::string_view, 6> kNames{"N", "Vy", "Vz", "T", "My", "Mz"};
        std::vector<double> column(cells + extra, 0.0);
        for (std::size_t k = 0; k < 6; ++k) {
            const std::string& unit = k < 3 ? force : moment;
            for (std::size_t end = 0; end < 2; ++end) {
                for (std::size_t e = 0; e < cells; ++e) {
                    column[e] = ends[e][6 * end + k];
                }
                dataArray<double>(xml, "Float64",
                                  std::string(kNames[k]) + (end == 0 ? " start" : " end") + unit, 1,
                                  column);
            }
        }
        if (stressColumns) {
            for (std::size_t k = 0; k < stressColumns->names.size(); ++k) {
                std::vector<double> values = stressColumns->cells[k];
                values.resize(cells + extra, kNaN);
                dataArray<double>(xml, "Float64", std::string(stressColumns->names[k]) + stress, 1,
                                  values);
            }
        }
        if (shellColumns) {
            for (ShellColumn& shellColumn : shellColumns->numbers) {
                shellColumn.cells.resize(cells + extra, kNaN);
                dataArray<double>(xml, "Float64", shellColumn.name, 1, shellColumn.cells);
            }
            shellColumns->localX.resize(3 * (cells + extra), 0.0);
            shellColumns->normal.resize(3 * (cells + extra), 0.0);
            dataArray<double>(xml, "Float64", "shell local x", 3, shellColumns->localX);
            dataArray<double>(xml, "Float64", "shell normal", 3, shellColumns->normal);
        }
    }
    xml += "      </CellData>\n";

    // The points.
    std::vector<double> xyz(3 * static_cast<std::size_t>(nodeCount));
    for (int i = 0; i < nodeCount; ++i) {
        const Eigen::Vector3d p = mesh.nodeCoordinates(i);
        const auto k = 3 * static_cast<std::size_t>(i);
        xyz[k] = p.x();
        xyz[k + 1] = p.y();
        xyz[k + 2] = p.z();
    }
    xml += "      <Points>\n";
    dataArray<double>(xml, "Float64", "Points", 3, xyz);
    xml += "      </Points>\n";

    // The cells, in the order of the elements; then the surfaces.
    std::vector<std::int64_t> connectivity;
    std::vector<std::int64_t> offsets;
    std::vector<std::uint8_t> types;
    offsets.reserve(cells + extra);
    types.reserve(cells + extra);
    for (const core::ElementBlock& block : mesh.blocks()) {
        const detail::VtkCell cell = detail::vtkCellOf(block.type);
        const auto perElement =
            static_cast<std::size_t>(core::elementTypeInfo(block.type).nodeCount);
        const auto count = static_cast<std::size_t>(block.elementCount());
        connectivity.reserve(connectivity.size() + count * cell.nodes.size());
        for (std::size_t e = 0; e < count; ++e) {
            for (const int node : cell.nodes) {
                connectivity.push_back(
                    block.connectivity[e * perElement + static_cast<std::size_t>(node)]);
            }
            offsets.push_back(static_cast<std::int64_t>(connectivity.size()));
            types.push_back(cell.type);
        }
    }
    for (const std::vector<core::NodeIndex>& nodes : surfaceCells.nodes) {
        connectivity.insert(connectivity.end(), nodes.begin(), nodes.end());
        offsets.push_back(static_cast<std::int64_t>(connectivity.size()));
        types.push_back(detail::vtkCellOf(nodes.size() == 3 ? core::ElementType::Tri3
                                                            : core::ElementType::Quad4)
                            .type);
    }
    xml += "      <Cells>\n";
    dataArray<std::int64_t>(xml, "Int64", "connectivity", 1, connectivity);
    dataArray<std::int64_t>(xml, "Int64", "offsets", 1, offsets);
    dataArray<std::uint8_t>(xml, "UInt8", "types", 1, types);
    xml += "      </Cells>\n"
           "    </Piece>\n"
           "  </UnstructuredGrid>\n"
           "</VTKFile>\n";
    return xml;
}

// --- The files ------------------------------------------------------------------

std::string utf8Of(const std::filesystem::path& path)
{
    const std::u8string text = path.u8string();
    return {reinterpret_cast<const char*>(text.data()), text.size()};
}

// The files written as ".tmp", renamed together at the end.
class Outputs
{
public:
    Outputs() = default;
    Outputs(const Outputs&) = delete;
    Outputs& operator=(const Outputs&) = delete;
    Outputs(Outputs&&) = delete;
    Outputs& operator=(Outputs&&) = delete;
    ~Outputs() { removeTemporaries(); }

    // The error, or "".
    std::string write(const std::filesystem::path& path, const std::string& content)
    {
        std::filesystem::path temporary = path;
        temporary += ".tmp";
        std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
        if (!out) {
            return "cannot create " + utf8Of(temporary.filename()) + ": " +
                   std::generic_category().message(errno);
        }
        m_files.push_back({.path = path, .temporary = temporary});
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
        out.close();
        if (!out) {
            return "cannot write " + utf8Of(temporary.filename());
        }
        return {};
    }

    // The error, or "": the .tmp still there are removed either way.
    std::string commit()
    {
        for (auto& file : m_files) {
            std::error_code error;
            std::filesystem::rename(file.temporary, file.path, error);
            if (error) {
                return "cannot write " + utf8Of(file.path.filename()) + ": " + error.message();
            }
            file.temporary.clear();
        }
        return {};
    }

private:
    void removeTemporaries() noexcept
    {
        for (const auto& file : m_files) {
            if (!file.temporary.empty()) {
                std::error_code ignored;
                std::filesystem::remove(file.temporary, ignored);
            }
        }
    }

    struct File
    {
        std::filesystem::path path;
        std::filesystem::path temporary; // empty once renamed
    };
    std::vector<File> m_files;
};

// The warnings of the cells VTK has not, once per type.
void warnAbout(const core::Mesh& mesh, std::vector<bool>& warned, std::vector<VtuWarning>& warnings)
{
    for (const core::ElementBlock& block : mesh.blocks()) {
        const auto index = static_cast<std::size_t>(block.type);
        const detail::VtkCell cell = detail::vtkCellOf(block.type);
        if (!cell.reduced || warned[index]) {
            continue;
        }
        warned[index] = true;
        const std::string name(core::elementTypeInfo(block.type).name);
        warnings.push_back({.detail = name + ": written as the linear cell of its vertices"});
    }
}

tl::unexpected<ProjectError> cannotWrite(std::string detail)
{
    return tl::unexpected(ProjectError{
        .kind = ProjectError::Kind::CannotWrite, .where = {}, .detail = std::move(detail)});
}

// "ULS, mode 2", with " (out of date)" when it is; a vibration mode with its
// frequency, "ULS, mode 2, 12.3456 Hz".
std::string modeLabel(const std::string& name, std::size_t mode, std::optional<double> frequency,
                      std::string_view outOfDate)
{
    std::string label = name;
    label += ", mode ";
    label += std::to_string(mode);
    if (frequency) {
        std::array<char, 32> text{};
        const auto written = std::snprintf(text.data(), text.size(), "%.6g", *frequency);
        label += ", ";
        label.append(text.data(), static_cast<std::size_t>(written));
        label += " Hz";
    }
    label += outOfDate;
    return label;
}

// The shape of a buckling or vibration mode.
template <class Mode>
Fields fieldsOfMode(const Mode& mode)
{
    Fields fields;
    fields.result = true;
    fields.displacements = mode.displacements;
    fields.rotations = mode.rotations;
    fields.beams = mode.beams;
    return fields;
}

Fields fieldsOfStatic(const core::StaticResult& result)
{
    return {.result = true,
            .displacements = result.displacements,
            .rotations = result.rotations,
            .reactions = result.reactions,
            .reactionMoments = result.reactionMoments,
            .beams = result.beams,
            .axialForce = result.axialForce,
            .factor = std::nullopt,
            .frequency = std::nullopt,
            .current = true,
            .name = {},
            .planes = &result.planes,
            .springForces = result.springForces,
            .solids = &result.solids,
            .shells = &result};
}

// REQ-034-18: "ULS, t = 0.125 s", with " (out of date)" when it is.
std::string instantLabel(const std::string& name, double time, std::string_view outOfDate)
{
    std::array<char, 32> text{};
    const auto written = std::snprintf(text.data(), text.size(), "%.6g", time);
    std::string label = name + ", t = ";
    label.append(text.data(), static_cast<std::size_t>(written));
    label += " s";
    label += outOfDate;
    return label;
}

// `index` with as many digits as the last of `count`.
std::string paddedIndex(std::size_t index, std::size_t count)
{
    const std::string last = std::to_string(count > 0 ? count - 1 : 0);
    std::string text = std::to_string(index);
    text.insert(0, last.size() - text.size(), '0');
    return text;
}

// A .pvd: the files, each with its time and name.
class Collection
{
public:
    // `timestep`: a number, as text.
    void add(std::string_view timestep, const std::filesystem::path& file, std::string_view label)
    {
        m_sets += R"(    <DataSet timestep=")";
        m_sets += timestep;
        m_sets += R"(" part="0" file=")";
        m_sets += escaped(utf8Of(file.filename()));
        m_sets += R"(" name=")";
        m_sets += escaped(label);
        m_sets += "\"/>\n";
    }
    [[nodiscard]] std::string xml() const
    {
        std::string text = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                           "<VTKFile type=\"Collection\" version=\"1.0\" "
                           "byte_order=\"LittleEndian\" header_type=\"UInt64\">\n"
                           "  <Collection>\n";
        text += m_sets;
        text += "  </Collection>\n</VTKFile>\n";
        return text;
    }

private:
    std::string m_sets;
};

} // namespace

tl::expected<std::vector<VtuWarning>, ProjectError> exportVtu(const VtuExport& what,
                                                              const std::filesystem::path& path)
{
    std::vector<VtuWarning> warnings;
    std::vector<bool> warned(static_cast<std::size_t>(core::kElementTypeCount), false);
    std::filesystem::path stem = path;
    stem.replace_extension();
    Outputs outputs;
    // REQ-026-27: those of the mesh, or of each result.
    const auto surfacesOf = [&what](std::size_t k) -> std::span<const setup::SurfaceGroup> {
        if (k < what.surfaces.size()) {
            return what.surfaces[k];
        }
        return {};
    };

    if (what.results.empty()) {
        if (what.mesh == nullptr) {
            return cannotWrite("there is no mesh");
        }
        warnAbout(*what.mesh, warned, warnings);
        std::filesystem::path file = stem;
        file += ".vtu";
        if (auto error =
                outputs.write(file, vtuOf(*what.mesh, Fields{}, what.units, surfacesOf(0)));
            !error.empty()) {
            return cannotWrite(std::move(error));
        }
    } else {
        Collection shared; // <stem>.pvd
        // REQ-034-18: whether <stem>.pvd is still free for a transient result.
        bool sharedFree = std::ranges::all_of(what.results, [](const setup::AnalysisResult* r) {
            return std::holds_alternative<core::TransientResult>(r->data);
        });
        int index = 0;
        const auto put = [&](const core::Mesh& mesh, const Fields& fields,
                             std::span<const setup::SurfaceGroup> surfaces,
                             std::string_view label) -> std::string {
            std::filesystem::path file = stem;
            file += "_" + std::to_string(index) + ".vtu";
            if (auto error = outputs.write(file, vtuOf(mesh, fields, what.units, surfaces));
                !error.empty()) {
                return error;
            }
            shared.add(std::to_string(index), file, label);
            ++index;
            return {};
        };
        // REQ-034-18: a file per instant, in <stem>.pvd or in one of their own.
        const auto putInstants = [&](const core::Mesh& mesh, const core::TransientResult& transient,
                                     std::span<const setup::SurfaceGroup> surfaces, bool current,
                                     const std::string& name,
                                     std::string_view outOfDate) -> std::string {
            std::filesystem::path base = stem;
            base += "_" + std::to_string(index);
            ++index;
            Collection own;
            Collection& collection = sharedFree ? shared : own;
            for (std::size_t i = 0; i < transient.frames.size(); ++i) {
                const core::TransientFrame& frame = transient.frames[i];
                Fields fields = fieldsOfStatic(frame.state);
                fields.current = current;
                fields.name = name;
                fields.time = frame.time;
                fields.velocities = frame.velocities;
                fields.accelerations = frame.accelerations;
                std::filesystem::path file = base;
                file += "_" + paddedIndex(i, transient.frames.size()) + ".vtu";
                if (auto error = outputs.write(file, vtuOf(mesh, fields, what.units, surfaces));
                    !error.empty()) {
                    return error;
                }
                // The shortest number that reads back the same.
                collection.add(detail::writeNumber(frame.time).dump(), file,
                               instantLabel(name, frame.time, outOfDate));
            }
            if (sharedFree) {
                sharedFree = false;
                return {};
            }
            base += ".pvd";
            return outputs.write(base, own.xml());
        };
        for (std::size_t r = 0; r < what.results.size(); ++r) {
            const setup::AnalysisResult& result = *what.results[r];
            if (result.mesh == nullptr) {
                return cannotWrite("a result without its mesh");
            }
            const core::Mesh& mesh = *result.mesh;
            warnAbout(mesh, warned, warnings);
            const bool current = r < what.current.size() && what.current[r];
            const std::string name = r < what.names.size() ? what.names[r] : std::string();
            const std::string outOfDate = current ? "" : " (out of date)";

            std::string error;
            const auto putMode = [&](Fields fields, std::size_t m) {
                fields.current = current;
                fields.name = name;
                error = put(mesh, fields, surfacesOf(r),
                            modeLabel(name, m + 1, fields.frequency, outOfDate));
            };
            if (const auto* buckling = std::get_if<core::BucklingResult>(&result.data)) {
                for (std::size_t m = 0; m < buckling->modes.size() && error.empty(); ++m) {
                    Fields fields = fieldsOfMode(buckling->modes[m]);
                    fields.factor = buckling->modes[m].factor;
                    putMode(std::move(fields), m);
                }
            } else if (const auto* modal = std::get_if<core::ModalResult>(&result.data)) {
                for (std::size_t m = 0; m < modal->modes.size() && error.empty(); ++m) {
                    Fields fields = fieldsOfMode(modal->modes[m]);
                    fields.frequency = modal->modes[m].frequency;
                    putMode(std::move(fields), m);
                }
            } else if (const auto* transient = std::get_if<core::TransientResult>(&result.data)) {
                error = putInstants(mesh, *transient, surfacesOf(r), current, name, outOfDate);
            } else {
                const core::StaticResult& data =
                    std::holds_alternative<core::StaticResult>(result.data)
                        ? std::get<core::StaticResult>(result.data)
                        : std::get<core::SecondOrderResult>(result.data).result;
                Fields fields = fieldsOfStatic(data);
                fields.current = current;
                fields.name = name;
                error = put(mesh, fields, surfacesOf(r), name + outOfDate);
            }
            if (!error.empty()) {
                return cannotWrite(std::move(error));
            }
        }
        std::filesystem::path file = stem;
        file += ".pvd";
        if (auto error = outputs.write(file, shared.xml()); !error.empty()) {
            return cannotWrite(std::move(error));
        }
    }

    if (auto error = outputs.commit(); !error.empty()) {
        return cannotWrite(std::move(error));
    }
    return warnings;
}

} // namespace fem::io
