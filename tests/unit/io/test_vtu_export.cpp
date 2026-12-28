// Feature 014 (T14): the export of the mesh and the results to VTK XML files
// (REQ-014-15, 16, 17; AC-9), read back by a small XML reader of the test.

#include "checked.hpp"
#include "crc32.hpp"
#include "frame_document.hpp"
#include "json_codec.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh_builder.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/io/gmsh_reader.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/editing.hpp>
#include <fem/setup/surface_groups.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

using fem::io::exportVtu;
using fem::io::ProjectError;
using fem::io::VtuExport;
namespace core = fem::core;
namespace detail = fem::io::detail;
namespace setup = fem::setup;
namespace ft = fem::setup::test;

using fem::io::test::checked;

namespace {

// --- A small XML reader -----------------------------------------------------------

// NOLINTNEXTLINE(bugprone-exception-escape): moving the map can only fail to allocate.
struct XmlNode
{
    std::string name;
    std::map<std::string, std::string> attributes;
    std::string text;
    std::vector<XmlNode> children;

    [[nodiscard]] const XmlNode& child(std::string_view tag) const
    {
        const XmlNode* found = nullptr;
        for (const XmlNode& node : children) {
            if (node.name == tag) {
                found = &node;
                break;
            }
        }
        INFO("no <" << tag << "> in <" << name << ">");
        REQUIRE(found != nullptr);
        return *found;
    }
    // The DataArray of that Name among the children.
    [[nodiscard]] const XmlNode& array(std::string_view arrayName) const
    {
        const XmlNode* found = nullptr;
        for (const XmlNode& node : children) {
            if (node.name == "DataArray" && node.attributes.at("Name") == arrayName) {
                found = &node;
                break;
            }
        }
        INFO("no array \"" << arrayName << "\" in <" << name << ">");
        REQUIRE(found != nullptr);
        return *found;
    }
    [[nodiscard]] bool hasArray(std::string_view arrayName) const
    {
        for (const XmlNode& node : children) {
            if (node.name == "DataArray" && node.attributes.at("Name") == arrayName) {
                return true;
            }
        }
        return false;
    }
};

std::string unescaped(std::string_view text)
{
    std::string out;
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] != '&') {
            out += text[i];
            continue;
        }
        const std::size_t end = text.find(';', i);
        REQUIRE(end != std::string_view::npos);
        const std::string_view entity = text.substr(i + 1, end - i - 1);
        if (entity == "amp") {
            out += '&';
        } else if (entity == "lt") {
            out += '<';
        } else if (entity == "gt") {
            out += '>';
        } else if (entity == "quot") {
            out += '"';
        } else {
            FAIL("unknown entity " << entity);
        }
        i = end;
    }
    return out;
}

class XmlReader
{
public:
    explicit XmlReader(std::string_view text)
        : m_text(text)
    {}

    XmlNode document()
    {
        skipSpace();
        if (m_text.substr(m_at).starts_with("<?xml")) {
            m_at = m_text.find("?>", m_at);
            REQUIRE(m_at != std::string_view::npos);
            m_at += 2;
        }
        skipSpace();
        XmlNode root = element();
        skipSpace();
        CHECK(m_at == m_text.size());
        return root;
    }

private:
    void skipSpace()
    {
        while (m_at < m_text.size() &&
               std::string_view(" \t\r\n").find(m_text[m_at]) != std::string_view::npos) {
            ++m_at;
        }
    }
    std::string_view nameHere()
    {
        const std::size_t start = m_at;
        while (m_at < m_text.size() &&
               std::string_view(" \t\r\n/>=").find(m_text[m_at]) == std::string_view::npos) {
            ++m_at;
        }
        return m_text.substr(start, m_at - start);
    }
    XmlNode element()
    {
        REQUIRE(m_text.at(m_at) == '<');
        ++m_at;
        XmlNode node;
        node.name = nameHere();
        for (;;) {
            skipSpace();
            if (m_text.substr(m_at).starts_with("/>")) {
                m_at += 2;
                return node;
            }
            if (m_text.at(m_at) == '>') {
                ++m_at;
                break;
            }
            const std::string key(nameHere());
            REQUIRE(m_text.at(m_at) == '=');
            REQUIRE(m_text.at(m_at + 1) == '"');
            const std::size_t end = m_text.find('"', m_at + 2);
            REQUIRE(end != std::string_view::npos);
            node.attributes[key] = unescaped(m_text.substr(m_at + 2, end - m_at - 2));
            m_at = end + 1;
        }
        for (;;) {
            const std::size_t open = m_text.find('<', m_at);
            REQUIRE(open != std::string_view::npos);
            node.text += unescaped(m_text.substr(m_at, open - m_at));
            m_at = open;
            if (m_text.substr(m_at).starts_with("</")) {
                m_at += 2;
                CHECK(nameHere() == node.name);
                REQUIRE(m_text.at(m_at) == '>');
                ++m_at;
                return node;
            }
            node.children.push_back(element());
        }
    }

    std::string_view m_text;
    std::size_t m_at = 0;
};

XmlNode readXml(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in);
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    return XmlReader(text).document();
}

std::string trimmed(const std::string& text)
{
    const std::size_t first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
}

// A binary DataArray: the base64 of a UInt64 byte count, then the values.
template <typename T>
std::vector<T> valuesOf(const XmlNode& array)
{
    REQUIRE(array.attributes.at("format") == "binary");
    const auto decoded = detail::decodeBase64(trimmed(array.text));
    if (!decoded) {
        FAIL("not base64");
        return {};
    }
    const std::vector<std::uint8_t>& bytes = *decoded;
    REQUIRE(bytes.size() >= 8);
    std::uint64_t size = 0;
    std::memcpy(&size, bytes.data(), 8);
    REQUIRE(size == bytes.size() - 8);
    REQUIRE(size % sizeof(T) == 0);
    std::vector<T> values(size / sizeof(T));
    if (!values.empty()) {
        std::memcpy(values.data(), bytes.data() + 8, size);
    }
    return values;
}

// The string of the field data: character codes ending in 0.
std::string stringOf(const XmlNode& array)
{
    REQUIRE(array.attributes.at("type") == "String");
    std::string out;
    std::size_t at = 0;
    const std::string text = trimmed(array.text);
    for (;;) {
        const std::size_t end = text.find(' ', at);
        const int code = std::stoi(text.substr(at, end - at));
        if (code == 0) {
            CHECK(end == std::string::npos);
            return out;
        }
        out += static_cast<char>(code);
        REQUIRE(end != std::string::npos);
        at = end + 1;
    }
}

// --- The VTK cells, by VTK's own documentation ------------------------------------

// The parametric coordinates of the vertices of VTK's linear cells
// (vtkTetra::GetParametricCoords and so on).
std::vector<std::array<double, 3>> vtkVertices(std::uint8_t linear)
{
    switch (linear) {
    case 1:
        return {{0, 0, 0}};
    case 3:
        return {{0, 0, 0}, {1, 0, 0}};
    case 5:
        return {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    case 9:
        return {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
    case 10:
        return {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    case 12:
        return {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    case 13:
        return {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {0, 1, 1}};
    case 14:
        return {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0.5, 0.5, 1}};
    default:
        throw std::logic_error("not a linear VTK cell: " + std::to_string(int{linear}));
    }
}

struct VtkLayout
{
    std::uint8_t linear = 0;
    // Each node past the vertices: the vertices it is the centre of.
    std::vector<std::vector<int>> derived;
};

VtkLayout vtkLayout(std::uint8_t type)
{
    const std::vector<std::vector<int>> hexEdges{{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                                                 {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    const std::vector<std::vector<int>> wedgeEdges{{0, 1}, {1, 2}, {2, 0}, {3, 4}, {4, 5},
                                                   {5, 3}, {0, 3}, {1, 4}, {2, 5}};
    switch (type) {
    case 1:
    case 3:
    case 5:
    case 9:
    case 10:
    case 12:
    case 13:
    case 14:
        return {.linear = type, .derived = {}};
    case 21:
        return {.linear = 3, .derived = {{0, 1}}};
    case 22:
        return {.linear = 5, .derived = {{0, 1}, {1, 2}, {2, 0}}};
    case 23:
        return {.linear = 9, .derived = {{0, 1}, {1, 2}, {2, 3}, {3, 0}}};
    case 28:
        return {.linear = 9, .derived = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {0, 1, 2, 3}}};
    case 24:
        return {.linear = 10, .derived = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}}};
    case 25:
        return {.linear = 12, .derived = hexEdges};
    case 29: {
        auto derived = hexEdges;
        // The faces x-, x+, y-, y+, z-, z+, then the centre.
        for (const std::vector<int>& face :
             std::vector<std::vector<int>>{{0, 4, 7, 3},
                                           {1, 2, 6, 5},
                                           {0, 1, 5, 4},
                                           {3, 2, 6, 7},
                                           {0, 1, 2, 3},
                                           {4, 7, 6, 5},
                                           {0, 1, 2, 3, 4, 5, 6, 7}}) {
            derived.push_back(face);
        }
        return {.linear = 12, .derived = derived};
    }
    case 26:
        return {.linear = 13, .derived = wedgeEdges};
    case 32: {
        auto derived = wedgeEdges;
        derived.push_back({0, 1, 4, 3});
        derived.push_back({1, 2, 5, 4});
        derived.push_back({2, 0, 3, 5});
        return {.linear = 13, .derived = derived};
    }
    case 27:
        return {.linear = 14,
                .derived = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {0, 4}, {1, 4}, {2, 4}, {3, 4}}};
    case 74: // the Lagrange pyramid of order 2: then the centre of the base
        return {.linear = 14,
                .derived = {
                    {0, 1}, {1, 2}, {2, 3}, {3, 0}, {0, 4}, {1, 4}, {2, 4}, {3, 4}, {0, 1, 2, 3}}};
    default:
        throw std::logic_error("unexpected VTK cell " + std::to_string(int{type}));
    }
}

// Gmsh's reference element to VTK's parametric one, for the vertices.
std::array<double, 3> toVtk(core::ElementFamily family, const std::array<double, 3>& g)
{
    const auto half = [](double x) { return (x + 1.0) / 2.0; };
    switch (family) {
    case core::ElementFamily::Line:
        return {half(g[0]), 0, 0};
    case core::ElementFamily::Quadrilateral:
        return {half(g[0]), half(g[1]), 0};
    case core::ElementFamily::Hexahedron:
        return {half(g[0]), half(g[1]), half(g[2])};
    case core::ElementFamily::Wedge:
        return {g[0], g[1], half(g[2])};
    case core::ElementFamily::Pyramid:
        return {half(g[0]), half(g[1]), g[2]};
    default:
        return g;
    }
}

// --- Files ------------------------------------------------------------------------

class ScratchFolder
{
public:
    ScratchFolder()
        : m_path(std::filesystem::temp_directory_path() /
                 ("femapp_vtu_" +
                  std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())))
    {
        std::filesystem::create_directories(m_path);
    }
    ScratchFolder(const ScratchFolder&) = delete;
    ScratchFolder& operator=(const ScratchFolder&) = delete;
    ScratchFolder(ScratchFolder&&) = delete;
    ScratchFolder& operator=(ScratchFolder&&) = delete;
    ~ScratchFolder()
    {
        std::error_code ignored;
        std::filesystem::remove_all(m_path, ignored);
    }
    [[nodiscard]] const std::filesystem::path& path() const { return m_path; }
    [[nodiscard]] std::vector<std::string> files() const
    {
        std::vector<std::string> names;
        for (const auto& entry : std::filesystem::directory_iterator(m_path)) {
            names.push_back(entry.path().filename().string());
        }
        std::ranges::sort(names);
        return names;
    }

private:
    std::filesystem::path m_path;
};

// The 2 x 2 frame of 010 with a current linear result of the load case, a
// second-order one of a combination and an out-of-date buckling of 3 modes.
struct FrameResults
{
    std::vector<setup::AnalysisResult> results;
    setup::UnitSystem units{};
};

FrameResults frameResults()
{
    FrameResults out;
    ft::Frame frame;
    ft::drawFrame(frame);
    ft::Setup prepared;
    ft::prepare(prepared, frame);
    setup::Document& d = prepared.document;
    const setup::MeshContext mesh = ft::meshOf(frame.drawing);
    out.units = d.units();

    const setup::CaseOutcome linear = setup::runCase(d, frame.drawing, mesh, prepared.loadCase, {});
    REQUIRE(linear.result.has_value());
    const setup::ItemId sls = ft::added(
        d, setup::addItem(d, setup::Combination{
                                 .id = {}, .name = "SLS", .terms = {{prepared.loadCase, 1.0}}}));
    d.apply(setup::changeAnalysis(d, {.type = setup::AnalysisType::SecondOrder,
                                      .tolerance = 1e-8,
                                      .maxIterations = 50,
                                      .modes = 1}));
    const setup::CaseOutcome second = setup::runCase(d, frame.drawing, mesh, sls, {});
    REQUIRE(second.result.has_value());
    const setup::ItemId uls = ft::added(
        d, setup::addItem(d, setup::Combination{
                                 .id = {}, .name = "ULS", .terms = {{prepared.loadCase, 1.5}}}));
    d.apply(setup::changeAnalysis(d, {.type = setup::AnalysisType::Buckling,
                                      .tolerance = 1e-8,
                                      .maxIterations = 50,
                                      .modes = 3}));
    const setup::CaseOutcome buckling = setup::runCase(d, frame.drawing, mesh, uls, {});
    REQUIRE((buckling.result &&
             std::get<core::BucklingResult>(buckling.result->data).modes.size() == 3));

    out.results = {checked(linear.result), checked(second.result), checked(buckling.result)};
    return out;
}

VtuExport exportOf(const FrameResults& frame)
{
    VtuExport what;
    for (const setup::AnalysisResult& result : frame.results) {
        what.results.push_back(&result);
    }
    what.current = std::vector<bool>(3, true);
    what.current[2] = false;
    what.names = {"Wind & dead", "SLS", "ULS"};
    what.units = frame.units;
    return what;
}

} // namespace

TEST_CASE("each Gmsh type becomes the VTK cell of the same nodes", "[io][vtu]")
{
    for (const core::ElementType type : core::allElementTypes()) {
        const core::ElementTypeInfo& info = core::elementTypeInfo(type);
        INFO(info.name);
        const detail::VtkCell cell = detail::vtkCellOf(type);
        const VtkLayout layout = vtkLayout(cell.type);
        const auto vertices = vtkVertices(layout.linear);
        REQUIRE(cell.nodes.size() == vertices.size() + layout.derived.size());
        // Orders above 2 are written reduced.
        CHECK(cell.reduced == (info.order > 2));
        if (info.order <= 2) {
            CHECK(static_cast<int>(cell.nodes.size()) == info.nodeCount);
        }

        // Each VTK node at its place in VTK's cell, from Gmsh's reference
        // coordinates.
        const auto gmsh = core::referenceNodeCoordinates(type);
        const auto at = [&](std::size_t k) {
            const int node = cell.nodes[k];
            REQUIRE(node >= 0);
            REQUIRE(node < info.nodeCount);
            return toVtk(info.family, gmsh[static_cast<std::size_t>(node)]);
        };
        for (std::size_t k = 0; k < vertices.size(); ++k) {
            INFO("vertex " << k);
            const auto p = at(k);
            for (std::size_t c = 0; c < 3; ++c) {
                CHECK(std::abs(p[c] - vertices[k][c]) < 1e-12);
            }
        }
        for (std::size_t k = 0; k < layout.derived.size(); ++k) {
            INFO("node " << vertices.size() + k);
            std::array<double, 3> centre{};
            for (const int v : layout.derived[k]) {
                for (std::size_t c = 0; c < 3; ++c) {
                    centre[c] += vertices[static_cast<std::size_t>(v)][c] /
                                 static_cast<double>(layout.derived[k].size());
                }
            }
            const auto p = at(vertices.size() + k);
            for (std::size_t c = 0; c < 3; ++c) {
                CHECK(std::abs(p[c] - centre[c]) < 1e-12);
            }
        }
    }
}

TEST_CASE("the types the design names map to its VTK cells", "[io][vtu]")
{
    using T = core::ElementType;
    const std::vector<std::pair<T, int>> table{
        {T::Point1, 1},    {T::Line2, 3},      {T::Line3, 21},    {T::Tri3, 5},
        {T::Tri6, 22},     {T::Quad4, 9},      {T::Quad8, 23},    {T::Quad9, 28},
        {T::Tet4, 10},     {T::Tet10, 24},     {T::Hex8, 12},     {T::Hex20, 25},
        {T::Hex27, 29},    {T::Wedge6, 13},    {T::Wedge15, 26},  {T::Wedge18, 32},
        {T::Pyramid5, 14}, {T::Pyramid13, 27}, {T::Pyramid14, 74}};
    for (const auto& [type, vtk] : table) {
        INFO(core::elementTypeInfo(type).name);
        CHECK(int{detail::vtkCellOf(type).type} == vtk);
    }
    // Tet10: only its nodes 8 and 9 swap.
    CHECK(detail::vtkCellOf(T::Tet10).nodes == std::vector<int>{0, 1, 2, 3, 4, 5, 6, 7, 9, 8});
}

TEST_CASE("the mesh of every type alone gives one file of the VTK cells", "[io][vtu]")
{
    const auto read =
        fem::io::readGmsh(std::filesystem::path(FEMAPP_TEST_DATA_DIR) / "gmsh" / "all_types.msh");
    REQUIRE(read.has_value());
    const core::Mesh& mesh = read->mesh;
    const ScratchFolder folder;
    const auto written = exportVtu({.mesh = &mesh,
                                    .results = {},
                                    .current = {},
                                    .names = {},
                                    .units = setup::UnitSystem::KilonewtonMetre},
                                   folder.path() / "all.vtu");
    REQUIRE(written.has_value());
    CHECK(folder.files() == std::vector<std::string>{"all.vtu"});

    // A warning per type written reduced, once.
    std::size_t reduced = 0;
    for (const core::ElementBlock& block : mesh.blocks()) {
        reduced += detail::vtkCellOf(block.type).reduced ? 1 : 0;
    }
    CHECK(written->size() == reduced);
    CHECK(reduced > 0);

    const XmlNode root = readXml(folder.path() / "all.vtu");
    CHECK(root.name == "VTKFile");
    CHECK(root.attributes.at("type") == "UnstructuredGrid");
    CHECK(root.attributes.at("header_type") == "UInt64");
    CHECK(root.attributes.at("byte_order") == "LittleEndian");
    const XmlNode& piece = root.child("UnstructuredGrid").child("Piece");
    CHECK(piece.attributes.at("NumberOfPoints") == std::to_string(mesh.nodeCount()));
    CHECK(piece.attributes.at("NumberOfCells") == std::to_string(mesh.elementCount()));
    CHECK_FALSE(piece.child("PointData").hasArray("displacement [m]"));

    // The points, the cells and the ids as the mesh has them.
    const auto xyz = valuesOf<double>(piece.child("Points").array("Points"));
    REQUIRE(xyz.size() == 3 * static_cast<std::size_t>(mesh.nodeCount()));
    for (int i = 0; i < mesh.nodeCount(); ++i) {
        const auto k = 3 * static_cast<std::size_t>(i);
        CHECK(xyz[k] == mesh.nodeCoordinates(i).x());
        CHECK(xyz[k + 2] == mesh.nodeCoordinates(i).z());
    }
    const XmlNode& cells = piece.child("Cells");
    const auto connectivity = valuesOf<std::int64_t>(cells.array("connectivity"));
    const auto offsets = valuesOf<std::int64_t>(cells.array("offsets"));
    const auto types = valuesOf<std::uint8_t>(cells.array("types"));
    const auto ids = valuesOf<std::int64_t>(piece.child("CellData").array("element id"));
    REQUIRE(types.size() == static_cast<std::size_t>(mesh.elementCount()));
    REQUIRE(offsets.size() == types.size());
    REQUIRE(ids.size() == types.size());
    std::size_t start = 0;
    for (int e = 0; e < mesh.elementCount(); ++e) {
        const auto k = static_cast<std::size_t>(e);
        const detail::VtkCell cell = detail::vtkCellOf(mesh.elementType(e));
        INFO(core::elementTypeInfo(mesh.elementType(e)).name);
        CHECK(types[k] == cell.type);
        CHECK(ids[k] == mesh.elementId(e));
        REQUIRE(static_cast<std::size_t>(offsets[k]) == start + cell.nodes.size());
        const auto nodes = mesh.elementNodes(e);
        for (std::size_t j = 0; j < cell.nodes.size(); ++j) {
            CHECK(connectivity[start + j] == nodes[static_cast<std::size_t>(cell.nodes[j])]);
        }
        start = static_cast<std::size_t>(offsets[k]);
    }
    CHECK(start == connectivity.size());
}

TEST_CASE("the frame with two results and a buckling of 3 modes gives 5 files and a pvd",
          "[io][vtu]")
{
    const FrameResults frame = frameResults();
    const ScratchFolder folder;
    const auto written = exportVtu(exportOf(frame), folder.path() / "frame.vtu");
    REQUIRE(written.has_value());
    CHECK(written->empty());
    CHECK(folder.files() == std::vector<std::string>{"frame.pvd", "frame_0.vtu", "frame_1.vtu",
                                                     "frame_2.vtu", "frame_3.vtu", "frame_4.vtu"});

    // The pvd, in order, with the names.
    const XmlNode pvd = readXml(folder.path() / "frame.pvd");
    CHECK(pvd.attributes.at("type") == "Collection");
    const auto& sets = pvd.child("Collection").children;
    REQUIRE(sets.size() == 5);
    const std::array<const char*, 5> names{"Wind & dead", "SLS", "ULS, mode 1 (out of date)",
                                           "ULS, mode 2 (out of date)",
                                           "ULS, mode 3 (out of date)"};
    for (std::size_t k = 0; k < 5; ++k) {
        CHECK(sets[k].name == "DataSet");
        CHECK(sets[k].attributes.at("timestep") == std::to_string(k));
        CHECK(sets[k].attributes.at("part") == "0");
        CHECK(sets[k].attributes.at("file") == "frame_" + std::to_string(k) + ".vtu");
        CHECK(sets[k].attributes.at("name") == names[k]);
    }

    // Each file's values are the core's, bit for bit.
    const auto& buckling = std::get<core::BucklingResult>(frame.results[2].data);
    for (std::size_t k = 0; k < 5; ++k) {
        INFO("frame_" << k);
        const XmlNode root = readXml(folder.path() / ("frame_" + std::to_string(k) + ".vtu"));
        const XmlNode& grid = root.child("UnstructuredGrid");
        const XmlNode& field = grid.child("FieldData");
        const XmlNode& piece = grid.child("Piece");
        const XmlNode& points = piece.child("PointData");
        const XmlNode& cells = piece.child("CellData");
        const core::Mesh& mesh = *frame.results[std::min<std::size_t>(k, 2)].mesh;

        const std::size_t r = std::min<std::size_t>(k, 2);
        CHECK(stringOf(field.array("case")) == (r == 0 ? "Wind & dead" : r == 1 ? "SLS" : "ULS"));
        CHECK(trimmed(field.array("current").text) == (r < 2 ? "1" : "0"));

        // The units of the document in the names (kN and m).
        const auto displacement = valuesOf<double>(points.array("displacement [m]"));
        const auto rotation = valuesOf<double>(points.array("rotation [rad]"));
        const auto reaction = valuesOf<double>(points.array("reaction [kN]"));
        const auto moment = valuesOf<double>(points.array("reaction moment [kN·m]"));
        const auto nStart = valuesOf<double>(cells.array("N start [kN]"));
        const auto mzEnd = valuesOf<double>(cells.array("Mz end [kN·m]"));
        CHECK(cells.hasArray("Vy start [kN]"));
        CHECK(cells.hasArray("T end [kN·m]"));
        CHECK(valuesOf<std::int32_t>(cells.array("group")).size() ==
              static_cast<std::size_t>(mesh.elementCount()));
        CHECK(valuesOf<std::int64_t>(points.array("node id")).size() ==
              static_cast<std::size_t>(mesh.nodeCount()));

        const std::vector<Eigen::Vector3d>* u = nullptr;
        const std::vector<Eigen::Vector3d>* theta = nullptr;
        const std::vector<std::optional<core::BeamResult>>* beams = nullptr;
        if (k < 2) {
            const core::StaticResult& result =
                k == 0 ? std::get<core::StaticResult>(frame.results[0].data)
                       : std::get<core::SecondOrderResult>(frame.results[1].data).result;
            u = &result.displacements;
            theta = &result.rotations;
            beams = &result.beams;
            CHECK_FALSE(field.hasArray("factor"));
            for (std::size_t i = 0; i < result.reactions.size(); ++i) {
                CHECK(reaction[3 * i + 1] == result.reactions[i].y());
                CHECK(moment[3 * i + 2] == result.reactionMoments[i].z());
            }
        } else {
            const core::BucklingMode& mode = buckling.modes[k - 2];
            u = &mode.displacements;
            theta = &mode.rotations;
            beams = &mode.beams;
            CHECK(std::stod(trimmed(field.array("factor").text)) == mode.factor);
            for (const double value : reaction) {
                CHECK(value == 0.0);
            }
        }
        REQUIRE(displacement.size() == 3 * u->size());
        for (std::size_t i = 0; i < u->size(); ++i) {
            CHECK(displacement[3 * i] == (*u)[i].x());
            CHECK(displacement[3 * i + 1] == (*u)[i].y());
            CHECK(rotation[3 * i + 2] == (*theta)[i].z());
        }
        std::size_t bars = 0;
        for (std::size_t e = 0; e < beams->size(); ++e) {
            if (const std::optional<core::BeamResult>& beam = (*beams)[e]) {
                ++bars;
                CHECK(nStart[e] == beam->start().n);
                CHECK(mzEnd[e] == beam->end().mz);
            } else {
                CHECK(nStart[e] == 0.0);
            }
        }
        CHECK(bars > 0);
    }
}

TEST_CASE("a failed export leaves no file of the chosen names", "[io][vtu]")
{
    const FrameResults frame = frameResults();
    const ScratchFolder folder;
    // The third file's .tmp cannot be made: a folder has its name.
    std::filesystem::create_directory(folder.path() / "frame_2.vtu.tmp");
    const auto written = exportVtu(exportOf(frame), folder.path() / "frame.vtu");
    REQUIRE_FALSE(written.has_value());
    CHECK(written.error().kind == ProjectError::Kind::CannotWrite);
    CHECK_FALSE(written.error().detail.empty());
    CHECK(folder.files() == std::vector<std::string>{"frame_2.vtu.tmp"});
}

// --- Feature 026, T14 (REQ-026-27): the surface groups ------------------------------

namespace {

constexpr core::ElementIndex kSurfacedTet = 1;
constexpr core::ElementIndex kSurfacedHex = 2;

// By index: a bar from the origin to the apex, a Tet4 on the top of a unit
// Hex8, and the Hex8; the group "body" has the two solids.
std::shared_ptr<const core::Mesh> surfacedMesh()
{
    core::MeshBuilder builder;
    const std::array<Eigen::Vector3d, 9> points{
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(1, 1, 0),
        Eigen::Vector3d(0, 1, 0), Eigen::Vector3d(0, 0, 1), Eigen::Vector3d(1, 0, 1),
        Eigen::Vector3d(1, 1, 1), Eigen::Vector3d(0, 1, 1), Eigen::Vector3d(0.5, 0.5, 2)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        REQUIRE(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)).has_value());
    }
    const std::array<core::ExternalId, 2> line{1, 9};
    const std::array<core::ExternalId, 4> tet{5, 6, 7, 9};
    const std::array<core::ExternalId, 8> hex{1, 2, 3, 4, 5, 6, 7, 8};
    REQUIRE(builder.addElement(core::ElementType::Line2, 11, line).has_value());
    REQUIRE(builder.addElement(core::ElementType::Tet4, 12, tet).has_value());
    REQUIRE(builder.addElement(core::ElementType::Hex8, 13, hex).has_value());
    REQUIRE(builder
                .addGroup("body", 3,
                          {{.type = core::ElementType::Tet4, .local = 0},
                           {.type = core::ElementType::Hex8, .local = 0}})
                .has_value());
    auto built = builder.build();
    REQUIRE(built.has_value());
    auto mesh = std::make_shared<const core::Mesh>(std::move(*built));
    REQUIRE(mesh->elementType(kSurfacedTet) == core::ElementType::Tet4);
    REQUIRE(mesh->elementType(kSurfacedHex) == core::ElementType::Hex8);
    return mesh;
}

setup::AnalysisResult surfacedResult(const std::shared_ptr<const core::Mesh>& mesh)
{
    setup::AnalysisResult result;
    result.mesh = mesh;
    core::StaticResult data;
    data.mesh = mesh;
    data.displacements.assign(9, Eigen::Vector3d(0.25, 0.5, -1));
    data.axialForce = {8.0};
    data.solids.appendElement(0);
    data.solids.appendElement(0);
    data.solids.appendElement(8);
    data.solids.centroidStress[2].xx = 4.0;
    result.data = data;
    return result;
}

std::string bytesOf(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    REQUIRE(in);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

std::uint32_t crcOf(const std::filesystem::path& path)
{
    const std::string bytes = bytesOf(path);
    return detail::crc32({reinterpret_cast<const std::uint8_t*>(bytes.data()), bytes.size()});
}

// The names of a string array: character codes, each name ending in 0.
std::vector<std::string> namesOf(const XmlNode& array)
{
    REQUIRE(array.attributes.at("type") == "String");
    std::vector<std::string> names;
    std::string name;
    std::istringstream codes(array.text);
    for (int code = 0; codes >> code;) {
        if (code == 0) {
            names.push_back(name);
            name.clear();
        } else {
            name += static_cast<char>(code);
        }
    }
    CHECK(name.empty());
    CHECK(array.attributes.at("NumberOfTuples") == std::to_string(names.size()));
    return names;
}

// The base of the hexahedron; its face x = 1 and a side of the tetrahedron.
std::vector<setup::SurfaceGroup> surfaceGroups()
{
    return {
        {.name = "entity 7 face 1", .faces = {{.element = kSurfacedHex, .face = 0}}},
        {.name = "entity 7 face 3",
         .faces = {{.element = kSurfacedHex, .face = 3}, {.element = kSurfacedTet, .face = 1}}}};
}

} // namespace

TEST_CASE("without surface groups the .vtu is byte for byte as before them", "[io][vtu]")
{
    const ScratchFolder folder;
    const auto mesh = surfacedMesh();
    VtuExport what;
    what.mesh = mesh.get();
    REQUIRE(exportVtu(what, folder.path() / "mesh.vtu").has_value());
    // The CRC32 of the files the exporter of feature 025 wrote.
    CHECK(crcOf(folder.path() / "mesh.vtu") == 0x6675f947U);
    what.surfaces = {{}};
    REQUIRE(exportVtu(what, folder.path() / "none.vtu").has_value());
    CHECK(bytesOf(folder.path() / "none.vtu") == bytesOf(folder.path() / "mesh.vtu"));

    const setup::AnalysisResult result = surfacedResult(mesh);
    VtuExport results;
    results.results = {&result};
    results.current = {true};
    results.names = {"G"};
    REQUIRE(exportVtu(results, folder.path() / "result.vtu").has_value());
    CHECK(crcOf(folder.path() / "result_0.vtu") == 0xf2f90ff0U);
    results.surfaces = {{}};
    REQUIRE(exportVtu(results, folder.path() / "empty.vtu").has_value());
    CHECK(bytesOf(folder.path() / "empty_0.vtu") == bytesOf(folder.path() / "result_0.vtu"));
}

TEST_CASE("the surface groups are 2D cells after the elements", "[io][vtu]")
{
    const ScratchFolder folder;
    const auto mesh = surfacedMesh();
    const bool withResult = GENERATE(false, true);
    INFO("with a result: " << withResult);
    const setup::AnalysisResult result = surfacedResult(mesh);
    VtuExport what;
    if (withResult) {
        what.results = {&result, &result};
        what.current = {true, true};
        what.names = {"G", "Q"};
        what.surfaces = {{}, surfaceGroups()}; // each result has its own
    } else {
        what.mesh = mesh.get();
        what.surfaces = {surfaceGroups()};
    }
    const auto written = exportVtu(what, folder.path() / "s.vtu");
    REQUIRE(written.has_value());
    CHECK(written->empty());
    const XmlNode root = readXml(folder.path() / (withResult ? "s_1.vtu" : "s.vtu"));
    const XmlNode& grid = root.child("UnstructuredGrid");
    const XmlNode& piece = grid.child("Piece");

    // The bar, the tetrahedron and the hexahedron; two quadrilaterals and a
    // triangle; the same nodes.
    CHECK(piece.attributes.at("NumberOfPoints") == "9");
    CHECK(piece.attributes.at("NumberOfCells") == "6");
    CHECK(valuesOf<double>(piece.child("Points").array("Points")).size() == 27);
    const XmlNode& cells = piece.child("Cells");
    CHECK(valuesOf<std::uint8_t>(cells.array("types")) ==
          std::vector<std::uint8_t>{3, 10, 12, 9, 9, 5});
    CHECK(valuesOf<std::int64_t>(cells.array("offsets")) ==
          std::vector<std::int64_t>{2, 6, 14, 18, 22, 25});
    const auto connectivity = valuesOf<std::int64_t>(cells.array("connectivity"));
    REQUIRE(connectivity.size() == 25);
    // By hand, counterclockwise seen from outside.
    CHECK(std::vector<std::int64_t>(connectivity.begin() + 14, connectivity.end()) ==
          std::vector<std::int64_t>{0, 3, 2, 1, 1, 2, 6, 5, 4, 5, 8});
    const auto normal = [&](std::size_t start) -> Eigen::Vector3d {
        const auto at = [&](std::size_t k) -> Eigen::Vector3d {
            return mesh->nodeCoordinates(static_cast<core::NodeIndex>(connectivity.at(start + k)));
        };
        return (at(1) - at(0)).cross(at(2) - at(0));
    };
    CHECK(normal(14) == Eigen::Vector3d(0, 0, -1));
    CHECK(normal(18) == Eigen::Vector3d(1, 0, 0));
    CHECK(normal(22) == Eigen::Vector3d(0, -1, 0.5));

    const XmlNode& data = piece.child("CellData");
    // The bar is in no group; "body" is 0 and the surfaces follow.
    CHECK(valuesOf<std::int32_t>(data.array("group")) ==
          std::vector<std::int32_t>{-1, 0, 0, 1, 2, 2});
    CHECK(valuesOf<std::int64_t>(data.array("element id")) ==
          std::vector<std::int64_t>{11, 12, 13, 0, 0, 0});
    CHECK(namesOf(grid.child("FieldData").array("group_names")) ==
          std::vector<std::string>{"body", "entity 7 face 1", "entity 7 face 3"});
    // Every array has a value for each cell: the group, the id, the 12 end
    // forces and the 7 stresses.
    CHECK(data.children.size() == (withResult ? 21U : 2U));
    for (const XmlNode& array : data.children) {
        INFO(array.attributes.at("Name"));
        const std::size_t size = array.attributes.at("type") == "Int32"
                                     ? valuesOf<std::int32_t>(array).size()
                                     : valuesOf<std::int64_t>(array).size();
        CHECK(size == 6);
    }
    if (withResult) {
        CHECK(stringOf(grid.child("FieldData").array("case")) == "Q");
        CHECK(valuesOf<double>(data.array("N start [N]")) == std::vector<double>{8, 0, 0, 0, 0, 0});
        // NaN, as the elements without stresses.
        const auto stress = valuesOf<double>(data.array("stress xx [N/m²]"));
        REQUIRE(stress.size() == 6);
        CHECK(std::isnan(stress[0]));
        CHECK(stress[2] == 4.0);
        for (std::size_t c = 3; c < 6; ++c) {
            CHECK(std::isnan(stress[c]));
        }
        // The other result has no surfaces.
        const XmlNode other = readXml(folder.path() / "s_0.vtu");
        const XmlNode& otherGrid = other.child("UnstructuredGrid");
        CHECK(otherGrid.child("Piece").attributes.at("NumberOfCells") == "3");
        CHECK_FALSE(otherGrid.child("FieldData").hasArray("group_names"));
    }
}

// REQ-027-30 (design §5.11): the group "entity <id>" of a surface, of
// dimension 2 with its Tri3 and Quad4 elements, goes to the .vtu as any group.
TEST_CASE("REQ-027-30: the group of a surface goes to the .vtu", "[io][vtu][surface]")
{
    const ScratchFolder folder;
    core::MeshBuilder builder;
    const std::array<Eigen::Vector3d, 5> points{
        Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(1, 1, 0.5),
        Eigen::Vector3d(0, 1, 0.5), Eigen::Vector3d(-1, 0, 0)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        REQUIRE(builder.addNode(static_cast<core::ExternalId>(i + 1), points.at(i)).has_value());
    }
    const std::array<core::ExternalId, 2> line{1, 5};
    const std::array<core::ExternalId, 4> quad{1, 2, 3, 4};
    const std::array<core::ExternalId, 3> tri{1, 4, 5};
    REQUIRE(builder.addElement(core::ElementType::Line2, 1, line).has_value());
    REQUIRE(builder.addElement(core::ElementType::Quad4, 2, quad).has_value());
    REQUIRE(builder.addElement(core::ElementType::Tri3, 3, tri).has_value());
    REQUIRE(builder
                .addGroup("entity 7", 2,
                          {{.type = core::ElementType::Quad4, .local = 0},
                           {.type = core::ElementType::Tri3, .local = 0}})
                .has_value());
    auto built = builder.build();
    REQUIRE(built.has_value());
    const core::Mesh mesh = std::move(*built);
    VtuExport what;
    what.mesh = &mesh;
    REQUIRE(exportVtu(what, folder.path() / "surface.vtu").has_value());

    const XmlNode root = readXml(folder.path() / "surface.vtu");
    const XmlNode& grid = root.child("UnstructuredGrid");
    const XmlNode& piece = grid.child("Piece");
    CHECK(piece.attributes.at("NumberOfCells") == "3");
    // The cells in the order of the mesh: the bar in no group, the two
    // elements of the surface in its group.
    std::vector<std::uint8_t> types;
    std::vector<std::int32_t> groups;
    std::vector<std::int64_t> ids;
    for (core::ElementIndex e = 0; e < mesh.elementCount(); ++e) {
        const core::ElementType type = mesh.elementType(e);
        types.push_back(type == core::ElementType::Line2  ? 3
                        : type == core::ElementType::Tri3 ? 5
                                                          : 9);
        groups.push_back(type == core::ElementType::Line2 ? -1 : 0);
        ids.push_back(mesh.elementId(e));
    }
    CHECK(valuesOf<std::uint8_t>(piece.child("Cells").array("types")) == types);
    const XmlNode& data = piece.child("CellData");
    CHECK(valuesOf<std::int32_t>(data.array("group")) == groups);
    CHECK(valuesOf<std::int64_t>(data.array("element id")) == ids);
    CHECK(std::ranges::none_of(grid.children,
                               [](const XmlNode& node) { return node.name == "FieldData"; }));

    // The names go with the surface groups of 026 (as before 027): the group
    // of the surface first, as a group of the mesh.
    what.surfaces = {{{.name = "entity 9 face 1", .faces = {}}}};
    REQUIRE(exportVtu(what, folder.path() / "named.vtu").has_value());
    const XmlNode named = readXml(folder.path() / "named.vtu");
    CHECK(namesOf(named.child("UnstructuredGrid").child("FieldData").array("group_names")) ==
          std::vector<std::string>{"entity 7", "entity 9 face 1"});
    CHECK(valuesOf<std::int32_t>(
              named.child("UnstructuredGrid").child("Piece").child("CellData").array("group")) ==
          groups);
}

// REQ-029-13 (design 029 §5.6): a Pyramid14 is VTK's Lagrange pyramid (74) of
// order 2, with its 14 points: the 5 vertices, the edges (0,1) (1,2) (2,3)
// (3,0) (0,4) (1,4) (2,4) (3,4), then the centre of the base; no warning.
TEST_CASE("REQ-029-13: a Pyramid14 is written as a Lagrange pyramid of 14 points", "[io][vtu]")
{
    const ScratchFolder folder;
    core::MeshBuilder builder;
    const auto reference = core::referenceNodeCoordinates(core::ElementType::Pyramid14);
    REQUIRE(reference.size() == 14);
    for (std::size_t i = 0; i < reference.size(); ++i) {
        const Eigen::Vector3d p(reference[i][0], reference[i][1], reference[i][2]);
        REQUIRE(builder.addNode(static_cast<core::ExternalId>(100 + i), p).has_value());
    }
    std::array<core::ExternalId, 14> nodes{};
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        nodes.at(i) = static_cast<core::ExternalId>(100 + i);
    }
    REQUIRE(builder.addElement(core::ElementType::Pyramid14, 1, nodes).has_value());
    auto built = builder.build();
    REQUIRE(built.has_value());
    const core::Mesh mesh = std::move(*built);
    VtuExport what;
    what.mesh = &mesh;
    const auto written = exportVtu(what, folder.path() / "pyramid.vtu");
    REQUIRE(written.has_value());
    CHECK(written->empty());

    const XmlNode root = readXml(folder.path() / "pyramid.vtu");
    const XmlNode& piece = root.child("UnstructuredGrid").child("Piece");
    CHECK(piece.attributes.at("NumberOfPoints") == "14");
    const XmlNode& cells = piece.child("Cells");
    CHECK(valuesOf<std::uint8_t>(cells.array("types")) == std::vector<std::uint8_t>{74});
    CHECK(valuesOf<std::int64_t>(cells.array("offsets")) == std::vector<std::int64_t>{14});
    // Gmsh's edges are (0,1) (0,3) (0,4) (1,2) (1,4) (2,3) (2,4) (3,4).
    CHECK(valuesOf<std::int64_t>(cells.array("connectivity")) ==
          std::vector<std::int64_t>{0, 1, 2, 3, 4, 5, 8, 10, 6, 7, 9, 11, 12, 13});
    // The last point is the centre of the base.
    const auto xyz = valuesOf<double>(piece.child("Points").array("Points"));
    REQUIRE(xyz.size() == 42);
    CHECK(std::abs(xyz[39]) < 1e-12);
    CHECK(std::abs(xyz[40]) < 1e-12);
    CHECK(std::abs(xyz[41]) < 1e-12);
}

TEST_CASE("REQ-033-14: a modal result gives a file per mode, named with its frequency",
          "[io][vtu][modal]")
{
    // The shapes of the buckling modes of the frame as vibration ones.
    FrameResults frame = frameResults();
    const auto buckling = std::get<core::BucklingResult>(frame.results[2].data);
    core::ModalResult modal;
    const std::array<double, 3> frequencies{0.0, 12.0 + (1.0 / 3.0), 1234567.0};
    for (std::size_t m = 0; m < 3; ++m) {
        core::VibrationMode mode;
        mode.frequency = frequencies.at(m);
        mode.displacements = buckling.modes[m].displacements;
        mode.rotations = buckling.modes[m].rotations;
        mode.beams = buckling.modes[m].beams;
        modal.modes.push_back(std::move(mode));
    }
    modal.rigidModes = 1;
    frame.results[2].data = std::move(modal);
    const ScratchFolder folder;
    const auto written = exportVtu(exportOf(frame), folder.path() / "modes.vtu");
    REQUIRE(written.has_value());
    CHECK(folder.files() == std::vector<std::string>{"modes.pvd", "modes_0.vtu", "modes_1.vtu",
                                                     "modes_2.vtu", "modes_3.vtu", "modes_4.vtu"});

    const XmlNode pvd = readXml(folder.path() / "modes.pvd");
    const auto& sets = pvd.child("Collection").children;
    REQUIRE(sets.size() == 5);
    const std::array<const char*, 3> names{"ULS, mode 1, 0 Hz (out of date)",
                                           "ULS, mode 2, 12.3333 Hz (out of date)",
                                           "ULS, mode 3, 1.23457e+06 Hz (out of date)"};
    for (std::size_t m = 0; m < 3; ++m) {
        INFO("mode " << m + 1);
        CHECK(sets[m + 2].attributes.at("timestep") == std::to_string(m + 2));
        CHECK(sets[m + 2].attributes.at("name") == names.at(m));
        const XmlNode root = readXml(folder.path() / ("modes_" + std::to_string(m + 2) + ".vtu"));
        const XmlNode& grid = root.child("UnstructuredGrid");
        const XmlNode& field = grid.child("FieldData");
        CHECK(stringOf(field.array("case")) == "ULS");
        CHECK_FALSE(field.hasArray("factor"));
        CHECK(std::stod(trimmed(field.array("frequency [Hz]").text)) == frequencies.at(m));
        const auto displacement =
            valuesOf<double>(grid.child("Piece").child("PointData").array("displacement [m]"));
        const auto& shape = buckling.modes[m].displacements;
        REQUIRE(displacement.size() == 3 * shape.size());
        for (std::size_t i = 0; i < shape.size(); ++i) {
            CHECK(displacement[3 * i] == shape[i].x());
            CHECK(displacement[3 * i + 1] == shape[i].y());
        }
    }
    // The others have no frequency.
    CHECK_FALSE(readXml(folder.path() / "modes_0.vtu")
                    .child("UnstructuredGrid")
                    .child("FieldData")
                    .hasArray("frequency [Hz]"));
}

// REQ-034-18: `instants` of a transient result, the static one times i + 1.
namespace {

core::TransientResult transientOf(const core::StaticResult& shape, int instants)
{
    core::TransientResult out;
    for (int i = 0; i < instants; ++i) {
        core::TransientFrame frame;
        frame.time = 0.1 * i;
        frame.state = shape;
        for (Eigen::Vector3d& u : frame.state.displacements) {
            u *= i + 1.0;
            frame.velocities.emplace_back(u * 2.0);
            frame.accelerations.emplace_back(u * -3.0);
        }
        out.frames.push_back(std::move(frame));
    }
    return out;
}

} // namespace

TEST_CASE("REQ-034-18: a transient result gives a file per instant, with its time in seconds",
          "[io][vtu][transient]")
{
    FrameResults frame = frameResults();
    const auto shape = std::get<core::StaticResult>(frame.results[0].data);
    frame.results[0].data = transientOf(shape, 11);
    VtuExport what = exportOf(frame);
    what.results.resize(1);
    what.current = {false};
    const ScratchFolder folder;
    const auto written = exportVtu(what, folder.path() / "t.vtu");
    REQUIRE(written.has_value());
    std::vector<std::string> files{"t.pvd"};
    for (int i = 0; i < 11; ++i) {
        files.push_back("t_0_" + std::string(i < 10 ? "0" : "") + std::to_string(i) + ".vtu");
    }
    CHECK(folder.files() == files); // sorted by name: also by time

    const XmlNode pvd = readXml(folder.path() / "t.pvd");
    const auto& sets = pvd.child("Collection").children;
    REQUIRE(sets.size() == 11);
    CHECK(sets[1].attributes.at("timestep") == "0.1");
    CHECK(sets[1].attributes.at("name") == "Wind & dead, t = 0.1 s (out of date)");
    for (std::size_t i = 0; i < 11; ++i) {
        INFO("instant " << i);
        const double time = 0.1 * static_cast<double>(i);
        CHECK(std::stod(sets[i].attributes.at("timestep")) == time);
        CHECK(sets[i].attributes.at("file") == files[i + 1]);
    }

    const XmlNode root = readXml(folder.path() / "t_0_03.vtu");
    const XmlNode& grid = root.child("UnstructuredGrid");
    CHECK(std::stod(trimmed(grid.child("FieldData").array("TimeValue").text)) == 0.1 * 3);
    CHECK(stringOf(grid.child("FieldData").array("case")) == "Wind & dead");
    const XmlNode& points = grid.child("Piece").child("PointData");
    const auto displacement = valuesOf<double>(points.array("displacement [m]"));
    const auto velocity = valuesOf<double>(points.array("velocity [m/s]"));
    const auto acceleration = valuesOf<double>(points.array("acceleration [m/s²]"));
    REQUIRE(displacement.size() == 3 * shape.displacements.size());
    REQUIRE(velocity.size() == displacement.size());
    REQUIRE(acceleration.size() == displacement.size());
    for (std::size_t n = 0; n < shape.displacements.size(); ++n) {
        const Eigen::Vector3d u = shape.displacements[n] * 4.0;
        for (std::size_t k = 0; k < 3; ++k) {
            const double value = u(static_cast<Eigen::Index>(k));
            CHECK(displacement[(3 * n) + k] == value);
            CHECK(velocity[(3 * n) + k] == value * 2.0);
            CHECK(acceleration[(3 * n) + k] == value * -3.0);
        }
    }
    // The static fields as in a static result.
    CHECK(grid.child("Piece").child("CellData").hasArray("Mz end [kN·m]"));
}

TEST_CASE("REQ-034-18: transient results beside others have a .pvd of their own",
          "[io][vtu][transient]")
{
    FrameResults frame = frameResults();
    const auto shape = std::get<core::StaticResult>(frame.results[0].data);
    const auto timesteps = [](const std::filesystem::path& path) {
        std::vector<std::string> out;
        const XmlNode pvd = readXml(path);
        for (const XmlNode& set : pvd.child("Collection").children) {
            out.push_back(set.attributes.at("timestep") + " " + set.attributes.at("file"));
        }
        return out;
    };
    using Strings = std::vector<std::string>;
    // A second-order result between two transient ones.
    frame.results[0].data = transientOf(shape, 2);
    frame.results[2].data = transientOf(shape, 2);
    VtuExport what = exportOf(frame);
    {
        const ScratchFolder folder;
        REQUIRE(exportVtu(what, folder.path() / "m.vtu").has_value());
        CHECK(folder.files() == Strings{"m.pvd", "m_0.pvd", "m_0_0.vtu", "m_0_1.vtu", "m_1.vtu",
                                        "m_2.pvd", "m_2_0.vtu", "m_2_1.vtu"});
        CHECK(timesteps(folder.path() / "m.pvd") == Strings{"1 m_1.vtu"});
        CHECK(timesteps(folder.path() / "m_0.pvd") == Strings{"0.0 m_0_0.vtu", "0.1 m_0_1.vtu"});
        CHECK(timesteps(folder.path() / "m_2.pvd") == Strings{"0.0 m_2_0.vtu", "0.1 m_2_1.vtu"});
        // No time on the one that is not transient.
        const XmlNode root = readXml(folder.path() / "m_1.vtu");
        CHECK_FALSE(root.child("UnstructuredGrid").child("FieldData").hasArray("TimeValue"));
    }
    // Only transient ones: the first in <stem>.pvd.
    what.results.erase(what.results.begin() + 1);
    const ScratchFolder folder;
    REQUIRE(exportVtu(what, folder.path() / "m.vtu").has_value());
    CHECK(folder.files() ==
          Strings{"m.pvd", "m_0_0.vtu", "m_0_1.vtu", "m_1.pvd", "m_1_0.vtu", "m_1_1.vtu"});
    CHECK(timesteps(folder.path() / "m.pvd") == Strings{"0.0 m_0_0.vtu", "0.1 m_0_1.vtu"});
    CHECK(timesteps(folder.path() / "m_1.pvd") == Strings{"0.0 m_1_0.vtu", "0.1 m_1_1.vtu"});
}

// --- The shells (REQ-035-15) -------------------------------------------------------

namespace {

struct ShellPatch
{
    std::shared_ptr<const core::Mesh> mesh;
    core::StaticResult result;
};

// Element 0 is a line without a result, and 1 to 4 are squares of side 1:
// 1 at x 0..1 and 2 at 1..2 in the plane XY, 3 standing on the edge x = 2 of 2
// (a fold), all of the assignment 0; 4 at x -1..0, in the plane but of the
// assignment 1. The forces of an element are the same at all its nodes. With
// `solid`, element 5 is a tetrahedron without a result.
ShellPatch shellPatch(bool solid = false)
{
    core::MeshBuilder builder;
    const std::vector<Eigen::Vector3d> points{{0, 0, 0},  {1, 0, 0},  {1, 1, 0},  {0, 1, 0},
                                              {2, 0, 0},  {2, 1, 0},  {2, 0, 1},  {2, 1, 1},
                                              {-1, 0, 0}, {-1, 1, 0}, {-2, 0, 0}, {-3, 0, 0}};
    for (std::size_t k = 0; k < points.size(); ++k) {
        REQUIRE(builder.addNode(static_cast<core::ExternalId>(k + 1), points[k]).has_value());
    }
    const std::vector<std::vector<core::ExternalId>> squares{
        {1, 2, 3, 4}, {2, 5, 6, 3}, {5, 7, 8, 6}, {9, 1, 4, 10}};
    const std::vector<core::ExternalId> line{11, 12};
    REQUIRE(builder.addElement(core::ElementType::Line2, 1, line).has_value());
    for (std::size_t k = 0; k < squares.size(); ++k) {
        REQUIRE(builder
                    .addElement(core::ElementType::Quad4, static_cast<core::ExternalId>(k + 2),
                                squares[k])
                    .has_value());
    }
    if (solid) {
        const std::vector<core::ExternalId> tetrahedron{1, 2, 4, 7};
        REQUIRE(builder.addElement(core::ElementType::Tet4, 6, tetrahedron).has_value());
    }
    auto built = builder.build();
    REQUIRE(built.has_value());

    ShellPatch patch;
    patch.mesh = std::make_shared<const core::Mesh>(std::move(*built));
    core::StaticResult& result = patch.result;
    result.mesh = patch.mesh;
    result.displacements.assign(points.size(), Eigen::Vector3d::Zero());
    result.shells.appendElement(0);
    for (int k = 1; k <= 4; ++k) {
        const double q = k;
        const core::ShellTensor forces{.nxx = 8.0 * q,
                                       .nyy = -4.0 * q,
                                       .nxy = 2.0 * q,
                                       .mxx = 0.5 * q,
                                       .myy = 0.25 * q,
                                       .mxy = -0.125 * q,
                                       .vxz = 16.0 * q,
                                       .vyz = -32.0 * q};
        const std::uint32_t first = result.shells.appendElement(4);
        for (std::uint32_t c = first; c < first + 4; ++c) {
            result.shells.stress[c] = forces;
        }
        result.shells.centroidStress.back() = forces;
    }
    result.shellGroup = {-1, 0, 0, 0, 1};
    result.shellThickness = {0.0, 0.5, 0.5, 0.5, 0.25};
    const core::ShellFrame flat;
    const core::ShellFrame standing{.x = -Eigen::Vector3d::UnitZ(),
                                    .normal = Eigen::Vector3d::UnitX()};
    result.shellFrames = {{}, flat, flat, standing, flat};
    return patch;
}

// The piece of the one file of `patch`.
XmlNode pieceOf(const ShellPatch& patch, std::vector<setup::SurfaceGroup> surfaces = {})
{
    setup::AnalysisResult result;
    result.mesh = patch.mesh;
    result.data = patch.result;
    VtuExport what;
    what.results = {&result};
    what.current = {true};
    what.names = {"Q"};
    what.units = setup::UnitSystem::KilonewtonMetre;
    if (!surfaces.empty()) {
        what.surfaces = {std::move(surfaces)};
    }
    const ScratchFolder folder;
    REQUIRE(exportVtu(what, folder.path() / "s.vtu").has_value());
    return readXml(folder.path() / "s_0.vtu").child("UnstructuredGrid").child("Piece");
}

} // namespace

TEST_CASE("REQ-035-15: the forces of the shells go to the .vtu, per cell and per node",
          "[io][vtu][shell]")
{
    const XmlNode piece = pieceOf(shellPatch());
    const XmlNode& cells = piece.child("CellData");
    const XmlNode& points = piece.child("PointData");
    struct Column
    {
        const char* name;
        double first; // of element 1; element k has k times it
    };
    for (const Column& column :
         {Column{.name = "Nx [kN/m]", .first = 8.0}, Column{.name = "Ny [kN/m]", .first = -4.0},
          Column{.name = "Nxy [kN/m]", .first = 2.0}, Column{.name = "Mx [kN·m/m]", .first = 0.5},
          Column{.name = "My [kN·m/m]", .first = 0.25},
          Column{.name = "Mxy [kN·m/m]", .first = -0.125},
          Column{.name = "Vx [kN/m]", .first = 16.0},
          Column{.name = "Vy [kN/m]", .first = -32.0}}) {
        INFO(column.name);
        const auto cell = valuesOf<double>(cells.array(column.name));
        REQUIRE(cell.size() == 5);
        CHECK(std::isnan(cell[0]));
        for (std::size_t k = 1; k <= 4; ++k) {
            CHECK(cell[k] == static_cast<double>(k) * column.first);
        }
        const auto node =
            valuesOf<double>(points.array(std::string(column.name) + " (nodal average)"));
        REQUIRE(node.size() == 12);
        // The nodes of elements 1 and 2: their average.
        CHECK(node[1] == 1.5 * column.first);
        CHECK(node[2] == 1.5 * column.first);
        // Of one element only.
        CHECK(node[6] == 3.0 * column.first);
        CHECK(node[7] == 3.0 * column.first);
        CHECK(node[8] == 4.0 * column.first);
        CHECK(node[9] == 4.0 * column.first);
        // The edge of the two assignments (0, 3) and the fold (4, 5) have two
        // values, and the line has none.
        for (const std::size_t n : {0U, 3U, 4U, 5U, 10U, 11U}) {
            INFO("node " << n);
            CHECK(std::isnan(node[n]));
        }
    }
}

TEST_CASE("REQ-035-15: the stresses of the shells go to the .vtu at the top, middle and bottom",
          "[io][vtu][shell]")
{
    const ShellPatch patch = shellPatch();
    const XmlNode piece = pieceOf(patch);
    const XmlNode& cells = piece.child("CellData");
    const XmlNode& points = piece.child("PointData");
    struct Side
    {
        const char* name;
        double sign; // z / (t / 2)
    };
    for (const Side& side : {Side{.name = "top", .sign = 1.0}, Side{.name = "middle", .sign = 0.0},
                             Side{.name = "bottom", .sign = -1.0}}) {
        INFO(side.name);
        const auto name = [&side](const char* what) {
            return std::string(what) + " " + side.name + " [kN/m²]";
        };
        // sigma = N / t + 12 M z / t^3 = N / t +- 6 M / t^2, by hand.
        const auto stressOf = [&](std::size_t e) {
            const core::ShellTensor f =
                patch.result.shells.centroidOf(static_cast<core::ElementIndex>(e));
            const double t = patch.result.shellThickness[e];
            const auto at = [&](double n, double m) {
                return (n / t) + (side.sign * 6.0 * m / (t * t));
            };
            return core::PlaneTensor{
                .xx = at(f.nxx, f.mxx), .yy = at(f.nyy, f.myy), .xy = at(f.nxy, f.mxy), .zz = 0.0};
        };
        const auto checkColumn = [&](const char* what, auto quantity) {
            INFO(what);
            const auto isNear = [](double a, double b) {
                return std::abs(a - b) <= 1e-6 * (1.0 + std::abs(b));
            };
            const auto cell = valuesOf<double>(cells.array(name(what)));
            REQUIRE(cell.size() == 5);
            CHECK(std::isnan(cell[0]));
            for (std::size_t e = 1; e <= 4; ++e) {
                CHECK(isNear(cell[e], quantity(stressOf(e))));
            }
            const auto node = valuesOf<double>(points.array(name(what) + " (nodal average)"));
            REQUIRE(node.size() == 12);
            CHECK(isNear(node[1], (quantity(stressOf(1)) + quantity(stressOf(2))) / 2.0));
            CHECK(isNear(node[7], quantity(stressOf(3))));
            CHECK(isNear(node[8], quantity(stressOf(4))));
            CHECK(std::isnan(node[11]));
        };
        checkColumn("stress xx", [](const core::PlaneTensor& t) { return t.xx; });
        checkColumn("stress yy", [](const core::PlaneTensor& t) { return t.yy; });
        checkColumn("stress xy", [](const core::PlaneTensor& t) { return t.xy; });
        checkColumn("principal stress 1",
                    [](const core::PlaneTensor& t) { return core::principal(t).s1; });
        checkColumn("principal stress 2",
                    [](const core::PlaneTensor& t) { return core::principal(t).s2; });
        checkColumn("principal stress 3",
                    [](const core::PlaneTensor& t) { return core::principal(t).s3; });
        checkColumn("von Mises", [](const core::PlaneTensor& t) { return core::vonMises(t); });
    }
    // Element 1 at the top: 8 / 0.5 + 6 * 0.5 / 0.25 = 28.
    CHECK(valuesOf<double>(cells.array("stress xx top [kN/m²]"))[1] == 28.0);
    CHECK(valuesOf<double>(cells.array("stress xx bottom [kN/m²]"))[1] == 4.0);
    // The columns of the 2D and 3D elements are not there.
    CHECK_FALSE(cells.hasArray("stress xx [kN/m²]"));
}

TEST_CASE("REQ-035-15: the local x and the normal of the shells go to the .vtu, per cell",
          "[io][vtu][shell]")
{
    // With a surface group: its cell, after the elements, has no value.
    const ShellPatch patch = shellPatch(true);
    setup::SurfaceGroup group;
    group.name = "base";
    group.faces = {{.element = 5, .face = 0}};
    const XmlNode piece = pieceOf(patch, {group});
    const XmlNode& cells = piece.child("CellData");
    CHECK(piece.attributes.at("NumberOfCells") == "7");
    constexpr std::size_t kCount = 7;
    const XmlNode& array = cells.array("shell normal");
    CHECK(array.attributes.at("NumberOfComponents") == "3");
    const auto normal = valuesOf<double>(array);
    const auto localX = valuesOf<double>(cells.array("shell local x"));
    REQUIRE(normal.size() == 3 * kCount);
    REQUIRE(localX.size() == 3 * kCount);
    CHECK(valuesOf<double>(cells.array("Nx [kN/m]")).size() == kCount);
    for (std::size_t e = 0; e < kCount; ++e) {
        INFO("cell " << e);
        const bool shell = e >= 1 && e <= 4;
        for (std::size_t k = 0; k < 3; ++k) {
            const auto axis = static_cast<Eigen::Index>(k);
            CHECK(localX[(3 * e) + k] == (shell ? patch.result.shellFrames[e].x(axis) : 0.0));
            CHECK(normal[(3 * e) + k] == (shell ? patch.result.shellFrames[e].normal(axis) : 0.0));
        }
    }
}

TEST_CASE("REQ-035-15: a result without shells has no columns of them", "[io][vtu][shell]")
{
    ShellPatch patch = shellPatch();
    patch.result.shells.clear();
    const XmlNode piece = pieceOf(patch);
    CHECK_FALSE(piece.child("CellData").hasArray("Nx [kN/m]"));
    CHECK_FALSE(piece.child("CellData").hasArray("shell normal"));
    CHECK_FALSE(piece.child("PointData").hasArray("Nx [kN/m] (nodal average)"));
}
