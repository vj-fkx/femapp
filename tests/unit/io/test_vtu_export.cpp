// Feature 014 (T14): the export of the mesh and the results to VTK XML files
// (REQ-014-15, 16, 17; AC-9), read back by a small XML reader of the test.

#include "checked.hpp"
#include "frame_document.hpp"
#include "json_codec.hpp"

#include <fem/core/element_type.hpp>
#include <fem/io/gmsh_reader.hpp>
#include <fem/io/vtu_export.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/editing.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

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
        for (const XmlNode& node : children) {
            if (node.name == tag) {
                return node;
            }
        }
        FAIL("no <" << tag << "> in <" << name << ">");
        return *this;
    }
    // The DataArray of that Name among the children.
    [[nodiscard]] const XmlNode& array(std::string_view arrayName) const
    {
        for (const XmlNode& node : children) {
            if (node.name == "DataArray" && node.attributes.at("Name") == arrayName) {
                return node;
            }
        }
        FAIL("no array \"" << arrayName << "\" in <" << name << ">");
        return *this;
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
        FAIL("not a linear VTK cell: " << int{linear});
        return {};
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
    default:
        FAIL("unexpected VTK cell " << int{type});
        return {};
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
        // Orders above 2 and the 14-node pyramid are written reduced.
        CHECK(cell.reduced == (info.order > 2 || type == core::ElementType::Pyramid14));
        if (info.order <= 2 && type != core::ElementType::Pyramid14) {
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
        {T::Pyramid5, 14}, {T::Pyramid13, 27}, {T::Pyramid14, 27}};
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
