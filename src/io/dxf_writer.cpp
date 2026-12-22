#include "dxf_colors.hpp"
#include "dxf_ocs.hpp"

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/io/dxf.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <variant>
#include <vector>

// Feature 020 (design §5.6): writing a DXF 2013.

namespace fem::io {

namespace {

using geom::Color;
using geom::DimensionEntity;
using geom::DimensionKind;
using geom::Drawing;
using geom::Entity;
using geom::Vec3;

constexpr double kDegrees = 180.0 / std::numbers::pi;

// $INSUNITS of `unit` metres; 0 (none) when it is not one of the table.
[[nodiscard]] int insUnitsOf(double unit)
{
    struct Known
    {
        double metres;
        int code;
    };
    static constexpr std::array kKnown{
        Known{.metres = 0.0254, .code = 1},   Known{.metres = 0.3048, .code = 2},
        Known{.metres = 1609.344, .code = 3}, Known{.metres = 1e-3, .code = 4},
        Known{.metres = 1e-2, .code = 5},     Known{.metres = 1.0, .code = 6},
        Known{.metres = 1e3, .code = 7},      Known{.metres = 1e-6, .code = 13},
        Known{.metres = 1e-1, .code = 14}};
    for (const Known& k : kKnown) {
        if (std::abs(unit - k.metres) <= 1e-12 * k.metres) {
            return k.code;
        }
    }
    return 0;
}

[[nodiscard]] std::string number(double value)
{
    std::array<char, 32> buffer{};
    const auto [end, error] = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    if (error != std::errc{}) {
        return "0";
    }
    std::string out(buffer.data(), end);
    // The shortest form; a dot keeps it a real for strict readers.
    if (out.find_first_of(".eEn") == std::string::npos) {
        out += ".0";
    }
    return out;
}

// The normal of the plane of `points` (Newell), if they lie in one within
// `tol`; +Z for a line or a point.
[[nodiscard]] std::optional<Vec3> planeOf(const std::vector<Vec3>& points, double tol)
{
    Vec3 normal = Vec3::Zero();
    const std::size_t n = points.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& a = points[i];
        const Vec3& b = points[(i + 1) % n];
        normal += Vec3((a.y() - b.y()) * (a.z() + b.z()), (a.z() - b.z()) * (a.x() + b.x()),
                       (a.x() - b.x()) * (a.y() + b.y()));
    }
    if (normal.norm() <= tol * tol) {
        // Collinear: any plane through them; that of Z when it holds them.
        Vec3 along = Vec3::Zero();
        for (const Vec3& p : points) {
            if ((p - points.front()).norm() > along.norm()) {
                along = p - points.front();
            }
        }
        if (along.norm() <= tol || std::abs(along.normalized().z()) < 1.0 - 1e-12) {
            normal = along.cross(Vec3::UnitZ()).cross(along);
            if (normal.norm() <= tol * tol) {
                return Vec3::UnitZ();
            }
        } else {
            normal = Vec3::UnitX();
        }
    }
    normal.normalize();
    if (normal.z() < -1e-12) {
        normal = -normal;
    }
    for (const Vec3& p : points) {
        if (std::abs((p - points.front()).dot(normal)) > tol) {
            return std::nullopt;
        }
    }
    return normal;
}

class Writer
{
public:
    Writer(const Drawing& drawing, double unit, geom::CadReport& report)
        : m_drawing(drawing)
        , m_unit(unit)
        , m_report(report)
    {}

    std::string run(std::span<const Entity* const> entities);

private:
    struct DimBlock
    {
        std::string name;
        std::string recordHandle{}; // NOLINT(readability-redundant-member-init)
        const Entity* entity = nullptr;
    };

    [[nodiscard]] std::string handle() { return hex(m_next++); }
    [[nodiscard]] static std::string hex(std::uint64_t value)
    {
        std::array<char, 20> buffer{};
        const auto [end, error] =
            std::to_chars(buffer.data(), buffer.data() + buffer.size(), value, 16);
        std::string out(buffer.data(), end);
        std::ranges::transform(out, out.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        return out;
    }
    void pair(int code, std::string_view value)
    {
        m_body += std::to_string(code);
        m_body += '\n';
        m_body += value;
        m_body += '\n';
    }
    void pair(int code, double value) { pair(code, number(value)); }
    void pair(int code, std::int64_t value) { pair(code, std::to_string(value)); }
    void pair(int code, int value) { pair(code, std::to_string(value)); }
    void point(int code, const Vec3& p)
    {
        pair(code, p.x());
        pair(code + 10, p.y());
        pair(code + 20, p.z());
    }

    void header();
    void tables();
    void table(std::string_view name, const std::string& tableHandle, int count);
    void blocks();
    void objects();
    void entityHead(std::string_view type, const Entity& entity, const std::string& owner,
                    bool paper = false);
    void color(const std::optional<Color>& color);
    void write(const geom::EntityShape& shape, const Entity& entity, const std::string& owner);
    void writeEdge(const geom::EdgeShape& edge, const Entity& entity, const std::string& owner);
    void writePolyline(const geom::PolylineEntity& p, const Entity& entity,
                       const std::string& owner);
    void writeSpline(const geom::SplineEntity& s, const Entity& entity, const std::string& owner);
    void writeDimension(const DimensionEntity& d, const Entity& entity, const DimBlock& block);
    void writeDimBlock(const DimBlock& block);
    [[nodiscard]] std::string layerName(const Entity& entity) const;
    [[nodiscard]] double tolerance() const { return 1e-9 * m_size; }

    const Drawing& m_drawing;
    double m_unit;
    geom::CadReport& m_report;
    std::string m_body;
    std::uint64_t m_next = 0x30; // below: the fixed handles
    double m_size = 1.0;
    std::vector<const Entity*> m_entities;
    std::vector<geom::LayerId> m_layers;
    std::vector<const geom::DimStyle*> m_styles;
    std::vector<DimBlock> m_dimBlocks;
    std::map<const Entity*, std::size_t> m_dimIndex;

    // Fixed handles of the tables, the blocks and the objects.
    static constexpr std::string_view kRootDictionary = "C";
    static constexpr std::string_view kGroupDictionary = "D";
    static constexpr std::string_view kLayoutDictionary = "1A";
    static constexpr std::string_view kModelLayout = "22";
    static constexpr std::string_view kPaperLayout = "1E";
    static constexpr std::string_view kModelRecord = "1F";
    static constexpr std::string_view kPaperRecord = "1B";
    static constexpr std::string_view kModelBlock = "20";
    static constexpr std::string_view kModelEnd = "21";
    static constexpr std::string_view kPaperBlock = "1C";
    static constexpr std::string_view kPaperEnd = "1D";
    static constexpr std::string_view kStandardStyle = "11";
};

std::string Writer::run(std::span<const Entity* const> entities)
{
    std::set<geom::LayerId> layers;
    std::set<geom::DimStyleId> styles;
    double size = 0.0;
    for (const Entity* entity : entities) {
        if (entity == nullptr) {
            continue;
        }
        m_entities.push_back(entity);
        layers.insert(entity->layer);
        if (const auto* d = std::get_if<DimensionEntity>(&entity->shape)) {
            styles.insert(d->style);
            m_dimIndex.emplace(entity, m_dimBlocks.size());
            m_dimBlocks.push_back(
                DimBlock{.name = "*D" + std::to_string(m_dimBlocks.size() + 1), .entity = entity});
        }
    }
    if (const auto box = m_drawing.bounds()) {
        size = std::max(box->min.cwiseAbs().maxCoeff(), box->max.cwiseAbs().maxCoeff());
    }
    m_size = std::max(size, 1.0);
    for (const geom::LayerId id : layers) {
        if (m_drawing.findLayer(id) != nullptr) {
            m_layers.push_back(id);
        }
    }
    m_styles.push_back(nullptr); // "Standard" is always there
    for (const geom::DimStyleId id : styles) {
        const geom::DimStyle* style = m_drawing.findDimStyle(id);
        if (style != nullptr && style->name != "Standard") {
            m_styles.push_back(style);
        }
    }
    for (DimBlock& block : m_dimBlocks) {
        block.recordHandle = handle();
    }

    // The body first (its handles are counted), then the header with the seed.
    std::string body;
    m_body.clear();
    tables();
    blocks();
    pair(0, "SECTION");
    pair(2, "ENTITIES");
    for (const Entity* entity : m_entities) {
        if (const auto* d = std::get_if<DimensionEntity>(&entity->shape)) {
            writeDimension(*d, *entity, m_dimBlocks[m_dimIndex.at(entity)]);
        } else {
            write(entity->shape, *entity, std::string(kModelRecord));
        }
    }
    pair(0, "ENDSEC");
    objects();
    pair(0, "EOF");
    body.swap(m_body);
    header();
    return m_body + body;
}

void Writer::header()
{
    pair(999, "femapp");
    pair(0, "SECTION");
    pair(2, "HEADER");
    pair(9, "$ACADVER");
    pair(1, "AC1027");
    pair(9, "$DWGCODEPAGE");
    pair(3, "ANSI_1252");
    pair(9, "$HANDSEED");
    pair(5, hex(m_next));
    pair(9, "$INSUNITS");
    const int units = insUnitsOf(m_unit);
    pair(70, units);
    pair(9, "$MEASUREMENT");
    pair(70, units == 1 || units == 2 || units == 3 ? 0 : 1);
    pair(0, "ENDSEC");
    pair(0, "SECTION");
    pair(2, "CLASSES");
    pair(0, "ENDSEC");
}

void Writer::table(std::string_view name, const std::string& tableHandle, int count)
{
    pair(0, "TABLE");
    pair(2, name);
    pair(5, tableHandle);
    pair(330, "0");
    pair(100, "AcDbSymbolTable");
    pair(70, count);
}

void Writer::tables()
{
    const auto record = [&](std::string_view type, const std::string& owner,
                            std::string_view subclass, std::string_view h = {}) {
        pair(0, type);
        pair(type == "DIMSTYLE" ? 105 : 5, h.empty() ? handle() : std::string(h));
        pair(330, owner);
        pair(100, "AcDbSymbolTableRecord");
        pair(100, subclass);
    };
    pair(0, "SECTION");
    pair(2, "TABLES");

    table("VPORT", "8", 1);
    record("VPORT", "8", "AcDbViewportTableRecord");
    pair(2, "*Active");
    pair(70, 0);
    point(10, Vec3::Zero());
    point(11, Vec3(1.0, 1.0, 0.0));
    point(12, Vec3::Zero());
    point(13, Vec3::Zero());
    point(14, Vec3(1.0, 1.0, 0.0));
    point(15, Vec3(1.0, 1.0, 0.0));
    point(16, Vec3::UnitZ());
    point(17, Vec3::Zero());
    pair(40, 2.0 * m_size);
    pair(41, 1.5);
    pair(42, 50.0);
    pair(43, 0.0);
    pair(44, 0.0);
    pair(50, 0.0);
    pair(51, 0.0);
    pair(71, 0);
    pair(72, 100);
    pair(73, 1);
    pair(74, 3);
    pair(75, 0);
    pair(76, 0);
    pair(77, 0);
    pair(78, 0);
    pair(0, "ENDTAB");

    table("LTYPE", "5", 3);
    for (const std::string_view name : {"ByBlock", "ByLayer", "Continuous"}) {
        record("LTYPE", "5", "AcDbLinetypeTableRecord");
        pair(2, name);
        pair(70, 0);
        pair(3, name == "Continuous" ? "Solid line" : "");
        pair(72, 65);
        pair(73, 0);
        pair(40, 0.0);
    }
    pair(0, "ENDTAB");

    table("LAYER", "2", static_cast<int>(m_layers.size()) + 1);
    bool zero = false;
    for (const geom::LayerId id : m_layers) {
        zero = zero || m_drawing.findLayer(id)->name == "0";
    }
    const auto layer = [&](std::string_view name, const Color& c, bool visible, bool locked) {
        record("LAYER", "2", "AcDbLayerTableRecord");
        pair(2, name);
        pair(70, locked ? 4 : 0);
        const int aci = detail::aciOf(c).value_or(7);
        pair(62, visible ? aci : -aci);
        pair(420, detail::trueColorValue(c));
        pair(6, "Continuous");
        pair(370, -3);
    };
    if (!zero) {
        layer("0", Color{}, true, false);
    }
    for (const geom::LayerId id : m_layers) {
        const geom::Layer* l = m_drawing.findLayer(id);
        layer(l->name, l->color, l->visible, l->locked);
    }
    pair(0, "ENDTAB");

    table("STYLE", "3", 1);
    record("STYLE", "3", "AcDbTextStyleTableRecord", kStandardStyle);
    pair(2, "Standard");
    pair(70, 0);
    pair(40, 0.0);
    pair(41, 1.0);
    pair(50, 0.0);
    pair(71, 0);
    pair(42, 2.5);
    pair(3, "txt");
    pair(4, "");
    pair(0, "ENDTAB");

    table("VIEW", "6", 0);
    pair(0, "ENDTAB");
    table("UCS", "7", 0);
    pair(0, "ENDTAB");

    table("APPID", "9", 1);
    record("APPID", "9", "AcDbRegAppTableRecord");
    pair(2, "ACAD");
    pair(70, 0);
    pair(0, "ENDTAB");

    table("DIMSTYLE", "A", static_cast<int>(m_styles.size()));
    pair(100, "AcDbDimStyleTable");
    pair(71, 0);
    for (const geom::DimStyle* s : m_styles) {
        const geom::DimStyle standard{};
        const geom::DimStyle& style = s != nullptr ? *s : standard;
        record("DIMSTYLE", "A", "AcDbDimStyleTableRecord");
        pair(2, style.name);
        pair(70, 0);
        pair(3, style.prefix + "<>" + style.suffix);
        pair(40, 1.0);
        pair(41, style.arrowSize);
        pair(42, style.extensionOffset);
        pair(44, style.extensionBeyond);
        pair(140, style.textHeight);
        pair(147, style.textGap);
        pair(144, style.scale);
        pair(77, style.textAbove ? 1 : 0);
        pair(271, style.decimals);
        pair(179, style.angleDecimals);
        pair(340, kStandardStyle);
    }
    pair(0, "ENDTAB");

    table("BLOCK_RECORD", "1", 2 + static_cast<int>(m_dimBlocks.size()));
    const auto blockRecord = [&](std::string_view name, std::string_view h,
                                 std::string_view layout) {
        record("BLOCK_RECORD", "1", "AcDbBlockTableRecord", h);
        pair(2, name);
        pair(340, layout.empty() ? std::string_view("0") : layout);
        pair(70, 0);
        pair(280, 1);
        pair(281, 0);
    };
    blockRecord("*Model_Space", kModelRecord, kModelLayout);
    blockRecord("*Paper_Space", kPaperRecord, kPaperLayout);
    for (const DimBlock& block : m_dimBlocks) {
        blockRecord(block.name, block.recordHandle, {});
    }
    pair(0, "ENDTAB");
    pair(0, "ENDSEC");
}

void Writer::blocks()
{
    pair(0, "SECTION");
    pair(2, "BLOCKS");
    const auto begin = [&](std::string_view name, std::string_view h, std::string_view record,
                           bool paper, int flags) {
        pair(0, "BLOCK");
        pair(5, h);
        pair(330, record);
        pair(100, "AcDbEntity");
        if (paper) {
            pair(67, 1);
        }
        pair(8, "0");
        pair(100, "AcDbBlockBegin");
        pair(2, name);
        pair(70, flags);
        point(10, Vec3::Zero());
        pair(3, name);
        pair(1, "");
    };
    const auto end = [&](std::string_view h, std::string_view record, bool paper) {
        pair(0, "ENDBLK");
        pair(5, h);
        pair(330, record);
        pair(100, "AcDbEntity");
        if (paper) {
            pair(67, 1);
        }
        pair(8, "0");
        pair(100, "AcDbBlockEnd");
    };
    begin("*Model_Space", kModelBlock, kModelRecord, false, 0);
    end(kModelEnd, kModelRecord, false);
    begin("*Paper_Space", kPaperBlock, kPaperRecord, true, 0);
    end(kPaperEnd, kPaperRecord, true);
    for (const DimBlock& block : m_dimBlocks) {
        begin(block.name, handle(), block.recordHandle, false, 1);
        writeDimBlock(block);
        end(handle(), block.recordHandle, false);
    }
    pair(0, "ENDSEC");
}

void Writer::objects()
{
    pair(0, "SECTION");
    pair(2, "OBJECTS");
    pair(0, "DICTIONARY");
    pair(5, kRootDictionary);
    pair(330, "0");
    pair(100, "AcDbDictionary");
    pair(281, 1);
    pair(3, "ACAD_GROUP");
    pair(350, kGroupDictionary);
    pair(3, "ACAD_LAYOUT");
    pair(350, kLayoutDictionary);

    pair(0, "DICTIONARY");
    pair(5, kGroupDictionary);
    pair(330, kRootDictionary);
    pair(100, "AcDbDictionary");
    pair(281, 1);

    pair(0, "DICTIONARY");
    pair(5, kLayoutDictionary);
    pair(330, kRootDictionary);
    pair(100, "AcDbDictionary");
    pair(281, 1);
    pair(3, "Layout1");
    pair(350, kPaperLayout);
    pair(3, "Model");
    pair(350, kModelLayout);

    const auto layout = [&](std::string_view h, std::string_view name, int order,
                            std::string_view record) {
        pair(0, "LAYOUT");
        pair(5, h);
        pair(330, kLayoutDictionary);
        pair(100, "AcDbPlotSettings");
        pair(1, "");
        pair(2, "none_device");
        pair(4, "");
        pair(6, "");
        pair(40, 0.0);
        pair(41, 0.0);
        pair(42, 0.0);
        pair(43, 0.0);
        pair(44, 0.0);
        pair(45, 0.0);
        pair(46, 0.0);
        pair(47, 0.0);
        pair(48, 0.0);
        pair(49, 0.0);
        pair(140, 0.0);
        pair(141, 0.0);
        pair(142, 1.0);
        pair(143, 1.0);
        pair(70, 688);
        pair(72, 0);
        pair(73, 0);
        pair(74, 5);
        pair(7, "");
        pair(75, 16);
        pair(76, 0);
        pair(77, 2);
        pair(78, 300);
        pair(147, 1.0);
        pair(148, 0.0);
        pair(149, 0.0);
        pair(100, "AcDbLayout");
        pair(1, name);
        pair(70, 1);
        pair(71, order);
        pair(10, 0.0);
        pair(20, 0.0);
        pair(11, 420.0);
        pair(21, 297.0);
        point(12, Vec3::Zero());
        point(14, Vec3::Zero());
        point(15, Vec3::Zero());
        pair(146, 0.0);
        point(13, Vec3::Zero());
        point(16, Vec3::UnitX());
        point(17, Vec3::UnitY());
        pair(76, 0);
        pair(330, record);
    };
    layout(kPaperLayout, "Layout1", 1, kPaperRecord);
    layout(kModelLayout, "Model", 0, kModelRecord);
    pair(0, "ENDSEC");
}

std::string Writer::layerName(const Entity& entity) const
{
    const geom::Layer* layer = m_drawing.findLayer(entity.layer);
    return layer != nullptr ? layer->name : "0";
}

void Writer::color(const std::optional<Color>& c)
{
    if (!c) {
        pair(62, 256);
        return;
    }
    if (const auto aci = detail::aciOf(*c)) {
        pair(62, *aci);
    }
    pair(420, detail::trueColorValue(*c));
}

void Writer::entityHead(std::string_view type, const Entity& entity, const std::string& owner,
                        bool paper)
{
    pair(0, type);
    pair(5, handle());
    pair(330, owner);
    pair(100, "AcDbEntity");
    if (paper) {
        pair(67, 1);
    }
    pair(8, layerName(entity));
    color(entity.color);
}

void Writer::writeEdge(const geom::EdgeShape& edge, const Entity& entity, const std::string& owner)
{
    std::visit([&](const auto& s) { write(geom::EntityShape(s), entity, owner); }, edge);
}

void Writer::write(const geom::EntityShape& shape, const Entity& entity, const std::string& owner)
{
    std::visit(
        [&](const auto& s) {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, geom::PointEntity>) {
                entityHead("POINT", entity, owner);
                pair(100, "AcDbPoint");
                point(10, s.position);
            } else if constexpr (std::is_same_v<S, geom::LineEntity>) {
                entityHead("LINE", entity, owner);
                pair(100, "AcDbLine");
                point(10, s.start);
                point(11, s.end);
            } else if constexpr (std::is_same_v<S, geom::CircleEntity> ||
                                 std::is_same_v<S, geom::ArcEntity>) {
                constexpr bool kArc = std::is_same_v<S, geom::ArcEntity>;
                entityHead(kArc ? "ARC" : "CIRCLE", entity, owner);
                pair(100, "AcDbCircle");
                point(10, detail::wcsToOcs(s.center, s.normal));
                pair(40, s.radius);
                point(210, s.normal);
                if constexpr (kArc) {
                    pair(100, "AcDbArc");
                    pair(50, s.startAngle * kDegrees);
                    pair(51, s.endAngle * kDegrees);
                }
            } else if constexpr (std::is_same_v<S, geom::EllipseEntity>) {
                entityHead("ELLIPSE", entity, owner);
                pair(100, "AcDbEllipse");
                point(10, s.center);
                point(11, s.majorAxis);
                point(210, s.normal);
                pair(40, s.ratio);
                pair(41, s.startParameter);
                pair(42, s.endParameter);
            } else if constexpr (std::is_same_v<S, geom::PolylineEntity>) {
                writePolyline(s, entity, owner);
            } else if constexpr (std::is_same_v<S, geom::SplineEntity>) {
                writeSpline(s, entity, owner);
            } else if constexpr (std::is_same_v<S, geom::RegionEntity>) {
                // Design §5.6: a region as the edges of its loops.
                ++m_report.asEdges;
                for (const geom::RegionLoop& loop : s.loops) {
                    for (const geom::RegionEdge& edge : loop) {
                        writeEdge(edge.shape, entity, owner);
                    }
                }
            } else if constexpr (std::is_same_v<S, geom::SolidEntity>) {
                ++m_report.asEdges;
                for (const geom::EdgeShape& edge : geom::solidEdges(s)) {
                    writeEdge(edge, entity, owner);
                }
            } else if constexpr (std::is_same_v<S, geom::SurfaceEntity>) {
                // REQ-027-07 (design §5.2): left out, counted by dxfText.
            } else {
                static_assert(std::is_same_v<S, DimensionEntity>);
            }
        },
        shape);
}

void Writer::writePolyline(const geom::PolylineEntity& p, const Entity& entity,
                           const std::string& owner)
{
    const bool arcs = std::ranges::any_of(p.bulges, [](double b) { return b != 0.0; });
    const Vec3 normal = p.normal.norm() > 0.0 ? Vec3(p.normal.normalized()) : Vec3::UnitZ();
    std::vector<Vec3> ocs;
    ocs.reserve(p.vertices.size());
    for (const Vec3& v : p.vertices) {
        ocs.push_back(detail::wcsToOcs(v, normal));
    }
    const bool flat = std::ranges::all_of(
        ocs, [&](const Vec3& v) { return std::abs(v.z() - ocs.front().z()) <= tolerance(); });
    if (flat) {
        entityHead("LWPOLYLINE", entity, owner);
        pair(100, "AcDbPolyline");
        pair(90, static_cast<std::int64_t>(ocs.size()));
        pair(70, p.closed ? 1 : 0);
        pair(38, ocs.front().z());
        for (std::size_t k = 0; k < ocs.size(); ++k) {
            pair(10, ocs[k].x());
            pair(20, ocs[k].y());
            if (arcs && k < p.bulges.size() && p.bulges[k] != 0.0) {
                pair(42, p.bulges[k]);
            }
        }
        point(210, normal);
        return;
    }
    if (arcs) {
        // Arcs out of their plane: the pieces one by one.
        for (const geom::EntityShape& piece : geom::exploded(p)) {
            write(piece, entity, owner);
        }
        return;
    }
    entityHead("POLYLINE", entity, owner);
    const std::string polyline = hex(m_next - 1);
    pair(100, "AcDb3dPolyline");
    pair(66, 1);
    point(10, Vec3::Zero());
    pair(70, 8 | (p.closed ? 1 : 0));
    for (const Vec3& v : p.vertices) {
        entityHead("VERTEX", entity, polyline);
        pair(100, "AcDbVertex");
        pair(100, "AcDb3dPolylineVertex");
        point(10, v);
        pair(70, 32);
    }
    entityHead("SEQEND", entity, polyline);
}

void Writer::writeSpline(const geom::SplineEntity& s, const Entity& entity,
                         const std::string& owner)
{
    const auto normal = planeOf(s.controlPoints, tolerance());
    const bool rational = !s.weights.empty();
    int flags = rational ? 4 : 0;
    flags |= normal ? 8 : 0;
    flags |= s.closed ? (1 | 2) : 0;
    entityHead("SPLINE", entity, owner);
    pair(100, "AcDbSpline");
    if (normal) {
        point(210, *normal);
    }
    pair(70, flags);
    pair(71, s.degree);
    pair(72, static_cast<std::int64_t>(s.knots.size()));
    pair(73, static_cast<std::int64_t>(s.controlPoints.size()));
    pair(74, 0);
    pair(42, 1e-10);
    pair(43, 1e-10);
    for (const double k : s.knots) {
        pair(40, k);
    }
    for (const double w : s.weights) {
        pair(41, w);
    }
    for (const Vec3& p : s.controlPoints) {
        point(10, p);
    }
}

void Writer::writeDimension(const DimensionEntity& d, const Entity& entity, const DimBlock& block)
{
    const geom::DimStyle* found = m_drawing.findDimStyle(d.style);
    const geom::DimStyle standard{};
    const geom::DimStyle& style = found != nullptr ? *found : standard;
    const Vec3 normal = d.normal.normalized();
    const geom::PlaneFrame frame = geom::planeFrame(normal);
    const double xAngle = std::atan2(d.xAxis.dot(frame.y), d.xAxis.dot(frame.x));
    Vec3 middle = Vec3::Zero();
    for (const Vec3& corner : d.graphics.textBox) {
        middle += corner / 4.0;
    }
    const bool radial = d.kind == DimensionKind::Radius || d.kind == DimensionKind::Diameter;
    const Vec3 textAt = d.textAt.value_or(radial ? d.line : middle);

    int type = 0;
    switch (d.kind) {
    case DimensionKind::Linear:
        type = 0;
        break;
    case DimensionKind::Aligned:
        type = 1;
        break;
    case DimensionKind::Angular:
        type = 5;
        break;
    case DimensionKind::Diameter:
        type = 3;
        break;
    case DimensionKind::Radius:
        type = 4;
        break;
    }
    entityHead("DIMENSION", entity, std::string(kModelRecord));
    pair(100, "AcDbDimension");
    pair(2, block.name);
    const auto origin = [&](std::size_t k) {
        return k < d.origins.size() ? d.origins[k] : Vec3::Zero();
    };
    Vec3 definition = d.line;
    if (d.kind == DimensionKind::Diameter) {
        definition = (2.0 * origin(0)) - origin(1); // the far end of the diameter
    } else if (d.kind == DimensionKind::Radius) {
        definition = origin(0);
    }
    point(10, definition);
    point(11, detail::wcsToOcs(textAt, normal));
    pair(70, type | 32 | (d.textAt ? 128 : 0));
    pair(71, 5);
    if (!d.text.empty()) {
        pair(1, d.text);
    }
    pair(42, geom::measureOf(d, style));
    pair(51, -xAngle * kDegrees);
    pair(3, style.name);
    point(210, normal);
    switch (d.kind) {
    case DimensionKind::Linear:
    case DimensionKind::Aligned:
        pair(100, "AcDbAlignedDimension");
        point(13, origin(0));
        point(14, origin(1));
        if (d.kind == DimensionKind::Linear) {
            pair(50, (d.rotation + xAngle) * kDegrees);
            pair(100, "AcDbRotatedDimension");
        }
        break;
    case DimensionKind::Angular:
        pair(100, "AcDb3PointAngularDimension");
        point(13, origin(1));
        point(14, origin(2));
        point(15, origin(0));
        break;
    case DimensionKind::Diameter:
        pair(100, "AcDbDiametricDimension");
        point(15, origin(1));
        pair(40, 0.0);
        break;
    case DimensionKind::Radius:
        pair(100, "AcDbRadialDimension");
        point(15, origin(1));
        pair(40, 0.0);
        break;
    }
}

void Writer::writeDimBlock(const DimBlock& block)
{
    const Entity& entity = *block.entity;
    const auto& d = std::get<DimensionEntity>(entity.shape);
    const std::string owner = block.recordHandle;
    // The graphics are in the color ByBlock: that of the DIMENSION.
    const auto head = [&](std::string_view type) {
        pair(0, type);
        pair(5, handle());
        pair(330, owner);
        pair(100, "AcDbEntity");
        pair(8, "0");
        pair(62, 0);
    };
    for (const auto& [a, b] : d.graphics.lines) {
        head("LINE");
        pair(100, "AcDbLine");
        point(10, a);
        point(11, b);
    }
    const Vec3 normal = d.normal.normalized();
    for (const auto& triangle : d.graphics.triangles) {
        head("SOLID");
        pair(100, "AcDbTrace");
        point(10, detail::wcsToOcs(triangle[0], normal));
        point(11, detail::wcsToOcs(triangle[1], normal));
        point(12, detail::wcsToOcs(triangle[2], normal));
        point(13, detail::wcsToOcs(triangle[2], normal));
        point(210, normal);
    }
}

} // namespace

std::string dxfText(const Drawing& drawing, std::span<const Entity* const> entities, double unit,
                    geom::CadReport& report)
{
    for (const Entity* entity : entities) {
        if (entity == nullptr) {
            continue;
        }
        // REQ-027-07: the surfaces stay out of the DXF.
        if (geom::isSurface(*entity)) {
            report.skip("surface", geom::CadSkip::Unsupported);
        } else {
            ++report.entities[entity->shape.index()];
        }
    }
    Writer writer(drawing, unit, report);
    return writer.run(entities);
}

tl::expected<geom::CadReport, geom::CadWriteError>
writeDxf(const Drawing& drawing, std::span<const Entity* const> entities,
         const std::filesystem::path& file, double unit, const geom::CadProgress& progress)
{
    using geom::CadWriteError;
    using geom::CadWriteReason;
    const bool any = std::ranges::any_of(entities, [](const Entity* e) { return e != nullptr; });
    if (!any) {
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Nothing});
    }
    if (progress.stopped()) {
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Cancelled});
    }
    geom::CadReport report;
    const std::string text = dxfText(drawing, entities, unit, report);
    progress(0.5);

    std::filesystem::path temporary = file;
    temporary += ".tmp";
    const auto removeTemporary = [&temporary] {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
    };
    if (progress.stopped()) {
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Cancelled});
    }
    {
        std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
        if (!out) {
            return tl::unexpected(CadWriteError{.reason = CadWriteReason::CannotWrite,
                                                .detail = "cannot create the temporary file"});
        }
        out.write(text.data(), static_cast<std::streamsize>(text.size()));
        out.close();
        if (!out) {
            removeTemporary();
            return tl::unexpected(CadWriteError{.reason = CadWriteReason::CannotWrite,
                                                .detail = "cannot write the temporary file"});
        }
    }
    if (progress.stopped()) {
        removeTemporary();
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Cancelled});
    }
    std::error_code error;
    std::filesystem::rename(temporary, file, error);
    if (error) {
        removeTemporary();
        return tl::unexpected(
            CadWriteError{.reason = CadWriteReason::CannotWrite,
                          .detail = "cannot replace the file: " + error.message()});
    }
    progress(1.0);
    return report;
}

} // namespace fem::io
