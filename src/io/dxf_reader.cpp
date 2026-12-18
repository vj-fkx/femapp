#include "dxf_colors.hpp"
#include "dxf_lexer.hpp"
#include "dxf_ocs.hpp"

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/plane_frame.hpp>
#include <fem/io/dxf.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <map>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// Feature 020 (design §5.4, §5.5): reading a DXF.

namespace fem::io {

namespace {

using detail::DxfEncoding;
using detail::DxfPair;
using detail::DxfTransform;
using geom::CadEntity;
using geom::CadImport;
using geom::CadLayer;
using geom::CadReadError;
using geom::CadReadReason;
using geom::CadSkip;
using geom::Color;
using geom::EntityShape;
using geom::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kDegree = kPi / 180.0;
constexpr int kMaxDepth = 32;
constexpr std::size_t kMaxEntities = 10'000'000;
constexpr std::size_t kCheckEvery = 1024;
constexpr double kLexShare = 0.4;
constexpr double kRelative = 1e-9; // what counts as equal lengths and right angles

[[nodiscard]] CadReadError readError(CadReadReason reason, std::size_t line, std::string detail)
{
    return CadReadError{.reason = reason, .line = line, .detail = std::move(detail)};
}

[[nodiscard]] std::string upper(std::string_view text)
{
    std::string out(text);
    std::ranges::transform(out, out.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return out;
}

// $INSUNITS in metres (the table of the DXF reference); 0 and the unknown
// ones give none.
[[nodiscard]] std::optional<double> insUnitsInMetres(std::int64_t code)
{
    static constexpr std::array<double, 21> kMetres{
        0.0,         0.0254, 0.3048, 1609.344,       1e-3,
        1e-2,        1.0,    1e3,    2.54e-8,        2.54e-5,
        0.9144,      1e-10,  1e-9,   1e-6,           1e-1,
        1e1,         1e2,    1e9,    1.495978707e11, 9.4607304725808e15,
        3.0856776e16};
    if (code <= 0 || code >= static_cast<std::int64_t>(kMetres.size())) {
        return std::nullopt;
    }
    return kMetres[static_cast<std::size_t>(code)];
}

// The pairs of one entity, from its "0" pair; a POLYLINE with its VERTEX.
// A group 0 pair with `word`: a marker of the structure.
[[nodiscard]] bool isMarker(const DxfPair& pair, std::string_view word)
{
    return pair.code == 0 && pair.trimmed() == word;
}

struct RawEntity
{
    std::size_t begin = 0;
    std::size_t end = 0;
    std::vector<std::pair<std::size_t, std::size_t>> vertices;
};

struct Block
{
    Vec3 base = Vec3::Zero();
    bool external = false; // an xref
    std::vector<RawEntity> entities;
};

// Where the entities of a block go (design §5.5, Explode).
struct Context
{
    DxfTransform transform;
    std::size_t layer = 0;                       // for the entities on "0"
    std::optional<Color> byBlock = std::nullopt; // the color of ByBlock
    int depth = 0;
};

[[nodiscard]] bool similar(const Vec3& u, const Vec3& v)
{
    const double nu = u.norm();
    const double nv = v.norm();
    return std::abs(u.dot(v)) <= kRelative * nu * nv && std::abs(nu - nv) <= kRelative * nu;
}

// The ellipse p(t) = c + u cos t + v sin t (u, v not parallel) as an
// EllipseEntity over [start, end] of t.
[[nodiscard]] geom::EllipseEntity ellipseOf(const Vec3& c, const Vec3& u, const Vec3& v,
                                            double start, double end)
{
    double t0 = 0.5 * std::atan2(2.0 * u.dot(v), u.dot(u) - v.dot(v));
    Vec3 a = (u * std::cos(t0)) + (v * std::sin(t0));
    Vec3 b = (v * std::cos(t0)) - (u * std::sin(t0));
    if (b.squaredNorm() > a.squaredNorm()) {
        const Vec3 major = b;
        b = -a;
        a = major;
        t0 += 0.5 * kPi;
    }
    const bool full = end - start >= 2.0 * kPi - 1e-12;
    double from = full ? 0.0 : start - t0;
    from -= 2.0 * kPi * std::floor(from / (2.0 * kPi));
    const double sweep = full ? 2.0 * kPi : end - start;
    return geom::EllipseEntity{.center = c,
                               .majorAxis = a,
                               .ratio = std::min(1.0, b.norm() / a.norm()),
                               .normal = u.cross(v).normalized(),
                               .startParameter = from,
                               .endParameter = from + sweep};
}

class Reader
{
public:
    Reader(std::string_view text, double unit, const geom::CadProgress& progress)
        : m_text(text)
        , m_unit(unit)
        , m_progress(progress)
    {}

    tl::expected<CadImport, CadReadError> run();

private:
    using Status = tl::expected<void, CadReadError>;

    Status lex();
    Status sections();
    Status header(std::size_t& i);
    void tables(std::size_t& i);
    Status blocks(std::size_t& i);
    Status entities(std::size_t& i, std::vector<RawEntity>& out);
    [[nodiscard]] RawEntity entityAt(std::size_t& i) const;
    Status convert(const RawEntity& raw, const Context& context);
    Status insert(const RawEntity& raw, const Context& context);
    void dimension(const RawEntity& raw, const Context& context);
    void polyline(const RawEntity& raw, const Context& context);

    [[nodiscard]] std::string text(std::string_view raw);
    [[nodiscard]] std::size_t layerIndex(std::string_view name);
    [[nodiscard]] std::size_t layerOf(const RawEntity& raw, const Context& context);
    [[nodiscard]] std::optional<Color> colorOf(const RawEntity& raw, const Context& context) const;
    void add(EntityShape shape, const RawEntity& raw, const Context& context,
             std::string dimStyle = {});
    [[nodiscard]] std::string_view typeOf(const RawEntity& raw) const
    {
        return m_pairs[raw.begin].trimmed();
    }
    [[nodiscard]] bool stopped() const { return m_progress.stopped(); }
    void report(double fraction) const { m_progress(fraction); }

    // The value of the first `code` of the entity (its own pairs, not its
    // extended data).
    [[nodiscard]] const DxfPair* find(std::size_t begin, std::size_t end, int code) const;
    [[nodiscard]] double number(std::size_t begin, std::size_t end, int code,
                                double otherwise) const;
    [[nodiscard]] std::int64_t integer(std::size_t begin, std::size_t end, int code,
                                       std::int64_t otherwise) const;
    [[nodiscard]] Vec3 point(std::size_t begin, std::size_t end, int code,
                             const Vec3& otherwise = Vec3::Zero()) const;
    [[nodiscard]] Vec3 extrusion(std::size_t begin, std::size_t end) const;

    // The arc of the OCS of `normal` (center in the OCS, angles in radians)
    // through the transform; a full circle when `full`.
    void addArc(const Vec3& centerOcs, double radius, const Vec3& normal, double from, double to,
                bool full, const RawEntity& raw, const Context& context);

    std::string_view m_text;
    double m_unit = 1.0;
    const geom::CadProgress& m_progress;
    std::vector<DxfPair> m_pairs;
    DxfEncoding m_encoding = DxfEncoding::Ansi1252;
    double m_scale = 1.0;
    std::map<std::string, Block, std::less<>> m_blocks; // by the name in capitals
    std::vector<std::string> m_stack;                   // the blocks being exploded
    std::map<std::string, std::size_t, std::less<>> m_layerByName;
    std::size_t m_visited = 0;
    CadImport m_out;
};

tl::expected<CadImport, CadReadError> Reader::run()
{
    if (auto lexed = lex(); !lexed) {
        return tl::unexpected(lexed.error());
    }
    if (auto read = sections(); !read) {
        return tl::unexpected(read.error());
    }
    report(1.0);
    return std::move(m_out);
}

Reader::Status Reader::lex()
{
    detail::DxfLexer lexer(m_text);
    while (true) {
        auto pair = lexer.next();
        if (!pair) {
            return tl::unexpected(pair.error());
        }
        if (!pair->has_value()) {
            return {};
        }
        m_pairs.push_back(**pair);
        if (m_pairs.size() % kCheckEvery == 0) {
            if (stopped()) {
                return tl::unexpected(readError(CadReadReason::Cancelled, 0, {}));
            }
            report(kLexShare * lexer.fraction());
        }
    }
}

std::string Reader::text(std::string_view raw)
{
    bool lossy = false;
    std::string out = detail::decodeDxfText(raw, m_encoding, lossy);
    m_out.report.textLossy = m_out.report.textLossy || lossy;
    return out;
}

const DxfPair* Reader::find(std::size_t begin, std::size_t end, int code) const
{
    for (std::size_t i = begin + 1; i < end; ++i) {
        if (m_pairs[i].code == 1001) {
            break;
        }
        if (m_pairs[i].code == code) {
            return &m_pairs[i];
        }
    }
    return nullptr;
}

double Reader::number(std::size_t begin, std::size_t end, int code, double otherwise) const
{
    const DxfPair* pair = find(begin, end, code);
    return pair != nullptr ? pair->number() : otherwise;
}

std::int64_t Reader::integer(std::size_t begin, std::size_t end, int code,
                             std::int64_t otherwise) const
{
    const DxfPair* pair = find(begin, end, code);
    return pair != nullptr ? pair->integer() : otherwise;
}

Vec3 Reader::point(std::size_t begin, std::size_t end, int code, const Vec3& otherwise) const
{
    const DxfPair* x = find(begin, end, code);
    if (x == nullptr) {
        return otherwise;
    }
    return {x->number(), number(begin, end, code + 10, 0.0), number(begin, end, code + 20, 0.0)};
}

Vec3 Reader::extrusion(std::size_t begin, std::size_t end) const
{
    const Vec3 n = point(begin, end, 210, Vec3::UnitZ());
    return n.norm() > 0.0 ? Vec3(n.normalized()) : Vec3::UnitZ();
}

Reader::Status Reader::sections()
{
    std::vector<RawEntity> model;
    std::size_t i = 0;
    const std::size_t n = m_pairs.size();
    bool sawSection = false;
    // Without a HEADER (a minimal R12) the unit is the project's.
    m_out.report.unitAssumed = true;
    while (i < n) {
        const DxfPair& pair = m_pairs[i];
        if (pair.code == 999) {
            ++i;
            continue;
        }
        if (pair.code != 0) {
            return tl::unexpected(
                readError(CadReadReason::Corrupt, pair.line,
                          "expected a SECTION, found group code " + std::to_string(pair.code)));
        }
        const std::string_view word = pair.trimmed();
        if (word == "EOF") {
            break;
        }
        if (word != "SECTION" || i + 1 >= n || m_pairs[i + 1].code != 2) {
            return tl::unexpected(
                readError(CadReadReason::Corrupt, pair.line, "expected a SECTION"));
        }
        sawSection = true;
        const std::string name = upper(m_pairs[i + 1].trimmed());
        i += 2;
        if (name == "HEADER") {
            if (auto read = header(i); !read) {
                return read;
            }
        } else if (name == "TABLES") {
            tables(i);
        } else if (name == "BLOCKS") {
            if (auto read = blocks(i); !read) {
                return read;
            }
        } else if (name == "ENTITIES") {
            if (auto read = entities(i, model); !read) {
                return read;
            }
        } else {
            while (i < n && !isMarker(m_pairs[i], "ENDSEC")) {
                ++i;
            }
        }
        if (i >= n) {
            return tl::unexpected(readError(CadReadReason::Truncated,
                                            n == 0 ? 0 : m_pairs[n - 1].line,
                                            "section " + name + " without ENDSEC"));
        }
        ++i; // ENDSEC
    }
    if (!sawSection) {
        return tl::unexpected(readError(CadReadReason::Corrupt, 0, "no section"));
    }

    // The layer "0" is always there.
    static_cast<void>(layerIndex("0"));
    const Context top{.transform = DxfTransform{.linear = m_scale * Eigen::Matrix3d::Identity()},
                      .layer = layerIndex("0")};
    for (std::size_t k = 0; k < model.size(); ++k) {
        if (k % 256 == 0) {
            if (stopped()) {
                return tl::unexpected(readError(CadReadReason::Cancelled, 0, {}));
            }
            report(kLexShare + ((1.0 - kLexShare) * static_cast<double>(k) /
                                static_cast<double>(model.size())));
        }
        if (auto done = convert(model[k], top); !done) {
            return done;
        }
    }
    return {};
}

Reader::Status Reader::header(std::size_t& i)
{
    const std::size_t n = m_pairs.size();
    std::optional<std::string> version;
    std::optional<std::string> codePage;
    std::optional<std::int64_t> insUnits;
    std::size_t versionLine = 0;
    std::string variable;
    for (; i < n && m_pairs[i].code != 0; ++i) {
        const DxfPair& pair = m_pairs[i];
        if (pair.code == 9) {
            variable = upper(pair.trimmed());
        } else if (variable == "$ACADVER" && pair.code == 1) {
            version = upper(pair.trimmed());
            versionLine = pair.line;
        } else if (variable == "$DWGCODEPAGE" && pair.code == 3) {
            codePage = upper(pair.trimmed());
        } else if (variable == "$INSUNITS" && pair.code == 70) {
            insUnits = pair.integer();
        }
    }
    if (version) {
        const bool known = version->size() == 6 && version->starts_with("AC") &&
                           *version >= "AC1009" && *version <= "AC1032";
        if (!known) {
            return tl::unexpected(
                readError(CadReadReason::UnsupportedVersion, versionLine, *version));
        }
        if (*version >= "AC1021") {
            m_encoding = DxfEncoding::Utf8;
        }
    }
    if (m_encoding != DxfEncoding::Utf8 && codePage && *codePage != "ANSI_1252") {
        m_encoding = DxfEncoding::Other;
    }
    const auto fileUnit = insUnits ? insUnitsInMetres(*insUnits) : std::nullopt;
    m_out.report.fileUnit = fileUnit;
    m_out.report.unitAssumed = !fileUnit.has_value();
    m_scale = fileUnit ? *fileUnit / m_unit : 1.0;
    return {};
}

void Reader::tables(std::size_t& i)
{
    const std::size_t n = m_pairs.size();
    while (i < n && !isMarker(m_pairs[i], "ENDSEC")) {
        if (m_pairs[i].code == 0 && m_pairs[i].trimmed() == "LAYER") {
            const std::size_t begin = i;
            ++i;
            while (i < n && m_pairs[i].code != 0) {
                ++i;
            }
            const DxfPair* name = find(begin, i, 2);
            if (name == nullptr) {
                continue;
            }
            const std::size_t index = layerIndex(text(name->trimmed()));
            CadLayer& layer = m_out.layers[index];
            const std::int64_t aci = integer(begin, i, 62, 7);
            const std::int64_t flags = integer(begin, i, 70, 0);
            if (const DxfPair* rgb = find(begin, i, 420)) {
                layer.color = detail::trueColor(rgb->integer());
            } else {
                layer.color = detail::aciColor(static_cast<int>(std::abs(aci))).value_or(Color{});
            }
            layer.visible = aci >= 0 && (flags & 1) == 0;
            layer.locked = (flags & 4) != 0;
            continue;
        }
        ++i;
    }
}

Reader::Status Reader::blocks(std::size_t& i)
{
    const std::size_t n = m_pairs.size();
    while (i < n && !isMarker(m_pairs[i], "ENDSEC")) {
        if (!isMarker(m_pairs[i], "BLOCK")) {
            ++i;
            continue;
        }
        const std::size_t begin = i;
        ++i;
        while (i < n && m_pairs[i].code != 0) {
            ++i;
        }
        Block block;
        const DxfPair* name = find(begin, i, 2);
        block.base = point(begin, i, 10);
        block.external = (integer(begin, i, 70, 0) & (4 | 32)) != 0;
        while (i < n && m_pairs[i].code == 0 && m_pairs[i].trimmed() != "ENDBLK" &&
               m_pairs[i].trimmed() != "ENDSEC") {
            block.entities.push_back(entityAt(i));
        }
        if (i >= n || m_pairs[i].trimmed() == "ENDSEC") {
            return tl::unexpected(
                readError(CadReadReason::Truncated, m_pairs[begin].line, "BLOCK without ENDBLK"));
        }
        // ENDBLK and its pairs.
        ++i;
        while (i < n && m_pairs[i].code != 0) {
            ++i;
        }
        if (name != nullptr) {
            m_blocks.insert_or_assign(upper(text(name->trimmed())), std::move(block));
        }
    }
    return {};
}

RawEntity Reader::entityAt(std::size_t& i) const
{
    const std::size_t n = m_pairs.size();
    RawEntity raw{.begin = i, .end = i, .vertices = {}};
    ++i;
    while (i < n && m_pairs[i].code != 0) {
        ++i;
    }
    raw.end = i;
    if (m_pairs[raw.begin].trimmed() == "POLYLINE") {
        while (i < n && m_pairs[i].code == 0 && m_pairs[i].trimmed() == "VERTEX") {
            const std::size_t begin = i;
            ++i;
            while (i < n && m_pairs[i].code != 0) {
                ++i;
            }
            raw.vertices.emplace_back(begin, i);
        }
        if (i < n && m_pairs[i].code == 0 && m_pairs[i].trimmed() == "SEQEND") {
            ++i;
            while (i < n && m_pairs[i].code != 0) {
                ++i;
            }
        }
    }
    return raw;
}

Reader::Status Reader::entities(std::size_t& i, std::vector<RawEntity>& out)
{
    const std::size_t n = m_pairs.size();
    while (i < n && !isMarker(m_pairs[i], "ENDSEC")) {
        if (m_pairs[i].code != 0) {
            return tl::unexpected(readError(CadReadReason::Corrupt, m_pairs[i].line,
                                            "expected an entity, found group code " +
                                                std::to_string(m_pairs[i].code)));
        }
        out.push_back(entityAt(i));
    }
    return {};
}

std::size_t Reader::layerIndex(std::string_view name)
{
    const std::string key = upper(name);
    if (const auto found = m_layerByName.find(key); found != m_layerByName.end()) {
        return found->second;
    }
    m_out.layers.push_back(CadLayer{.name = std::string(name), .color = Color{}});
    m_layerByName.emplace(key, m_out.layers.size() - 1);
    return m_out.layers.size() - 1;
}

std::size_t Reader::layerOf(const RawEntity& raw, const Context& context)
{
    const DxfPair* name = find(raw.begin, raw.end, 8);
    if (name == nullptr) {
        return context.depth > 0 ? context.layer : layerIndex("0");
    }
    const std::string decoded = text(name->trimmed());
    if (context.depth > 0 && decoded == "0") {
        return context.layer;
    }
    return layerIndex(decoded);
}

std::optional<Color> Reader::colorOf(const RawEntity& raw, const Context& context) const
{
    if (const DxfPair* rgb = find(raw.begin, raw.end, 420)) {
        return detail::trueColor(rgb->integer());
    }
    const std::int64_t aci = integer(raw.begin, raw.end, 62, 256);
    if (aci == 0) {
        return context.byBlock;
    }
    return detail::aciColor(static_cast<int>(std::abs(aci)));
}

void Reader::add(EntityShape shape, const RawEntity& raw, const Context& context,
                 std::string dimStyle)
{
    ++m_out.report.entities[shape.index()];
    CadEntity entity{.shape = std::move(shape),
                     .layer = layerOf(raw, context),
                     .color = colorOf(raw, context),
                     .dimStyle = std::move(dimStyle)};
    m_out.entities.push_back(std::move(entity));
}

void Reader::addArc(const Vec3& centerOcs, double radius, const Vec3& normal, double from,
                    double to, bool full, const RawEntity& raw, const Context& context)
{
    const geom::PlaneFrame frame = geom::planeFrame(normal);
    const DxfTransform& t = context.transform;
    const Vec3 center = t.point(detail::ocsToWcs(centerOcs, normal));
    const Vec3 u = t.vector(frame.x * radius);
    const Vec3 v = t.vector(frame.y * radius);
    double sweep = to - from;
    if (!full) {
        sweep -= 2.0 * kPi * std::floor(sweep / (2.0 * kPi));
        if (sweep <= 0.0) {
            sweep += 2.0 * kPi;
        }
    }
    if (similar(u, v)) {
        const Vec3 n = u.cross(v).normalized();
        const geom::PlaneFrame image = geom::planeFrame(n);
        const double turn = std::atan2(u.dot(image.y), u.dot(image.x));
        if (full) {
            add(geom::CircleEntity{.center = center, .radius = u.norm(), .normal = n}, raw,
                context);
        } else {
            add(geom::ArcEntity{.center = center,
                                .radius = u.norm(),
                                .normal = n,
                                .startAngle = from + turn,
                                .endAngle = from + turn + sweep},
                raw, context);
        }
        return;
    }
    add(ellipseOf(center, u, v, full ? 0.0 : from, full ? 2.0 * kPi : from + sweep), raw, context);
}

Reader::Status Reader::convert(const RawEntity& raw, const Context& context)
{
    if (++m_visited > kMaxEntities) {
        return tl::unexpected(readError(CadReadReason::TooLarge, m_pairs[raw.begin].line,
                                        "more than 10000000 entities"));
    }
    const std::string_view type = typeOf(raw);
    const std::size_t b = raw.begin;
    const std::size_t e = raw.end;
    if (integer(b, e, 67, 0) == 1) {
        m_out.report.skip(type, CadSkip::PaperSpace);
        return {};
    }
    const DxfTransform& t = context.transform;
    const auto degenerate = [&] { m_out.report.skip(type, CadSkip::Degenerate); };
    if (type == "POINT") {
        add(geom::PointEntity{.position = t.point(point(b, e, 10))}, raw, context);
    } else if (type == "LINE") {
        const Vec3 start = t.point(point(b, e, 10));
        const Vec3 end = t.point(point(b, e, 11));
        if ((end - start).norm() <= 0.0) {
            degenerate();
        } else {
            add(geom::LineEntity{.start = start, .end = end}, raw, context);
        }
    } else if (type == "CIRCLE" || type == "ARC") {
        const double radius = number(b, e, 40, 0.0);
        if (!(radius > 0.0)) {
            degenerate();
            return {};
        }
        const bool full = type == "CIRCLE";
        addArc(point(b, e, 10), radius, extrusion(b, e),
               full ? 0.0 : number(b, e, 50, 0.0) * kDegree,
               full ? 2.0 * kPi : number(b, e, 51, 0.0) * kDegree, full, raw, context);
    } else if (type == "ELLIPSE") {
        const Vec3 normal = extrusion(b, e);
        const Vec3 major = point(b, e, 11);
        const double ratio = number(b, e, 40, 1.0);
        if (!(major.norm() > 0.0) || !(ratio > 0.0) || ratio > 1.0 + 1e-9) {
            degenerate();
            return {};
        }
        const Vec3 minor = normal.cross(major) * ratio;
        const double from = number(b, e, 41, 0.0);
        double to = number(b, e, 42, 2.0 * kPi);
        if (to <= from) {
            to += 2.0 * kPi;
        }
        add(ellipseOf(t.point(point(b, e, 10)), t.vector(major), t.vector(minor), from, to), raw,
            context);
    } else if (type == "LWPOLYLINE" || type == "POLYLINE") {
        polyline(raw, context);
    } else if (type == "SPLINE") {
        geom::SplineEntity spline{.degree = static_cast<int>(integer(b, e, 71, 3))};
        std::vector<Vec3> fit;
        for (std::size_t i = b + 1; i < e && m_pairs[i].code != 1001; ++i) {
            const DxfPair& pair = m_pairs[i];
            if (pair.code == 40) {
                spline.knots.push_back(pair.number());
            } else if (pair.code == 41) {
                spline.weights.push_back(pair.number());
            } else if (pair.code == 10 || pair.code == 11) {
                Vec3 p(pair.number(), 0.0, 0.0);
                for (std::size_t k = i + 1; k < e && k <= i + 2; ++k) {
                    if (m_pairs[k].code == pair.code + 10) {
                        p.y() = m_pairs[k].number();
                    } else if (m_pairs[k].code == pair.code + 20) {
                        p.z() = m_pairs[k].number();
                    }
                }
                (pair.code == 10 ? spline.controlPoints : fit).push_back(t.point(p));
            }
        }
        if (spline.controlPoints.empty()) {
            const double size = fit.empty() ? 0.0 : (fit.back() - fit.front()).norm();
            auto through = geom::splineThroughPoints(fit, (integer(b, e, 70, 0) & 1) != 0,
                                                     std::max(size, 1.0) * 1e-12);
            if (!through) {
                degenerate();
                return {};
            }
            add(std::move(*through), raw, context);
            return {};
        }
        const std::size_t n = spline.controlPoints.size();
        const auto p = static_cast<std::size_t>(std::max(spline.degree, 0));
        const bool weightsOk =
            spline.weights.empty() ||
            (spline.weights.size() == n &&
             std::ranges::all_of(spline.weights, [](double w) { return w > 0.0; }));
        const bool knotsOk =
            spline.degree >= 1 && spline.degree <= 5 && n > p && spline.knots.size() == n + p + 1 &&
            std::ranges::is_sorted(spline.knots) && spline.knots[p] < spline.knots[n];
        if (!weightsOk || !knotsOk) {
            m_out.report.skip(type, CadSkip::Invalid);
            return {};
        }
        if (std::ranges::all_of(spline.weights, [](double w) { return w == 1.0; })) {
            spline.weights.clear();
        }
        const auto& k = spline.knots;
        const bool clamped = std::all_of(k.begin(), k.begin() + static_cast<std::ptrdiff_t>(p + 1),
                                         [&](double u) { return u == k.front(); }) &&
                             std::all_of(k.end() - static_cast<std::ptrdiff_t>(p + 1), k.end(),
                                         [&](double u) { return u == k.back(); });
        if (!clamped) {
            const double from = k[p];
            const double to = k[n];
            spline = geom::clampedPart(spline, from, to);
        }
        add(std::move(spline), raw, context);
    } else if (type == "INSERT" || type == "MINSERT") {
        return insert(raw, context);
    } else if (type == "DIMENSION") {
        dimension(raw, context);
    } else {
        m_out.report.skip(type, CadSkip::Unsupported);
    }
    return {};
}

void Reader::polyline(const RawEntity& raw, const Context& context)
{
    const std::size_t b = raw.begin;
    const std::size_t e = raw.end;
    const std::string_view type = typeOf(raw);
    const std::int64_t flags = integer(b, e, 70, 0);
    const Vec3 normal = extrusion(b, e);
    std::vector<Vec3> ocs; // in the OCS (2D) or the WCS (3D)
    std::vector<double> bulges;
    bool is3d = false;
    if (type == "LWPOLYLINE") {
        const double elevation = number(b, e, 38, 0.0);
        for (std::size_t i = b + 1; i < e && m_pairs[i].code != 1001; ++i) {
            if (m_pairs[i].code == 10) {
                ocs.emplace_back(m_pairs[i].number(), 0.0, elevation);
                bulges.push_back(0.0);
            } else if (m_pairs[i].code == 20 && !ocs.empty()) {
                ocs.back().y() = m_pairs[i].number();
            } else if (m_pairs[i].code == 42 && !bulges.empty()) {
                bulges.back() = m_pairs[i].number();
            }
        }
    } else {
        if ((flags & (16 | 64)) != 0) {
            m_out.report.skip((flags & 64) != 0 ? "POLYLINE (polyface)" : "POLYLINE (mesh)",
                              CadSkip::Unsupported);
            return;
        }
        is3d = (flags & 8) != 0;
        const double elevation = point(b, e, 10).z();
        for (const auto& [vb, ve] : raw.vertices) {
            if ((integer(vb, ve, 70, 0) & 16) != 0) {
                continue; // a control point of the spline frame
            }
            Vec3 p = point(vb, ve, 10);
            if (!is3d) {
                p.z() = elevation;
            }
            ocs.push_back(p);
            bulges.push_back(is3d ? 0.0 : number(vb, ve, 42, 0.0));
        }
    }
    const bool closed = (flags & 1) != 0;
    if (ocs.size() < 2) {
        m_out.report.skip(type, CadSkip::Degenerate);
        return;
    }
    const DxfTransform& t = context.transform;
    std::vector<Vec3> wcs;
    wcs.reserve(ocs.size());
    for (const Vec3& p : ocs) {
        wcs.push_back(t.point(is3d ? p : detail::ocsToWcs(p, normal)));
    }
    const bool arcs = std::ranges::any_of(bulges, [](double g) { return g != 0.0; });
    const geom::PlaneFrame frame = geom::planeFrame(normal);
    const Vec3 u = t.vector(frame.x);
    const Vec3 v = t.vector(frame.y);
    if (!arcs || similar(u, v)) {
        geom::PolylineEntity out{.vertices = std::move(wcs), .closed = closed};
        if (arcs) {
            out.bulges = std::move(bulges);
            if (!closed) {
                out.bulges.pop_back();
            }
        }
        out.normal = is3d ? Vec3::UnitZ() : Vec3(u.cross(v).normalized());
        add(std::move(out), raw, context);
        return;
    }
    // Design §5.5: under a scale not uniform in its plane, the polyline
    // breaks into its pieces, the arcs as arcs of ellipses.
    const std::size_t pieces = closed ? ocs.size() : ocs.size() - 1;
    for (std::size_t k = 0; k < pieces; ++k) {
        const Vec3& p0 = ocs[k];
        const Vec3& p1 = ocs[(k + 1) % ocs.size()];
        const double bulge = bulges[k];
        if (bulge == 0.0) {
            const Vec3 a = wcs[k];
            const Vec3 c = wcs[(k + 1) % wcs.size()];
            if ((c - a).norm() > 0.0) {
                add(geom::LineEntity{.start = a, .end = c}, raw, context);
            }
            continue;
        }
        const Vec3 d = p1 - p0;
        const Vec3 middle = 0.5 * (p0 + p1);
        const Vec3 left(-d.y(), d.x(), 0.0);
        const Vec3 center = middle + (left * ((1.0 - (bulge * bulge)) / (4.0 * bulge)));
        const double radius = (p0 - center).norm();
        const double a0 = std::atan2(p0.y() - center.y(), p0.x() - center.x());
        const double a1 = std::atan2(p1.y() - center.y(), p1.x() - center.x());
        if (bulge > 0.0) {
            addArc(center, radius, normal, a0, a1, false, raw, context);
        } else {
            addArc(center, radius, normal, a1, a0, false, raw, context);
        }
    }
}

Reader::Status Reader::insert(const RawEntity& raw, const Context& context)
{
    const std::size_t b = raw.begin;
    const std::size_t e = raw.end;
    const std::string_view type = typeOf(raw);
    const DxfPair* nameField = find(b, e, 2);
    const std::string name = nameField != nullptr ? upper(text(nameField->trimmed())) : "";
    const auto block = m_blocks.find(name);
    if (block == m_blocks.end()) {
        m_out.report.skip(type, CadSkip::Invalid, 1, name);
        return {};
    }
    if (block->second.external) {
        m_out.report.skip("XREF", CadSkip::Unsupported, 1, name);
        return {};
    }
    if (std::ranges::find(m_stack, name) != m_stack.end()) {
        return tl::unexpected(readError(CadReadReason::Corrupt, m_pairs[b].line,
                                        "block " + name + " contains itself"));
    }
    if (context.depth >= kMaxDepth) {
        return tl::unexpected(readError(CadReadReason::Corrupt, m_pairs[b].line,
                                        "blocks nested deeper than 32 at " + name));
    }
    const Vec3 scale(number(b, e, 41, 1.0), number(b, e, 42, 1.0), number(b, e, 43, 1.0));
    if (scale.x() == 0.0 || scale.y() == 0.0 || scale.z() == 0.0) {
        m_out.report.skip(type, CadSkip::Degenerate, 1, name);
        return {};
    }
    const Vec3 normal = extrusion(b, e);
    const double rotation = number(b, e, 50, 0.0) * kDegree;
    const Vec3 at = point(b, e, 10);
    const std::int64_t columns = std::max<std::int64_t>(1, integer(b, e, 70, 1));
    const std::int64_t rows = std::max<std::int64_t>(1, integer(b, e, 71, 1));
    const double columnStep = number(b, e, 44, 0.0);
    const double rowStep = number(b, e, 45, 0.0);
    if (static_cast<double>(columns) * static_cast<double>(rows) *
            static_cast<double>(block->second.entities.size()) >
        static_cast<double>(kMaxEntities)) {
        return tl::unexpected(
            readError(CadReadReason::TooLarge, m_pairs[b].line, "more than 10000000 entities"));
    }

    Context inner{.transform = DxfTransform{},
                  .layer = layerOf(raw, context),
                  .byBlock = std::nullopt,
                  .depth = context.depth + 1};
    const std::int64_t aci = integer(b, e, 62, 256);
    if (const DxfPair* rgb = find(b, e, 420)) {
        inner.byBlock = detail::trueColor(rgb->integer());
    } else if (aci == 0) {
        inner.byBlock = context.byBlock;
    } else if (aci == 256) {
        inner.byBlock = m_out.layers[inner.layer].color;
    } else {
        inner.byBlock = detail::aciColor(static_cast<int>(std::abs(aci)));
    }
    ++m_out.report.exploded;
    m_stack.push_back(name);
    const double c = std::cos(rotation);
    const double s = std::sin(rotation);
    for (std::int64_t row = 0; row < rows; ++row) {
        for (std::int64_t column = 0; column < columns; ++column) {
            const double dx = static_cast<double>(column) * columnStep;
            const double dy = static_cast<double>(row) * rowStep;
            const Vec3 place = at + Vec3((c * dx) - (s * dy), (s * dx) + (c * dy), 0.0);
            inner.transform = context.transform.after(
                detail::insertTransform(place, scale, rotation, block->second.base, normal));
            for (const RawEntity& entity : block->second.entities) {
                if (auto done = convert(entity, inner); !done) {
                    m_stack.pop_back();
                    return done;
                }
            }
        }
    }
    m_stack.pop_back();
    return {};
}

void Reader::dimension(const RawEntity& raw, const Context& context)
{
    const std::size_t b = raw.begin;
    const std::size_t e = raw.end;
    const std::int64_t flags = integer(b, e, 70, 0);
    const std::int64_t kind = flags & 7;
    if (kind == 6) {
        m_out.report.skip("DIMENSION (ordinate)", CadSkip::Unsupported);
        return;
    }
    const DxfTransform& t = context.transform;
    const Vec3 normal = extrusion(b, e);
    const geom::PlaneFrame frame = geom::planeFrame(normal);
    const double horizontal = -number(b, e, 51, 0.0) * kDegree;
    const Vec3 xOcs = (frame.x * std::cos(horizontal)) + (frame.y * std::sin(horizontal));
    const Vec3 u = t.vector(frame.x);
    const Vec3 v = t.vector(frame.y);
    const Vec3 n = u.cross(v).normalized();
    Vec3 xAxis = t.vector(xOcs);
    xAxis = (xAxis - (n * xAxis.dot(n))).normalized();

    const auto wcs = [&](int code) { return t.point(point(b, e, code)); };
    const auto fromOcs = [&](int code) {
        return t.point(detail::ocsToWcs(point(b, e, code), normal));
    };
    geom::DimensionEntity dim{.normal = n, .xAxis = xAxis};
    switch (kind) {
    case 0:
    case 1: {
        dim.kind = kind == 0 ? geom::DimensionKind::Linear : geom::DimensionKind::Aligned;
        dim.origins = {wcs(13), wcs(14)};
        dim.line = wcs(10);
        if (kind == 0) {
            // The direction of the dimension line, from the x of the OCS.
            const double angle = number(b, e, 50, 0.0) * kDegree;
            const Vec3 along = t.vector((frame.x * std::cos(angle)) + (frame.y * std::sin(angle)));
            dim.rotation = std::atan2(along.dot(n.cross(xAxis)), along.dot(xAxis));
        }
        break;
    }
    case 2: {
        // The arms 13-14 and 10-15; the vertex where they cross.
        const Vec3 a0 = wcs(13);
        const Vec3 a1 = wcs(14);
        const Vec3 b0 = wcs(10);
        const Vec3 b1 = wcs(15);
        const Vec3 da = a1 - a0;
        const Vec3 db = b1 - b0;
        const Vec3 cross = da.cross(db);
        if (cross.squaredNorm() <= 1e-24 * da.squaredNorm() * db.squaredNorm()) {
            m_out.report.skip("DIMENSION", CadSkip::Degenerate);
            return;
        }
        const double s = (b0 - a0).cross(db).dot(cross) / cross.squaredNorm();
        const Vec3 vertex = a0 + (da * s);
        const auto outer = [&](const Vec3& p, const Vec3& q) {
            return (p - vertex).norm() >= (q - vertex).norm() ? p : q;
        };
        dim.kind = geom::DimensionKind::Angular;
        dim.origins = {vertex, outer(a1, a0), outer(b1, b0)};
        dim.line = fromOcs(16);
        break;
    }
    case 5:
        dim.kind = geom::DimensionKind::Angular;
        dim.origins = {wcs(15), wcs(13), wcs(14)};
        dim.line = wcs(10);
        break;
    case 3: {
        const Vec3 p = wcs(15);
        const Vec3 q = wcs(10);
        dim.kind = geom::DimensionKind::Diameter;
        dim.origins = {0.5 * (p + q), p};
        dim.line = fromOcs(11);
        break;
    }
    case 4:
        dim.kind = geom::DimensionKind::Radius;
        dim.origins = {wcs(10), wcs(15)};
        dim.line = fromOcs(11);
        break;
    default:
        m_out.report.skip("DIMENSION", CadSkip::Unsupported);
        return;
    }
    if ((flags & 128) != 0 && find(b, e, 11) != nullptr) {
        dim.textAt = fromOcs(11);
    }
    if (const DxfPair* replaced = find(b, e, 1)) {
        const std::string value = text(replaced->value);
        if (!value.empty() && value != "<>") {
            dim.text = value;
        }
    }
    const DxfPair* style = find(b, e, 3);
    add(std::move(dim), raw, context, style != nullptr ? text(style->trimmed()) : "Standard");
}

} // namespace

tl::expected<geom::CadImport, geom::CadReadError> parseDxf(std::string_view text, double unit,
                                                           const geom::CadProgress& progress)
{
    if (const auto format = geom::cadFormatOf(text.substr(0, 4096)); !format) {
        return tl::unexpected(format.error());
    } else if (*format != geom::CadFormat::Dxf) {
        return tl::unexpected(readError(CadReadReason::WrongFormat, 0,
                                        *format == geom::CadFormat::Step ? "STEP" : "IGES"));
    }
    Reader reader(text, unit, progress);
    return reader.run();
}

tl::expected<geom::CadImport, geom::CadReadError>
readDxf(const std::filesystem::path& file, double unit, const geom::CadProgress& progress)
{
    std::error_code error;
    if (!std::filesystem::is_regular_file(file, error)) {
        return tl::unexpected(readError(CadReadReason::CannotOpen, 0, "not a file"));
    }
    std::ifstream in(file, std::ios::binary);
    if (!in) {
        return tl::unexpected(readError(CadReadReason::CannotOpen, 0, "cannot open the file"));
    }
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    if (in.bad()) {
        return tl::unexpected(readError(CadReadReason::CannotOpen, 0, "cannot read the file"));
    }
    return parseDxf(text, unit, progress);
}

} // namespace fem::io
