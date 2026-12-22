#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>
#include <ranges>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom {

namespace {

std::uint64_t key(EntityId id) noexcept
{
    return static_cast<std::uint64_t>(id);
}

std::uint32_t key(DimStyleId id) noexcept
{
    return static_cast<std::uint32_t>(id);
}

// REQ-018-33: the edit changes what the mesh and the results depend on:
// entities that are not dimensions, or the layers.
bool changesGeometry(const DrawingEdit& edit)
{
    const auto geometric = [](const Entity& e) { return !isDimension(e); };
    return std::ranges::any_of(edit.removed, geometric) ||
           std::ranges::any_of(edit.added, geometric) || !edit.layersRemoved.empty() ||
           !edit.layersAdded.empty() || edit.current.has_value() ||
           edit.meshSettings.has_value(); // REQ-028-13: the mesh depends on its order
}

// The entities an anchor holds on to.
template <typename F>
void forEachAnchored(const Entity& entity, const F& f)
{
    const auto* dimension = std::get_if<DimensionEntity>(&entity.shape);
    if (dimension == nullptr) {
        return;
    }
    for (const std::optional<Anchor>& anchor : dimension->anchors) {
        if (!anchor) {
            continue;
        }
        f(anchor->entity);
        if (anchor->kind == Anchor::Kind::Intersection) {
            f(anchor->other);
        }
    }
}

std::uint32_t key(LayerId id) noexcept
{
    return static_cast<std::uint32_t>(id);
}

std::uint32_t key(UcsId id) noexcept
{
    return static_cast<std::uint32_t>(id);
}

char lower(char c) noexcept
{
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

bool sameName(std::string_view a, std::string_view b) noexcept
{
    return std::ranges::equal(a, b, {}, lower, lower);
}

// Folds the changes of `next` into `mine`, as DrawingEdit::append does with
// the entities: what this edit put in and `next` takes out again just goes.
template <typename T, typename Id>
void fold(std::vector<T>& removed, std::vector<T>& added, const std::vector<T>& nextRemoved,
          const std::vector<T>& nextAdded, Id T::* id)
{
    for (const T& item : nextRemoved) {
        const auto created = std::ranges::find(added, item.*id, id);
        if (created != added.end()) {
            added.erase(created);
        } else {
            removed.push_back(item);
        }
    }
    added.insert(added.end(), nextAdded.begin(), nextAdded.end());
}

constexpr double kRelativeTolerance = 1e-9;

// Design §5.3: the sag of the approximation of a general curve, as a part of
// the diagonal of its box.
constexpr double kRelativeSag = 1e-3;

// The curve of an entity, or nullptr for a point and for a polyline of fewer
// than two vertices (which has no pieces).
std::unique_ptr<Curve> curveOfEntity(const Entity& entity)
{
    const auto* polyline = std::get_if<PolylineEntity>(&entity.shape);
    if (polyline != nullptr && polyline->vertices.size() < 2) {
        return nullptr;
    }
    return curveOf(entity);
}

// REQ-015-06, design §5.5: the points of the approximation of a curve, in
// order. The straight curves give their vertices exactly (a closed polyline
// back to the first), the others the points of tessellate with chords
// within `sag` (design 016 §5.7), or within the relative sag of the 015 of
// the diagonal of their box without one.
std::vector<Vec3> approximationOf(const Curve& curve, std::optional<double> sag = std::nullopt)
{
    switch (curve.kind()) {
    case CurveKind::Line: {
        const auto& line = static_cast<const LineCurve&>(curve);
        return {line.start(), line.end()};
    }
    case CurveKind::Polyline: {
        const auto& polyline = static_cast<const PolylineCurve&>(curve);
        if (polyline.hasArcs()) {
            break; // the arc pieces by tessellate
        }
        std::vector<Vec3> points(polyline.vertices().begin(), polyline.vertices().end());
        if (polyline.closed()) {
            points.push_back(polyline.vertices().front());
        }
        return points;
    }
    case CurveKind::Arc:
    case CurveKind::Ellipse:
    case CurveKind::Spline:
    case CurveKind::Other:
        break;
    }
    const Interval d = curve.domain();
    if (!sag) {
        const Box box = curve.box();
        sag = kRelativeSag * (box.max - box.min).norm();
    }
    if (!(*sag > 0.0) || !std::isfinite(*sag)) {
        return {curve.point(d.t0), curve.point(d.t1)};
    }
    std::vector<Vec3> points;
    for (const double t : tessellate(curve, *sag)) {
        points.push_back(curve.point(t));
    }
    return points;
}

// REQ-016-28: the extremities of a curve: the vertices of a line or a
// polyline; the ends of the others (only the start of a closed one).
std::vector<Vec3> extremitiesOf(const Curve& curve)
{
    switch (curve.kind()) {
    case CurveKind::Line: {
        const auto& line = static_cast<const LineCurve&>(curve);
        return {line.start(), line.end()};
    }
    case CurveKind::Polyline: {
        const auto& polyline = static_cast<const PolylineCurve&>(curve);
        return {polyline.vertices().begin(), polyline.vertices().end()};
    }
    case CurveKind::Arc:
    case CurveKind::Ellipse:
    case CurveKind::Spline:
    case CurveKind::Other:
        break;
    }
    const Interval d = curve.domain();
    if (curve.closed()) {
        return {curve.point(d.t0)};
    }
    return {curve.point(d.t0), curve.point(d.t1)};
}

// The box of an entity: its points for a point, a line and a straight
// polyline (no curve to build, NFR-015-02), the box of its curve otherwise.
std::optional<Box> boxOfEntity(const Entity& entity)
{
    // REQ-019b-01: a solid by its own box.
    if (const auto* solid = std::get_if<SolidEntity>(&entity.shape)) {
        return solidBox(*solid);
    }
    // REQ-027-01: a surface likewise.
    if (const auto* surface = std::get_if<SurfaceEntity>(&entity.shape)) {
        return solidBox(*surface);
    }
    // REQ-019-12: a region by its edges.
    if (const auto* region = std::get_if<RegionEntity>(&entity.shape)) {
        std::optional<Box> box;
        for (const RegionLoop& loop : region->loops) {
            for (const RegionEdge& edge : loop) {
                const auto part = boxOfEntity(Entity{.id = entity.id, .shape = edgeShape(edge)});
                if (!part) {
                    continue;
                }
                if (!box) {
                    box = part;
                } else {
                    box->min = box->min.cwiseMin(part->min);
                    box->max = box->max.cwiseMax(part->max);
                }
            }
        }
        return box;
    }
    const auto* polyline = std::get_if<PolylineEntity>(&entity.shape);
    const bool straight =
        std::holds_alternative<PointEntity>(entity.shape) ||
        std::holds_alternative<LineEntity>(entity.shape) ||
        (polyline != nullptr &&
         std::ranges::all_of(polyline->bulges, [](double b) { return b == 0.0; }));
    if (!straight) {
        if (const std::unique_ptr<Curve> curve = curveOfEntity(entity)) {
            return curve->box();
        }
    }
    std::optional<Box> box;
    for (const Vec3& p : verticesOf(entity)) {
        if (!box) {
            box = Box{.min = p, .max = p};
        } else {
            box->min = box->min.cwiseMin(p);
            box->max = box->max.cwiseMax(p);
        }
    }
    return box;
}

} // namespace

void DrawingEdit::append(const DrawingEdit& next)
{
    // Something created (or changed) by this edit is taken out again: it
    // simply no longer appears among the added ones.
    fold(removed, added, next.removed, next.added, &Entity::id);
    fold(layersRemoved, layersAdded, next.layersRemoved, next.layersAdded, &Layer::id);
    if (next.current) {
        current = {current ? current->first : next.current->first, next.current->second};
    }
    fold(stylesRemoved, stylesAdded, next.stylesRemoved, next.stylesAdded, &DimStyle::id);
    fold(ucsRemoved, ucsAdded, next.ucsRemoved, next.ucsAdded, &NamedUcs::id);
    if (next.currentStyle) {
        currentStyle = {currentStyle ? currentStyle->first : next.currentStyle->first,
                        next.currentStyle->second};
    }
    if (next.meshSettings) {
        meshSettings = {meshSettings ? meshSettings->first : next.meshSettings->first,
                        next.meshSettings->second};
    }
    // An entity this edit made and `next` took out for good has no lineage
    // left (one taken out and put back changed keeps it).
    for (const Entity& gone : next.removed) {
        if (std::ranges::find(next.added, gone.id, &Entity::id) == next.added.end()) {
            std::erase_if(derived, [&gone](const Derivation& d) { return d.entity == gone.id; });
            std::erase_if(copies, [&gone](const auto& c) { return c.second == gone.id; });
        }
    }
    derived.insert(derived.end(), next.derived.begin(), next.derived.end());
    copies.insert(copies.end(), next.copies.begin(), next.copies.end());
}

EntityId Drawing::nextId() noexcept
{
    return EntityId{++m_lastId};
}

const Entity* Drawing::find(EntityId id) const
{
    const auto found = m_index.find(key(id));
    return found == m_index.end() ? nullptr : &m_entities[found->second];
}

const Layer* Drawing::findLayer(LayerId id) const
{
    const auto found = std::ranges::lower_bound(m_layers, key(id), {},
                                                [](const Layer& layer) { return key(layer.id); });
    return (found != m_layers.end() && found->id == id) ? &*found : nullptr;
}

const Layer* Drawing::findLayer(std::string_view name) const
{
    const auto found = std::ranges::find_if(
        m_layers, [name](const Layer& layer) { return sameName(layer.name, name); });
    return found == m_layers.end() ? nullptr : &*found;
}

const DimStyle* Drawing::findDimStyle(DimStyleId id) const
{
    const auto at = std::ranges::lower_bound(m_dimStyles, key(id), {},
                                             [](const DimStyle& s) { return key(s.id); });
    return at != m_dimStyles.end() && at->id == id ? &*at : nullptr;
}

const DimStyle* Drawing::findDimStyle(std::string_view name) const
{
    const auto at = std::ranges::find_if(
        m_dimStyles, [name](const DimStyle& s) { return sameName(s.name, name); });
    return at != m_dimStyles.end() ? &*at : nullptr;
}

DimStyleId Drawing::nextDimStyleId() noexcept
{
    return DimStyleId{++m_lastDimStyleId};
}

const NamedUcs* Drawing::findUcs(UcsId id) const
{
    const auto at = std::ranges::lower_bound(m_namedUcs, key(id), {},
                                             [](const NamedUcs& u) { return key(u.id); });
    return at != m_namedUcs.end() && at->id == id ? &*at : nullptr;
}

const NamedUcs* Drawing::findUcs(std::string_view name) const
{
    const auto at = std::ranges::find_if(
        m_namedUcs, [name](const NamedUcs& u) { return sameName(u.name, name); });
    return at != m_namedUcs.end() ? &*at : nullptr;
}

UcsId Drawing::nextUcsId() noexcept
{
    return UcsId{++m_lastUcsId};
}

std::span<const EntityId> Drawing::dimensionsOn(EntityId entity) const
{
    const auto found = m_dimensionsOn.find(key(entity));
    if (found == m_dimensionsOn.end()) {
        return {};
    }
    return found->second;
}

LayerId Drawing::nextLayerId() noexcept
{
    return LayerId{++m_lastLayerId};
}

Color Drawing::colorOf(const Entity& entity) const
{
    if (entity.color) {
        return *entity.color;
    }
    const Layer* layer = findLayer(entity.layer);
    assert(layer != nullptr);
    return layer != nullptr ? layer->color : Color{};
}

bool Drawing::visible(const Entity& entity) const
{
    const Layer* layer = findLayer(entity.layer);
    return layer != nullptr && layer->visible;
}

bool Drawing::editable(const Entity& entity) const
{
    const Layer* layer = findLayer(entity.layer);
    return layer != nullptr && layer->visible && !layer->locked;
}

std::optional<Box> Drawing::bounds() const
{
    std::optional<Box> box;
    for (const Entity& entity : m_entities) {
        const std::optional<Box> b = boxOfEntity(entity);
        if (!b) {
            continue;
        }
        if (!box) {
            box = b;
        } else {
            box->min = box->min.cwiseMin(b->min);
            box->max = box->max.cwiseMax(b->max);
        }
    }
    return box;
}

double Drawing::tolerance() const
{
    const auto box = bounds();
    const double size = box ? (box->max - box->min).norm() : 0.0;
    return kRelativeTolerance * std::max(1.0, size);
}

void Drawing::apply(const DrawingEdit& edit)
{
    for (const Entity& entity : edit.removed) {
        erase(entity.id);
    }
    for (const Entity& entity : edit.added) {
        insert(entity);
    }
    for (const Layer& layer : edit.layersRemoved) {
        eraseLayer(layer.id);
    }
    for (const Layer& layer : edit.layersAdded) {
        insertLayer(layer);
    }
    if (edit.current) {
        m_currentLayer = edit.current->second;
    }
    for (const DimStyle& style : edit.stylesRemoved) {
        eraseStyle(style.id);
    }
    for (const DimStyle& style : edit.stylesAdded) {
        insertStyle(style);
    }
    if (edit.currentStyle) {
        m_currentDimStyle = edit.currentStyle->second;
    }
    for (const NamedUcs& ucs : edit.ucsRemoved) {
        eraseUcs(ucs.id);
    }
    for (const NamedUcs& ucs : edit.ucsAdded) {
        insertUcs(ucs);
    }
    if (edit.meshSettings) {
        m_meshSettings = edit.meshSettings->second;
    }
    m_earlier.push_back(m_revision);
    m_revision = ++m_lastRevision;
    m_earlierGeometry.push_back(m_geometryRevision);
    if (changesGeometry(edit)) {
        m_geometryRevision = ++m_lastGeometryRevision;
    }
}

void Drawing::revert(const DrawingEdit& edit)
{
    for (const Entity& entity : edit.added) {
        erase(entity.id);
    }
    for (const Entity& entity : edit.removed) {
        insert(entity);
    }
    for (const Layer& layer : edit.layersAdded) {
        eraseLayer(layer.id);
    }
    for (const Layer& layer : edit.layersRemoved) {
        insertLayer(layer);
    }
    if (edit.current) {
        m_currentLayer = edit.current->first;
    }
    for (const DimStyle& style : edit.stylesAdded) {
        eraseStyle(style.id);
    }
    for (const DimStyle& style : edit.stylesRemoved) {
        insertStyle(style);
    }
    if (edit.currentStyle) {
        m_currentDimStyle = edit.currentStyle->first;
    }
    for (const NamedUcs& ucs : edit.ucsAdded) {
        eraseUcs(ucs.id);
    }
    for (const NamedUcs& ucs : edit.ucsRemoved) {
        insertUcs(ucs);
    }
    if (edit.meshSettings) {
        m_meshSettings = edit.meshSettings->first;
    }
    if (m_earlier.empty()) {
        m_revision = ++m_lastRevision; // not the inverse of an apply here
    } else {
        m_revision = m_earlier.back();
        m_earlier.pop_back();
    }
    if (m_earlierGeometry.empty()) {
        if (changesGeometry(edit)) {
            m_geometryRevision = ++m_lastGeometryRevision;
        }
    } else {
        m_geometryRevision = m_earlierGeometry.back();
        m_earlierGeometry.pop_back();
    }
}

void Drawing::foldApplies(std::size_t applies, bool empty)
{
    const std::size_t n = std::min(applies, m_earlier.size());
    if (n == 0) {
        return;
    }
    const std::size_t first = m_earlier.size() - n;
    if (empty) {
        m_revision = m_earlier[first];
        m_earlier.resize(first);
        m_geometryRevision = m_earlierGeometry[first];
        m_earlierGeometry.resize(first);
    } else {
        m_earlier.resize(first + 1);
        m_earlierGeometry.resize(first + 1);
    }
}

void Drawing::restore(std::vector<Entity> entities, std::uint64_t lastId)
{
    restore(std::move(entities), {Layer{}}, LayerId{}, lastId);
}

void Drawing::restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                      std::uint64_t lastId)
{
    restore(std::move(entities), std::move(layers), current, {DimStyle{}}, DimStyleId{}, lastId);
}

void Drawing::restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                      std::vector<DimStyle> styles, DimStyleId currentStyle, std::uint64_t lastId)
{
    restore(std::move(entities), std::move(layers), current, std::move(styles), currentStyle,
            lastId, UcsTable{}, false);
}

void Drawing::restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                      std::vector<DimStyle> styles, DimStyleId currentStyle, std::uint64_t lastId,
                      UcsTable ucs, bool keepRegionSources)
{
    restore(std::move(entities), std::move(layers), current, std::move(styles), currentStyle,
            lastId, std::move(ucs), keepRegionSources, SolidSettings{});
}

void Drawing::restore(std::vector<Entity> entities, std::vector<Layer> layers, LayerId current,
                      std::vector<DimStyle> styles, DimStyleId currentStyle, std::uint64_t lastId,
                      UcsTable ucs, bool keepRegionSources, const SolidSettings& solids)
{
    m_solidSettings = solids;
    m_meshSettings = MeshSettings{};
    std::ranges::sort(ucs.named, {}, [](const NamedUcs& u) { return key(u.id); });
    m_namedUcs = std::move(ucs.named);
    m_lastUcsId = std::max(ucs.lastId, m_namedUcs.empty() ? 0U : key(m_namedUcs.back().id));
    m_currentUcs = ucs.current;
    m_keepRegionSources = keepRegionSources;
    std::ranges::sort(styles, {}, [](const DimStyle& style) { return key(style.id); });
    m_dimStyles = std::move(styles);
    assert(!m_dimStyles.empty() && m_dimStyles.front().id == DimStyleId{});
    m_lastDimStyleId = m_dimStyles.empty() ? 0 : key(m_dimStyles.back().id);
    m_currentDimStyle = currentStyle;
    assert(findDimStyle(currentStyle) != nullptr);
    std::ranges::sort(layers, {}, [](const Layer& layer) { return key(layer.id); });
    m_layers = std::move(layers);
    assert(!m_layers.empty() && m_layers.front().id == LayerId{});
    m_lastLayerId = m_layers.empty() ? 0 : key(m_layers.back().id);
    m_currentLayer = current;
    assert(findLayer(current) != nullptr);
    m_entities = std::move(entities);
    m_index.clear();
    m_index.reserve(m_entities.size());
    m_lastId = lastId;
    m_dimensionsOn.clear();
    for (std::size_t i = 0; i < m_entities.size(); ++i) {
        assert(findLayer(m_entities[i].layer) != nullptr);
        // Design 018 §5.9: the graphics are not saved; they are made again.
        if (auto* dimension = std::get_if<DimensionEntity>(&m_entities[i].shape)) {
            const DimStyle* style = findDimStyle(dimension->style);
            refreshGraphics(*dimension, style != nullptr ? *style : m_dimStyles.front());
        }
        m_index.emplace(key(m_entities[i].id), i);
        m_lastId = std::max(m_lastId, key(m_entities[i].id));
        indexAnchors(m_entities[i]);
    }
    m_earlier.clear();
    m_revision = ++m_lastRevision;
    m_earlierGeometry.clear();
    m_geometryRevision = ++m_lastGeometryRevision;
}

DrawingEdit changeMeshSettings(const Drawing& drawing, const MeshSettings& settings)
{
    DrawingEdit edit;
    if (drawing.meshSettings() != settings) {
        edit.meshSettings = {drawing.meshSettings(), settings};
    }
    return edit;
}

void Drawing::insert(const Entity& entity)
{
    const auto found = m_index.find(key(entity.id));
    if (found != m_index.end()) {
        unindexAnchors(m_entities[found->second]);
        m_entities[found->second] = entity;
        indexAnchors(entity);
        return;
    }
    m_index.emplace(key(entity.id), m_entities.size());
    m_entities.push_back(entity);
    indexAnchors(entity);
    // Ids coming back with an undo never lower the counter.
    m_lastId = std::max(m_lastId, key(entity.id));
}

void Drawing::insertLayer(const Layer& layer)
{
    const auto at = std::ranges::lower_bound(m_layers, key(layer.id), {},
                                             [](const Layer& l) { return key(l.id); });
    if (at != m_layers.end() && at->id == layer.id) {
        *at = layer;
    } else {
        m_layers.insert(at, layer);
    }
    // Ids coming back with an undo never lower the counter.
    m_lastLayerId = std::max(m_lastLayerId, key(layer.id));
}

void Drawing::insertStyle(const DimStyle& style)
{
    const auto at = std::ranges::lower_bound(m_dimStyles, key(style.id), {},
                                             [](const DimStyle& s) { return key(s.id); });
    if (at != m_dimStyles.end() && at->id == style.id) {
        *at = style;
    } else {
        m_dimStyles.insert(at, style);
    }
    m_lastDimStyleId = std::max(m_lastDimStyleId, key(style.id));
}

void Drawing::insertUcs(const NamedUcs& ucs)
{
    const auto at = std::ranges::lower_bound(m_namedUcs, key(ucs.id), {},
                                             [](const NamedUcs& u) { return key(u.id); });
    if (at != m_namedUcs.end() && at->id == ucs.id) {
        *at = ucs;
    } else {
        m_namedUcs.insert(at, ucs);
    }
    m_lastUcsId = std::max(m_lastUcsId, key(ucs.id));
}

void Drawing::eraseUcs(UcsId id)
{
    const auto at = std::ranges::lower_bound(m_namedUcs, key(id), {},
                                             [](const NamedUcs& u) { return key(u.id); });
    if (at != m_namedUcs.end() && at->id == id) {
        m_namedUcs.erase(at);
    }
}

void Drawing::eraseStyle(DimStyleId id)
{
    const auto at = std::ranges::lower_bound(m_dimStyles, key(id), {},
                                             [](const DimStyle& s) { return key(s.id); });
    if (at != m_dimStyles.end() && at->id == id) {
        m_dimStyles.erase(at);
    }
}

void Drawing::indexAnchors(const Entity& entity)
{
    forEachAnchored(entity, [&](EntityId on) {
        std::vector<EntityId>& list = m_dimensionsOn[key(on)];
        if (std::ranges::find(list, entity.id) == list.end()) {
            list.push_back(entity.id);
        }
    });
}

void Drawing::unindexAnchors(const Entity& entity)
{
    forEachAnchored(entity, [&](EntityId on) {
        const auto found = m_dimensionsOn.find(key(on));
        if (found == m_dimensionsOn.end()) {
            return;
        }
        std::erase(found->second, entity.id);
        if (found->second.empty()) {
            m_dimensionsOn.erase(found);
        }
    });
}

void Drawing::eraseLayer(LayerId id)
{
    const auto at =
        std::ranges::lower_bound(m_layers, key(id), {}, [](const Layer& l) { return key(l.id); });
    if (at != m_layers.end() && at->id == id) {
        m_layers.erase(at);
    }
}

void Drawing::erase(EntityId id)
{
    const auto found = m_index.find(key(id));
    if (found == m_index.end()) {
        return;
    }
    const std::size_t index = found->second;
    m_index.erase(found);
    unindexAnchors(m_entities[index]);
    if (index + 1 != m_entities.size()) {
        m_entities[index] = std::move(m_entities.back());
        m_index[key(m_entities[index].id)] = index;
    }
    m_entities.pop_back();
}

namespace {

std::vector<Segment> segmentsOf(const Entity& entity, std::optional<double> sag)
{
    // REQ-018-13: a dimension is drawn and picked by its derived lines.
    if (const auto* dimension = std::get_if<DimensionEntity>(&entity.shape)) {
        std::vector<Segment> segments;
        segments.reserve(dimension->graphics.lines.size());
        for (const auto& [a, b] : dimension->graphics.lines) {
            segments.push_back({.a = a, .b = b, .entity = entity.id});
        }
        return segments;
    }
    // REQ-019-21, 22: a region is drawn and picked by its edges.
    if (const auto* region = std::get_if<RegionEntity>(&entity.shape)) {
        std::vector<Segment> segments;
        for (const RegionLoop& loop : region->loops) {
            for (const RegionEdge& edge : loop) {
                const auto part =
                    segmentsOf(Entity{.id = entity.id, .shape = edgeShape(edge)}, sag);
                segments.insert(segments.end(), part.begin(), part.end());
            }
        }
        return segments;
    }
    const std::unique_ptr<Curve> curve = curveOfEntity(entity);
    if (curve == nullptr) {
        return {};
    }
    const std::vector<Vec3> points = approximationOf(*curve, sag);
    std::vector<Segment> segments;
    segments.reserve(points.size() - 1);
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        segments.push_back({.a = points[i], .b = points[i + 1], .entity = entity.id});
    }
    return segments;
}

} // namespace

std::vector<Segment> segmentsOf(const Entity& entity)
{
    return segmentsOf(entity, std::nullopt);
}

std::vector<Segment> segmentsOf(const Entity& entity, double sag)
{
    if (!(sag > 0.0) || !std::isfinite(sag)) {
        throw std::invalid_argument("segmentsOf: the sag must be finite and positive");
    }
    return segmentsOf(entity, std::optional<double>(sag));
}

std::vector<Vec3> verticesOf(const Entity& entity)
{
    if (const auto* point = std::get_if<PointEntity>(&entity.shape)) {
        return {point->position};
    }
    // The extremities of a line and of a polyline are its points: no curve
    // to build (design §14, NFR-015-02).
    if (const auto* line = std::get_if<LineEntity>(&entity.shape)) {
        return {line->start, line->end};
    }
    if (const auto* polyline = std::get_if<PolylineEntity>(&entity.shape)) {
        return polyline->vertices;
    }
    // A region: the ends of its edges.
    if (const auto* region = std::get_if<RegionEntity>(&entity.shape)) {
        std::vector<Vec3> points;
        for (const RegionLoop& loop : region->loops) {
            for (const RegionEdge& edge : loop) {
                const auto ends = verticesOf(Entity{.id = entity.id, .shape = edgeShape(edge)});
                points.insert(points.end(), ends.begin(), ends.end());
            }
        }
        return points;
    }
    // Every other shape has a curve (curveOf).
    const std::unique_ptr<Curve> curve = curveOfEntity(entity);
    return curve != nullptr ? extremitiesOf(*curve) : std::vector<Vec3>{};
}

Entity translated(const Entity& entity, const Vec3& by, EntityId id)
{
    // REQ-016-29: the layer and the color go with it; normals, angles and
    // the weights and knots of a spline do not change.
    Entity result{.id = id, .shape = entity.shape, .layer = entity.layer, .color = entity.color};
    std::visit(
        [&](auto& shape) {
            using Shape = std::decay_t<decltype(shape)>;
            const auto move = [&](std::vector<Vec3>& points) {
                for (Vec3& p : points) {
                    p += by;
                }
            };
            if constexpr (std::is_same_v<Shape, PointEntity>) {
                shape.position += by;
            } else if constexpr (std::is_same_v<Shape, LineEntity>) {
                shape.start += by;
                shape.end += by;
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                move(shape.vertices);
            } else if constexpr (std::is_same_v<Shape, SplineEntity>) {
                move(shape.controlPoints);
                move(shape.fitPoints);
            } else if constexpr (std::is_same_v<Shape, DimensionEntity>) {
                mapPoints(shape, [&](const Vec3& p) -> Vec3 { return p + by; });
            } else if constexpr (std::is_same_v<Shape, RegionEntity>) {
                mapEdges(shape, [&](const Entity& edge) { return translated(edge, by, id); });
                // REQ-021-23 (ADR 0020): the picked corners go with it.
                move(shape.mesh.corners);
                if (shape.mesh.sweep) { // REQ-026-05
                    shape.mesh.sweep->axisPoint += by;
                }
            } else if constexpr (std::is_same_v<Shape, SolidEntity>) {
                const SolidMeshOptions mesh = shape.mesh; // REQ-026-17
                shape = transformed(shape, Eigen::Affine3d(Eigen::Translation3d(by)));
                shape.mesh = mesh;
            } else if constexpr (std::is_same_v<Shape, SurfaceEntity>) {
                // REQ-027-10: transformed keeps the mesh options.
                shape = transformed(shape, Eigen::Affine3d(Eigen::Translation3d(by)));
            } else {
                // Circle, arc and ellipse.
                shape.center += by;
            }
        },
        result.shape);
    return result;
}

} // namespace fem::geom
