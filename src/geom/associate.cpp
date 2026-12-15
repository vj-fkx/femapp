#include <fem/geom/associate.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

// Feature 018, T12 to T15 (design §4.3, §5.3; ADR 0016).

namespace fem::geom {

namespace {

using Kind = Grip::Kind;

std::uint64_t key(EntityId id) noexcept
{
    return static_cast<std::uint64_t>(id);
}

// Design §5.3: the kinds of point that the lineage takes for one another:
// an end of a line is a vertex of the polyline it joined, and back.
int classOf(Kind kind) noexcept
{
    switch (kind) {
    case Kind::End:
    case Kind::Vertex:
    case Kind::Point:
        return 0;
    default:
        return 1 + static_cast<int>(kind);
    }
}

// The arc of a radial anchor: the circle or arc, or the arc piece `index`
// of a polyline.
std::optional<std::pair<Vec3, PlaneFrame>> radialFrame(const Entity& entity, std::size_t index,
                                                       double& radius)
{
    if (const auto* circle = std::get_if<CircleEntity>(&entity.shape)) {
        radius = circle->radius;
        return std::pair{circle->center, planeFrame(circle->normal)};
    }
    if (const auto* arc = std::get_if<ArcEntity>(&entity.shape)) {
        radius = arc->radius;
        return std::pair{arc->center, planeFrame(arc->normal)};
    }
    if (std::holds_alternative<PolylineEntity>(entity.shape)) {
        const std::unique_ptr<Curve> curve = curveOf(entity);
        const auto* polyline = dynamic_cast<const PolylineCurve*>(curve.get());
        if (polyline == nullptr || index >= polyline->pieceCount() || polyline->straight(index)) {
            return std::nullopt;
        }
        const ArcCurve& arc = polyline->arcAt(index);
        radius = arc.radius();
        return std::pair{arc.center(), arc.frame()};
    }
    return std::nullopt;
}

std::optional<Vec3> gripPoint(const Entity& entity, Kind kind, std::size_t index)
{
    for (const Grip& grip : anchorPointsOf(entity)) {
        if (grip.kind == kind && grip.index == index) {
            return grip.point;
        }
    }
    return std::nullopt;
}

std::optional<Vec3> nearestCrossing(const Entity& a, const Entity& b, const Vec3& near, double tol)
{
    const std::unique_ptr<Curve> ca = curveOf(a);
    const std::unique_ptr<Curve> cb = curveOf(b);
    if (ca == nullptr || cb == nullptr) {
        return std::nullopt;
    }
    const CurveIntersection found =
        a.id == b.id ? selfIntersections(*ca, tol) : intersect(*ca, *cb, tol);
    std::optional<Vec3> best;
    for (const CurveCrossing& crossing : found.crossings) {
        if (!best || (crossing.point - near).norm() < (*best - near).norm()) {
            best = crossing.point;
        }
    }
    return best;
}

// --- followDimensions ----------------------------------------------------------

// What the edit did to the entities: the ids it touched, the copies, and
// the lineage, indexed by id once, so that each dimension costs the same
// whatever the size of the edit (NFR-018-02).
class EditFacts
{
public:
    explicit EditFacts(const DrawingEdit& edit)
        : m_edit(edit)
    {
        for (std::size_t i = 0; i < edit.removed.size(); ++i) {
            m_touched.insert(key(edit.removed[i].id));
            m_removed.try_emplace(key(edit.removed[i].id), i);
        }
        for (const Entity& e : edit.added) {
            m_touched.insert(key(e.id));
            m_added.insert(key(e.id));
        }
        for (const auto& [from, to] : edit.copies) {
            m_copies[key(from)].push_back(to);
            m_copied.insert(key(to));
        }
        for (std::size_t i = 0; i < edit.derived.size(); ++i) {
            const Derivation& d = edit.derived[i];
            m_derivations[key(d.entity)].push_back(i);
            for (const EntityId from : d.from) {
                m_derivations[key(from)].push_back(i);
            }
        }
    }

    [[nodiscard]] bool touched(EntityId id) const { return m_touched.contains(key(id)); }
    [[nodiscard]] bool added(EntityId id) const { return m_added.contains(key(id)); }

    [[nodiscard]] const Entity* before(EntityId id) const
    {
        const auto at = m_removed.find(key(id));
        return at != m_removed.end() ? &m_edit.removed[at->second] : nullptr;
    }

    // REQ-018-23: whether `id` is a copy made by the edit, and the copies
    // of `original`.
    [[nodiscard]] bool isCopy(EntityId id) const { return m_copied.contains(key(id)); }
    [[nodiscard]] std::vector<EntityId> copiesOf(EntityId original) const
    {
        const auto at = m_copies.find(key(original));
        return at != m_copies.end() ? at->second : std::vector<EntityId>{};
    }

    // REQ-018-21: the entities that may hold now what `id` held: itself
    // (if it is still there), its pieces, or what absorbed it. Empty when
    // it was not split nor joined (nothing to choose from).
    [[nodiscard]] std::vector<EntityId> lineage(const Drawing& drawing, EntityId id) const
    {
        std::vector<EntityId> out;
        bool related = false;
        const auto at = m_derivations.find(key(id));
        if (at == m_derivations.end()) {
            return out;
        }
        for (const std::size_t index : at->second) {
            const Derivation& d = m_edit.derived[index];
            const bool from = std::ranges::find(d.from, id) != d.from.end();
            // The entity that absorbed others (JOIN keeps the id of one) is
            // its own lineage: its points may be of another kind now.
            if ((d.kind == Derivation::Kind::Joined && (from || d.entity == id)) ||
                (d.kind == Derivation::Kind::Piece && from && d.from.front() == id)) {
                out.push_back(d.entity);
                related = true;
            }
        }
        std::ranges::sort(out, {}, key);
        const auto repeated = std::ranges::unique(out);
        out.erase(repeated.begin(), repeated.end());
        std::erase(out, id);
        if (related && drawing.find(id) != nullptr) {
            out.insert(out.begin(), id);
        }
        std::erase_if(out, [&](EntityId e) { return drawing.find(e) == nullptr; });
        return out;
    }

private:
    const DrawingEdit& m_edit;
    std::unordered_set<std::uint64_t> m_touched;
    std::unordered_set<std::uint64_t> m_added;
    std::unordered_map<std::uint64_t, std::size_t> m_removed; // the first, by id
    std::unordered_map<std::uint64_t, std::vector<EntityId>> m_copies;
    std::unordered_set<std::uint64_t> m_copied;
    // The derivations an id is the entity or a source of.
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> m_derivations;
};

// REQ-018-21: the anchor moved to the candidate whose point of the same
// kind is nearest to where the origin was; std::nullopt when none has one.
std::optional<Anchor> followLineage(const Drawing& drawing, const Anchor& anchor,
                                    const std::vector<EntityId>& entities,
                                    const std::vector<EntityId>& others, const Vec3& was)
{
    double best = std::numeric_limits<double>::infinity();
    std::optional<Anchor> out;
    const auto offer = [&](const Anchor& candidate, const Vec3& p) {
        const double d = (p - was).norm();
        if (d < best) {
            best = d;
            out = candidate;
        }
    };
    for (const EntityId id : entities) {
        const Entity* entity = drawing.find(id);
        if (entity == nullptr) {
            continue;
        }
        switch (anchor.kind) {
        case Anchor::Kind::Grip:
            for (const Grip& grip : anchorPointsOf(*entity)) {
                if (classOf(grip.kind) == classOf(anchor.grip)) {
                    Anchor moved = anchor;
                    moved.entity = id;
                    moved.grip = grip.kind;
                    moved.index = grip.index;
                    offer(moved, grip.point);
                }
            }
            break;
        case Anchor::Kind::Radial: {
            Anchor moved = anchor;
            moved.entity = id;
            if (const auto p = evaluate(drawing, moved, was)) {
                offer(moved, *p);
            }
            break;
        }
        case Anchor::Kind::Intersection:
            for (const EntityId other : others) {
                Anchor moved = anchor;
                moved.entity = id;
                moved.other = other;
                if (const auto p = evaluate(drawing, moved, was)) {
                    offer(moved, *p);
                }
            }
            break;
        }
    }
    return out;
}

// Design §5.3, step 6: the frame the line and the text are kept in: an
// origin and a direction in the plane of the dimension.
struct Frame2
{
    Vec3 origin = Vec3::Zero();
    Vec3 x = Vec3::UnitX();
    Vec3 y = Vec3::UnitY();
};

Frame2 dragFrame(const DimensionEntity& d)
{
    const Vec3 n = d.normal.normalized();
    const auto inPlane = [&](const Vec3& v) { return v - v.dot(n) * n; };
    Frame2 f;
    f.origin = d.origins.front();
    Vec3 x = d.xAxis.normalized();
    if ((d.kind == DimensionKind::Aligned && d.origins.size() >= 2) ||
        (d.kind == DimensionKind::Angular && d.origins.size() >= 3)) {
        x = inPlane(d.origins[1] - d.origins[0]);
    }
    if (!(x.norm() > 0.0)) {
        x = d.xAxis;
    }
    f.x = x.normalized();
    f.y = n.cross(f.x);
    return f;
}

Vec3 carried(const Vec3& p, const Frame2& from, const Frame2& to)
{
    const Vec3 d = p - from.origin;
    return to.origin + d.dot(from.x) * to.x + d.dot(from.y) * to.y +
           (p - from.origin).dot(from.x.cross(from.y)) * to.x.cross(to.y);
}

} // namespace

std::vector<Grip> anchorPointsOf(const Entity& entity)
{
    std::vector<Grip> out = gripsOf(entity);
    if (std::holds_alternative<PolylineEntity>(entity.shape)) {
        const std::unique_ptr<Curve> curve = curveOf(entity);
        const auto* polyline = dynamic_cast<const PolylineCurve*>(curve.get());
        if (polyline != nullptr) {
            const auto parameters = polyline->parameters();
            for (std::size_t k = 0; k < polyline->pieceCount(); ++k) {
                out.push_back(
                    Grip{.kind = Kind::Mid,
                         .index = k,
                         .point = polyline->point((parameters[k] + parameters[k + 1]) / 2.0)});
                if (!polyline->straight(k)) {
                    out.push_back(Grip{
                        .kind = Kind::Center, .index = k, .point = polyline->arcAt(k).center()});
                }
            }
        }
    } else if (std::holds_alternative<ArcEntity>(entity.shape)) {
        const std::unique_ptr<Curve> curve = curveOf(entity);
        const Interval domain = curve->domain();
        out.push_back(
            Grip{.kind = Kind::Mid, .point = curve->point((domain.t0 + domain.t1) / 2.0)});
    } else if (std::holds_alternative<EllipseEntity>(entity.shape) ||
               std::holds_alternative<SplineEntity>(entity.shape)) {
        const std::unique_ptr<Curve> curve = curveOf(entity);
        if (curve != nullptr && !curve->closed()) {
            out.push_back(
                Grip{.kind = Kind::End, .index = 0, .point = curve->point(curve->domain().t0)});
            out.push_back(
                Grip{.kind = Kind::End, .index = 1, .point = curve->point(curve->domain().t1)});
        }
    }
    return out;
}

std::optional<Anchor> anchorAt(const Drawing& drawing, const SnapSource& snap, const Vec3& point)
{
    // REQ-019-24: nor on the edges of a region, which only snap;
    // REQ-019b-21: nor on those of a solid.
    const Entity* entity = drawing.find(snap.entity);
    if (entity == nullptr || isLeftOutByCuts(*entity)) {
        return std::nullopt;
    }
    switch (snap.mode) {
    case SnapMode::Intersection: {
        if (!snap.other) {
            return std::nullopt;
        }
        const Entity* other = drawing.find(*snap.other);
        if (other == nullptr || isLeftOutByCuts(*other)) {
            return std::nullopt;
        }
        return Anchor{
            .kind = Anchor::Kind::Intersection, .entity = snap.entity, .other = *snap.other};
    }
    case SnapMode::Endpoint:
    case SnapMode::Midpoint:
    case SnapMode::Center: {
        const double tol = drawing.tolerance();
        std::optional<Anchor> best;
        double nearest = std::numeric_limits<double>::infinity();
        for (const Grip& grip : anchorPointsOf(*entity)) {
            const double d = (grip.point - point).norm();
            if (d <= tol && d < nearest) {
                nearest = d;
                best = Anchor{.kind = Anchor::Kind::Grip,
                              .entity = snap.entity,
                              .grip = grip.kind,
                              .index = grip.index};
            }
        }
        return best;
    }
    default:
        return std::nullopt;
    }
}

std::optional<Anchor> radialAnchor(const Drawing& drawing, EntityId id, const Vec3& point)
{
    const Entity* entity = drawing.find(id);
    if (entity == nullptr) {
        return std::nullopt;
    }
    std::size_t index = 0;
    if (std::holds_alternative<PolylineEntity>(entity->shape)) {
        const std::unique_ptr<Curve> curve = curveOf(*entity);
        const auto* polyline = dynamic_cast<const PolylineCurve*>(curve.get());
        if (polyline == nullptr) {
            return std::nullopt;
        }
        index = polyline->locate(closestPoint(*curve, point, drawing.tolerance()).t).piece;
    }
    double radius = 0.0;
    const auto frame = radialFrame(*entity, index, radius);
    if (!frame) {
        return std::nullopt;
    }
    const Vec3 d = point - frame->first;
    return Anchor{.kind = Anchor::Kind::Radial,
                  .entity = id,
                  .index = index,
                  .angle = std::atan2(d.dot(frame->second.y), d.dot(frame->second.x))};
}

std::optional<Vec3> evaluate(const Drawing& drawing, const Anchor& anchor, const Vec3& near)
{
    const Entity* entity = drawing.find(anchor.entity);
    if (entity == nullptr || isDimension(*entity)) {
        return std::nullopt;
    }
    switch (anchor.kind) {
    case Anchor::Kind::Grip:
        return gripPoint(*entity, anchor.grip, anchor.index);
    case Anchor::Kind::Intersection: {
        const Entity* other = drawing.find(anchor.other);
        if (other == nullptr || isDimension(*other)) {
            return std::nullopt;
        }
        return nearestCrossing(*entity, *other, near, drawing.tolerance());
    }
    case Anchor::Kind::Radial: {
        double radius = 0.0;
        const auto frame = radialFrame(*entity, anchor.index, radius);
        if (!frame) {
            return std::nullopt;
        }
        return frame->first + radius * (std::cos(anchor.angle) * frame->second.x +
                                        std::sin(anchor.angle) * frame->second.y);
    }
    }
    return std::nullopt;
}

Followed followDimensions(const Drawing& drawing, const DrawingEdit& edit)
{
    Followed out;
    const EditFacts facts(edit);
    const double tol = drawing.tolerance();

    // 1. The dimensions to look at: those of the edit, and those with an
    // anchor on an entity it touched (NFR-018-02).
    std::vector<EntityId> dimensions;
    std::unordered_set<std::uint64_t> seen;
    const auto consider = [&](EntityId id) {
        if (seen.insert(key(id)).second) {
            dimensions.push_back(id);
        }
    };
    for (const Entity& e : edit.added) {
        if (isDimension(e)) {
            consider(e.id);
        }
    }
    for (const auto* list : {&edit.removed, &edit.added}) {
        for (const Entity& e : *list) {
            for (const EntityId d : drawing.dimensionsOn(e.id)) {
                consider(d);
            }
        }
    }

    for (const EntityId id : dimensions) {
        const Entity* current = drawing.find(id);
        if (current == nullptr || !isDimension(*current)) {
            continue;
        }
        const auto& now = std::get<DimensionEntity>(current->shape);
        const Entity* old = facts.before(id);
        const auto& was =
            old != nullptr && isDimension(*old) ? std::get<DimensionEntity>(old->shape) : now;
        DimensionEntity d = now;
        d.anchors.resize(d.origins.size());
        const bool mine = facts.added(id);
        bool lost = false;

        // 2. A copy holds on to the copies of its entities (REQ-018-23);
        // without them it lets go.
        if (mine && facts.isCopy(id)) {
            for (std::size_t i = 0; i < d.anchors.size(); ++i) {
                std::optional<Anchor>& anchor = d.anchors[i];
                if (!anchor) {
                    continue;
                }
                std::optional<Anchor> best;
                double nearest = std::numeric_limits<double>::infinity();
                for (const EntityId copy : facts.copiesOf(anchor->entity)) {
                    std::vector<EntityId> others{anchor->other};
                    if (anchor->kind == Anchor::Kind::Intersection) {
                        others = facts.copiesOf(anchor->other);
                    }
                    for (const EntityId other : others) {
                        Anchor moved = *anchor;
                        moved.entity = copy;
                        moved.other = other;
                        const auto p = evaluate(drawing, moved, d.origins[i]);
                        if (p && (*p - d.origins[i]).norm() < nearest) {
                            nearest = (*p - d.origins[i]).norm();
                            best = moved;
                        }
                    }
                }
                anchor = best;
            }
        }

        bool moved = false;
        for (std::size_t i = 0; i < d.anchors.size(); ++i) {
            std::optional<Anchor>& anchor = d.anchors[i];
            if (!anchor) {
                continue;
            }
            const bool entityTouched =
                facts.touched(anchor->entity) ||
                (anchor->kind == Anchor::Kind::Intersection && facts.touched(anchor->other));
            if (!entityTouched && !mine) {
                continue;
            }
            const Vec3 previous = i < was.origins.size() ? was.origins[i] : d.origins[i];
            // 3. The lineage of a split, joined or gone entity.
            const std::vector<EntityId> entities = facts.lineage(drawing, anchor->entity);
            const std::vector<EntityId> others = anchor->kind == Anchor::Kind::Intersection
                                                     ? facts.lineage(drawing, anchor->other)
                                                     : std::vector<EntityId>{};
            if (!entities.empty() || !others.empty()) {
                const std::vector<EntityId> a =
                    entities.empty() ? std::vector<EntityId>{anchor->entity} : entities;
                const std::vector<EntityId> b =
                    others.empty() ? std::vector<EntityId>{anchor->other} : others;
                anchor = followLineage(drawing, *anchor, a, b, previous);
                if (!anchor) {
                    lost = true;
                    continue;
                }
            }
            // 4. The point it holds now; gone, the origin stays and lets go.
            const std::optional<Vec3> p = evaluate(drawing, *anchor, previous);
            if (!p) {
                anchor.reset();
                lost = true;
                continue;
            }
            // 5. A dimension moved without its entity lets go of it.
            if (mine && !entityTouched) {
                if ((*p - d.origins[i]).norm() > tol) {
                    anchor.reset();
                }
                continue;
            }
            if ((*p - d.origins[i]).norm() > tol) {
                d.origins[i] = *p;
                moved = true;
            }
        }

        // 6. The line and the text go with the origins.
        if (moved) {
            const Frame2 from = dragFrame(now);
            const Frame2 to = dragFrame(d);
            d.line = carried(now.line, from, to);
            if (d.textAt) {
                d.textAt = carried(*now.textAt, from, to);
            }
        }

        // 7. Drawn again with its style.
        refreshGraphics(d, styleOf(drawing, d));
        if (d == now) {
            continue;
        }
        if (lost) {
            ++out.disassociated;
        }
        Entity after = *current;
        after.shape = std::move(d);
        out.edit.removed.push_back(*current);
        out.edit.added.push_back(std::move(after));
    }
    return out;
}

} // namespace fem::geom
