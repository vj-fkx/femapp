#include <fem/setup/follow_entities.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace fem::setup {

namespace {

bool names(const Targets& targets, geom::EntityId id)
{
    return std::ranges::find(targets.entities, id) != targets.entities.end();
}

void addOnce(std::vector<geom::EntityId>& ids, geom::EntityId id)
{
    if (std::ranges::find(ids, id) == ids.end()) {
        ids.push_back(id);
    }
}

// The items acting at the ends of a bar.
bool atEnds(const Item& item)
{
    return std::holds_alternative<ConnectionItem>(item) ||
           std::holds_alternative<OffsetItem>(item) || std::holds_alternative<WarpingEndItem>(item);
}

// The items with targets, copied, and whether each changed.
struct Working
{
    std::vector<Item> items;
    std::vector<const Item*> before;
    std::vector<bool> changed;

    explicit Working(const Document& document)
    {
        for (const Item& item : document.items()) {
            if (targetsOf(item) != nullptr) {
                items.push_back(item);
                before.push_back(&item);
            }
        }
        changed.assign(items.size(), false);
    }

    // The indices of the items naming `id`.
    [[nodiscard]] std::vector<std::size_t> naming(geom::EntityId id) const
    {
        std::vector<std::size_t> out;
        for (std::size_t i = 0; i < items.size(); ++i) {
            if (names(*targetsOf(items[i]), id)) {
                out.push_back(i);
            }
        }
        return out;
    }

    void append(std::size_t i, geom::EntityId id)
    {
        Targets& t = *targetsOf(items[i]);
        if (!names(t, id)) {
            t.entities.push_back(id);
            changed[i] = true;
        }
    }

    // REQ-026-23, REQ-035-06: the copy of a solid, of a surface or of a swept
    // region goes into the items that name the original, with the same faces
    // and edges.
    void copy(geom::EntityId original, geom::EntityId copied, const geom::Drawing& drawing)
    {
        const geom::Entity* entity = drawing.find(copied);
        if (entity == nullptr) {
            return;
        }
        const auto* region = std::get_if<geom::RegionEntity>(&entity->shape);
        if (!std::holds_alternative<geom::SolidEntity>(entity->shape) &&
            !std::holds_alternative<geom::SurfaceEntity>(entity->shape) &&
            (region == nullptr || !region->mesh.sweep)) {
            return;
        }
        for (std::size_t i = 0; i < items.size(); ++i) {
            Targets& t = *targetsOf(items[i]);
            if (names(t, original)) {
                append(i, copied);
            }
            std::vector<SolidFaceTarget> fresh;
            for (const SolidFaceTarget& f : t.solidFaces) {
                const SolidFaceTarget own{.solid = copied, .face = f.face};
                if (f.solid == original &&
                    std::ranges::find(t.solidFaces, own) == t.solidFaces.end()) {
                    fresh.push_back(own);
                }
            }
            if (!fresh.empty()) {
                t.solidFaces.insert(t.solidFaces.end(), fresh.begin(), fresh.end());
                changed[i] = true;
            }
            std::vector<SurfaceEdgeTarget> edges;
            for (const SurfaceEdgeTarget& e : t.surfaceEdges) {
                const SurfaceEdgeTarget own{.surface = copied, .edge = e.edge};
                if (e.surface == original &&
                    std::ranges::find(t.surfaceEdges, own) == t.surfaceEdges.end()) {
                    edges.push_back(own);
                }
            }
            if (!edges.empty()) {
                t.surfaceEdges.insert(t.surfaceEdges.end(), edges.begin(), edges.end());
                changed[i] = true;
            }
        }
    }

    // REQ-026-23: the solid face targets through the Faces derivations, read
    // as they were: every one of them gives its places after the edit, or
    // stays as a lost face of the first solid made of its own. REQ-035-06: so
    // does every surface edge target on it, whose edges have new numbers.
    void moveFaces(std::span<const geom::Derivation> derived, std::vector<geom::EntityId>& lost)
    {
        std::map<std::uint64_t, geom::EntityId> results;
        std::map<std::pair<std::uint64_t, int>, std::vector<SolidFaceTarget>> places;
        for (const geom::Derivation& d : derived) {
            if (d.kind != geom::Derivation::Kind::Faces || d.from.empty()) {
                continue;
            }
            const auto from = static_cast<std::uint64_t>(d.from.front());
            results.try_emplace(from, d.entity);
            for (const auto& [old, now] : d.faces) {
                places[{from, old}].push_back({.solid = d.entity, .face = now});
            }
        }
        if (results.empty()) {
            return;
        }
        for (std::size_t i = 0; i < items.size(); ++i) {
            Targets& t = *targetsOf(items[i]);
            std::vector<SolidFaceTarget> out;
            const auto add = [&out](const SolidFaceTarget& f) {
                if (std::ranges::find(out, f) == out.end()) {
                    out.push_back(f);
                }
            };
            for (const SolidFaceTarget& f : t.solidFaces) {
                const auto key = static_cast<std::uint64_t>(f.solid);
                const auto result = results.find(key);
                if (result == results.end()) {
                    add(f);
                    continue;
                }
                if (const auto to = places.find({key, f.face}); to != places.end()) {
                    std::ranges::for_each(to->second, add);
                    continue;
                }
                add({.solid = result->second, .face = kLostFace});
                if (f.face != kLostFace) { // else lost, and told, in an earlier edit
                    addOnce(lost, result->second);
                }
            }
            if (out != t.solidFaces) {
                t.solidFaces = std::move(out);
                changed[i] = true;
            }
            std::vector<SurfaceEdgeTarget> edges;
            for (SurfaceEdgeTarget e : t.surfaceEdges) {
                const auto result = results.find(static_cast<std::uint64_t>(e.surface));
                if (result != results.end()) {
                    if (e.edge != kLostEdge) { // else told in an earlier edit
                        addOnce(lost, result->second);
                    }
                    e = {.surface = result->second, .edge = kLostEdge};
                }
                if (std::ranges::find(edges, e) == edges.end()) {
                    edges.push_back(e);
                }
            }
            if (edges != t.surfaceEdges) {
                t.surfaceEdges = std::move(edges);
                changed[i] = true;
            }
        }
    }

    // REQ-024-10: the loops of `region` were reversed: edge i of n is now
    // n - 1 - i in every region edge target on it, and in the walls of its
    // sweep (REQ-026-23): the face 2 + k is that of the edge k of all loops.
    void reverse(geom::EntityId region, const geom::Drawing& drawing)
    {
        const geom::Entity* entity = drawing.find(region);
        const auto* shape =
            entity != nullptr ? std::get_if<geom::RegionEntity>(&entity->shape) : nullptr;
        if (shape == nullptr) {
            return;
        }
        for (std::size_t i = 0; i < items.size(); ++i) {
            for (RegionEdgeTarget& t : targetsOf(items[i])->regionEdges) {
                if (t.region != region || t.loop < 0 ||
                    static_cast<std::size_t>(t.loop) >= shape->loops.size()) {
                    continue;
                }
                const auto n =
                    static_cast<int>(shape->loops[static_cast<std::size_t>(t.loop)].size());
                if (t.edge >= 0 && t.edge < n) {
                    t.edge = n - 1 - t.edge;
                    changed[i] = true;
                }
            }
            for (SolidFaceTarget& t : targetsOf(items[i])->solidFaces) {
                int first = 2;
                for (const geom::RegionLoop& loop : shape->loops) {
                    const auto n = static_cast<int>(loop.size());
                    if (t.solid == region && t.face >= first && t.face < first + n) {
                        t.face = first + (first + n - 1 - t.face);
                        changed[i] = true;
                        break;
                    }
                    first += n;
                }
            }
        }
    }

    void erase(std::size_t i, geom::EntityId id)
    {
        Targets& t = *targetsOf(items[i]);
        if (std::erase(t.entities, id) > 0) {
            changed[i] = true;
        }
    }
};

} // namespace

Followed followEntities(const Document& document, std::span<const geom::Derivation> derived,
                        const geom::Drawing* drawing,
                        std::span<const std::pair<geom::EntityId, geom::EntityId>> copies)
{
    Working w(document);
    Followed out;
    // Before the derivations: a copy may be Reversed.
    if (drawing != nullptr) {
        for (const auto& [original, copied] : copies) {
            w.copy(original, copied, *drawing);
        }
    }
    for (const geom::Derivation& d : derived) {
        if (d.kind == geom::Derivation::Kind::Reversed) {
            if (drawing != nullptr) {
                w.reverse(d.entity, *drawing);
            }
            continue;
        }
        if (d.from.empty()) {
            continue;
        }
        switch (d.kind) {
        case geom::Derivation::Kind::Piece:
            for (const std::size_t i : w.naming(d.from.front())) {
                w.append(i, d.entity);
                if (atEnds(w.items[i])) {
                    addOnce(out.report.endDetails, d.from.front());
                }
            }
            break;
        case geom::Derivation::Kind::Joined: {
            const std::vector<std::size_t> kept = w.naming(d.entity);
            for (const geom::EntityId absorbed : d.from) {
                const std::vector<std::size_t> own = w.naming(absorbed);
                // Only one with items of its own loses them.
                if (!own.empty() && own != kept) {
                    addOnce(out.report.lostAssignments, absorbed);
                }
                for (const std::size_t i : own) {
                    w.erase(i, absorbed);
                }
            }
            break;
        }
        case geom::Derivation::Kind::Reversed:
        case geom::Derivation::Kind::Faces: // all at once, below
            break;
        case geom::Derivation::Kind::Bridge:
            if (d.from.size() < 2) {
                break;
            }
            for (const std::size_t i : w.naming(d.from[0])) {
                if (names(*targetsOf(w.items[i]), d.from[1])) {
                    w.append(i, d.entity);
                }
            }
            break;
        }
    }
    w.moveFaces(derived, out.report.lostFaces);
    for (std::size_t i = 0; i < w.items.size(); ++i) {
        if (w.changed[i]) {
            out.edit.removed.push_back(*w.before[i]);
            out.edit.added.push_back(w.items[i]);
        }
    }
    return out;
}

} // namespace fem::setup
