#include <fem/setup/follow_entities.hpp>

#include <algorithm>
#include <cstddef>
#include <optional>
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

    // REQ-024-10: the loops of `region` were reversed: edge i of n is now
    // n - 1 - i in every region edge target on it.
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
                        const geom::Drawing* drawing)
{
    Working w(document);
    Followed out;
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
    for (std::size_t i = 0; i < w.items.size(); ++i) {
        if (w.changed[i]) {
            out.edit.removed.push_back(*w.before[i]);
            out.edit.added.push_back(w.items[i]);
        }
    }
    return out;
}

} // namespace fem::setup
