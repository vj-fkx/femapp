#include <fem/geom/drawing.hpp>

#include <algorithm>
#include <cstddef>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>

// Feature 016, T05 (design §4, §7): the changes of the layer panel as
// drawing edits, with their refusals (REQ-016-22, 24, 27).

namespace fem::geom {

namespace {

tl::unexpected<LayerProblem> refuse(LayerRefusal reason, std::size_t entities = 0)
{
    return tl::unexpected(LayerProblem{.reason = reason, .entities = entities});
}

bool blank(char c) noexcept
{
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
}

std::string_view trimmed(std::string_view name) noexcept
{
    while (!name.empty() && blank(name.front())) {
        name.remove_prefix(1);
    }
    while (!name.empty() && blank(name.back())) {
        name.remove_suffix(1);
    }
    return name;
}

// The refusal of `name` for the layer `self` (nullopt: a new layer), if any.
std::optional<LayerRefusal> nameProblem(const Drawing& drawing, std::string_view name,
                                        std::optional<LayerId> self)
{
    if (name.empty()) {
        return LayerRefusal::EmptyName;
    }
    const Layer* other = drawing.findLayer(name);
    if (other != nullptr && (!self || other->id != *self)) {
        return LayerRefusal::NameTaken;
    }
    return std::nullopt;
}

DrawingEdit replaced(const Layer& before, const Layer& after)
{
    DrawingEdit edit;
    if (before != after) {
        edit.layersRemoved.push_back(before);
        edit.layersAdded.push_back(after);
    }
    return edit;
}

template <typename Change>
DrawingEdit changedEntities(const Drawing& drawing, std::span<const EntityId> ids, Change change)
{
    DrawingEdit edit;
    for (const EntityId id : ids) {
        const Entity* entity = drawing.find(id);
        if (entity == nullptr ||
            std::ranges::find(edit.removed, id, &Entity::id) != edit.removed.end()) {
            continue;
        }
        Entity after = *entity;
        if (change(after)) {
            edit.removed.push_back(*entity);
            edit.added.push_back(std::move(after));
        }
    }
    return edit;
}

} // namespace

tl::expected<DrawingEdit, LayerProblem> addLayer(Drawing& drawing, std::string_view name,
                                                 Color color)
{
    name = trimmed(name);
    if (const auto problem = nameProblem(drawing, name, std::nullopt)) {
        return refuse(*problem);
    }
    DrawingEdit edit;
    edit.layersAdded.push_back(
        Layer{.id = drawing.nextLayerId(), .name = std::string(name), .color = color});
    return edit;
}

tl::expected<DrawingEdit, LayerProblem> renameLayer(const Drawing& drawing, LayerId id,
                                                    std::string_view name)
{
    const Layer* layer = drawing.findLayer(id);
    if (layer == nullptr) {
        return refuse(LayerRefusal::UnknownLayer);
    }
    Layer changed = *layer;
    changed.name = std::string(name);
    return changeLayer(drawing, changed);
}

tl::expected<DrawingEdit, LayerProblem> deleteLayer(const Drawing& drawing, LayerId id)
{
    const Layer* layer = drawing.findLayer(id);
    if (layer == nullptr) {
        return refuse(LayerRefusal::UnknownLayer);
    }
    if (id == LayerId{}) {
        return refuse(LayerRefusal::LayerZero);
    }
    if (id == drawing.currentLayer()) {
        return refuse(LayerRefusal::CurrentLayer);
    }
    const auto count =
        static_cast<std::size_t>(std::ranges::count(drawing.entities(), id, &Entity::layer));
    if (count > 0) {
        return refuse(LayerRefusal::HasEntities, count);
    }
    DrawingEdit edit;
    edit.layersRemoved.push_back(*layer);
    return edit;
}

tl::expected<DrawingEdit, LayerProblem> changeLayer(const Drawing& drawing, const Layer& changed)
{
    const Layer* layer = drawing.findLayer(changed.id);
    if (layer == nullptr) {
        return refuse(LayerRefusal::UnknownLayer);
    }
    Layer after = changed;
    after.name = std::string(trimmed(changed.name));
    if (after.name != layer->name) {
        if (changed.id == LayerId{}) {
            return refuse(LayerRefusal::LayerZero);
        }
        if (const auto problem = nameProblem(drawing, after.name, changed.id)) {
            return refuse(*problem);
        }
    }
    if (changed.id == drawing.currentLayer() && (!after.visible || after.locked)) {
        return refuse(LayerRefusal::CurrentLayer);
    }
    return replaced(*layer, after);
}

tl::expected<DrawingEdit, LayerProblem> setCurrentLayer(const Drawing& drawing, LayerId id)
{
    const Layer* layer = drawing.findLayer(id);
    if (layer == nullptr) {
        return refuse(LayerRefusal::UnknownLayer);
    }
    if (id == drawing.currentLayer()) {
        return DrawingEdit{};
    }
    Layer after = *layer;
    after.visible = true;
    after.locked = false;
    DrawingEdit edit = replaced(*layer, after);
    edit.current = {drawing.currentLayer(), id};
    return edit;
}

DrawingEdit assignLayer(const Drawing& drawing, std::span<const EntityId> ids, LayerId layer)
{
    if (drawing.findLayer(layer) == nullptr) {
        return {};
    }
    return changedEntities(drawing, ids, [layer](Entity& entity) {
        return std::exchange(entity.layer, layer) != layer;
    });
}

DrawingEdit assignColor(const Drawing& drawing, std::span<const EntityId> ids,
                        std::optional<Color> color)
{
    return changedEntities(drawing, ids, [color](Entity& entity) {
        return std::exchange(entity.color, color) != color;
    });
}

} // namespace fem::geom
