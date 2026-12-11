#include <fem/geom/dim_style.hpp>
#include <fem/geom/dimension.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

// Feature 018, T10 (design §4.2, §5.2): the changes of the dimension styles
// as drawing edits, with their refusals (REQ-018-25 to 28).

namespace fem::geom {

namespace {

tl::unexpected<DimStyleProblem> refuse(DimStyleRefusal reason, std::size_t dimensions = 0)
{
    return tl::unexpected(DimStyleProblem{.reason = reason, .dimensions = dimensions});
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

std::optional<DimStyleRefusal> nameProblem(const Drawing& drawing, std::string_view name,
                                           std::optional<DimStyleId> self)
{
    if (name.empty()) {
        return DimStyleRefusal::EmptyName;
    }
    const DimStyle* other = drawing.findDimStyle(name);
    if (other != nullptr && (!self || other->id != *self)) {
        return DimStyleRefusal::NameTaken;
    }
    return std::nullopt;
}

// The dimensions changed by `change` (which says whether it changed one),
// with their graphics made again by `style` of each.
template <typename Change, typename Style>
void rewrite(const Drawing& drawing, DrawingEdit& edit, Change change, Style style)
{
    for (const Entity& entity : drawing.entities()) {
        const auto* dimension = std::get_if<DimensionEntity>(&entity.shape);
        if (dimension == nullptr) {
            continue;
        }
        Entity after = entity;
        auto& changed = std::get<DimensionEntity>(after.shape);
        if (!change(entity.id, changed)) {
            continue;
        }
        refreshGraphics(changed, style(changed));
        edit.removed.push_back(entity);
        edit.added.push_back(std::move(after));
    }
}

std::size_t dimensionsOf(const Drawing& drawing, DimStyleId id)
{
    return static_cast<std::size_t>(
        std::ranges::count_if(drawing.entities(), [id](const Entity& e) {
            const auto* d = std::get_if<DimensionEntity>(&e.shape);
            return d != nullptr && d->style == id;
        }));
}

} // namespace

bool inRange(const DimStyle& s)
{
    const auto finite = [](double v) { return std::isfinite(v); };
    return finite(s.textHeight) && s.textHeight > 0.0 && finite(s.arrowSize) && s.arrowSize > 0.0 &&
           finite(s.extensionOffset) && s.extensionOffset >= 0.0 && finite(s.extensionBeyond) &&
           s.extensionBeyond >= 0.0 && finite(s.textGap) && s.textGap >= 0.0 && s.decimals >= 0 &&
           s.decimals <= 8 && s.angleDecimals >= 0 && s.angleDecimals <= 8 && finite(s.scale) &&
           s.scale > 0.0;
}

const DimStyle& styleOf(const Drawing& drawing, const DimensionEntity& dimension)
{
    const DimStyle* style = drawing.findDimStyle(dimension.style);
    return style != nullptr ? *style : drawing.dimStyles().front();
}

void refreshGraphics(Entity& entity, const Drawing& drawing)
{
    if (auto* dimension = std::get_if<DimensionEntity>(&entity.shape)) {
        refreshGraphics(*dimension, styleOf(drawing, *dimension));
    }
}

tl::expected<DrawingEdit, DimStyleProblem> addDimStyle(Drawing& drawing, std::string_view name)
{
    const std::string_view clean = trimmed(name);
    if (const auto problem = nameProblem(drawing, clean, std::nullopt)) {
        return refuse(*problem);
    }
    DimStyle style = *drawing.findDimStyle(drawing.currentDimStyle());
    style.id = drawing.nextDimStyleId();
    style.name = std::string(clean);
    DrawingEdit edit;
    edit.stylesAdded.push_back(std::move(style));
    return edit;
}

tl::expected<DrawingEdit, DimStyleProblem> changeDimStyle(const Drawing& drawing,
                                                          const DimStyle& changed)
{
    const DimStyle* before = drawing.findDimStyle(changed.id);
    if (before == nullptr) {
        return refuse(DimStyleRefusal::UnknownStyle);
    }
    DimStyle after = changed;
    after.name = std::string(trimmed(changed.name));
    if (after.name != before->name) {
        if (before->id == DimStyleId{}) {
            return refuse(DimStyleRefusal::Standard);
        }
        if (const auto problem = nameProblem(drawing, after.name, after.id)) {
            return refuse(*problem);
        }
    }
    if (!inRange(after)) {
        return refuse(DimStyleRefusal::OutOfRange);
    }
    DrawingEdit edit;
    if (after == *before) {
        return edit;
    }
    edit.stylesRemoved.push_back(*before);
    edit.stylesAdded.push_back(after);
    // REQ-018-26: its dimensions drawn again with the new values.
    rewrite(
        drawing, edit, [&](EntityId, const DimensionEntity& d) { return d.style == after.id; },
        [&](const DimensionEntity&) -> const DimStyle& { return after; });
    return edit;
}

tl::expected<DrawingEdit, DimStyleProblem> deleteDimStyle(const Drawing& drawing, DimStyleId id)
{
    const DimStyle* style = drawing.findDimStyle(id);
    if (style == nullptr) {
        return refuse(DimStyleRefusal::UnknownStyle);
    }
    if (id == DimStyleId{}) {
        return refuse(DimStyleRefusal::Standard);
    }
    if (id == drawing.currentDimStyle()) {
        return refuse(DimStyleRefusal::Current);
    }
    if (const std::size_t n = dimensionsOf(drawing, id); n > 0) {
        return refuse(DimStyleRefusal::InUse, n);
    }
    DrawingEdit edit;
    edit.stylesRemoved.push_back(*style);
    return edit;
}

tl::expected<DrawingEdit, DimStyleProblem> setCurrentDimStyle(const Drawing& drawing, DimStyleId id)
{
    if (drawing.findDimStyle(id) == nullptr) {
        return refuse(DimStyleRefusal::UnknownStyle);
    }
    DrawingEdit edit;
    if (id != drawing.currentDimStyle()) {
        edit.currentStyle = std::pair{drawing.currentDimStyle(), id};
    }
    return edit;
}

DrawingEdit assignDimStyle(const Drawing& drawing, std::span<const EntityId> ids, DimStyleId style)
{
    DrawingEdit edit;
    const DimStyle* target = drawing.findDimStyle(style);
    if (target == nullptr) {
        return edit;
    }
    rewrite(
        drawing, edit,
        [&](EntityId id, DimensionEntity& d) {
            if (d.style == style || std::ranges::find(ids, id) == ids.end()) {
                return false;
            }
            d.style = style;
            return true;
        },
        [&](const DimensionEntity&) -> const DimStyle& { return *target; });
    return edit;
}

DrawingEdit assignDimText(const Drawing& drawing, std::span<const EntityId> ids,
                          std::string_view text)
{
    DrawingEdit edit;
    rewrite(
        drawing, edit,
        [&](EntityId id, DimensionEntity& d) {
            if (d.text == text || std::ranges::find(ids, id) == ids.end()) {
                return false;
            }
            d.text = std::string(text);
            return true;
        },
        [&](const DimensionEntity& d) -> const DimStyle& { return styleOf(drawing, d); });
    return edit;
}

} // namespace fem::geom
