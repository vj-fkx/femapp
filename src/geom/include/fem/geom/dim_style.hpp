#pragma once

// REQ-018-25 to 28 (design 018 §4.2, §5.2): the changes of the dimension
// styles, checked against the drawing, as edits to apply (one undo step
// each). The dimensions of a changed style are rewritten in the same edit
// with their new graphics.

#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace fem::geom {

// REQ-018-27: why a change of the styles was refused; nothing changes.
enum class DimStyleRefusal : std::uint8_t {
    EmptyName,    // the name is empty (or only blanks)
    NameTaken,    // another style has the name (capitals aside)
    Standard,     // the "Standard" cannot be renamed nor deleted
    Current,      // the current style cannot be deleted
    InUse,        // a style of some dimension cannot be deleted
    OutOfRange,   // a value out of its range
    UnknownStyle, // no style has the id
};

struct DimStyleProblem
{
    DimStyleRefusal reason = DimStyleRefusal::UnknownStyle;
    std::size_t dimensions = 0; // InUse: how many
};

// The values of a style within their ranges: the text height and the arrow
// size > 0; the offsets and the gap >= 0; the places from 0 to 8; the scale
// > 0; all finite.
[[nodiscard]] bool inRange(const DimStyle& style);

// A new style named `name` (without its leading and trailing blanks), a
// copy of the current one with a fresh id.
[[nodiscard]] tl::expected<DrawingEdit, DimStyleProblem> addDimStyle(Drawing& drawing,
                                                                     std::string_view name);
// The style of id `changed.id` becomes `changed` (its name and values); its
// dimensions are drawn again. An empty edit when nothing changes.
[[nodiscard]] tl::expected<DrawingEdit, DimStyleProblem> changeDimStyle(const Drawing& drawing,
                                                                        const DimStyle& changed);
[[nodiscard]] tl::expected<DrawingEdit, DimStyleProblem> deleteDimStyle(const Drawing& drawing,
                                                                        DimStyleId id);
[[nodiscard]] tl::expected<DrawingEdit, DimStyleProblem> setCurrentDimStyle(const Drawing& drawing,
                                                                            DimStyleId id);
// REQ-018-17, 28: the dimensions among `ids` given `style` (which must
// exist) or the text `text`, drawn again. Unknown ids, other entities and
// the dimensions already so are left out; nothing left gives an empty edit.
[[nodiscard]] DrawingEdit assignDimStyle(const Drawing& drawing, std::span<const EntityId> ids,
                                         DimStyleId style);
[[nodiscard]] DrawingEdit assignDimText(const Drawing& drawing, std::span<const EntityId> ids,
                                        std::string_view text);

// The style of a dimension in `drawing`, or the "Standard" when it has none
// there.
[[nodiscard]] const DimStyle& styleOf(const Drawing& drawing, const DimensionEntity& dimension);

// The entity (a dimension) with its graphics made again in `drawing`.
void refreshGraphics(Entity& entity, const Drawing& drawing);

} // namespace fem::geom
