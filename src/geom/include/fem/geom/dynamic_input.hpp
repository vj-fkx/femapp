#pragma once

// Feature 016 (design §5.6; REQ-016-20, 21): the boxes of the dynamic input
// next to the cursor, without Qt. The application sends the keys typed with
// the focus on the viewport here, draws the boxes, moves the cursor by
// constrain and, on Enter, sends the line of accept to the command session.

#include <fem/geom/command_input.hpp>
#include <fem/geom/drawing.hpp>

#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace fem::geom {

class DynamicInput
{
public:
    DynamicInput();

    // Empties and unlocks the boxes for a prompt that asks for `kind`:
    // x and y (Point), distance and angle (PointFromPrevious), one number
    // (Number, Angle) or text (Text).
    void reset(InputKind kind);

    // A printable ASCII character into the active box; others are ignored.
    // A letter typed first, with every box empty, turns the boxes into one
    // text box, for the options and the commands. Typing into a locked box
    // unlocks it and starts it over.
    void type(char32_t c);
    // Takes the last character of the active box back; an emptied text box
    // of a letter gives the boxes of the prompt back.
    void backspace();
    // Locks the active box when it holds something (unlocks it when empty)
    // and moves to the next one.
    void tab();

    // The kind of the boxes shown: Text after a letter typed first.
    [[nodiscard]] InputKind kind() const noexcept;
    [[nodiscard]] std::span<const std::string> boxes() const noexcept { return m_boxes; }
    [[nodiscard]] std::size_t active() const noexcept { return m_active; }
    [[nodiscard]] bool locked(std::size_t box) const noexcept;
    // Whether nothing has been typed.
    [[nodiscard]] bool empty() const noexcept;

    // The cursor point with the locked values applied: x and y; or, from
    // `last`, the distance (the radius) and the angle (the direction) in
    // the XY plane; or the number of a Number or Angle prompt, as a
    // distance or a direction from `last`. A locked box that is not a
    // number is left out. REQ-019-06: the boxes hold coordinates of `ucs`
    // (and the angles are in its XY); `cursor`, `last` and the point given
    // are in the WCS.
    [[nodiscard]] Vec3 constrain(const Vec3& cursor, const std::optional<Vec3>& last,
                                 const Ucs& ucs = Ucs{}) const;

    // Enter: the line the command line would have taken, in its syntax
    // (REQ-005-10 to 13), with the boxes left empty taken from the cursor;
    // std::nullopt when a box does not parse.
    //   Point: "x,y". PointFromPrevious: "@d<a".
    //   A box that holds a whole point ("x,y[,z]", "d<a") is taken as it is,
    //   relative to `last` when there is one (REQ-016-21); "#" makes it
    //   absolute and "@" relative.
    //   Number and Angle: the number; an empty box gives the cursor point.
    //   Text: the text.
    //   REQ-019-06: the numbers are coordinates of `ucs` (the line is read
    //   in it); a box that starts with "*" is taken as it is (the WCS).
    [[nodiscard]] std::optional<std::string>
    accept(const Vec3& cursor, const std::optional<Vec3>& last, const Ucs& ucs = Ucs{}) const;

private:
    // The same, with every point in the coordinates of the UCS.
    [[nodiscard]] Vec3 constrainLocal(const Vec3& cursor, const std::optional<Vec3>& last) const;
    [[nodiscard]] std::optional<std::string> acceptLocal(const Vec3& cursor,
                                                         const std::optional<Vec3>& last) const;

    InputKind m_kind = InputKind::Text;
    bool m_text = false; // a letter typed first
    std::vector<std::string> m_boxes;
    std::vector<bool> m_locked;
    std::size_t m_active = 0;
};

} // namespace fem::geom
