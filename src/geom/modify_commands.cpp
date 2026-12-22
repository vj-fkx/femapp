// Feature 017 (design §4.3, §5.1, §5.6; REQ-017-01 to 08, 24 to 30):
// ROTATE, SCALE and MIRROR, one state machine for the three, ARRAYRECT and
// ARRAYPOLAR, EXPLODE and JOIN.

#include "detail/draft_command.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace fem::geom::detail {

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

// The polar angle of `v` in the XY plane, in degrees (REQ-017-04).
double polarDegrees(const Vec3& v)
{
    return std::atan2(v.y(), v.x()) / kDegree;
}

// ROTATE (REQ-017-06): Select objects, BasePoint, RotationAngle with
// Reference (ReferenceAngle, NewAngle) and Copy.
// SCALE (REQ-017-08): Select objects, BasePoint, ScaleFactor with Reference
// (ReferenceLength, NewLength) and Copy.
// MIRROR (REQ-017-07): Select objects, MirrorFirst, MirrorSecond,
// EraseSource (Yes, No; Enter is No).
// A point is taken where a number is asked (REQ-017-04): at an angle its
// polar angle from the base point, at a factor or a length its distance to
// the base point; the reference may also be given by two points. Done in
// place, the entities keep their ids; copies are new entities on the layer
// and with the color of their originals, without lineage (REQ-017-02).
class ModifyCommand final : public DraftCommand
{
public:
    explicit ModifyCommand(CommandName name)
        : m_name(name)
    {}

    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return confirm(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        const bool rotate = m_name == CommandName::Rotate;
        switch (m_step) {
        case Step::Select:
            return {.id = PromptId::SelectObjects, .options = {}};
        case Step::Base:
            return {.id = PromptId::BasePoint, .options = {}};
        case Step::Value:
            return {.id = rotate ? PromptId::RotationAngle : PromptId::ScaleFactor,
                    .options = {OptionId::Copy, OptionId::Reference}};
        case Step::ReferenceFirst:
            return {.id = rotate ? PromptId::ReferenceAngle : PromptId::ReferenceLength,
                    .options = {}};
        case Step::ReferenceSecond:
            return {.id = PromptId::SecondPoint, .options = {}};
        case Step::NewValue:
            return {.id = rotate ? PromptId::NewAngle : PromptId::NewLength, .options = {}};
        case Step::MirrorFirst:
            return {.id = PromptId::MirrorFirst, .options = {}};
        case Step::MirrorSecond:
            return {.id = PromptId::MirrorSecond, .options = {}};
        case Step::Erase:
            break;
        }
        return {.id = PromptId::EraseSource, .options = {OptionId::Yes, OptionId::No}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        const InputKind value =
            m_name == CommandName::Rotate ? InputKind::Angle : InputKind::Number;
        switch (m_step) {
        case Step::Select:
        case Step::Erase:
            return InputKind::Text;
        case Step::Base:
        case Step::MirrorFirst:
            return InputKind::Point;
        case Step::Value:
        case Step::ReferenceFirst:
        case Step::NewValue:
            return value;
        case Step::ReferenceSecond:
        case Step::MirrorSecond:
            break;
        }
        return InputKind::PointFromPrevious;
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        return m_step != Step::Select && m_step != Step::Erase;
    }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        switch (m_step) {
        case Step::Value:
        case Step::NewValue:
            return m_base;
        case Step::ReferenceSecond:
        case Step::MirrorSecond:
            return m_first;
        default:
            return std::nullopt;
        }
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step == Step::Value) {
            if (keyword == "C" || keyword == "COPY") {
                return OptionId::Copy;
            }
            if (keyword == "R" || keyword == "REFERENCE") {
                return OptionId::Reference;
            }
        }
        if (m_step == Step::Erase) {
            if (keyword == "Y" || keyword == "YES") {
                return OptionId::Yes;
            }
            if (keyword == "N" || keyword == "NO") {
                return OptionId::No;
            }
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        switch (option) {
        case OptionId::Copy:
            m_copy = true;
            return Outcome::Continue;
        case OptionId::Reference:
            m_step = Step::ReferenceFirst;
            return Outcome::Continue;
        case OptionId::Yes:
        case OptionId::No:
            if (m_mirror) {
                apply(*m_mirror, option == OptionId::Yes, context);
            }
            return Outcome::Finished;
        default:
            return Outcome::Continue;
        }
    }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    Outcome enter(Context& context) override
    {
        if (m_step == Step::Select) {
            return confirm(context);
        }
        if (m_step == Step::Erase) {
            return option(OptionId::No, context);
        }
        return Outcome::Finished;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        switch (m_step) {
        case Step::Value:
        case Step::NewValue:
            return take(value, context);
        case Step::ReferenceFirst:
            return setReference(value, context);
        default:
            return DraftCommand::feedNumber(value, context);
        }
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        switch (m_step) {
        case Step::Base:
            m_base = point;
            m_step = Step::Value;
            return Outcome::Continue;
        case Step::Value:
        case Step::NewValue:
            return take(valueOf(point), context);
        case Step::ReferenceFirst:
        case Step::MirrorFirst:
            m_first = point;
            m_step = m_step == Step::MirrorFirst ? Step::MirrorSecond : Step::ReferenceSecond;
            return Outcome::Continue;
        case Step::ReferenceSecond: {
            const Vec3 d = point - m_first.value_or(point);
            return setReference(m_name == CommandName::Rotate ? polarDegrees(d) : d.norm(),
                                context);
        }
        case Step::MirrorSecond:
            m_mirror =
                Similarity::mirror(m_first.value_or(point), point, context.drawing().tolerance());
            if (!m_mirror) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            m_step = Step::Erase;
            return Outcome::Continue;
        case Step::Select:
        case Step::Erase:
            break;
        }
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        std::optional<Similarity> s;
        if (m_step == Step::Erase) {
            s = m_mirror;
        } else if (cursor && m_step == Step::MirrorSecond) {
            s = Similarity::mirror(m_first.value_or(*cursor), *cursor, drawing.tolerance());
        } else if (cursor && (m_step == Step::Value || m_step == Step::NewValue)) {
            s = similarity(valueOf(*cursor), drawing.tolerance());
        }
        if (s) {
            for (const Entity& entity : entitiesOf(drawing, m_selection)) {
                result.ghosts.push_back(transformed(entity, *s, entity.id));
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t {
        Select,
        Base,
        Value,
        ReferenceFirst,
        ReferenceSecond,
        NewValue,
        MirrorFirst,
        MirrorSecond,
        Erase,
    };

    Outcome confirm(Context& context)
    {
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        m_step = m_name == CommandName::Mirror ? Step::MirrorFirst : Step::Base;
        return Outcome::Continue;
    }

    // The value of a point at the angle or factor prompt.
    [[nodiscard]] double valueOf(const Vec3& point) const
    {
        const Vec3 d = point - m_base.value_or(point);
        return m_name == CommandName::Rotate ? polarDegrees(d) : d.norm();
    }

    // The transformation for a value typed or pointed at the angle or factor
    // prompt (the new one after a reference); none for a factor at or below
    // tol.
    [[nodiscard]] std::optional<Similarity> similarity(double value, double tol) const
    {
        const Vec3 base = m_base.value_or(Vec3::Zero());
        const bool referenced = m_step == Step::NewValue;
        if (m_name == CommandName::Rotate) {
            return Similarity::rotationZ(base,
                                         (value - (referenced ? m_reference : 0.0)) * kDegree);
        }
        const double factor = referenced ? value / m_reference : value;
        if (!(factor > tol)) {
            return std::nullopt;
        }
        return Similarity::scaling(base, factor);
    }

    // The reference angle, or the reference length (refused at or below
    // tol); then the new one is asked.
    Outcome setReference(double value, Context& context)
    {
        if (m_name == CommandName::Scale && !(value > context.drawing().tolerance())) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        m_reference = value;
        m_step = Step::NewValue;
        return Outcome::Continue;
    }

    Outcome take(double value, Context& context)
    {
        const auto s = similarity(value, context.drawing().tolerance());
        if (!s) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        apply(*s, !m_copy, context);
        return Outcome::Finished;
    }

    void apply(const Similarity& s, bool inPlace, Context& context)
    {
        Drawing& drawing = context.drawing();
        const std::vector<Entity> entities = entitiesOf(drawing, m_selection);
        DrawingEdit edit;
        edit.added.reserve(entities.size());
        for (const Entity& entity : entities) {
            if (inPlace) {
                edit.removed.push_back(entity);
                edit.added.push_back(transformed(entity, s, entity.id));
                noteReversed(edit, entity, s);
            } else {
                // REQ-018-23: the copies are told, for the dimensions.
                addCopy(edit, entity, s, drawing.nextId());
            }
        }
        context.apply(edit);
        const MessageId done = m_name == CommandName::Rotate  ? MessageId::EntitiesRotated
                               : m_name == CommandName::Scale ? MessageId::EntitiesScaled
                                                              : MessageId::EntitiesMirrored;
        context.message(done, static_cast<int>(entities.size()));
    }

    CommandName m_name;
    Step m_step = Step::Select;
    std::vector<EntityId> m_selection;
    std::optional<Vec3> m_base;
    std::optional<Vec3> m_first;        // of the reference, or of the mirror line
    double m_reference = 0.0;           // the reference angle (degrees) or length
    bool m_copy = false;                // Copy: the originals stay
    std::optional<Similarity> m_mirror; // the mirror, once its line is given
};

// More new entities than this refuse the array, and the preview shows no
// more ghosts than kMaxGhosts (design §5.6, NFR-016-01).
constexpr std::size_t kMaxCopies = 1'000'000;
constexpr std::size_t kMaxGhosts = 2'000;
constexpr double kMaxCount = 1'000'000.0;

// A count typed: a whole number from `least` up.
std::optional<int> countOf(double value, int least)
{
    if (!std::isfinite(value) || value != std::floor(value) || value < least || value > kMaxCount) {
        return std::nullopt;
    }
    return static_cast<int>(value);
}

// The center of the box of the entities (design §5.6: the reference of a
// polar array without Rotate).
Vec3 centerOf(const std::vector<Entity>& entities)
{
    std::optional<Box> box;
    for (const Entity& entity : entities) {
        std::optional<Box> b;
        if (const auto* point = std::get_if<PointEntity>(&entity.shape)) {
            b = Box{.min = point->position, .max = point->position};
        } else if (const std::unique_ptr<Curve> curve = curveOf(entity)) {
            b = curve->box();
        }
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
    return box ? Vec3((box->min + box->max) / 2.0) : Vec3::Zero();
}

// ARRAYRECT (REQ-017-24): Select objects, Columns, ColumnSpacing (or a
// point: the first corner of a cell, then OtherCorner gives the column and
// row spacings), Rows, RowSpacing, Levels, LevelSpacing (only for more
// than one level).
// ARRAYPOLAR (REQ-017-25): Select objects, ArrayCenter, Items, FillAngle
// (degrees; a point gives its polar angle from the center), RotateItems
// (Yes, No).
// Enter keeps a value, the one remembered in the session (EditDefaults),
// where the values made go. The copies are new entities on the layer and
// with the color of their originals, without lineage (REQ-017-02); the
// preview shows at most kMaxGhosts of them (REQ-017-03); more than
// kMaxCopies is refused (TooManyCopies) and the count asked again.
class ArrayCommand final : public DraftCommand
{
public:
    explicit ArrayCommand(CommandName name)
        : m_name(name)
    {}

    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        const EditDefaults& d = context.defaults();
        m_rect = {.columns = d.arrayColumns,
                  .rows = d.arrayRows,
                  .levels = d.arrayLevels,
                  .dx = d.arrayColumnSpacing,
                  .dy = d.arrayRowSpacing,
                  .dz = d.arrayLevelSpacing};
        m_polar = {.center = Vec3::Zero(),
                   .items = d.polarItems,
                   .fillRadians = d.polarFillAngleDeg * kDegree,
                   .rotate = d.polarRotateItems};
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return confirm(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        switch (m_step) {
        case Step::Select:
            return {.id = PromptId::SelectObjects, .options = {}};
        case Step::Columns:
            return {.id = PromptId::Columns, .options = {}};
        case Step::ColumnSpacing:
            return {.id = PromptId::ColumnSpacing, .options = {}};
        case Step::Cell:
            return {.id = PromptId::OtherCorner, .options = {}};
        case Step::Rows:
            return {.id = PromptId::Rows, .options = {}};
        case Step::RowSpacing:
            return {.id = PromptId::RowSpacing, .options = {}};
        case Step::Levels:
            return {.id = PromptId::Levels, .options = {}};
        case Step::LevelSpacing:
            return {.id = PromptId::LevelSpacing, .options = {}};
        case Step::Center:
            return {.id = PromptId::ArrayCenter, .options = {}};
        case Step::Items:
            return {.id = PromptId::Items, .options = {}};
        case Step::Fill:
            return {.id = PromptId::FillAngle, .options = {}};
        case Step::Rotate:
            break;
        }
        return {.id = PromptId::RotateItems, .options = {OptionId::Yes, OptionId::No}};
    }

    [[nodiscard]] InputKind inputKind() const override
    {
        switch (m_step) {
        case Step::Select:
        case Step::Rotate:
            return InputKind::Text;
        case Step::Center:
            return InputKind::Point;
        case Step::Cell:
            return InputKind::PointFromPrevious;
        case Step::Fill:
            return InputKind::Angle;
        case Step::Columns:
        case Step::ColumnSpacing:
        case Step::Rows:
        case Step::RowSpacing:
        case Step::Levels:
        case Step::LevelSpacing:
        case Step::Items:
            break;
        }
        return InputKind::Number;
    }

    [[nodiscard]] bool wantsPoint() const override
    {
        return m_step == Step::ColumnSpacing || m_step == Step::Cell || m_step == Step::Center ||
               m_step == Step::Fill;
    }
    [[nodiscard]] bool wantsSelection() const override { return m_step == Step::Select; }

    [[nodiscard]] std::optional<Vec3> referencePoint() const override
    {
        if (m_step == Step::Cell) {
            return m_cellCorner;
        }
        if (m_step == Step::Fill) {
            return m_polar.center;
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<OptionId> optionFor(std::string_view keyword) const override
    {
        if (m_step != Step::Rotate) {
            return std::nullopt;
        }
        if (keyword == "Y" || keyword == "YES") {
            return OptionId::Yes;
        }
        if (keyword == "N" || keyword == "NO") {
            return OptionId::No;
        }
        return std::nullopt;
    }

    Outcome option(OptionId option, Context& context) override
    {
        if (option == OptionId::Yes || option == OptionId::No) {
            m_polar.rotate = option == OptionId::Yes;
            return make(context);
        }
        return Outcome::Continue;
    }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    Outcome enter(Context& context) override
    {
        switch (m_step) {
        case Step::Select:
            return confirm(context);
        case Step::Columns:
            return setColumns(m_rect.columns, context);
        case Step::ColumnSpacing:
            return setSpacing(m_rect.dx, context);
        case Step::Rows:
            return setRows(m_rect.rows, context);
        case Step::RowSpacing:
            return setSpacing(m_rect.dy, context);
        case Step::Levels:
            return setLevels(m_rect.levels, context);
        case Step::LevelSpacing:
            return setSpacing(m_rect.dz, context);
        case Step::Items:
            return setItems(m_polar.items, context);
        case Step::Fill:
            return setFill(m_polar.fillRadians / kDegree, context);
        case Step::Rotate:
            return make(context);
        case Step::Center:
        case Step::Cell:
            break;
        }
        return Outcome::Finished;
    }

    Outcome feedNumber(double value, Context& context) override
    {
        switch (m_step) {
        case Step::Columns:
            return setColumns(value, context);
        case Step::Rows:
            return setRows(value, context);
        case Step::Levels:
            return setLevels(value, context);
        case Step::ColumnSpacing:
        case Step::RowSpacing:
        case Step::LevelSpacing:
            return setSpacing(value, context);
        case Step::Items:
            return setItems(value, context);
        case Step::Fill:
            return setFill(value, context);
        case Step::Select:
        case Step::Cell:
        case Step::Center:
        case Step::Rotate:
            break;
        }
        return DraftCommand::feedNumber(value, context);
    }

    Outcome feedPoint(const Vec3& point, Context& context) override
    {
        switch (m_step) {
        case Step::ColumnSpacing:
            m_cellCorner = point;
            m_step = Step::Cell;
            return Outcome::Continue;
        case Step::Cell: {
            const Vec3 d = point - m_cellCorner;
            const double tol = context.drawing().tolerance();
            if (std::abs(d.x()) <= tol || std::abs(d.y()) <= tol) {
                context.message(MessageId::ZeroLength);
                return Outcome::Continue;
            }
            m_rect.dx = d.x();
            m_rect.dy = d.y();
            m_byCell = true;
            m_step = Step::Rows;
            return Outcome::Continue;
        }
        case Step::Center:
            m_polar.center = point;
            m_step = Step::Items;
            return Outcome::Continue;
        case Step::Fill:
            return setFill(polarDegrees(point - m_polar.center), context);
        case Step::Select:
        case Step::Columns:
        case Step::Rows:
        case Step::RowSpacing:
        case Step::Levels:
        case Step::LevelSpacing:
        case Step::Items:
        case Step::Rotate:
            break;
        }
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor,
                                  const Drawing& drawing) const override
    {
        Preview result = DraftCommand::preview(cursor, drawing);
        if (m_step == Step::Select || m_step == Step::Center) {
            return result;
        }
        std::vector<Similarity> places;
        if (rectangular()) {
            RectArray shown = m_rect;
            if (cursor && m_step == Step::Cell) {
                shown.dx = cursor->x() - m_cellCorner.x();
                shown.dy = cursor->y() - m_cellCorner.y();
            }
            places = placements(shown);
        } else {
            PolarArray shown = m_polar;
            if (cursor && m_step == Step::Fill) {
                const double degrees = polarDegrees(*cursor - m_polar.center);
                if (std::abs(degrees) > kTinyDegrees) {
                    shown.fillRadians = degrees * kDegree;
                }
            }
            places = placements(shown, m_reference);
        }
        const std::vector<Entity> entities = entitiesOf(drawing, m_selection);
        for (std::size_t k = 1; k < places.size(); ++k) {
            for (const Entity& entity : entities) {
                if (result.ghosts.size() >= kMaxGhosts) {
                    return result;
                }
                result.ghosts.push_back(transformed(entity, places[k], entity.id));
            }
        }
        return result;
    }

private:
    enum class Step : std::uint8_t {
        Select,
        Columns,
        ColumnSpacing,
        Cell,
        Rows,
        RowSpacing,
        Levels,
        LevelSpacing,
        Center,
        Items,
        Fill,
        Rotate,
    };

    // A fill angle at or below this (degrees) makes no array.
    static constexpr double kTinyDegrees = 1e-9;

    [[nodiscard]] bool rectangular() const { return m_name == CommandName::ArrayRect; }

    Outcome confirm(Context& context)
    {
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        m_reference = centerOf(entitiesOf(context.drawing(), m_selection));
        m_step = rectangular() ? Step::Columns : Step::Center;
        return Outcome::Continue;
    }

    // Whether `places` placements (the original one of them) of the
    // selection stay within kMaxCopies new entities; TooManyCopies if not.
    bool fits(double places, Context& context) const
    {
        if ((places - 1.0) * static_cast<double>(m_selection.size()) >
            static_cast<double>(kMaxCopies)) {
            context.message(MessageId::TooManyCopies);
            return false;
        }
        return true;
    }

    // A count of the rectangular array, checked with those already given.
    Outcome setCount(double value, int& count, Step next, Context& context)
    {
        const std::optional<int> n = countOf(value, 1);
        if (!n) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        const int before = count;
        count = *n;
        const double places = static_cast<double>(m_rect.columns) *
                              (m_step == Step::Columns ? 1.0 : m_rect.rows) *
                              (m_step == Step::Levels ? m_rect.levels : 1.0);
        if (!fits(places, context)) {
            count = before;
            return Outcome::Continue;
        }
        m_step = next;
        return Outcome::Continue;
    }

    Outcome setColumns(double value, Context& context)
    {
        return setCount(value, m_rect.columns, Step::ColumnSpacing, context);
    }
    Outcome setRows(double value, Context& context)
    {
        return setCount(value, m_rect.rows, m_byCell ? Step::Levels : Step::RowSpacing, context);
    }
    Outcome setLevels(double value, Context& context)
    {
        const Outcome out = setCount(value, m_rect.levels, Step::LevelSpacing, context);
        if (m_step == Step::LevelSpacing && m_rect.levels == 1) {
            return make(context);
        }
        return out;
    }

    // The spacing of the step asked; any finite value, not zero.
    Outcome setSpacing(double value, Context& context)
    {
        if (!std::isfinite(value)) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        if (std::abs(value) <= context.drawing().tolerance()) {
            context.message(MessageId::ZeroLength);
            return Outcome::Continue;
        }
        switch (m_step) {
        case Step::ColumnSpacing:
            m_rect.dx = value;
            m_step = Step::Rows;
            return Outcome::Continue;
        case Step::RowSpacing:
            m_rect.dy = value;
            m_step = Step::Levels;
            return Outcome::Continue;
        case Step::LevelSpacing:
            m_rect.dz = value;
            return make(context);
        default:
            return Outcome::Continue;
        }
    }

    Outcome setItems(double value, Context& context)
    {
        const std::optional<int> n = countOf(value, 2);
        if (!n) {
            context.message(MessageId::InvalidInput);
            return Outcome::Continue;
        }
        if (!fits(*n, context)) {
            return Outcome::Continue;
        }
        m_polar.items = *n;
        m_step = Step::Fill;
        return Outcome::Continue;
    }

    // The fill angle in degrees: not zero, at most a whole turn either way.
    Outcome setFill(double degrees, Context& context)
    {
        if (!std::isfinite(degrees) || std::abs(degrees) <= kTinyDegrees ||
            std::abs(degrees) > 360.0) {
            context.message(MessageId::BadAngle);
            return Outcome::Continue;
        }
        m_polar.fillRadians = degrees * kDegree;
        m_step = Step::Rotate;
        return Outcome::Continue;
    }

    Outcome make(Context& context)
    {
        Drawing& drawing = context.drawing();
        const std::vector<Similarity> places =
            rectangular() ? placements(m_rect) : placements(m_polar, m_reference);
        const std::vector<Entity> entities = entitiesOf(drawing, m_selection);
        DrawingEdit edit;
        edit.added.reserve((places.size() - 1) * entities.size());
        for (std::size_t k = 1; k < places.size(); ++k) {
            for (const Entity& entity : entities) {
                addCopy(edit, entity, places[k], drawing.nextId());
            }
        }
        if (!edit.added.empty()) {
            context.apply(edit);
        }
        context.message(MessageId::ArrayCreated, static_cast<int>(edit.added.size()));
        EditDefaults& d = context.defaults();
        if (rectangular()) {
            d.arrayColumns = m_rect.columns;
            d.arrayRows = m_rect.rows;
            d.arrayLevels = m_rect.levels;
            d.arrayColumnSpacing = m_rect.dx;
            d.arrayRowSpacing = m_rect.dy;
            d.arrayLevelSpacing = m_rect.dz;
        } else {
            d.polarItems = m_polar.items;
            d.polarFillAngleDeg = m_polar.fillRadians / kDegree;
            d.polarRotateItems = m_polar.rotate;
        }
        return Outcome::Finished;
    }

    CommandName m_name;
    Step m_step = Step::Select;
    std::vector<EntityId> m_selection;
    RectArray m_rect;
    PolarArray m_polar;
    Vec3 m_reference = Vec3::Zero();  // the center of the box of the selection
    Vec3 m_cellCorner = Vec3::Zero(); // the first corner of a cell
    bool m_byCell = false;            // the row spacing came with the cell
};

// EXPLODE (REQ-017-26) and JOIN (REQ-017-27, 28): Select objects, then
// done (at once with objects selected before the command). EXPLODE makes
// each polyline lines and arcs on its layer and with its color, the first
// piece with the id of the polyline and the others new pieces of it
// (REQ-017-29); the other entities stay, counted (NotExploded). JOIN makes
// one entity of the chain, with the id of the first chosen that joins
// (REQ-017-30), the others gone into it (Derivation::Joined), and counts
// those left out (JoinLeftOut).
class ExplodeJoinCommand final : public DraftCommand
{
public:
    explicit ExplodeJoinCommand(CommandName name)
        : m_name(name)
    {}

    Outcome start(std::span<const EntityId> preselected, Context& context) override
    {
        if (preselected.empty()) {
            return Outcome::Continue;
        }
        m_selection.assign(preselected.begin(), preselected.end());
        return run(context);
    }

    [[nodiscard]] Prompt prompt() const override
    {
        return {.id = PromptId::SelectObjects, .options = {}};
    }
    [[nodiscard]] InputKind inputKind() const override { return InputKind::Text; }
    [[nodiscard]] bool wantsPoint() const override { return false; }
    [[nodiscard]] bool wantsSelection() const override { return true; }

    void feedSelection(std::span<const EntityId> ids) override
    {
        m_selection.assign(ids.begin(), ids.end());
    }

    Outcome enter(Context& context) override { return run(context); }

    Outcome feedPoint(const Vec3& /*point*/, Context& /*context*/) override
    {
        return Outcome::Continue;
    }

    void finish(Context& /*context*/) override {}

private:
    Outcome run(Context& context)
    {
        // REQ-018-16: the dimensions are not exploded nor joined;
        // REQ-019-25, 26: the regions are exploded, not joined;
        // REQ-019b-22: the solids are neither; REQ-027-10: nor the surfaces.
        if (m_name == CommandName::Join) {
            skipAnnotationsAndRegions(m_selection, context);
        } else {
            skipDimensions(m_selection, context);
            skipSolids(m_selection, context);
            skipSurfaces(m_selection, context);
        }
        if (!keepEditable(m_selection, context)) {
            return Outcome::Finished;
        }
        if (m_name == CommandName::Explode) {
            explode(context);
        } else {
            join(context);
        }
        return Outcome::Finished;
    }

    void explode(Context& context)
    {
        Drawing& drawing = context.drawing();
        DrawingEdit edit;
        int done = 0;
        int left = 0;
        for (const Entity& entity : entitiesOf(drawing, m_selection)) {
            const auto* polyline = std::get_if<PolylineEntity>(&entity.shape);
            const auto* region = std::get_if<RegionEntity>(&entity.shape);
            std::vector<EntityShape> pieces;
            if (polyline != nullptr) {
                pieces = exploded(*polyline);
            } else if (region != nullptr) {
                pieces = explodedRegion(*region);
            }
            if (pieces.empty()) {
                ++left;
                continue;
            }
            ++done;
            edit.removed.push_back(entity);
            if (region != nullptr) {
                // REQ-019-25: the curves of its loops, new and with no
                // lineage (a region has no assignment to pass on).
                for (EntityShape& piece : pieces) {
                    edit.added.push_back({.id = drawing.nextId(),
                                          .shape = std::move(piece),
                                          .layer = entity.layer,
                                          .color = entity.color});
                }
                continue;
            }
            for (std::size_t i = 0; i < pieces.size(); ++i) {
                const EntityId id = i == 0 ? entity.id : drawing.nextId();
                edit.added.push_back(
                    {.id = id, .shape = pieces[i], .layer = entity.layer, .color = entity.color});
                if (i > 0) {
                    edit.derived.push_back(
                        {.kind = Derivation::Kind::Piece, .entity = id, .from = {entity.id}});
                }
            }
        }
        if (done > 0) {
            context.apply(edit);
        }
        context.message(MessageId::Exploded, done);
        if (left > 0) {
            context.message(MessageId::NotExploded, left);
        }
    }

    void join(Context& context)
    {
        const Drawing& drawing = context.drawing();
        const std::optional<Joined> result = joined(drawing, m_selection);
        if (!result) {
            context.message(MessageId::Joined, 0);
            context.message(MessageId::JoinLeftOut, static_cast<int>(m_selection.size()));
            return;
        }
        const std::vector<Entity> used = entitiesOf(drawing, result->used);
        const Entity& kept = used.front();
        DrawingEdit edit{
            .removed = used,
            .added = {
                {.id = kept.id, .shape = result->shape, .layer = kept.layer, .color = kept.color}}};
        if (used.size() > 1) {
            Derivation into{.kind = Derivation::Kind::Joined, .entity = kept.id, .from = {}};
            for (std::size_t i = 1; i < used.size(); ++i) {
                into.from.push_back(used[i].id);
            }
            edit.derived.push_back(std::move(into));
        }
        context.apply(edit);
        context.message(MessageId::Joined, static_cast<int>(used.size()));
        if (!result->leftOut.empty()) {
            context.message(MessageId::JoinLeftOut, static_cast<int>(result->leftOut.size()));
        }
    }

    CommandName m_name;
    std::vector<EntityId> m_selection;
};

} // namespace

void addCopy(DrawingEdit& edit, const Entity& entity, const Similarity& s, EntityId id)
{
    edit.added.push_back(transformed(entity, s, id));
    edit.copies.emplace_back(entity.id, id);
    const auto* region = std::get_if<RegionEntity>(&entity.shape);
    if (region != nullptr && region->mesh.sweep) {
        noteReversed(edit, edit.added.back(), s);
    }
}

std::unique_ptr<DraftCommand> makeModifyCommand(CommandName name)
{
    if (name == CommandName::ArrayRect || name == CommandName::ArrayPolar) {
        return std::make_unique<ArrayCommand>(name);
    }
    if (name == CommandName::Explode || name == CommandName::Join) {
        return std::make_unique<ExplodeJoinCommand>(name);
    }
    return std::make_unique<ModifyCommand>(name);
}

} // namespace fem::geom::detail
