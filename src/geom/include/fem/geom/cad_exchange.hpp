#pragma once

// Feature 020 (design §4, ADR 0019): the exchange of CAD files. The reader
// (STEP and IGES) gives a result, which one edit adds to the drawing; the
// writer (STEP) reports what it wrote in the same terms.

#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <stop_token>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace fem::geom {

// The kinds of entity, by their index in EntityShape.
inline constexpr std::size_t kEntityKinds = std::variant_size_v<EntityShape>;

enum class CadFormat : std::uint8_t { Step, Iges };

// NOLINTBEGIN(readability-redundant-member-init): the {} keep the designated
// initializers free of missing-field warnings (see PolylineEntity::bulges).

// A layer as the file has it; the entities point to it by index.
struct CadLayer
{
    std::string name;
    Color color{};
    bool visible = true;
    bool locked = false;

    friend bool operator==(const CadLayer&, const CadLayer&) = default;
};

struct CadEntity
{
    EntityShape shape; // a solid, a surface, a curve or a point
    std::optional<std::size_t> layer =
        std::nullopt;                          // into CadImport::layers; none: the current one
    std::optional<Color> color = std::nullopt; // none: ByLayer
};

// REQ-020-04: why something stayed out.
enum class CadSkip : std::uint8_t {
    Unsupported, // a type the drawing does not have (a loose vertex...)
    Invalid,     // still invalid after the repair
    OpenShell,   // STEP, IGES: faces that close no solid
};

struct CadSkipped
{
    std::string type; // "solid", "face", "vertex"...
    CadSkip reason = CadSkip::Unsupported;
    std::size_t count = 0;
    std::vector<std::string> names{}; // the part names, when the file has them (first 20)

    friend bool operator==(const CadSkipped&, const CadSkipped&) = default;
};

// REQ-020-04: what came in (or went out), what was changed on the way,
// what stayed out.
struct CadReport
{
    std::array<std::size_t, kEntityKinds> entities{}; // by EntityShape index
    std::size_t repaired = 0;                         // solids changed by the repair
    std::size_t sewn = 0;                             // solids made of sewn faces
    std::size_t approximated = 0; // curves turned into splines within the tolerance
    std::vector<CadSkipped> skipped{};
    std::optional<double> fileUnit{}; // metres; none: the file gives none
    bool unitAssumed = false;         // REQ-020-03: the unit of the project was taken

    // Counts `count` more of `type` left out for `reason`; `name`, when not
    // empty, joins the names of that entry (the first 20 kept).
    void skip(std::string_view type, CadSkip reason, std::size_t count = 1,
              std::string_view name = {});
};

struct CadImport
{
    std::vector<CadLayer> layers{};
    std::vector<CadEntity> entities{};
    CadReport report{};
};

enum class CadReadReason : std::uint8_t {
    CannotOpen,
    WrongFormat,
    Corrupt,
    Cancelled,
};

struct CadReadError
{
    CadReadReason reason = CadReadReason::Corrupt;
    std::string detail{}; // the format found, the OCCT message

    friend bool operator==(const CadReadError&, const CadReadError&) = default;
};

enum class CadWriteReason : std::uint8_t { Nothing, CannotWrite, Failed, Cancelled };

struct CadWriteError
{
    CadWriteReason reason = CadWriteReason::Failed;
    std::string detail{};
};

// REQ-020-06: called on the worker thread with 0 to 1; the work stops at
// the next check once `stop` is requested.
struct CadProgress
{
    std::function<void(double)> report{};
    std::stop_token stop{};

    void operator()(double fraction) const
    {
        if (report) {
            report(fraction);
        }
    }
    [[nodiscard]] bool stopped() const noexcept { return stop.stop_requested(); }
};

// NOLINTEND(readability-redundant-member-init)

// The detail of a DWG refused by cadFormatOf.
inline constexpr std::string_view kDwgFormat = "DWG";

// REQ-020-01, 05 (design §5.1): the format from the first bytes of a file
// (a UTF-8 byte order mark and blanks before it allowed):
// - STEP: "ISO-10303-21;";
// - IGES: a first line of 73 to 80 columns with "S" in the column 73.
// Anything else is WrongFormat, a DWG ("AC10nn") with kDwgFormat as the
// detail.
[[nodiscard]] tl::expected<CadFormat, CadReadError> cadFormatOf(std::string_view head);

// REQ-020-08 to 14 (design §5.2): a STEP or an IGES file (as cadFormatOf
// tells), in drawing units of `unit` metres: the closed solids, repaired;
// the loose faces that close a shell, sewn into solids; the loose edges as
// curves; the rest left out, counted. One lock for all STEP and IGES work.
[[nodiscard]] tl::expected<CadImport, CadReadError>
readStepIges(const std::filesystem::path& file, double unit, const CadProgress& progress);

// REQ-020-22, 25 (design §5.3): `entities` of `drawing` as STEP AP214 in
// the unit of the drawing (`unit` metres): the solids as solids, the
// regions as planar faces, the curves as edges (a polyline as a wire), the
// points as vertices, with their colors and layers; the dimensions left
// out, counted. Written to `file`.tmp, renamed at the end; the file before
// stays as it was on a failure. Nothing when `entities` is empty.
[[nodiscard]] tl::expected<CadReport, CadWriteError>
writeStep(const Drawing& drawing, std::span<const Entity* const> entities,
          const std::filesystem::path& file, double unit, const CadProgress& progress);

// REQ-020-02, 07, 14, 17, 19 (design §5.7): the edit that adds `imported`
// to `drawing`, one undo step. The layers of the file are matched by name
// (without its blanks, capitals aside) or added with fresh ids, as the file
// has them; an existing layer is left as it is. An entity without a layer,
// or with a layer of no name, goes to the current one. Empty when no entity came in, also with
// layers in the file.
[[nodiscard]] DrawingEdit importEdit(Drawing& drawing, const CadImport& imported);

// REQ-020-21 (design §5.8): what to export, in the order of the drawing: the
// whole drawing when `selection` is empty, else the entities of
// `selection`; ids not in the drawing are ignored.
[[nodiscard]] std::vector<const Entity*> exportedEntities(const Drawing& drawing,
                                                          std::span<const EntityId> selection);

} // namespace fem::geom
