// Feature 023 (design §5.3): the colors of the quality and the highlight of
// the poor elements (REQ-023-09, 10).

#include <fem/render/colormap.hpp>
#include <fem/render/quality_display.hpp>

#include <catch2/catch_test_macros.hpp>

#include <limits>
#include <memory>
#include <vector>

using fem::render::ColorMode;
using fem::render::kInvertedColor;
using fem::render::kNoGroupColor;
using fem::render::kPoorColor;
using fem::render::qualityColors;
using fem::render::QualityDisplay;
using fem::render::QualityMark;
using fem::render::Rgba;

namespace {

constexpr Rgba kRgb = 0x00FFFFFFU;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

Rgba mapColor(double t)
{
    return fem::render::colormapColor(t) & kRgb;
}

// NOLINTBEGIN(clang-analyzer-cplusplus.NewDeleteLeaks): a false positive on
// the shared_ptr control blocks.
QualityDisplay display(std::vector<float> values, std::vector<QualityMark> marks, double worst,
                       double best, bool highlight = false)
{
    return {.values = std::make_shared<const std::vector<float>>(std::move(values)),
            .marks = std::make_shared<const std::vector<QualityMark>>(std::move(marks)),
            .worst = worst,
            .best = best,
            .highlight = highlight};
}
// NOLINTEND(clang-analyzer-cplusplus.NewDeleteLeaks)

} // namespace

TEST_CASE("quality colors go from blue at the best to red at the worst", "[render][quality]")
{
    // A scaled Jacobian: lower is worse.
    const QualityDisplay d = display({1.0F, 0.0F, 0.5F, -2.0F, 3.0F}, {}, 0.0, 1.0);
    const std::vector<Rgba> base(5, 0x00123456U);
    const std::vector<Rgba> colors = qualityColors(d, ColorMode::ByQuality, base);
    REQUIRE(colors.size() == 5);
    CHECK(colors[0] == mapColor(0.0)); // best: blue
    CHECK(colors[1] == mapColor(1.0)); // worst: red
    CHECK(colors[2] == mapColor(0.5));
    CHECK(colors[3] == mapColor(1.0)); // past the worst: clamped
    CHECK(colors[4] == mapColor(0.0)); // past the best: clamped
    for (const Rgba c : colors) {
        CHECK((c >> 24U) == 0U); // alpha 0, as elementColors
    }
}

TEST_CASE("quality colors when higher is worse and with infinities", "[render][quality]")
{
    // An aspect ratio: higher is worse; +inf is the worst end.
    const QualityDisplay d = display({1.0F, 4.0F, kInf, -kInf}, {}, 4.0, 1.0);
    const std::vector<Rgba> colors = qualityColors(d, ColorMode::ByQuality, {});
    REQUIRE(colors.size() == 4);
    CHECK(colors[0] == mapColor(0.0));
    CHECK(colors[1] == mapColor(1.0));
    CHECK(colors[2] == mapColor(1.0));
    CHECK(colors[3] == mapColor(0.0));
}

TEST_CASE("quality colors of an empty range", "[render][quality]")
{
    const QualityDisplay d = display({2.0F, kInf}, {}, 2.0, 2.0);
    const std::vector<Rgba> colors = qualityColors(d, ColorMode::ByQuality, {});
    REQUIRE(colors.size() == 2);
    CHECK(colors[0] == mapColor(0.0));
    CHECK(colors[1] == mapColor(0.0)); // no side to go to: not past the worst
}

TEST_CASE("elements without quality are gray", "[render][quality]")
{
    // A NaN value (a line), and an element past the values given.
    const QualityDisplay d = display({kNaN, 0.5F}, {}, 0.0, 1.0);
    const std::vector<Rgba> base(3, 0x00ABCDEFU);
    const std::vector<Rgba> colors = qualityColors(d, ColorMode::ByQuality, base);
    REQUIRE(colors.size() == 3);
    CHECK(colors[0] == kNoGroupColor);
    CHECK(colors[1] == mapColor(0.5));
    CHECK(colors[2] == kNoGroupColor);

    // Without values at all.
    const QualityDisplay none;
    CHECK(qualityColors(none, ColorMode::ByQuality, base) == std::vector<Rgba>(3, kNoGroupColor));
}

TEST_CASE("other color modes keep the base colors", "[render][quality]")
{
    const QualityDisplay d =
        display({0.1F, 0.9F}, {QualityMark::Poor, QualityMark::None}, 0.0, 1.0);
    const std::vector<Rgba> base = {0x00000011U, 0x00000022U};
    CHECK(qualityColors(d, ColorMode::ByDimension, base) == base);
    CHECK(qualityColors(d, ColorMode::ByGroup, base) == base);
}

TEST_CASE("the highlight paints the poor elements in every mode", "[render][quality]")
{
    const QualityDisplay d =
        display({0.25F, 0.75F, -0.5F},
                {QualityMark::Poor, QualityMark::None, QualityMark::Inverted}, 0.0, 1.0, true);
    const std::vector<Rgba> base = {0x00000011U, 0x00000022U, 0x00000033U};
    for (const ColorMode mode :
         {ColorMode::ByDimension, ColorMode::ByGroup, ColorMode::ByQuality}) {
        const std::vector<Rgba> colors = qualityColors(d, mode, base);
        REQUIRE(colors.size() == 3);
        CHECK(colors[0] == kPoorColor);
        CHECK(colors[2] == kInvertedColor);
    }
    CHECK(qualityColors(d, ColorMode::ByGroup, base)[1] == base[1]);
    CHECK(qualityColors(d, ColorMode::ByQuality, base)[1] == mapColor(0.25));
}

TEST_CASE("inverted elements are marked even without the highlight", "[render][quality]")
{
    const QualityDisplay d =
        display({0.25F, -0.5F}, {QualityMark::Poor, QualityMark::Inverted}, 0.0, 1.0, false);
    const std::vector<Rgba> base = {0x00000011U, 0x00000022U};
    const std::vector<Rgba> byGroup = qualityColors(d, ColorMode::ByGroup, base);
    CHECK(byGroup[0] == base[0]); // poor, not highlighted
    CHECK(byGroup[1] == kInvertedColor);
    const std::vector<Rgba> byQuality = qualityColors(d, ColorMode::ByQuality, base);
    CHECK(byQuality[0] == mapColor(0.75));
    CHECK(byQuality[1] == kInvertedColor);
}

TEST_CASE("missing marks count as none", "[render][quality]")
{
    // Fewer marks than elements, and no marks at all.
    const QualityDisplay d = display({0.5F, 0.5F}, {QualityMark::Poor}, 0.0, 1.0, true);
    const std::vector<Rgba> base = {0x00000011U, 0x00000022U};
    const std::vector<Rgba> colors = qualityColors(d, ColorMode::ByGroup, base);
    CHECK(colors[0] == kPoorColor);
    CHECK(colors[1] == base[1]);

    QualityDisplay noMarks = d;
    noMarks.marks.reset();
    CHECK(qualityColors(noMarks, ColorMode::ByGroup, base) == base);
}
