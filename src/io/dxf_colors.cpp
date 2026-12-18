#include "dxf_colors.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

// Feature 020 (design §5.5): the 256 colors of the ACI.

namespace fem::io::detail {

namespace {

using geom::Color;

[[nodiscard]] Color rgb(int r, int g, int b)
{
    return Color{.r = static_cast<std::uint8_t>(r),
                 .g = static_cast<std::uint8_t>(g),
                 .b = static_cast<std::uint8_t>(b)};
}

// 10 to 249: 24 hues 15 degrees apart; in each, five values (255, 165,
// 127, 76, 38), each full and at half saturation.
[[nodiscard]] Color hueColor(int index)
{
    constexpr std::array kValues{255, 165, 127, 76, 38};
    const int hue = ((index / 10) - 1) * 15;
    const int step = index % 10;
    const double value = kValues[static_cast<std::size_t>(step / 2)];
    const double low = (step % 2 == 0) ? 0.0 : std::floor(value / 2.0);
    const double sector = hue / 60.0;
    const auto at = [&](double f) {
        return static_cast<int>(std::floor(low + ((value - low) * f)));
    };
    const double f = sector - std::floor(sector);
    const int high = static_cast<int>(value);
    const int base = static_cast<int>(low);
    switch (static_cast<int>(std::floor(sector))) {
    case 0:
        return rgb(high, at(f), base);
    case 1:
        return rgb(at(1.0 - f), high, base);
    case 2:
        return rgb(base, high, at(f));
    case 3:
        return rgb(base, at(1.0 - f), high);
    case 4:
        return rgb(at(f), base, high);
    default:
        return rgb(high, base, at(1.0 - f));
    }
}

[[nodiscard]] std::array<Color, 256> makeTable()
{
    std::array<Color, 256> table{};
    table[1] = rgb(255, 0, 0);
    table[2] = rgb(255, 255, 0);
    table[3] = rgb(0, 255, 0);
    table[4] = rgb(0, 255, 255);
    table[5] = rgb(0, 0, 255);
    table[6] = rgb(255, 0, 255);
    table[7] = rgb(255, 255, 255);
    table[8] = rgb(128, 128, 128);
    table[9] = rgb(192, 192, 192);
    for (int i = 10; i < 250; ++i) {
        table[static_cast<std::size_t>(i)] = hueColor(i);
    }
    constexpr std::array kGrays{51, 91, 132, 173, 214, 255};
    for (std::size_t i = 0; i < kGrays.size(); ++i) {
        table[250 + i] = rgb(kGrays[i], kGrays[i], kGrays[i]);
    }
    return table;
}

const std::array<Color, 256>& table()
{
    static const std::array<Color, 256> colors = makeTable();
    return colors;
}

} // namespace

std::optional<Color> aciColor(int index)
{
    if (index < 1 || index > 255) {
        return std::nullopt;
    }
    return table()[static_cast<std::size_t>(index)];
}

std::optional<int> aciOf(const Color& color)
{
    for (int i = 1; i < 256; ++i) {
        if (table()[static_cast<std::size_t>(i)] == color) {
            return i;
        }
    }
    return std::nullopt;
}

Color trueColor(std::int64_t value)
{
    return Color{.r = static_cast<std::uint8_t>((value >> 16) & 0xFF),
                 .g = static_cast<std::uint8_t>((value >> 8) & 0xFF),
                 .b = static_cast<std::uint8_t>(value & 0xFF)};
}

std::int64_t trueColorValue(const Color& color)
{
    return (std::int64_t{color.r} << 16) | (std::int64_t{color.g} << 8) | std::int64_t{color.b};
}

} // namespace fem::io::detail
