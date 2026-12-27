#pragma once

// Feature 034 (REQ-034-16): the response of a node in time: its values at
// the instants of a transient result, and their export to CSV. No widgets.

#include <fem/core/mesh.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/units.hpp>

#include <QByteArray>
#include <QString>

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace fem::app {

enum class HistoryQuantity : std::uint8_t { Displacement, Velocity, Acceleration, Reaction };
inline constexpr int kHistoryQuantityCount = 4;
enum class HistoryComponent : std::uint8_t { X, Y, Z, Magnitude };
inline constexpr int kHistoryComponentCount = 4;

struct TimeHistory
{
    core::ExternalId node = 0;
    HistoryQuantity quantity = HistoryQuantity::Displacement;
    std::vector<double> times; // seconds
    std::vector<Eigen::Vector3d> values;

    // One component at every instant.
    [[nodiscard]] std::vector<double> component(HistoryComponent component) const;
};

// The history of a node; nullopt for another type of analysis, or a node
// that is not of its mesh.
[[nodiscard]] std::optional<TimeHistory> historyOf(const setup::AnalysisResult& result,
                                                   core::NodeIndex node, HistoryQuantity quantity);

// The first of the values largest in size; nullopt without a finite one.
[[nodiscard]] std::optional<std::size_t> largestAt(std::span<const double> values);

// "Displacement", "x", "magnitude"; the unit "m", "m/s", "m/s²", "kN".
[[nodiscard]] QString historyName(HistoryQuantity quantity);
[[nodiscard]] QString componentName(HistoryComponent component);
[[nodiscard]] QString historyUnit(HistoryQuantity quantity, setup::UnitSystem units);

// REQ-034-16: a header with the units, then a line per instant: the time,
// the three components and the magnitude, exact, with a decimal point. In
// UTF-8.
[[nodiscard]] QByteArray historyCsv(const TimeHistory& history, setup::UnitSystem units);
// Writes a file whole or not at all; the reason when it could not.
[[nodiscard]] std::optional<QString> writeFile(const QString& path, const QByteArray& content);

} // namespace fem::app
