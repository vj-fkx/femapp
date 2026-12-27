#include "time_history.hpp"

#include <QCoreApplication>
#include <QLocale>
#include <QSaveFile>

#include <array>
#include <cmath>
#include <variant>

namespace fem::app {

namespace {

QString tr(const char* text)
{
    return QCoreApplication::translate("fem::app::TimeHistory", text);
}

// A field of a CSV file: in quotes when it needs them.
QString csvField(QString text)
{
    if (!text.contains(QLatin1Char(',')) && !text.contains(QLatin1Char('"'))) {
        return text;
    }
    text.replace(QLatin1Char('"'), QStringLiteral("\"\""));
    return QStringLiteral("\"%1\"").arg(text);
}

} // namespace

std::vector<double> TimeHistory::component(HistoryComponent component) const
{
    std::vector<double> out;
    out.reserve(values.size());
    for (const Eigen::Vector3d& v : values) {
        out.push_back(component == HistoryComponent::Magnitude ? v.norm()
                                                               : v[static_cast<int>(component)]);
    }
    return out;
}

std::optional<TimeHistory> historyOf(const setup::AnalysisResult& result, core::NodeIndex node,
                                     HistoryQuantity quantity)
{
    const auto* transient = std::get_if<core::TransientResult>(&result.data);
    if (transient == nullptr || !result.mesh || node < 0 || node >= result.mesh->nodeCount()) {
        return std::nullopt;
    }
    TimeHistory out;
    out.node = result.mesh->nodeId(node);
    out.quantity = quantity;
    out.times.reserve(transient->frames.size());
    out.values.reserve(transient->frames.size());
    const auto n = static_cast<std::size_t>(node);
    for (const core::TransientFrame& frame : transient->frames) {
        const std::vector<Eigen::Vector3d>* values = &frame.state.displacements;
        switch (quantity) {
        case HistoryQuantity::Displacement:
            break;
        case HistoryQuantity::Velocity:
            values = &frame.velocities;
            break;
        case HistoryQuantity::Acceleration:
            values = &frame.accelerations;
            break;
        case HistoryQuantity::Reaction:
            values = &frame.state.reactions;
            break;
        }
        out.times.push_back(frame.time);
        out.values.push_back(n < values->size() ? (*values)[n] : Eigen::Vector3d::Zero());
    }
    return out;
}

std::optional<std::size_t> largestAt(std::span<const double> values)
{
    std::optional<std::size_t> found;
    for (std::size_t k = 0; k < values.size(); ++k) {
        if (std::isfinite(values[k]) &&
            (!found || std::abs(values[k]) > std::abs(values[*found]))) {
            found = k;
        }
    }
    return found;
}

QString historyName(HistoryQuantity quantity)
{
    switch (quantity) {
    case HistoryQuantity::Displacement:
        return tr("Displacement");
    case HistoryQuantity::Velocity:
        return tr("Velocity");
    case HistoryQuantity::Acceleration:
        return tr("Acceleration");
    case HistoryQuantity::Reaction:
        return tr("Reaction");
    }
    return {};
}

QString componentName(HistoryComponent component)
{
    switch (component) {
    case HistoryComponent::X:
        return QStringLiteral("x");
    case HistoryComponent::Y:
        return QStringLiteral("y");
    case HistoryComponent::Z:
        return QStringLiteral("z");
    case HistoryComponent::Magnitude:
        return tr("magnitude");
    }
    return {};
}

QString historyUnit(HistoryQuantity quantity, setup::UnitSystem units)
{
    setup::Quantity of = setup::quantity::kLength;
    switch (quantity) {
    case HistoryQuantity::Displacement:
        break;
    case HistoryQuantity::Velocity:
        of = setup::Quantity{.force = 0, .length = 1, .time = -1, .temperature = 0};
        break;
    case HistoryQuantity::Acceleration:
        of = setup::quantity::kAcceleration;
        break;
    case HistoryQuantity::Reaction:
        of = setup::quantity::kForce;
        break;
    }
    return QString::fromStdString(setup::unitLabel(units, of));
}

QByteArray historyCsv(const TimeHistory& history, setup::UnitSystem units)
{
    const QString unit = historyUnit(history.quantity, units);
    QString text = csvField(tr("Time [s]"));
    for (int c = 0; c < kHistoryComponentCount; ++c) {
        text += QLatin1Char(',');
        text += csvField(
            tr("%1 %2 of node %3 [%4]")
                .arg(historyName(history.quantity), componentName(static_cast<HistoryComponent>(c)))
                .arg(history.node)
                .arg(unit));
    }
    text += QLatin1Char('\n');
    const auto number = [](double v) {
        return QString::number(v, 'g', QLocale::FloatingPointShortest);
    };
    for (std::size_t k = 0; k < history.times.size(); ++k) {
        const Eigen::Vector3d& v = history.values[k];
        const std::array<double, 5> line{history.times[k], v.x(), v.y(), v.z(), v.norm()};
        for (std::size_t c = 0; c < line.size(); ++c) {
            text += c > 0 ? QStringLiteral(",") : QString();
            text += number(line.at(c));
        }
        text += QLatin1Char('\n');
    }
    return text.toUtf8();
}

std::optional<QString> writeFile(const QString& path, const QByteArray& content)
{
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(content) != content.size() ||
        !file.commit()) {
        return file.errorString();
    }
    return std::nullopt;
}

} // namespace fem::app
