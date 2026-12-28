#include "result_display_settings.hpp"

#include "shell_text.hpp"
#include "transient_ranges.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/solid.hpp>

#include <QCoreApplication>
#include <QLocale>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <optional>
#include <span>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace fem::app {

namespace {

using core::ResultQuantity;

constexpr std::array<const char*, core::kResultQuantityCount> kNames = {
    "u",
    "v",
    "w",
    "|u|",
    "θx",
    "θy",
    "θz",
    "N",
    "Vy",
    "Vz",
    "T",
    "My",
    "Mz",
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σx"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σy"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "τxy"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σ1"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σ2"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σ3"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "von Mises"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Tresca"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "εx"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "εy"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "γxy"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "εz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "τyz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "τzx"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "γyz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "γzx"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Nx (shell)"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Ny (shell)"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Nxy (shell)"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Mx (shell)"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "My (shell)"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Mxy (shell)"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Vx (shell)"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Vy (shell)")};

// REQ-024-17, 23: the axisymmetric names of Sxx..Ezz (x = r, y = z,
// zz = theta); the derived ones keep theirs.
constexpr std::array<const char*, 13> kAxisymmetricNames = {
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σr"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "τrz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σθ"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σ1"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σ2"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "σ3"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "von Mises"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "Tresca"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "εr"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "εz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "γrz"),
    QT_TRANSLATE_NOOP("fem::app::ResultDisplay", "εθ")};

QString tr(const char* text)
{
    return QCoreApplication::translate("fem::app::ResultDisplay", text);
}

// REQ-024-23: the strains have no unit.
bool isStrain(ResultQuantity quantity)
{
    return (quantity >= ResultQuantity::Exx && quantity <= ResultQuantity::Ezz) ||
           quantity == ResultQuantity::Gyz || quantity == ResultQuantity::Gzx;
}

// REQ-035-09: the moments of the shells, per length.
bool isShellMoment(ResultQuantity quantity)
{
    return quantity >= ResultQuantity::Mxx && quantity <= ResultQuantity::Mxy;
}

// The label of the unit of a quantity: "kN·m", "rad", or none (strains).
QString unitLabelOf(ResultQuantity quantity, setup::UnitSystem units)
{
    if (isStrain(quantity)) {
        return {};
    }
    if (isShellMoment(quantity)) {
        // "kN·m/m" says more than the "kN" it equals.
        return shellMomentUnit(units);
    }
    const setup::Quantity unit = quantityUnit(quantity);
    return unit == setup::quantity::kNone ? QStringLiteral("rad")
                                          : QString::fromStdString(setup::unitLabel(units, unit));
}

// The unit after a value: " kN·m", " rad", or nothing in a mode shape.
QString unitText(ResultQuantity quantity, setup::UnitSystem units, bool modeShape)
{
    const QString label = modeShape ? QString() : unitLabelOf(quantity, units);
    return label.isEmpty() ? QString() : QStringLiteral(" ") + label;
}

QString lengthText(setup::UnitSystem units)
{
    return QString::fromStdString(setup::unitLabel(units, setup::quantity::kLength));
}

// "node 12", or "bar 17, x = 2.5 m".
QString whereText(const core::Mesh& mesh, core::ElementIndex element, const core::Station& at,
                  core::NodeIndex node, setup::UnitSystem units)
{
    if (node >= 0) {
        return tr("node %1").arg(mesh.nodeId(node));
    }
    return tr("bar %1, x = %2 %3")
        .arg(mesh.elementId(element))
        .arg(formatResult(at.x), lengthText(units));
}

QString vectorText(const Eigen::Vector3d& v)
{
    return QStringLiteral("(%1, %2, %3)")
        .arg(formatResult(v.x()), formatResult(v.y()), formatResult(v.z()));
}

// "u = (1, 2, 3) m"; without the unit in a mode shape.
QString displacementText(const Eigen::Vector3d& u, setup::UnitSystem units, bool modeShape)
{
    const QString text = QStringLiteral("u = %1").arg(vectorText(u));
    return modeShape ? text : text + QStringLiteral(" ") + lengthText(units);
}

// The element of the bar that holds a sample.
core::ElementIndex elementOf(const core::ShapeSamples& shape, std::uint32_t sample)
{
    const auto after = std::ranges::upper_bound(shape.bars, sample, {}, &core::SampledBar::first);
    return after == shape.bars.begin() ? -1 : std::prev(after)->element;
}

// A label of the extremes: its value, where it is and what it says there.
struct ExtremeAt
{
    double value = 0.0;
    Eigen::Vector3d at = Eigen::Vector3d::Zero();
    Eigen::Vector3d displacement = Eigen::Vector3d::Zero();
    QString where;
};

// The position of `element` among the 2D (or 3D) elements of `corners`, or
// none.
template <typename Corners>
std::optional<std::size_t> planeIndex(const Corners& corners, core::ElementIndex element)
{
    const auto found = std::ranges::lower_bound(corners.elements, element);
    if (found == corners.elements.end() || *found != element ||
        corners.offsets.size() != corners.elements.size() + 1) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(std::distance(corners.elements.begin(), found));
}

// The displacement of a node, zero without one.
Eigen::Vector3d displacementOf(const core::StaticResult& solved, core::NodeIndex node)
{
    const auto n = static_cast<std::size_t>(node);
    return node >= 0 && n < solved.displacements.size() ? solved.displacements[n]
                                                        : Eigen::Vector3d::Zero();
}

// REQ-024-17, 025-22: an extreme of the field of the 2D (or 3D) elements,
// at its corner.
template <typename Corners>
std::optional<ExtremeAt> planeExtreme(const core::Mesh& mesh, const core::StaticResult& solved,
                                      const Corners& corners, const core::PlaneExtreme& extreme)
{
    if (extreme.corner >= corners.nodes.size() || corners.offsets.empty()) {
        return std::nullopt;
    }
    const auto after = std::ranges::upper_bound(corners.offsets, extreme.corner);
    const auto k = static_cast<std::size_t>(std::distance(corners.offsets.begin(), after)) - 1;
    if (after == corners.offsets.begin() || k >= corners.elements.size()) {
        return std::nullopt;
    }
    const core::NodeIndex node = corners.nodes[extreme.corner];
    return ExtremeAt{.value = extreme.value,
                     .at = mesh.nodeCoordinates(node),
                     .displacement = displacementOf(solved, node),
                     .where = tr("element %1, node %2")
                                  .arg(mesh.elementId(corners.elements[k]))
                                  .arg(mesh.nodeId(node))};
}

// REQ-028-21: whether an element is quadratic (its query lists the stresses
// at all its nodes).
bool isQuadratic(const core::Mesh& mesh, core::ElementIndex element)
{
    return core::elementTypeInfo(mesh.elementType(element)).order >= 2;
}

// The components of a 2D stress, "σx = 1, σy = 2, τxy = 3, σz = 4" (the
// axisymmetric names in that state).
QString planeStressText(const core::PlaneTensor& t, bool axisymmetric)
{
    return (axisymmetric ? QStringLiteral("σr = %1, σz = %2, τrz = %3, σθ = %4")
                         : QStringLiteral("σx = %1, σy = %2, τxy = %3, σz = %4"))
        .arg(formatResult(t.xx), formatResult(t.yy), formatResult(t.xy), formatResult(t.zz));
}

QString solidStressText(const core::SolidTensor& t)
{
    return QStringLiteral("σx = %1, σy = %2, σz = %3, τxy = %4, τyz = %5, τzx = %6")
        .arg(formatResult(t.xx), formatResult(t.yy), formatResult(t.zz), formatResult(t.xy),
             formatResult(t.yz), formatResult(t.zx));
}

// REQ-028-21: one line per node of a quadratic element, "node 12: σx = ...",
// its mid-edge nodes included, in the local order of the element.
template <typename Tensor, typename Text>
void appendNodeStresses(QStringList& lines, const core::Mesh& mesh, core::ElementIndex element,
                        std::span<const Tensor> stresses, const QString& unit, const Text& text)
{
    const auto nodes = mesh.elementNodes(element);
    for (std::size_t k = 0; k < stresses.size() && k < nodes.size(); ++k) {
        lines.append(tr("node %1: %2%3").arg(mesh.nodeId(nodes[k])).arg(text(stresses[k]), unit));
    }
}

// REQ-024-19: the query of a point of a 2D element: the element, the node
// nearest, the quantity there (nodal average and the element's own,
// interpolated from the corners) and the displacement.
struct PlaneQueryInput
{
    const core::Mesh* mesh = nullptr;
    const core::StaticResult* solved = nullptr;
    const core::PlaneCorners* corners = nullptr;
    const core::PlaneField* field = nullptr; // of `quantity`, or nullptr
    ResultQuantity quantity = ResultQuantity::UMagnitude;
    QString name;
    QString unit;
    bool colored = true;
    setup::UnitSystem units = setup::UnitSystem::NewtonMetre;
    bool modeShape = false; // REQ-033-12: no stresses, no units
    core::ShellSide side = core::ShellSide::Top;
};

// REQ-035-12: the forces of a shell at its centroid, in its local axes.
void appendShellForces(QStringList& lines, const core::ShellTensor& f, setup::UnitSystem units)
{
    const QString force =
        QString::fromStdString(setup::unitLabel(units, setup::quantity::kForcePerLength));
    lines.append(tr("Centroid: Nx = %1, Ny = %2, Nxy = %3 %4")
                     .arg(formatResult(f.nxx), formatResult(f.nyy), formatResult(f.nxy), force));
    lines.append(QStringLiteral("Mx = %1, My = %2, Mxy = %3 %4")
                     .arg(formatResult(f.mxx), formatResult(f.myy), formatResult(f.mxy),
                          shellMomentUnit(units)));
    lines.append(
        QStringLiteral("Vx = %1, Vy = %2 %3").arg(formatResult(f.vxz), formatResult(f.vyz), force));
}

std::optional<render::ResultLabel> planeQueryLabel(const PlaneQueryInput& in,
                                                   const render::PlanePick& pick)
{
    const core::Mesh& mesh = *in.mesh;
    const core::PlaneCorners& corners = *in.corners;
    const std::optional<std::size_t> k = planeIndex(corners, pick.element);
    if (!k) {
        return std::nullopt;
    }
    const std::uint32_t first = corners.offsets[*k];
    const std::uint32_t count = corners.offsets[*k + 1] - first;
    if (count == 0 || first + count > corners.nodes.size()) {
        return std::nullopt;
    }
    const core::ElementType type = mesh.elementType(pick.element);
    const auto interpolate = [&](const std::vector<double>& values) {
        return core::interpolateNodes(type, values, pick.xi);
    };
    const bool fieldFits = in.field != nullptr && in.field->values.size() == corners.count();
    std::vector<double> averaged(count);
    std::vector<double> own(count);
    std::array<std::vector<double>, 3> u{std::vector<double>(count), std::vector<double>(count),
                                         std::vector<double>(count)};
    std::array<std::vector<double>, 3> x = u;
    for (std::uint32_t c = 0; c < count; ++c) {
        const core::NodeIndex node = corners.nodes[first + c];
        own[c] =
            core::cornerValue(*in.solved, pick.element, static_cast<int>(c), in.quantity, in.side);
        averaged[c] = fieldFits ? static_cast<double>(in.field->values[first + c]) : own[c];
        const Eigen::Vector3d d = displacementOf(*in.solved, node);
        const Eigen::Vector3d p = mesh.nodeCoordinates(node);
        for (std::size_t i = 0; i < 3; ++i) {
            u.at(i)[c] = d(static_cast<Eigen::Index>(i));
            x.at(i)[c] = p(static_cast<Eigen::Index>(i));
        }
    }
    const Eigen::Vector3d displacement(interpolate(u[0]), interpolate(u[1]), interpolate(u[2]));
    const Eigen::Vector3d position(interpolate(x[0]), interpolate(x[1]), interpolate(x[2]));
    const core::NodeIndex node =
        pick.node >= 0
            ? pick.node
            : corners.nodes[first + std::min<std::uint32_t>(static_cast<std::uint32_t>(pick.corner),
                                                            count - 1)];
    QStringList lines;
    lines.append(
        tr("element %1, node %2").arg(mesh.elementId(pick.element)).arg(mesh.nodeId(node)));
    if (in.colored) {
        const double value = interpolate(averaged);
        if (core::isPlaneQuantity(in.quantity)) {
            const bool nodal = fieldFits && in.field->averaging == core::Averaging::Nodal;
            if (nodal && std::isfinite(value)) {
                lines.append(
                    tr("%1 = %2%3 (nodal average)").arg(in.name, formatResult(value), in.unit));
            }
            if (const double element = interpolate(own); std::isfinite(element)) {
                lines.append(
                    tr("%1 = %2%3 (element)").arg(in.name, formatResult(element), in.unit));
            }
        } else if (std::isfinite(value)) {
            lines.append(QStringLiteral("%1 = %2%3").arg(in.name, formatResult(value), in.unit));
        }
    }
    const bool shell = pick.element >= 0 && in.solved->shells.count(pick.element) > 0;
    if (!in.modeShape && shell) {
        appendShellForces(lines, in.solved->shells.centroidOf(pick.element), in.units);
    }
    // REQ-028-21: of a quadratic element, the stresses at its centroid and
    // at all its nodes.
    if (!in.modeShape && !shell && isQuadratic(mesh, pick.element)) {
        const bool axisymmetric = in.solved->planeState == core::PlaneState::Axisymmetric;
        const QString stress = unitText(ResultQuantity::Sxx, in.units, false);
        const auto text = [axisymmetric](const core::PlaneTensor& t) {
            return planeStressText(t, axisymmetric);
        };
        lines.append(
            tr("Centroid: %1%2").arg(text(in.solved->planes.centroidOf(pick.element)), stress));
        appendNodeStresses(lines, mesh, pick.element, in.solved->planes.stressOf(pick.element),
                           stress, text);
    }
    lines.append(displacementText(displacement, in.units, in.modeShape));
    return render::ResultLabel{.kind = render::ResultLabel::Kind::Query,
                               .at = position,
                               .displacement = displacement,
                               .text = lines.join(QLatin1Char('\n')),
                               .bar = {}};
}

// REQ-025-24: the query of a 3D element: the element and the node of the
// corner picked, the quantity at its corners (the nodal average at the one
// picked, the element's own at each), its stresses at the centroid and the
// displacement of that node.
struct SolidQueryInput
{
    const core::Mesh* mesh = nullptr;
    const core::StaticResult* solved = nullptr;
    const core::SolidCorners* corners = nullptr;
    const core::SolidField* field = nullptr; // of `quantity`, or nullptr
    ResultQuantity quantity = ResultQuantity::UMagnitude;
    QString name;
    QString unit;
    bool colored = true;
    setup::UnitSystem units = setup::UnitSystem::NewtonMetre;
    bool modeShape = false; // REQ-033-12: no stresses, no units
};

std::optional<render::ResultLabel> solidQueryLabel(const SolidQueryInput& in,
                                                   const render::SolidPick& pick)
{
    const core::Mesh& mesh = *in.mesh;
    const core::SolidCorners& corners = *in.corners;
    const std::optional<std::size_t> k = planeIndex(corners, pick.element);
    const auto at = static_cast<std::size_t>(pick.element);
    if (!k || pick.element < 0 || at >= in.solved->solids.elementCount()) {
        return std::nullopt;
    }
    const std::uint32_t first = corners.offsets[*k];
    const std::uint32_t count = corners.offsets[*k + 1] - first;
    if (count == 0 || first + count > corners.nodes.size()) {
        return std::nullopt;
    }
    const auto corner =
        std::min<std::uint32_t>(static_cast<std::uint32_t>(std::max(pick.corner, 0)), count - 1);
    const core::NodeIndex node = pick.node >= 0 ? pick.node : corners.nodes[first + corner];
    const bool quadratic = isQuadratic(mesh, pick.element);
    QStringList lines;
    lines.append(
        tr("element %1, node %2").arg(mesh.elementId(pick.element)).arg(mesh.nodeId(node)));
    if (in.colored) {
        const bool fieldFits = in.field != nullptr && in.field->values.size() == corners.count();
        if (core::isPlaneQuantity(in.quantity) && fieldFits &&
            in.field->averaging == core::Averaging::Nodal) {
            const double value = in.field->values[first + corner];
            if (std::isfinite(value)) {
                lines.append(
                    tr("%1 = %2%3 (nodal average)").arg(in.name, formatResult(value), in.unit));
            }
        }
        QStringList values;
        bool any = false;
        for (std::uint32_t c = 0; c < count; ++c) {
            const std::optional<double> value =
                core::solidCornerValue(*in.solved, pick.element, static_cast<int>(c), in.quantity);
            any = any || (value && std::isfinite(*value));
            values.append(value && std::isfinite(*value) ? formatResult(*value)
                                                         : QStringLiteral("-"));
        }
        if (any) {
            // REQ-028-21: a quadratic element has values at all its nodes.
            lines.append((quadratic ? tr("%1 at the nodes: %2%3") : tr("%1 at the corners: %2%3"))
                             .arg(in.name, values.join(QStringLiteral("; ")), in.unit));
        }
    }
    if (!in.modeShape) {
        const core::SolidTensor t = in.solved->solids.centroidOf(pick.element);
        const QString stress = unitText(ResultQuantity::Sxx, in.units, false);
        lines.append(tr("Centroid: σx = %1, σy = %2, σz = %3%4")
                         .arg(formatResult(t.xx), formatResult(t.yy), formatResult(t.zz), stress));
        lines.append(tr("τxy = %1, τyz = %2, τzx = %3%4")
                         .arg(formatResult(t.xy), formatResult(t.yz), formatResult(t.zx), stress));
        lines.append(tr("von Mises = %1%2").arg(formatResult(core::vonMises(t)), stress));
        if (quadratic) {
            appendNodeStresses(lines, mesh, pick.element, in.solved->solids.stressOf(pick.element),
                               stress, solidStressText);
        }
    }
    const Eigen::Vector3d displacement = displacementOf(*in.solved, node);
    lines.append(displacementText(displacement, in.units, in.modeShape));
    return render::ResultLabel{.kind = render::ResultLabel::Kind::Query,
                               .at = pick.point,
                               .displacement = displacement,
                               .text = lines.join(QLatin1Char('\n')),
                               .bar = {}};
}

} // namespace

bool isModeShape(const setup::AnalysisResult& result)
{
    return result.settings.type == setup::AnalysisType::Buckling ||
           result.settings.type == setup::AnalysisType::Modal;
}

bool hasPlanes(const setup::AnalysisResult& result)
{
    const core::StaticResult* solved = staticOf(result);
    return solved != nullptr && solved->planes.any();
}

bool hasSolids(const setup::AnalysisResult& result)
{
    const core::StaticResult* solved = staticOf(result);
    return solved != nullptr && solved->solids.any();
}

bool hasShells(const setup::AnalysisResult& result)
{
    const core::StaticResult* solved = staticOf(result);
    return solved != nullptr && solved->shells.any();
}

bool isAxisymmetric(const setup::AnalysisResult& result)
{
    const core::StaticResult* solved = staticOf(result);
    return solved != nullptr && solved->planeState == core::PlaneState::Axisymmetric;
}

std::vector<ResultQuantity> quantitiesOf(const setup::AnalysisResult& result)
{
    const bool modeShape = isModeShape(result);
    const bool solids = !modeShape && hasSolids(result);
    // REQ-024-17, 025-21: the continuum quantities with 2D or 3D elements;
    // Syz..Gzx with 3D elements only. REQ-035-09: those of the shells too.
    // They have no strain across their thickness (Ezz).
    const bool shells = !modeShape && hasShells(result);
    const bool planes = solids || (!modeShape && hasPlanes(result));
    std::vector<ResultQuantity> out;
    for (int q = 0; q < core::kResultQuantityCount; ++q) {
        const auto quantity = static_cast<ResultQuantity>(q);
        const bool offered = core::isShellQuantity(quantity)   ? shells
                             : core::isSolidQuantity(quantity) ? solids
                             : core::isPlaneQuantity(quantity)
                                 ? planes || (shells && quantity != ResultQuantity::Ezz)
                                 : !modeShape || !core::isForce(quantity);
        if (offered) {
            out.push_back(quantity);
        }
    }
    return out;
}

ResultQuantity shownQuantity(const setup::AnalysisResult& result, ResultQuantity wanted)
{
    if (isModeShape(result) && core::isForce(wanted)) {
        return ResultQuantity::UMagnitude;
    }
    // REQ-024-17, 025-21: a stress without 2D or 3D elements; Syz..Gzx
    // without 3D elements.
    if (core::isPlaneQuantity(wanted) && !isModeShape(result)) {
        const bool solids = hasSolids(result);
        const bool shells = hasShells(result);
        const bool offered =
            core::isShellQuantity(wanted) ? shells
            : core::isSolidQuantity(wanted)
                ? solids
                : solids || hasPlanes(result) || (shells && wanted != ResultQuantity::Ezz);
        if (!offered) {
            return ResultQuantity::UMagnitude;
        }
    } else if (core::isPlaneQuantity(wanted)) {
        return ResultQuantity::UMagnitude;
    }
    return wanted;
}

QString quantityName(ResultQuantity quantity, bool axisymmetric)
{
    if (core::isPlaneQuantity(quantity)) {
        // REQ-024-23: the names of the 2D quantities through tr().
        const auto at =
            static_cast<std::size_t>(quantity) - static_cast<std::size_t>(ResultQuantity::Sxx);
        return tr(axisymmetric && at < kAxisymmetricNames.size()
                      ? kAxisymmetricNames.at(at)
                      : kNames.at(static_cast<std::size_t>(quantity)));
    }
    return QString::fromUtf8(kNames.at(static_cast<std::size_t>(quantity)));
}

setup::Quantity quantityUnit(ResultQuantity quantity)
{
    switch (quantity) {
    case ResultQuantity::Ux:
    case ResultQuantity::Uy:
    case ResultQuantity::Uz:
    case ResultQuantity::UMagnitude:
        return setup::quantity::kLength;
    case ResultQuantity::N:
    case ResultQuantity::Vy:
    case ResultQuantity::Vz:
        return setup::quantity::kForce;
    case ResultQuantity::T:
    case ResultQuantity::My:
    case ResultQuantity::Mz:
        return setup::quantity::kMoment;
    case ResultQuantity::Sxx:
    case ResultQuantity::Syy:
    case ResultQuantity::Sxy:
    case ResultQuantity::Szz:
    case ResultQuantity::S1:
    case ResultQuantity::S2:
    case ResultQuantity::S3:
    case ResultQuantity::VonMises:
    case ResultQuantity::Tresca:
    case ResultQuantity::Syz: // REQ-025-21
    case ResultQuantity::Szx:
        return setup::quantity::kStress; // REQ-024-23
    case ResultQuantity::Nxx:            // REQ-035-09, per length
    case ResultQuantity::Nyy:
    case ResultQuantity::Nxy:
    case ResultQuantity::Vxz:
    case ResultQuantity::Vyz:
        return setup::quantity::kForcePerLength;
    case ResultQuantity::Mxx:
    case ResultQuantity::Myy:
    case ResultQuantity::Mxy:
        return setup::quantity::kForce; // moment per length
    default:
        return setup::quantity::kNone; // rotations, in rad
    }
}

QString shellMomentUnit(setup::UnitSystem units)
{
    return QStringLiteral("%1/%2").arg(
        QString::fromStdString(setup::unitLabel(units, setup::quantity::kMoment)),
        QString::fromStdString(setup::unitLabel(units, setup::quantity::kLength)));
}

QString quantityTitle(ResultQuantity quantity, setup::UnitSystem units, bool modeShape,
                      bool axisymmetric, std::optional<core::ShellSide> side)
{
    QString name = quantityName(quantity, axisymmetric);
    if (side && dependsOnSide(quantity)) {
        name = atSideText(name, *side);
    }
    if (modeShape) {
        return tr("%1 (normalized)").arg(name);
    }
    const QString label = unitLabelOf(quantity, units);
    return label.isEmpty() ? name : QStringLiteral("%1 [%2]").arg(name, label);
}

QString formatResult(double value)
{
    constexpr int kDigits = 6;
    return QLocale().toString(value, 'g', kDigits);
}

QString cellText(const QVariant& value)
{
    if (value.typeId() == QMetaType::Double || value.typeId() == QMetaType::Float) {
        return formatResult(value.toDouble());
    }
    return value.toString();
}

render::ResultDisplay displayFor(const ResultDisplaySettings& settings,
                                 const core::FieldSamples& field, double autoScale, bool modeShape,
                                 const core::PlaneField* plane, const core::SolidField* solid,
                                 std::optional<std::pair<double, double>> overall)
{
    render::ResultDisplay display;
    switch (settings.scaleMode) {
    case ScaleMode::Automatic:
        display.scale = autoScale;
        break;
    case ScaleMode::User:
        display.scale = settings.userScale;
        break;
    case ScaleMode::Real:
        display.scale = 1.0;
        break;
    }
    display.deformed = settings.deformed;
    display.original = settings.original;
    display.colored = settings.colored;
    double min = settings.rangeFixed ? settings.rangeMin : field.min.value;
    double max = settings.rangeFixed ? settings.rangeMax : field.max.value;
    // REQ-024-17, 025-22: the union of the finite values of the bars and of
    // the 2D and 3D elements.
    if (!settings.rangeFixed && overall) {
        std::tie(min, max) = *overall; // REQ-034-15
    } else if (!settings.rangeFixed) {
        bool any = std::ranges::any_of(field.values, [](double v) { return std::isfinite(v); });
        const auto join = [&](ResultQuantity quantity, const std::vector<float>& values,
                              const core::PlaneExtreme& low, const core::PlaneExtreme& high) {
            if (quantity != field.quantity ||
                std::ranges::none_of(values, [](float v) { return std::isfinite(v); })) {
                return;
            }
            min = any ? std::min(min, low.value) : low.value;
            max = any ? std::max(max, high.value) : high.value;
            any = true;
        };
        if (plane != nullptr) {
            join(plane->quantity, plane->values, plane->min, plane->max);
        }
        if (solid != nullptr) {
            join(solid->quantity, solid->values, solid->min, solid->max);
        }
    }
    if (!(max > min)) {
        // REQ-012-11 (design §7): one value: a range around it.
        const double value = min;
        min = value != 0.0 ? value - 1.0 : -1.0;
        max = value != 0.0 ? value + 1.0 : 1.0;
    }
    display.min = min;
    display.max = max;
    display.bands = settings.bands;
    display.animation = modeShape ? render::Animation::Mode : render::Animation::Static;
    display.period = settings.period;
    display.playing = settings.playing;
    return display;
}

std::optional<ResultQuantity> shownDiagram(const setup::AnalysisResult& result,
                                           const ResultDisplaySettings& settings)
{
    if (!settings.diagram || !core::isForce(*settings.diagram) || isModeShape(result)) {
        return std::nullopt;
    }
    return settings.diagram;
}

render::DiagramDisplay diagramDisplayFor(const ResultDisplaySettings& settings, double autoScale)
{
    return {.scale = settings.diagramScaleMode == ScaleMode::User ? settings.diagramUserScale
                                                                  : autoScale,
            .labels = settings.diagramLabels};
}

std::vector<render::ResultLabel> diagramAnnotations(const DiagramLabelInput& in)
{
    std::vector<render::ResultLabel> out;
    if (in.result == nullptr || in.fields == nullptr || in.shape == nullptr ||
        in.field == nullptr || !in.settings.diagramLabels) {
        return out;
    }
    const std::optional<ResultQuantity> force = shownDiagram(*in.result, in.settings);
    const core::ShapeSamples& shape = *in.shape;
    if (!force || in.field->quantity != *force || shape.axes.size() != shape.positions.size() ||
        in.field->values.size() != shape.positions.size()) {
        return out;
    }
    const core::DiagramAxis axis = core::diagramAxis(*force);
    const QString unit = unitText(*force, in.units, false);
    const auto ordinate = [&](const Eigen::Matrix3d& axes, double value) -> Eigen::Vector3d {
        return value * axis.sign * axes.col(axis.axis);
    };
    // The ends of each bar, and where its samples are.
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> ends;
    const auto elements =
        in.fields->mesh ? static_cast<std::size_t>(in.fields->mesh->elementCount()) : 0;
    std::vector<std::size_t> barOf(elements, shape.bars.size());
    ends.reserve(shape.bars.size());
    for (const core::SampledBar& bar : shape.bars) {
        if (bar.count == 0) {
            ends.emplace_back();
            continue;
        }
        const std::size_t first = bar.first;
        const std::size_t last = first + bar.count - 1;
        const auto span = std::pair{shape.positions[first], shape.positions[last]};
        const auto e = static_cast<std::size_t>(bar.element);
        if (e < barOf.size()) {
            barOf[e] = ends.size();
        }
        ends.push_back(span);
        for (const std::size_t k : {first, last}) {
            const double value = in.field->values[k];
            if (!std::isfinite(value)) {
                continue;
            }
            out.push_back({.kind = render::ResultLabel::Kind::Diagram,
                           .at = shape.positions[k],
                           .displacement = ordinate(shape.axes[k], value),
                           .text = formatResult(value) + unit,
                           .bar = span});
        }
    }
    // The extremes inside the bars (REQ-013-05: where the core has them).
    for (const core::BarExtreme& extreme : in.extremes) {
        const auto e = static_cast<std::size_t>(extreme.element);
        if (e >= barOf.size() || barOf[e] >= ends.size() || e >= in.fields->beams.size()) {
            continue;
        }
        const std::optional<core::BeamResult>& beam = in.fields->beams[e];
        if (!beam.has_value()) {
            continue;
        }
        const core::BeamPlacement placement = beam->placementAt(extreme.at.x);
        out.push_back({.kind = render::ResultLabel::Kind::Diagram,
                       .at = placement.position,
                       .displacement = ordinate(placement.axes, extreme.value),
                       .text = QStringLiteral("%1%2\nx = %3 %4")
                                   .arg(formatResult(extreme.value), unit,
                                        formatResult(extreme.at.x), lengthText(in.units)),
                       .bar = ends[barOf[e]]});
    }
    return out;
}

render::ResultAnnotations annotationsFor(const AnnotationInput& in)
{
    render::ResultAnnotations out;
    if (in.result == nullptr || in.fields == nullptr || in.shape == nullptr ||
        in.field == nullptr || !in.fields->mesh) {
        return out;
    }
    const setup::AnalysisResult& result = *in.result;
    const core::Mesh& mesh = *in.fields->mesh;
    const bool modeShape = isModeShape(result);
    const ResultQuantity quantity = in.field->quantity;
    const QString unit = unitText(quantity, in.units, modeShape);
    const bool axisymmetric = isAxisymmetric(result);
    // REQ-035-10: a stress or a strain of the shells says where it is.
    const std::optional<core::ShellSide> side =
        !modeShape && hasShells(result) ? std::optional(in.settings.side) : std::nullopt;
    const QString name = side && dependsOnSide(quantity)
                             ? atSideText(quantityName(quantity, axisymmetric), *side)
                             : quantityName(quantity, axisymmetric);
    const core::StaticResult* solved = modeShape ? in.modeShape : staticOf(result, in.mode);
    // REQ-024-17: the field of the 2D elements, when it is of the quantity.
    const core::PlaneField* plane = in.planeField != nullptr && in.planeCorners != nullptr &&
                                            solved != nullptr &&
                                            in.planeField->quantity == quantity &&
                                            in.planeField->values.size() == in.planeCorners->count()
                                        ? in.planeField
                                        : nullptr;
    // REQ-025-22: the field of the 3D elements, when it is of the quantity.
    const core::SolidField* solid = in.solidField != nullptr && in.solidCorners != nullptr &&
                                            solved != nullptr &&
                                            in.solidField->quantity == quantity &&
                                            in.solidField->values.size() == in.solidCorners->count()
                                        ? in.solidField
                                        : nullptr;

    // REQ-012-11: the legend.
    if (in.settings.colored) {
        render::ResultLegend legend;
        legend.title = quantityTitle(quantity, in.units, modeShape, axisymmetric, side);
        legend.min = in.display.min;
        legend.max = in.display.max;
        legend.bands = in.display.bands;
        for (const double tick : render::legendTicks(legend.min, legend.max, legend.bands)) {
            legend.ticks.emplace_back(tick, formatResult(tick));
        }
        out.legend = std::move(legend);
    }

    // The headline (REQ-012-02, 06, 14).
    if (!in.caseName.isEmpty()) {
        out.headline.append(in.caseName);
    }
    const QString how = in.settings.scaleMode == ScaleMode::Automatic ? tr("auto")
                        : in.settings.scaleMode == ScaleMode::User    ? tr("user")
                                                                      : tr("real");
    out.headline.append(tr("Scale \u00d7%1 (%2)").arg(formatResult(in.display.scale), how));
    if (const auto* modes = std::get_if<core::BucklingResult>(&result.data)) {
        const auto index = static_cast<std::size_t>(in.mode);
        if (index < modes->modes.size()) {
            out.headline.append(tr("Mode %1: factor %2")
                                    .arg(in.mode + 1)
                                    .arg(formatResult(modes->modes[index].factor)));
        }
    }
    // REQ-033-12: the mode and its frequency.
    if (const auto* modal = std::get_if<core::ModalResult>(&result.data)) {
        const auto index = static_cast<std::size_t>(in.mode);
        if (index < modal->modes.size()) {
            out.headline.append(tr("Mode %1: %2 Hz")
                                    .arg(in.mode + 1)
                                    .arg(formatResult(modal->modes[index].frequency)));
        }
    }
    // REQ-034-06, 15: the instant and its time.
    if (const auto* transient = std::get_if<core::TransientResult>(&result.data);
        transient != nullptr && !transient->frames.empty()) {
        const int count = instantCount(result);
        const int instant = std::clamp(in.mode, 0, count - 1);
        out.headline.append(tr("Instant %1 of %2: t = %3 s")
                                .arg(instant + 1)
                                .arg(count)
                                .arg(formatResult(instantTime(result, instant).value_or(0.0))));
        if (transient->groundMotion) {
            out.headline.append(tr("Displacements relative to the base"));
        }
    }
    if (!in.current) {
        out.headline.append(tr("Out of date: the model changed after this analysis."));
        out.warning = true;
    }

    // REQ-012-18: the query.
    if (in.query) {
        const render::ResultPick& pick = *in.query;
        const core::Station station = pick.station;
        QStringList lines;
        lines.append(whereText(mesh, pick.element, station, pick.node, in.units));
        if (in.settings.colored) {
            const double value = core::valueAt(*in.fields, pick.element, station, quantity);
            if (std::isfinite(value)) {
                lines.append(QStringLiteral("%1 = %2%3").arg(name, formatResult(value), unit));
            }
        }
        const Eigen::Vector3d u = core::displacementAt(*in.fields, pick.element, station);
        lines.append(displacementText(u, in.units, modeShape));
        out.labels.push_back({.kind = render::ResultLabel::Kind::Query,
                              .at = core::positionAt(*in.fields, pick.element, station),
                              .displacement = u,
                              .text = lines.join(QLatin1Char('\n')),
                              .bar = {}});
    }
    // REQ-024-19: the query of a 2D element.
    if (in.planeQuery && in.planeCorners != nullptr && solved != nullptr) {
        const PlaneQueryInput query{.mesh = &mesh,
                                    .solved = solved,
                                    .corners = in.planeCorners,
                                    .field = plane,
                                    .quantity = quantity,
                                    .name = name,
                                    .unit = unit,
                                    .colored = in.settings.colored,
                                    .units = in.units,
                                    .modeShape = modeShape,
                                    .side = in.settings.side};
        if (std::optional<render::ResultLabel> label = planeQueryLabel(query, *in.planeQuery)) {
            out.labels.push_back(std::move(*label));
        }
    }
    // REQ-025-24: the query of a 3D element.
    if (in.solidQuery && in.solidCorners != nullptr && solved != nullptr) {
        const SolidQueryInput query{.mesh = &mesh,
                                    .solved = solved,
                                    .corners = in.solidCorners,
                                    .field = solid,
                                    .quantity = quantity,
                                    .name = name,
                                    .unit = unit,
                                    .colored = in.settings.colored,
                                    .units = in.units,
                                    .modeShape = modeShape};
        if (std::optional<render::ResultLabel> label = solidQueryLabel(query, *in.solidQuery)) {
            out.labels.push_back(std::move(*label));
        }
    }

    // REQ-012-17: the extremes of the quantity colored; REQ-024-19: among
    // the bars and the corners of the 2D elements.
    const bool anyValue =
        std::ranges::any_of(in.field->values, [](double v) { return std::isfinite(v); });
    const bool anyPlaneValue = plane != nullptr && std::ranges::any_of(plane->values, [](float v) {
                                   return std::isfinite(v);
                               });
    const bool anySolidValue = solid != nullptr && std::ranges::any_of(solid->values, [](float v) {
                                   return std::isfinite(v);
                               });
    if (in.settings.extremes && in.settings.colored &&
        (anyValue || anyPlaneValue || anySolidValue)) {
        const auto barExtreme = [&](const core::Extreme& extreme) -> std::optional<ExtremeAt> {
            const std::uint32_t sample = extreme.sample;
            if (!anyValue || sample >= in.shape->stations.size()) {
                return std::nullopt;
            }
            const core::Station& station = in.shape->stations[sample];
            const core::ElementIndex element = elementOf(*in.shape, sample);
            return ExtremeAt{.value = extreme.value,
                             .at = in.shape->positions[sample],
                             .displacement = in.shape->displacements[sample],
                             .where = whereText(mesh, element, station, station.node, in.units)};
        };
        const auto cornerExtreme = [&](const core::PlaneExtreme& extreme) {
            return anyPlaneValue ? planeExtreme(mesh, *solved, *in.planeCorners, extreme)
                                 : std::nullopt;
        };
        const std::optional<ExtremeAt> barMax = barExtreme(in.field->max);
        const std::optional<ExtremeAt> barMin = barExtreme(in.field->min);
        const std::optional<ExtremeAt> planeMax =
            anyPlaneValue ? cornerExtreme(plane->max) : std::nullopt;
        const std::optional<ExtremeAt> planeMin =
            anyPlaneValue ? cornerExtreme(plane->min) : std::nullopt;
        // REQ-025-22: and among the corners of the 3D elements.
        const std::optional<ExtremeAt> solidMax =
            anySolidValue ? planeExtreme(mesh, *solved, *in.solidCorners, solid->max)
                          : std::nullopt;
        const std::optional<ExtremeAt> solidMin =
            anySolidValue ? planeExtreme(mesh, *solved, *in.solidCorners, solid->min)
                          : std::nullopt;
        std::optional<ExtremeAt> largest =
            !planeMax || (barMax && barMax->value >= planeMax->value) ? barMax : planeMax;
        std::optional<ExtremeAt> smallest =
            !planeMin || (barMin && barMin->value <= planeMin->value) ? barMin : planeMin;
        if (solidMax && (!largest || solidMax->value > largest->value)) {
            largest = solidMax;
        }
        if (solidMin && (!smallest || solidMin->value < smallest->value)) {
            smallest = solidMin;
        }
        for (const auto& [label, extreme] :
             {std::pair{tr("max"), largest}, std::pair{tr("min"), smallest}}) {
            if (!extreme) {
                continue;
            }
            out.labels.push_back(
                {.kind = render::ResultLabel::Kind::Extreme,
                 .at = extreme->at,
                 .displacement = extreme->displacement,
                 .text = QStringLiteral("%1 %2 = %3%4\n%5")
                             .arg(label, name, formatResult(extreme->value), unit, extreme->where),
                 .bar = {}});
        }
    }

    // REQ-012-16: the reactions of the supported nodes.
    if (in.settings.reactions && solved != nullptr) {
        double largestForce = 0.0;
        double largestMoment = 0.0;
        for (const core::NodeIndex node : result.supported) {
            const auto n = static_cast<std::size_t>(node);
            if (n < solved->reactions.size()) {
                largestForce = std::max(largestForce, solved->reactions[n].cwiseAbs().maxCoeff());
            }
            if (n < solved->reactionMoments.size()) {
                largestMoment =
                    std::max(largestMoment, solved->reactionMoments[n].cwiseAbs().maxCoeff());
            }
        }
        constexpr double kNegligible = 1e-9;
        const QString force =
            QString::fromStdString(setup::unitLabel(in.units, setup::quantity::kForce));
        const QString moment =
            QString::fromStdString(setup::unitLabel(in.units, setup::quantity::kMoment));
        static constexpr std::array<const char*, 3> kForces = {"Fx", "Fy", "Fz"};
        static constexpr std::array<const char*, 3> kMoments = {"Mx", "My", "Mz"};
        for (const core::NodeIndex node : result.supported) {
            const auto n = static_cast<std::size_t>(node);
            QStringList lines;
            const auto add = [&](const std::vector<Eigen::Vector3d>& values,
                                 const std::array<const char*, 3>& names, double largest,
                                 const QString& unitLabel) {
                if (n >= values.size()) {
                    return;
                }
                for (int k = 0; k < 3; ++k) {
                    const double v = values[n](k);
                    if (std::abs(v) > kNegligible * largest) {
                        lines.append(
                            QStringLiteral("%1 = %2 %3")
                                .arg(QString::fromUtf8(names.at(static_cast<std::size_t>(k))),
                                     formatResult(v), unitLabel));
                    }
                }
            };
            add(solved->reactions, kForces, largestForce, force);
            add(solved->reactionMoments, kMoments, largestMoment, moment);
            if (lines.isEmpty()) {
                continue;
            }
            out.labels.push_back({.kind = render::ResultLabel::Kind::Reaction,
                                  .at = mesh.nodeCoordinates(node),
                                  .displacement = n < solved->displacements.size()
                                                      ? solved->displacements[n]
                                                      : Eigen::Vector3d::Zero(),
                                  .text = lines.join(QLatin1Char('\n')),
                                  .bar = {}});
        }
        // REQ-024-20: the forces of the springs, with the reactions.
        double largestSpring = 0.0;
        for (const Eigen::Vector3d& f : solved->springForces) {
            largestSpring = std::max(largestSpring, f.cwiseAbs().maxCoeff());
        }
        double largestSpringMoment = 0.0;
        for (const Eigen::Vector3d& m : solved->springMoments) {
            largestSpringMoment = std::max(largestSpringMoment, m.cwiseAbs().maxCoeff());
        }
        const std::size_t springNodes =
            std::max(solved->springForces.size(), solved->springMoments.size());
        for (std::size_t n = 0; n < springNodes && n < static_cast<std::size_t>(mesh.nodeCount());
             ++n) {
            QStringList lines;
            const auto add = [&](const std::vector<Eigen::Vector3d>& values,
                                 const std::array<const char*, 3>& names, double largest,
                                 const QString& unitLabel) {
                if (n >= values.size() || !(largest > 0.0)) {
                    return;
                }
                for (int k = 0; k < 3; ++k) {
                    const double v = values[n](k);
                    if (std::abs(v) > kNegligible * largest) {
                        lines.append(
                            QStringLiteral("%1 = %2 %3")
                                .arg(QString::fromUtf8(names.at(static_cast<std::size_t>(k))),
                                     formatResult(v), unitLabel));
                    }
                }
            };
            add(solved->springForces, kForces, largestSpring, force);
            add(solved->springMoments, kMoments, largestSpringMoment, moment);
            if (lines.isEmpty()) {
                continue;
            }
            const auto node = static_cast<core::NodeIndex>(n);
            out.labels.push_back({.kind = render::ResultLabel::Kind::Reaction,
                                  .at = mesh.nodeCoordinates(node),
                                  .displacement = displacementOf(*solved, node),
                                  .text = tr("Spring: %1").arg(lines.join(QStringLiteral(", "))),
                                  .bar = {}});
        }
    }
    return out;
}

} // namespace fem::app
