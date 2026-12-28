#include "results_model.hpp"

#include "result_display_settings.hpp"
#include "shell_text.hpp"
#include "transient_ranges.hpp"

#include <fem/core/plane.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/stability_analysis.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <variant>

namespace fem::app {

namespace {

constexpr int kNodeColumns = 7; // id, three displacements, three rotations
constexpr int kBarColumns = 8;  // id, end, six forces
constexpr int kEnds = 2;
constexpr int kForce = 3; // the columns of a group of three
// REQ-028-21: the second column is the point: the centroid or a node.
constexpr int kPlaneColumns = 7; // id, point, σx, σy, τxy, σz, von Mises
// REQ-033-12: mode, f, period, omega, three masses, three sums.
constexpr int kModeColumns = 10;
constexpr int kSolidColumns = 9; // id, point, σx, σy, σz, τxy, τyz, τzx, von Mises
// REQ-035-12: id, point, then the eight forces, or σx, σy, τxy, σ1, σ2, σ3
// and von Mises.
constexpr int kShellForceColumns = 10;
constexpr int kShellStressColumns = 9;

// REQ-028-21: the first row of each element (one row at its centroid, one
// at each node), one more at the end.
template <typename Tensors>
std::vector<int> rowsOf(const Tensors& tensors, const std::vector<core::ElementIndex>& elements)
{
    std::vector<int> rows{0};
    rows.reserve(elements.size() + 1);
    for (const core::ElementIndex e : elements) {
        rows.push_back(rows.back() + 1 + static_cast<int>(tensors.count(e)));
    }
    return rows;
}

// The element (its index in `elements`) of a row, by the first rows.
std::size_t elementOfRow(const std::vector<int>& rows, int row)
{
    const auto after = std::ranges::upper_bound(rows, row);
    return static_cast<std::size_t>(std::distance(rows.begin(), after)) - 1;
}

bool anyNonZero(const std::vector<double>& values)
{
    return std::ranges::any_of(values, [](double v) { return v != 0.0; });
}

QString unit(setup::UnitSystem units, setup::Quantity quantity)
{
    return QString::fromStdString(setup::unitLabel(units, quantity));
}

QString withUnit(const char* name, const QString& unit)
{
    return QStringLiteral("%1 [%2]").arg(QString::fromUtf8(name), unit);
}

double component(const Eigen::Vector3d& v, int k)
{
    return v[k];
}

} // namespace

ResultsModel::ResultsModel(QObject* parent)
    : QAbstractTableModel(parent)
{
    updateColumns();
}

void ResultsModel::setResult(const setup::AnalysisResult* result, setup::UnitSystem units)
{
    beginResetModel();
    m_result = result;
    m_units = units;
    m_bars.clear();
    m_planes.clear();
    m_solids.clear();
    m_shells.clear();
    m_planeRows = {0};
    m_solidRows = {0};
    m_shellRows = {0};
    m_springs.clear();
    m_modal = modalSummary() != nullptr ? setup::summarize(*result) : setup::Summary{};
    // Before the rows, which are those of any instant.
    m_mode = std::clamp(m_mode, 0, std::max(0, modeCount() - 1));
    if (const core::StaticResult* r = staticResult()) {
        for (std::size_t e = 0; e < r->planes.elementCount(); ++e) {
            if (r->planes.count(static_cast<core::ElementIndex>(e)) > 0) {
                m_planes.push_back(static_cast<core::ElementIndex>(e));
            }
        }
        for (std::size_t e = 0; e < r->solids.elementCount(); ++e) {
            if (r->solids.count(static_cast<core::ElementIndex>(e)) > 0) {
                m_solids.push_back(static_cast<core::ElementIndex>(e));
            }
        }
        for (std::size_t e = 0; e < r->shells.elementCount(); ++e) {
            if (r->shells.count(static_cast<core::ElementIndex>(e)) > 0) {
                m_shells.push_back(static_cast<core::ElementIndex>(e));
            }
        }
        m_shellRows = rowsOf(r->shells, m_shells);
        m_planeRows = rowsOf(r->planes, m_planes);
        m_solidRows = rowsOf(r->solids, m_solids);
        const std::size_t nodes = std::max(r->springForces.size(), r->springMoments.size());
        const std::vector<const core::StaticResult*> states = samples();
        for (std::size_t n = 0; n < nodes; ++n) {
            const auto loaded = [n](const core::StaticResult* s) {
                return (n < s->springForces.size() && !s->springForces[n].isZero()) ||
                       (n < s->springMoments.size() && !s->springMoments[n].isZero());
            };
            if (std::ranges::any_of(states, loaded)) {
                m_springs.push_back(static_cast<core::NodeIndex>(n));
            }
        }
        const auto elements =
            static_cast<core::ElementIndex>(std::max(r->beams.size(), r->axialForce.size()));
        for (core::ElementIndex e = 0; e < elements; ++e) {
            const auto at = static_cast<std::size_t>(e);
            const bool beam = at < r->beams.size() && r->beams[at].has_value();
            const bool truss = at < r->axialForce.size() && std::isfinite(r->axialForce[at]);
            if (beam || truss) {
                m_bars.push_back(e);
            }
        }
    }
    updateColumns();
    endResetModel();
}

std::vector<const core::StaticResult*> ResultsModel::samples() const
{
    return m_result != nullptr ? sampledInstants(*m_result)
                               : std::vector<const core::StaticResult*>();
}

bool ResultsModel::isTransient() const
{
    return m_result != nullptr && std::holds_alternative<core::TransientResult>(m_result->data);
}

std::vector<ResultsModel::Table> ResultsModel::tables() const
{
    if (m_result == nullptr) {
        return {};
    }
    if (std::holds_alternative<core::BucklingResult>(m_result->data)) {
        return {Table::ModeShape};
    }
    if (modalSummary() != nullptr) {
        return {Table::Modes, Table::ModeShape};
    }
    std::vector<Table> out{Table::Displacements, Table::Reactions, Table::BarForces};
    if (!m_planes.empty()) {
        out.push_back(Table::PlaneStresses);
    }
    if (!m_solids.empty()) {
        out.push_back(Table::SolidStresses); // REQ-025-24
    }
    if (!m_shells.empty()) {
        out.push_back(Table::ShellForces); // REQ-035-12
        out.push_back(Table::ShellStresses);
    }
    if (!m_springs.empty()) {
        out.push_back(Table::SpringForces);
    }
    return out;
}

void ResultsModel::setTable(Table table)
{
    if (table != m_table) {
        beginResetModel();
        m_table = table;
        updateColumns();
        endResetModel();
    }
}

void ResultsModel::setShellSide(core::ShellSide side)
{
    if (side == m_side) {
        return;
    }
    m_side = side;
    if (m_table == Table::ShellStresses && rowCount() > 0) {
        emit dataChanged(index(0, 0), index(rowCount() - 1, columnCount() - 1));
        emit headerDataChanged(Qt::Horizontal, 0, columnCount() - 1);
    }
}

void ResultsModel::setMode(int mode)
{
    mode = std::clamp(mode, 0, std::max(0, modeCount() - 1));
    if (m_table == Table::Modes) {
        m_mode = mode; // the table does not depend on it
        return;
    }
    if (mode != m_mode && isTransient()) {
        m_mode = mode;
        if (rowCount() > 0 && columnCount() > 0) {
            emit dataChanged(index(0, 0), index(rowCount() - 1, columnCount() - 1));
        }
        return;
    }
    if (mode != m_mode) {
        beginResetModel();
        m_mode = mode;
        updateColumns();
        endResetModel();
    }
}

int ResultsModel::modeCount() const
{
    if (m_result == nullptr) {
        return 0;
    }
    if (const auto* modal = std::get_if<core::ModalResult>(&m_result->data)) {
        return static_cast<int>(modal->modes.size());
    }
    if (isTransient()) {
        return instantCount(*m_result);
    }
    const auto* buckling = std::get_if<core::BucklingResult>(&m_result->data);
    return buckling != nullptr ? static_cast<int>(buckling->modes.size()) : 0;
}

double ResultsModel::factor(int mode) const
{
    const auto* buckling =
        m_result != nullptr ? std::get_if<core::BucklingResult>(&m_result->data) : nullptr;
    if (buckling == nullptr || mode < 0 || mode >= modeCount()) {
        return 0.0;
    }
    return buckling->modes[static_cast<std::size_t>(mode)].factor;
}

const setup::Summary* ResultsModel::modalSummary() const
{
    return m_result != nullptr && std::holds_alternative<core::ModalResult>(m_result->data)
               ? &m_modal
               : nullptr;
}

bool ResultsModel::byElement() const noexcept
{
    return m_table == Table::BarForces || m_table == Table::PlaneStresses ||
           m_table == Table::SolidStresses || m_table == Table::ShellForces ||
           m_table == Table::ShellStresses;
}

const core::StaticResult* ResultsModel::staticResult() const
{
    return m_result != nullptr ? setup::staticOf(*m_result, m_mode) : nullptr;
}

std::optional<ResultsModel::Shape> ResultsModel::shape() const
{
    if (m_mode >= modeCount() || isTransient()) {
        return std::nullopt;
    }
    const auto at = static_cast<std::size_t>(m_mode);
    const auto of = [](const auto& mode) {
        return Shape{.displacements = &mode.displacements,
                     .rotations = &mode.rotations,
                     .warping = &mode.warping};
    };
    if (const auto* modal = std::get_if<core::ModalResult>(&m_result->data)) {
        return of(modal->modes[at]);
    }
    return of(std::get<core::BucklingResult>(m_result->data).modes[at]);
}

const core::Mesh* ResultsModel::mesh() const
{
    if (m_result == nullptr) {
        return nullptr;
    }
    if (const core::StaticResult* r = staticResult(); r != nullptr && r->mesh) {
        return r->mesh.get();
    }
    return m_result->mesh.get();
}

bool ResultsModel::hasWarping() const
{
    if (m_table == Table::ModeShape) {
        const std::optional<Shape> mode = shape();
        return mode && anyNonZero(*mode->warping);
    }
    return std::ranges::any_of(samples(),
                               [](const core::StaticResult* r) { return anyNonZero(r->warping); });
}

bool ResultsModel::hasBimoments() const
{
    return std::ranges::any_of(
        samples(), [](const core::StaticResult* r) { return anyNonZero(r->reactionBimoments); });
}

int ResultsModel::rowCount(const QModelIndex& parent) const
{
    if (!parent.isValid() && m_table == Table::Modes) {
        return static_cast<int>(m_modal.modal.size());
    }
    if (parent.isValid() || mesh() == nullptr) {
        return 0;
    }
    switch (m_table) {
    case Table::Displacements:
        return staticResult() != nullptr ? static_cast<int>(staticResult()->displacements.size())
                                         : 0;
    case Table::Reactions:
        return staticResult() != nullptr ? static_cast<int>(m_result->supported.size()) : 0;
    case Table::BarForces:
        return kEnds * static_cast<int>(m_bars.size());
    case Table::PlaneStresses:
        return staticResult() != nullptr ? m_planeRows.back() : 0;
    case Table::SpringForces:
        return staticResult() != nullptr ? static_cast<int>(m_springs.size()) : 0;
    case Table::SolidStresses:
        return staticResult() != nullptr ? m_solidRows.back() : 0;
    case Table::ShellForces:
    case Table::ShellStresses:
        return staticResult() != nullptr ? m_shellRows.back() : 0;
    case Table::ModeShape: {
        const auto shown = shape();
        return shown ? static_cast<int>(shown->displacements->size()) : 0;
    }
    case Table::Modes:
        break; // above
    }
    return 0;
}

int ResultsModel::columnCount(const QModelIndex& parent) const
{
    return parent.isValid() ? 0 : m_columns;
}

void ResultsModel::updateColumns()
{
    m_columns = 0;
    switch (m_table) {
    case Table::Displacements:
    case Table::ModeShape:
        m_columns = kNodeColumns + (hasWarping() ? 1 : 0);
        break;
    case Table::Reactions:
        m_columns = kNodeColumns + (hasBimoments() ? 1 : 0);
        break;
    case Table::BarForces:
        m_columns = kBarColumns;
        break;
    case Table::PlaneStresses:
        m_columns = kPlaneColumns;
        break;
    case Table::SpringForces:
        m_columns = kNodeColumns;
        break;
    case Table::SolidStresses:
        m_columns = kSolidColumns;
        break;
    case Table::ShellForces:
        m_columns = kShellForceColumns;
        break;
    case Table::ShellStresses:
        m_columns = kShellStressColumns;
        break;
    case Table::Modes:
        m_columns = kModeColumns;
        break;
    }
}

int ResultsModel::itemOf(int row) const
{
    switch (m_table) {
    case Table::Reactions:
        return m_result->supported[static_cast<std::size_t>(row)];
    case Table::BarForces:
        return m_bars[static_cast<std::size_t>(row / kEnds)];
    case Table::PlaneStresses:
        return m_planes[elementOfRow(m_planeRows, row)];
    case Table::SpringForces:
        return m_springs[static_cast<std::size_t>(row)];
    case Table::SolidStresses:
        return m_solids[elementOfRow(m_solidRows, row)];
    case Table::ShellForces:
    case Table::ShellStresses:
        return m_shells[elementOfRow(m_shellRows, row)];
    case Table::Displacements:
    case Table::ModeShape:
    case Table::Modes:
        break;
    }
    return row;
}

int ResultsModel::pointOf(int row) const
{
    const std::vector<int>& rows =
        m_table == Table::SolidStresses
            ? m_solidRows
            : (m_table == Table::ShellForces || m_table == Table::ShellStresses ? m_shellRows
                                                                                : m_planeRows);
    return row - rows[elementOfRow(rows, row)];
}

double ResultsModel::shellValue(const core::StaticResult& result, core::ElementIndex element,
                                int point, std::size_t k) const
{
    const core::ShellTensor f =
        point == 0 ? result.shells.centroidOf(element)
                   : result.shells.stressOf(element)[static_cast<std::size_t>(point - 1)];
    if (m_table == Table::ShellForces) {
        const std::array<double, kShellForceColumns - 2> values{f.nxx, f.nyy, f.nxy, f.mxx,
                                                                f.myy, f.mxy, f.vxz, f.vyz};
        return values.at(k);
    }
    const auto e = static_cast<std::size_t>(element);
    if (e >= result.shellThickness.size()) {
        return 0.0;
    }
    const core::PlaneTensor s = core::surfaceStress(f, result.shellThickness[e], m_side);
    const core::Principal p = core::principal(s);
    const std::array<double, kShellStressColumns - 2> values{
        s.xx, s.yy, s.xy, p.s1, p.s2, p.s3, core::vonMises(s)};
    return values.at(k);
}

QVariant ResultsModel::modeValue(int row, int column) const
{
    const setup::ModalLine& mode = m_modal.modal[static_cast<std::size_t>(row)];
    const auto text = [](double v) {
        return std::isfinite(v) ? QVariant(v) : QVariant(QStringLiteral("-"));
    };
    switch (column) {
    case 0:
        return row + 1;
    case 1:
        return mode.frequency;
    case 2:
        return text(mode.period);
    case 3:
        return mode.omega;
    default:
        break;
    }
    constexpr int kFirstMass = 4;
    constexpr double kPercent = 100.0;
    const int k = column - kFirstMass;
    return text(kPercent * (k < kForce ? mode.massFraction[k] : mode.accumulated[k - kForce]));
}

QVariant ResultsModel::value(int row, int column) const
{
    if (m_table == Table::Modes) {
        return modeValue(row, column);
    }
    const int item = itemOf(row);
    const auto at = static_cast<std::size_t>(item);
    if (column == 0) {
        const core::Mesh* m = mesh();
        return QVariant::fromValue(
            static_cast<qlonglong>(byElement() ? m->elementId(item) : m->nodeId(item)));
    }
    const core::StaticResult* r = staticResult();
    switch (m_table) {
    case Table::Displacements:
        if (column <= kForce) {
            return component(r->displacements[at], column - 1);
        }
        if (column < kNodeColumns) {
            return component(r->rotations[at], column - 1 - kForce);
        }
        return at < r->warping.size() ? r->warping[at] : 0.0;
    case Table::Reactions:
        if (column <= kForce) {
            return component(r->reactions[at], column - 1);
        }
        if (column < kNodeColumns) {
            return component(r->reactionMoments[at], column - 1 - kForce);
        }
        return at < r->reactionBimoments.size() ? r->reactionBimoments[at] : 0.0;
    case Table::BarForces: {
        const bool start = row % kEnds == 0;
        if (column == 1) {
            return start ? tr("start") : tr("end");
        }
        if (const auto* beam = at < r->beams.size() ? &r->beams[at] : nullptr;
            beam != nullptr && beam->has_value()) {
            const core::BeamForces& f = start ? (*beam)->start() : (*beam)->end();
            const std::array<double, 6> forces{f.n, f.vy, f.vz, f.t, f.my, f.mz};
            return forces.at(static_cast<std::size_t>(column - 2));
        }
        // A truss: N alone, the same at both ends.
        return column == 2 ? QVariant(r->axialForce[at]) : QVariant();
    }
    case Table::PlaneStresses:
    case Table::ShellForces:
    case Table::ShellStresses:
    case Table::SolidStresses: {
        // REQ-028-21: the centroid, or node k of the element.
        const int point = pointOf(row);
        const auto element = static_cast<core::ElementIndex>(at);
        if (column == 1) {
            if (point == 0) {
                return tr("centroid");
            }
            const auto nodes = mesh()->elementNodes(element);
            const auto k = static_cast<std::size_t>(point - 1);
            return k < nodes.size() ? tr("node %1").arg(mesh()->nodeId(nodes[k])) : QVariant();
        }
        const auto k = static_cast<std::size_t>(column - 2);
        if (m_table == Table::ShellForces || m_table == Table::ShellStresses) {
            return shellValue(*r, element, point, k);
        }
        if (m_table == Table::PlaneStresses) {
            const core::PlaneTensor t =
                point == 0 ? r->planes.centroidOf(element)
                           : r->planes.stressOf(element)[static_cast<std::size_t>(point - 1)];
            const std::array<double, kPlaneColumns - 2> values{t.xx, t.yy, t.xy, t.zz,
                                                               core::vonMises(t)};
            return values.at(k);
        }
        const core::SolidTensor t =
            point == 0 ? r->solids.centroidOf(element)
                       : r->solids.stressOf(element)[static_cast<std::size_t>(point - 1)];
        const std::array<double, kSolidColumns - 2> values{
            t.xx, t.yy, t.zz, t.xy, t.yz, t.zx, core::vonMises(t)};
        return values.at(k);
    }
    case Table::SpringForces:
        if (column <= kForce) {
            return at < r->springForces.size() ? component(r->springForces[at], column - 1) : 0.0;
        }
        return at < r->springMoments.size() ? component(r->springMoments[at], column - 1 - kForce)
                                            : 0.0;
    case Table::ModeShape: {
        const std::optional<Shape> mode = shape();
        if (!mode) {
            return {};
        }
        if (column <= kForce) {
            return component((*mode->displacements)[at], column - 1);
        }
        if (column < kNodeColumns) {
            return at < mode->rotations->size()
                       ? component((*mode->rotations)[at], column - 1 - kForce)
                       : 0.0;
        }
        return at < mode->warping->size() ? (*mode->warping)[at] : 0.0;
    }
    case Table::Modes:
        break; // above
    }
    return {};
}

QVariant ResultsModel::data(const QModelIndex& index, int role) const
{
    if (!index.isValid() || index.row() >= rowCount() || index.column() >= columnCount()) {
        return {};
    }
    if (role == Qt::TextAlignmentRole) {
        return QVariant::fromValue(Qt::Alignment(Qt::AlignRight | Qt::AlignVCenter));
    }
    if (role != Qt::DisplayRole) {
        return {};
    }
    return value(index.row(), index.column());
}

QVariant ResultsModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (orientation != Qt::Horizontal || role != Qt::DisplayRole || section < 0 ||
        section >= columnCount()) {
        return {};
    }
    const QString length = unit(m_units, setup::quantity::kLength);
    const QString force = unit(m_units, setup::quantity::kForce);
    const QString moment = unit(m_units, setup::quantity::kMoment);
    const QString rad = QStringLiteral("rad");
    const QString perLength = unit(m_units, setup::Quantity{.length = -1});
    static constexpr std::array<const char*, kNodeColumns + 1> kMotions{"",   "u",  "v",  "w",
                                                                        "θx", "θy", "θz", "θ'"};
    static constexpr std::array<const char*, kNodeColumns + 1> kReactions{"",   "Rx", "Ry", "Rz",
                                                                          "Mx", "My", "Mz", "B"};
    static constexpr std::array<const char*, kNodeColumns> kSprings{"",   "Fx", "Fy", "Fz",
                                                                    "Mx", "My", "Mz"};
    static constexpr std::array<const char*, kBarColumns> kForces{"",   "",  "N",  "Vy",
                                                                  "Vz", "T", "My", "Mz"};
    const auto at = static_cast<std::size_t>(section);
    switch (m_table) {
    case Table::Displacements:
        if (section == 0) {
            return tr("Node");
        }
        return withUnit(kMotions.at(at),
                        section <= kForce ? length : (section < kNodeColumns ? rad : perLength));
    case Table::Reactions:
        if (section == 0) {
            return tr("Node");
        }
        return withUnit(
            kReactions.at(at),
            section <= kForce
                ? force
                : (section < kNodeColumns ? moment : unit(m_units, setup::quantity::kBimoment)));
    case Table::BarForces:
        if (section == 0) {
            return tr("Element");
        }
        if (section == 1) {
            return tr("End");
        }
        return withUnit(kForces.at(at), section < 2 + kForce ? force : moment);
    case Table::PlaneStresses: {
        if (section == 0) {
            return tr("Element");
        }
        // REQ-024-17, 23: the names of the state (x = r, y = z, z = θ).
        const core::StaticResult* r = staticResult();
        const bool axisymmetric = r != nullptr && r->planeState == core::PlaneState::Axisymmetric;
        if (section == 1) {
            return tr("Point"); // REQ-028-21
        }
        static constexpr std::array<const char*, kPlaneColumns> kPlane{"",    "",   "σx", "σy",
                                                                       "τxy", "σz", ""};
        static constexpr std::array<const char*, kPlaneColumns> kAxisymmetric{
            "", "", "σr", "σz", "τrz", "σθ", ""};
        const QString stress = unit(m_units, setup::quantity::kStress);
        if (section == kPlaneColumns - 1) {
            return QStringLiteral("%1 [%2]").arg(tr("von Mises"), stress);
        }
        return withUnit(axisymmetric ? kAxisymmetric.at(at) : kPlane.at(at), stress);
    }
    case Table::SpringForces:
        if (section == 0) {
            return tr("Node");
        }
        return withUnit(kSprings.at(at), section <= kForce ? force : moment);
    case Table::SolidStresses: {
        if (section == 0) {
            return tr("Element");
        }
        if (section == 1) {
            return tr("Point"); // REQ-028-21
        }
        static constexpr std::array<const char*, kSolidColumns> kSolid{
            "", "", "σx", "σy", "σz", "τxy", "τyz", "τzx", ""};
        const QString stress = unit(m_units, setup::quantity::kStress);
        if (section == kSolidColumns - 1) {
            return QStringLiteral("%1 [%2]").arg(tr("von Mises"), stress);
        }
        return withUnit(kSolid.at(at), stress);
    }
    case Table::ShellForces:
    case Table::ShellStresses: {
        if (section == 0) {
            return tr("Element");
        }
        if (section == 1) {
            return tr("Point");
        }
        const std::size_t k = at - 2;
        if (m_table == Table::ShellForces) {
            // REQ-035-09: the title of the table says that they are of shells.
            static constexpr std::array<const char*, kShellForceColumns - 2> kNames{
                "Nx", "Ny", "Nxy", "Mx", "My", "Mxy", "Vx", "Vy"};
            const bool isMoment = k >= 3 && k <= 5;
            return withUnit(kNames.at(k), isMoment
                                              ? shellMomentUnit(m_units)
                                              : unit(m_units, setup::quantity::kForcePerLength));
        }
        static constexpr std::array<const char*, kShellStressColumns - 3> kStresses{
            "σx", "σy", "τxy", "σ1", "σ2", "σ3"};
        const QString name =
            k < kStresses.size() ? QString::fromUtf8(kStresses.at(k)) : tr("von Mises");
        return QStringLiteral("%1 [%2]").arg(atSideText(name, m_side),
                                             unit(m_units, setup::quantity::kStress));
    }
    case Table::ModeShape:
        // Normalized as in the core: no units.
        return section == 0 ? tr("Node") : QString::fromUtf8(kMotions.at(at));
    case Table::Modes: {
        // REQ-033-12: the seconds of every unit system.
        const std::array<QString, 4> first{tr("Mode"), QStringLiteral("f [Hz]"), tr("Period [s]"),
                                           QString::fromUtf8("ω [rad/s]")};
        if (at < first.size()) {
            return first.at(at);
        }
        static constexpr std::array<char, 3> kAxes{'x', 'y', 'z'};
        const std::size_t k = at - first.size();
        const QChar axis = QLatin1Char(kAxes.at(k % kAxes.size()));
        return (k < kAxes.size() ? tr("Mass %1 [%]") : tr("Sum %1 [%]")).arg(axis);
    }
    }
    return {};
}

NamedIds ResultsModel::idsOf(const QModelIndexList& rows) const
{
    NamedIds ids;
    const core::Mesh* m = mesh();
    if (m == nullptr || m_table == Table::Modes) {
        return ids;
    }
    const int count = rowCount();
    for (const QModelIndex& index : rows) {
        if (!index.isValid() || index.row() >= count) {
            continue;
        }
        const int item = itemOf(index.row());
        if (byElement()) {
            ids.elements.push_back(m->elementId(item));
        } else {
            ids.nodes.push_back(m->nodeId(item));
        }
    }
    for (std::vector<core::ExternalId>* list : {&ids.elements, &ids.nodes}) {
        std::ranges::sort(*list);
        const auto [first, last] = std::ranges::unique(*list);
        list->erase(first, last);
    }
    return ids;
}

} // namespace fem::app
