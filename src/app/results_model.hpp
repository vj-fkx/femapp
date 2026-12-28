#pragma once

// Feature 011 (design §5.7; REQ-011-14, 15, NFR-011-04): the tables of the
// results of an analysis, a virtual table model: data() reads the result,
// no row is copied.

#include "check_issues.hpp"

#include <fem/core/mesh.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/units.hpp>

#include <QAbstractTableModel>
#include <QModelIndexList>

#include <cstdint>
#include <optional>
#include <vector>

namespace fem::app {

class ResultsModel : public QAbstractTableModel
{
    Q_OBJECT

public:
    enum class Table : std::uint8_t {
        Displacements, // per node: u, v, w, θx, θy, θz (and the warping)
        Reactions,     // per supported node: Rx, Ry, Rz, Mx, My, Mz (and B)
        BarForces,     // per bar, two rows (start, end): N, Vy, Vz, T, My, Mz
        ModeShape,     // per node, the displacement of the chosen mode
        // Feature 024 (REQ-024-17, 20): per 2D element, its stresses at the
        // centroid (σx, σy, τxy, σz, von Mises; axisymmetric: σr, σz, τrz,
        // σθ); per node with a spring, its forces and moments.
        // REQ-028-21: per 2D (and 3D) element, a row at its centroid, then
        // one at each of its nodes (the mid-edge ones included), the second
        // column saying which.
        PlaneStresses,
        SpringForces,
        // Feature 025 (REQ-025-24): per 3D element, its stresses at the
        // centroid: σx, σy, σz, τxy, τyz, τzx, von Mises.
        SolidStresses,
        // Feature 033 (REQ-033-12): per mode of a modal analysis, f, the
        // period, omega, and the effective masses in x, y and z in % of the
        // total, then their running sums.
        Modes,
        // Feature 035 (REQ-035-09, 10, 12): per shell, rows as the plane
        // stresses: its forces per length in its local axes (Nx, Ny, Nxy, Mx,
        // My, Mxy, Vx, Vy), and its stresses at the side chosen (σx, σy, τxy,
        // σ1, σ2, σ3, von Mises).
        ShellForces,
        ShellStresses
    };

    explicit ResultsModel(QObject* parent = nullptr);

    // The result shown, nullptr for none. It is not copied: whoever owns it
    // sets it again (or nullptr) before it changes or goes, as the panel
    // does on every resultsChanged of the controller.
    void setResult(const setup::AnalysisResult* result, setup::UnitSystem units);
    [[nodiscard]] const setup::AnalysisResult* result() const noexcept { return m_result; }
    // The tables a result has: the static ones (with the plane stresses, the
    // solid stresses, the forces and the stresses of the shells and the spring forces when it has
    // them), the shape of the modes of a buckling, or the modes and their shapes of a modal one.
    [[nodiscard]] std::vector<Table> tables() const;
    void setTable(Table table);
    [[nodiscard]] Table table() const noexcept { return m_table; }
    // REQ-035-10: the side of the shells of the table of their stresses.
    void setShellSide(core::ShellSide side);
    [[nodiscard]] core::ShellSide shellSide() const noexcept { return m_side; }
    // The mode of a buckling or modal result, or the instant of a transient
    // one (REQ-034-15), from 0. Another instant has the same rows and
    // columns: only the values change.
    void setMode(int mode);
    [[nodiscard]] int mode() const noexcept { return m_mode; }
    [[nodiscard]] int modeCount() const; // or of instants
    [[nodiscard]] bool isTransient() const;
    // The factor of a buckling mode.
    [[nodiscard]] double factor(int mode) const;
    // REQ-033-12: the frequencies and the masses of a modal result, or
    // nullptr.
    [[nodiscard]] const setup::Summary* modalSummary() const;

    [[nodiscard]] int rowCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] int columnCount(const QModelIndex& parent = {}) const override;
    [[nodiscard]] QVariant data(const QModelIndex& index, int role) const override;
    [[nodiscard]] QVariant headerData(int section, Qt::Orientation orientation,
                                      int role) const override;

    // REQ-011-15: the nodes or elements of some rows, unique, by their
    // external ids.
    [[nodiscard]] NamedIds idsOf(const QModelIndexList& rows) const;

private:
    [[nodiscard]] const core::StaticResult* staticResult() const;
    // REQ-034-15: what the rows and the columns are made from: the static
    // result, or some instants of a transient one.
    [[nodiscard]] std::vector<const core::StaticResult*> samples() const;
    // The rows of the table are elements (not nodes).
    [[nodiscard]] bool byElement() const noexcept;
    // The shape of the chosen mode of a buckling or modal result.
    struct Shape
    {
        const std::vector<Eigen::Vector3d>* displacements = nullptr;
        const std::vector<Eigen::Vector3d>* rotations = nullptr;
        const std::vector<double>* warping = nullptr;
    };
    [[nodiscard]] std::optional<Shape> shape() const;
    [[nodiscard]] QVariant modeValue(int row, int column) const;
    [[nodiscard]] const core::Mesh* mesh() const;
    [[nodiscard]] bool hasWarping() const;
    [[nodiscard]] bool hasBimoments() const;
    // The internal index of the node or element of a row.
    [[nodiscard]] int itemOf(int row) const;
    // REQ-028-21: of a row of the stress tables, 0 for the centroid, k for
    // the node k of the element (from 1).
    [[nodiscard]] int pointOf(int row) const;
    // REQ-035-09, 10: a value of the tables of the shells: `k`, the column
    // after the point.
    [[nodiscard]] double shellValue(const core::StaticResult& result, core::ElementIndex element,
                                    int point, std::size_t k) const;
    [[nodiscard]] QVariant value(int row, int column) const;
    // The columns of what is shown, kept so that data() does not look for
    // the warping in every cell (NFR-011-04); called inside each reset.
    void updateColumns();

    const setup::AnalysisResult* m_result = nullptr;
    setup::UnitSystem m_units{};
    Table m_table = Table::Displacements;
    int m_mode = 0;
    setup::Summary m_modal;                   // of a modal result
    std::vector<core::ElementIndex> m_bars;   // the elements with forces
    std::vector<core::ElementIndex> m_planes; // the 2D elements
    std::vector<core::ElementIndex> m_solids; // the 3D elements
    std::vector<core::ElementIndex> m_shells; // REQ-035-12
    // REQ-028-21: the first row of each of m_planes (m_solids), one more at
    // the end: the centroid, then the nodes of the element.
    std::vector<int> m_planeRows{0};
    std::vector<int> m_solidRows{0};
    std::vector<int> m_shellRows{0};
    core::ShellSide m_side = core::ShellSide::Top;
    std::vector<core::NodeIndex> m_springs; // the nodes with spring forces
    int m_columns = 0;
};

} // namespace fem::app
