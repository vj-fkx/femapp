#pragma once

// Feature 011: the analysis of a load case or combination of the document
// (design 011 §4, §5.4; REQ-011-02, 05, 10).

#include <fem/core/expected.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/sparse_accelerator.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/setup/analysis_settings.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/document.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <ranges>
#include <span>
#include <string>
#include <variant>
#include <vector>

namespace fem::setup {

// What was analysed: the result is current while these are the state's
// (REQ-011-12).
struct AnalysedState
{
    std::uint64_t documentRevision = 0;
    std::uint64_t drawingRevision = 0;
    std::uint64_t meshGeneration = 0;
    friend bool operator==(const AnalysedState&, const AnalysedState&) = default;
};

using CoreResult = std::variant<core::StaticResult, core::SecondOrderResult, core::BucklingResult,
                                core::ModalResult, core::TransientResult>;

struct AnalysisResult
{
    ItemId item{};
    AnalysisSettings settings;
    AnalysedState state;
    std::shared_ptr<const core::Mesh> mesh;
    CoreResult data;
    std::vector<BuildIssue> warnings; // REQ-011-05
    // REQ-011-14: the nodes with a restrained dof (internal indices,
    // sorted), for the table of the reactions.
    std::vector<core::NodeIndex> supported;
};

// The static result to show: the one of a linear or second-order analysis, or
// of the instant `index` (clamped) of a transient one (ADR 0032); nullptr for
// the others.
[[nodiscard]] const core::StaticResult* staticOf(const AnalysisResult& result, int index = 0);

// REQ-011-02, 05, 10: one case or combination: build (010), check, run.
// Errors of the check refuse it (the issues come back, nothing runs); a
// failure or a cancellation of the core comes back as its Error.
// REQ-033-07: the modal analysis also runs without a load case (ItemId{}).
struct CaseOutcome
{
    std::optional<AnalysisResult> result;
    std::vector<BuildIssue> issues; // the check: errors, or the warnings of a result
    std::optional<core::Error> error;
};

[[nodiscard]] CaseOutcome runCase(const Document& document, const geom::Drawing& drawing,
                                  const MeshContext& mesh, ItemId item,
                                  const core::RunControl& control,
                                  const std::shared_ptr<core::SparseAccelerator>& accelerator = {});

// REQ-011-11, 12: the results by item, one each, in the order of the items'
// ids, and whether each is current.
class ResultSet
{
public:
    void put(AnalysisResult result); // replaces the item's
    // The same, shared (feature 014, design §12, item 8); never null.
    void put(std::shared_ptr<const AnalysisResult> result);
    void erase(ItemId item); // the item left the document
    [[nodiscard]] const AnalysisResult* find(ItemId item) const;
    // Feature 012 (design §6): the result itself, shared, without a copy; it
    // stays alive for its holder when a new analysis replaces it here.
    [[nodiscard]] std::shared_ptr<const AnalysisResult> share(ItemId item) const;
    // The results, sorted by item.
    [[nodiscard]] auto all() const
    {
        return m_results | std::views::transform(
                               [](const auto& result) -> const AnalysisResult& { return *result; });
    }
    // Current while the state analysed is the state now: undoing back to it
    // makes a result current again (a redo gives new revisions: design §5.3).
    [[nodiscard]] static bool isCurrent(const AnalysisResult& result,
                                        const AnalysedState& now) noexcept
    {
        return result.state == now;
    }

private:
    std::vector<std::shared_ptr<const AnalysisResult>> m_results; // sorted by item
};

// REQ-011-13: the numbers of the summary; the app writes them. A value is
// signed; the largest magnitude wins, equal ones (to 1e-12) by the smaller
// id.
struct Extreme
{
    double value = 0.0;
    core::ExternalId id = 0; // node or element
    int direction = 0;       // 0..2: x, y, z (or the force: N, Vy, Vz, T, My, Mz: 0..5)
};

// REQ-033-05, 06: a vibration mode as shown. NaN: the period of a rigid
// motion, and a direction the model does not have.
struct ModalLine
{
    double frequency = 0.0;                                 // Hz
    double period = 0.0;                                    // s
    double omega = 0.0;                                     // rad/s
    Eigen::Vector3d massFraction = Eigen::Vector3d::Zero(); // effective, of the total mass
    Eigen::Vector3d accumulated = Eigen::Vector3d::Zero();  // with the modes before it
};

// REQ-034-09, 10: a transient analysis as shown.
struct TransientSummary
{
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    Extreme peak{}; // the largest displacement of all the steps
    double peakTime = 0.0;
    double duration = 0.0;
    double step = 0.0;
    std::int64_t steps = 0;
    int instants = 0; // kept
    int modes = 0;    // the modal superposition's
    core::Damping damping{};
    // NOLINTEND(readability-redundant-member-init)
    bool groundMotion = false; // relative to the base
};

struct Summary
{
    // Static and second order: per node, the largest component.
    std::optional<Extreme> displacement;
    std::optional<Extreme> rotation;
    Eigen::Vector3d reactions = Eigen::Vector3d::Zero(); // their sum
    Eigen::Vector3d applied = Eigen::Vector3d::Zero();   // the loads' sum
    std::array<std::optional<Extreme>, 6> barForces;     // N, Vy, Vz, T, My, Mz over the bar ends
    int iterations = 0;                                  // second order
    double change = 0.0;
    std::vector<double> factors; // buckling
    // REQ-033-03, 05, 06: the modal analysis.
    std::vector<ModalLine> modal;
    int rigidModes = 0;
    double mass = 0.0;
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    std::string note;
    std::optional<TransientSummary> transient; // Feature 034
};

[[nodiscard]] Summary summarize(const AnalysisResult& result);

} // namespace fem::setup
