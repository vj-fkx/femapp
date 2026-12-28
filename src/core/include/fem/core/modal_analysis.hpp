#pragma once

// Feature 033 (design 033 §3, §4): the natural frequencies and the vibration
// modes of a model.

#include <fem/core/beam_result.hpp>
#include <fem/core/element_formulation.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/model.hpp>
#include <fem/core/static_analysis.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace fem::core {

// The most frequencies that can be asked (REQ-033-01).
inline constexpr int kMaxFrequencies = 200;

struct ModalOptions
{
    StaticOptions base{}; // the threads, the control and the linear solver
    int count = 10;       // the frequencies wanted, 1 to kMaxFrequencies
    MassKind mass = MassKind::Consistent;
    double tolerance = 1e-8; // relative, on omega^2
};

// REQ-033-05, 06: a mode. The shape has its largest nodal translation 1 (its
// largest rotation without translations), as a buckling mode; the beams give
// it along each bar by at(x).displacement.
struct VibrationMode
{
    double frequency = 0.0;                     // Hz; 0 for a rigid motion
    std::vector<Eigen::Vector3d> displacements; // per node
    std::vector<Eigen::Vector3d> rotations;
    std::vector<double> warping;
    std::vector<std::optional<BeamResult>> beams;
    // Along x, y and z, for the mode of unit modal mass: Gamma = phi^T M r,
    // and the effective mass Gamma^2. NaN in a direction that is not a
    // translation of the model (z in the plane, x and z axisymmetric).
    Eigen::Vector3d participation = Eigen::Vector3d::Zero();
    Eigen::Vector3d effectiveMass = Eigen::Vector3d::Zero();
};

// What an element was in the analysis (REQ-033-12: what the view draws).
enum class ElementRole : std::uint8_t { None, Truss, Beam, Plane, Solid, Shell };

struct ModalResult
{
    std::vector<VibrationMode> modes; // increasing frequencies
    int rigidModes = 0;               // REQ-033-03: the first ones, at 0 Hz
    double mass = 0.0;                // of the model (massSummary)
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    std::vector<ElementRole> roles; // per element
    std::string note;               // fewer modes than asked, or a count not confirmed
};

// REQ-033-01 to 08, 10: K phi = omega^2 M phi with the supports of the model;
// its loads and settlements do not matter. A model without enough supports is
// accepted. Fails with the issues of validate() and without mass.
[[nodiscard]] Expected<ModalResult> runModal(const Model& model, const ModalOptions& options = {});

} // namespace fem::core
