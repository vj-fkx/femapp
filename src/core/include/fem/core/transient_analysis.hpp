#pragma once

// Feature 034 (design 034 §3, §4): the response of a model in time,
// M a + C v + K u = F(t).

#include <fem/core/element_formulation.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/model.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/time_function.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace fem::core {

inline constexpr std::int64_t kMaxTimeSteps = 1000000;
// REQ-034-11: what the instants kept may take, in bytes.
inline constexpr std::int64_t kTransientMemory = std::int64_t{4} * 1024 * 1024 * 1024;

enum class TimeIntegration : std::uint8_t { Newmark, Modal };

// REQ-034-07: at rest without displacements, or in static equilibrium with
// the loads of before the start (TimeFunction::before()).
enum class InitialState : std::uint8_t { AtRest, Equilibrium };

// REQ-034-04: C = alpha M + beta K, or the same ratio in every mode (the
// modal superposition only; alpha and beta are then ignored).
struct Damping
{
    double alpha = 0.0; // 1/s
    double beta = 0.0;  // s
    std::optional<double> ratio = std::nullopt;
};

// REQ-034-04: alpha and beta that give the damping ratios at two different
// frequencies (Hz). Fails for frequencies that are not positive and
// different, ratios outside [0, 1), and a negative alpha or beta.
[[nodiscard]] Expected<Damping> rayleighFrom(double frequency1, double ratio1, double frequency2,
                                             double ratio2);

// REQ-034-05: the loads of a case, already times its factor, and how they
// vary in time. Of `loads` only the actions count (gravity, forces,
// temperatures, initial strains...), on the mesh and the assignments of the
// structure; its restraint values do not.
struct LoadPart
{
    Model loads;
    TimeFunction function;
};

// REQ-034-06: the acceleration of the base, the same at every support.
struct GroundMotion
{
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero(); // times the function
    TimeFunction function;
};

struct TransientOptions
{
    StaticOptions base{}; // the threads, the control and the linear solver
    TimeIntegration method = TimeIntegration::Newmark;
    double duration = 1.0; // seconds; rounded up to a whole number of steps
    double step = 0.01;
    int outputEvery = 1; // steps between the instants kept
    InitialState initial = InitialState::AtRest;
    MassKind mass = MassKind::Consistent;
    Damping damping{};
    double newmarkBeta = 0.25;
    double newmarkGamma = 0.5;
    int modes = 10; // Modal: 1 to kMaxFrequencies
    std::optional<GroundMotion> ground = std::nullopt;
};

// REQ-034-09: an instant kept. With a ground motion everything is relative to
// the base. The reactions of `state` include the inertia and the damping; its
// appliedForce, the loads of this instant without the ones of the base.
struct TransientFrame
{
    double time = 0.0;
    StaticResult state;
    std::vector<Eigen::Vector3d> velocities; // per node, translations
    std::vector<Eigen::Vector3d> accelerations;
};

// REQ-034-10: the largest displacement of all the steps.
struct TransientPeak
{
    double value = 0.0; // signed
    NodeIndex node = -1;
    int direction = 0; // 0..2: x, y, z
    double time = 0.0;
};

struct TransientResult
{
    std::vector<TransientFrame> frames; // increasing times: the first at 0, the last at the end
    TransientPeak peak;
    double step = 0.0;
    std::int64_t steps = 0;
    Damping damping;           // the one used
    int modes = 0;             // Modal: the ones used
    bool groundMotion = false; // relative to the base
    std::string note;
};

// REQ-034-01 to 13: the response of `structure` (its supports, settlements,
// springs and masses; its own loads are ignored) to the sum of the parts and
// the motion of the base. Fails with the issues of validate(), with an
// invalid option, and without mass.
[[nodiscard]] Expected<TransientResult> runTransient(const Model& structure,
                                                     const std::vector<LoadPart>& parts,
                                                     const TransientOptions& options = {});

} // namespace fem::core
