#pragma once

// Feature 012 (design §5.2 to 5.4): a result sampled along its bars, for the
// display of the deformed shape and of a quantity in colors: the points of
// every bar, where they are and how they move.

#include <fem/core/beam_result.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/stability_analysis.hpp>
#include <fem/core/static_analysis.hpp>

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace fem::core {

// REQ-012-09: what the bars can be colored by.
enum class ResultQuantity : std::uint8_t {
    Ux,
    Uy,
    Uz,
    UMagnitude, // global displacements and their size
    Rx,
    Ry,
    Rz, // global rotations
    N,
    Vy,
    Vz,
    T,
    My,
    Mz, // internal forces, principal local axes (REQ-008-21)
    // REQ-024-17: stresses and strains of 2D elements (axisymmetric: x = r,
    // y = z axial, zz = theta); NaN on bars.
    Sxx,
    Syy,
    Sxy,
    Szz,
    S1,
    S2,
    S3,
    VonMises,
    Tresca,
    Exx,
    Eyy,
    Gxy,
    Ezz,
    // REQ-025-21: the out-of-plane shear of 3D elements (NaN on 2D ones).
    Syz,
    Szx,
    Gyz,
    Gzx,
    // REQ-035-09: the forces of shells per length, local axes (NaN on the
    // other elements).
    Nxx,
    Nyy,
    Nxy,
    Mxx,
    Myy,
    Mxy,
    Vxz,
    Vyz,
};
inline constexpr int kResultQuantityCount = 38;
// N, Vy, Vz, T, My, Mz.
[[nodiscard]] bool isForce(ResultQuantity quantity) noexcept;
// Sxx to Vyz: the quantities of 2D and 3D elements and of shells, not of bars.
[[nodiscard]] bool isPlaneQuantity(ResultQuantity quantity) noexcept;
// REQ-025-21: Syz, Szx, Gyz, Gzx: of 3D elements only.
[[nodiscard]] bool isSolidQuantity(ResultQuantity quantity) noexcept;
// REQ-035-09: Nxx to Vyz: of shells only. They do not depend on the side of
// the shell; Sxx to Ezz do (REQ-035-10).
[[nodiscard]] bool isShellQuantity(ResultQuantity quantity) noexcept;

// REQ-013-02: the principal local axis (1: y, 2: z) the diagram of a force
// is drawn along, and its sign: Vy, N, T: +y; Vz: +z; Mz: -y and My: +z,
// the side in tension (sigma = N/A - Mz y/Iz + My z/Iy). Other quantities:
// +y.
struct DiagramAxis
{
    int axis = 1;
    double sign = 1.0;
};
[[nodiscard]] DiagramAxis diagramAxis(ResultQuantity force) noexcept;

// The response to draw: a static result or a buckling mode.
struct ResultFields
{
    std::shared_ptr<const Mesh> mesh;
    std::span<const Eigen::Vector3d> displacements; // per node
    std::span<const Eigen::Vector3d> rotations;     // per node
    std::span<const std::optional<BeamResult>> beams;
    // Per element, NaN for elements that are not bars: finite marks the
    // trusses (bars without a beam result). Empty for a mode.
    std::span<const double> axialForce;
    // A buckling mode: no internal forces, and the trusses are its line
    // elements without a beam result.
    bool mode = false;
};
[[nodiscard]] ResultFields fieldsOf(const StaticResult& result);
[[nodiscard]] ResultFields fieldsOf(std::shared_ptr<const Mesh> mesh, const BucklingMode& mode);
[[nodiscard]] ResultFields fieldsOf(std::shared_ptr<const Mesh> mesh, const VibrationMode& mode);

// A point of a bar: x from the start of its flexible length (from the start
// node for a truss) and the side of a concentrated load there. `node` is
// set on the ends of a rigid link, the bar's node itself.
struct Station
{
    double x = 0.0;
    Side side = Side::After;
    NodeIndex node = -1;
};

struct SampledBar
{
    ElementIndex element = -1;
    std::uint32_t first = 0; // its first sample
    std::uint32_t count = 0; // consecutive samples make its segments
};

struct ShapeSamples
{
    std::vector<SampledBar> bars;               // in the order of the elements
    std::vector<Station> stations;              // per sample
    std::vector<Eigen::Vector3d> positions;     // per sample, global, original
    std::vector<Eigen::Vector3d> displacements; // per sample, global
    BoundingBox bounds;                         // of the positions
    // REQ-013-02, 09 (SampleOptions::frames, else empty), per sample: the
    // principal local axes (columns, global) and the global rotation. A
    // truss has the axes of its chord (x along it).
    std::vector<Eigen::Matrix3d> axes;
    std::vector<Eigen::Vector3d> rotations;
};

// The samples of a beam: from the budget when 0, else this odd count >= 3.
inline constexpr std::size_t kSampleBudget = 1'000'000;
inline constexpr int kMinSamplesPerBeam = 5;
inline constexpr int kMaxSamplesPerBeam = 17;
struct SampleOptions
{
    int perBeam = 0;
    int threads = 0;     // 0: all cores
    bool frames = false; // the axes and rotations of the samples too
};

// The axes of a straight chord from a to b: x along it, y and z square to
// it (z up when the chord is not vertical).
[[nodiscard]] Eigen::Matrix3d chordAxes(const Eigen::Vector3d& a, const Eigen::Vector3d& b);

// The uniform samples of each of `beams` beams: kSampleBudget / beams,
// odd, within [kMinSamplesPerBeam, kMaxSamplesPerBeam].
[[nodiscard]] int samplesPerBeam(std::size_t beams) noexcept;

// REQ-012-05, 10: the stations of a beam, in order: the start node before
// a rigid link; perBeam uniform points from 0 to its length (the middle
// among them); both sides of each concentrated load inside it; the
// junctions of the parts; the end node after a rigid link. Repeated ones
// are merged.
[[nodiscard]] std::vector<Station> beamStations(const BeamResult& beam, int perBeam,
                                                NodeIndex startLink = -1, NodeIndex endLink = -1);

// REQ-012-05: the stations of every bar and the shape there: beams from
// placementAt and at(); trusses from their nodes. Other elements are left
// out. The same for any number of threads.
[[nodiscard]] ShapeSamples sampleShape(const ResultFields& fields,
                                       const SampleOptions& options = {});

struct Extreme
{
    double value = 0.0;
    std::uint32_t sample = 0;
};

struct FieldSamples
{
    ResultQuantity quantity = ResultQuantity::UMagnitude;
    std::vector<double> values; // per sample
    Extreme min;                // the first sample of the smallest finite value
    Extreme max;                // the first sample of the largest finite value
};

// REQ-012-09, 10, 17: the quantity at every sample of `shape` and its
// extremes. Forces are per bar, never averaged at the nodes, and each side
// of a concentrated load has its own; a rigid link takes the forces of the
// flexible end next to it. NaN where there is no value (forces of a mode):
// left out of the extremes, which are 0 at sample 0 without any value.
[[nodiscard]] FieldSamples sampleField(const ResultFields& fields, const ShapeSamples& shape,
                                       ResultQuantity quantity, int threads = 0);

// REQ-013-05 (design 013 §5.2): the largest and the smallest value of a
// force inside each beam, where it turns, when they beat both ends of the
// bar: found from the samples of `field` (that force on `shape`), then
// refined with the core by Brent's method (parabolas, golden sections)
// between the neighbouring samples, to `tolerance` x the length. A corner
// at a concentrated load is an extreme at its station. Nothing for trusses
// and modes. In the order of the bars, the largest first.
struct BarExtreme
{
    ElementIndex element = -1;
    Station at;
    double value = 0.0;
};
[[nodiscard]] std::vector<BarExtreme> barExtremes(const ResultFields& fields,
                                                  const ShapeSamples& shape,
                                                  const FieldSamples& field,
                                                  double tolerance = 1e-9, int threads = 0);

// REQ-012-18: the quantity and the global displacement at one point of a
// bar, straight from the core (trusses: linear between their nodes).
[[nodiscard]] double valueAt(const ResultFields& fields, ElementIndex element, const Station& at,
                             ResultQuantity quantity);
[[nodiscard]] Eigen::Vector3d displacementAt(const ResultFields& fields, ElementIndex element,
                                             const Station& at);
// REQ-012-18: where that point is (the node of a node station).
[[nodiscard]] Eigen::Vector3d positionAt(const ResultFields& fields, ElementIndex element,
                                         const Station& at);

// REQ-012-06: the factor that makes the largest displacement of the samples
// kAutoScaleFraction of the largest side of their bounds; 1 when nothing
// moves or there is no size.
inline constexpr double kAutoScaleFraction = 0.1;
[[nodiscard]] double autoScale(const ShapeSamples& shape) noexcept;

} // namespace fem::core
