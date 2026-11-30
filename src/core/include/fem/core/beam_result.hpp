#pragma once

#include <fem/core/beam_loads.hpp>
#include <fem/core/section.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace fem::core {

// REQ-008-21: internal forces of a beam, on the face of normal +x, in the
// principal local axes (design 008 §5.7). N > 0 is tension; Mz > 0 stretches
// the fibres of y < 0: sigma = N/A - Mz y/Iz + My z/Iy. T is about the shear
// centre.
struct BeamForces
{
    double n = 0.0;
    double vy = 0.0;
    double vz = 0.0;
    double t = 0.0;
    double my = 0.0;
    double mz = 0.0;
    // REQ-008d-07: the bimoment B (sigma_w = B omega / Iw) and the parts of
    // the torque, t = tsv + tw (Saint-Venant and warping; without warping,
    // tsv = t).
    double b = 0.0;
    double tsv = 0.0;
    double tw = 0.0;
};

// Forces, and displacements and rotations of the centroid axis, at a point.
struct BeamPoint
{
    BeamForces forces;
    Eigen::Vector3d displacement = Eigen::Vector3d::Zero(); // principal local axes
    Eigen::Vector3d rotation = Eigen::Vector3d::Zero();
    double warping = 0.0; // REQ-008d-08: the rate of twist, with warping
};

// Feature 012 (REQ-012-05): where a point of the centroid axis of a bar is.
struct BeamPlacement
{
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); // global
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity(); // principal, columns, global
};

// At a concentrated load: the value just before or just after it.
enum class Side : std::uint8_t { Before, After };

struct IsoBeamData;

// REQ-008-21, 22: one beam after the analysis.
class BeamResult
{
public:
    // What the evaluation needs; filled by the analysis.
    struct Data
    {
        double length = 0.0;                                // flexible
        Eigen::Matrix3d axes = Eigen::Matrix3d::Identity(); // principal, columns, global
        BeamData beam;                                      // stiffnesses, shear centre, foundation
        SpanLoads loads;                                    // span loads and imposed strains
        BeamVector displacements = BeamVector::Zero();      // ends, local, centroid
        BeamForces start;                                   // internal forces at x = 0
        BeamForces end;                                     // internal forces at x = length
        // REQ-008b-19: an exact beam (design 008b §5.3): the state engine
        // from the local dofs of both ends of its flexible length.
        bool exact = false;
        bool planar = false;
        StateBarVector ends;
        // Feature 008c: the junctions of the parts, when given (the shape of
        // a bar buckling with its nodes held, design 008c §5.6).
        std::vector<double> junctions;
        // REQ-008b-19: an isoparametric beam (design 008b §5.5): its data,
        // its nodes and the values of its nodal dofs.
        std::shared_ptr<const IsoBeamData> iso;
        ElementNodes isoNodes;
        std::vector<double> isoValues;
        // Feature 012: the global position of the start of the flexible
        // length (the start node moved by offsets[0]).
        Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    };

    explicit BeamResult(Data data);

    [[nodiscard]] double length() const { return m_data.length; }
    [[nodiscard]] const Eigen::Matrix3d& axes() const { return m_data.axes; }
    [[nodiscard]] const BeamForces& start() const { return m_data.start; }
    [[nodiscard]] const BeamForces& end() const { return m_data.end; }

    // x in [0, length()] from the start of the flexible length. Exact for the
    // span loads within the theory; approximate on an elastic foundation
    // (REQ-008-15).
    [[nodiscard]] BeamPoint at(double x, Side side = Side::After) const;

    // REQ-012-05 (design 012 §5.1): the point at x and the principal axes
    // there, in which at() gives the displacements. Straight bars: on the
    // line from origin(), the axes constant; arcs: on the circle, the axes
    // turned with it; isoparametric bars: on the flexible curve.
    [[nodiscard]] BeamPlacement placementAt(double x) const;
    [[nodiscard]] const Eigen::Vector3d& origin() const { return m_data.origin; }
    // The concentrated span loads and, in a buckling mode, the junctions of
    // the parts: where the values jump or the shape has a kink.
    [[nodiscard]] std::span<const SpanPoint> concentrated() const { return m_data.loads.points; }
    [[nodiscard]] std::span<const double> junctions() const { return m_data.junctions; }
    // Feature 014 (ADR 0012): everything it was made from, for the project
    // file, which writes it and makes it again from what it reads.
    [[nodiscard]] const Data& data() const noexcept { return m_data; }

private:
    Data m_data;
};

// REQ-008-23: the stresses at a point of the section.
struct PointStress
{
    std::string name;
    Eigen::Vector2d position = Eigen::Vector2d::Zero(); // principal (y', z'), from the centroid
    double normal = 0.0;                                // N/A - Mz y'/Iz + My z'/Iy
    double shear = 0.0;    // |tau_V| + |tau_T|: the sum is on the safe side
    double vonMises = 0.0; // sqrt(sigma^2 + 3 tau^2)
    // REQ-008d-09: the parts of warping, included in `normal` and `shear`:
    // sigma_w = B omega / Iw and |tau_w| = |Tw| S_omega / (Iw t).
    double warpingNormal = 0.0;
    double warpingShear = 0.0;
};

// At the stress points of the shape of `section`; empty for a generic
// section or an impossible shape.
[[nodiscard]] std::vector<PointStress> sectionStresses(const Section& section,
                                                       const BeamForces& forces);
// The same for a solved section (REQ-008b-06): for a solid polygon, the
// shear at its vertices comes from the warping and shear functions, and is
// the size of the shear stress vector.
[[nodiscard]] std::vector<PointStress> sectionStresses(const SectionSolution& solution,
                                                       const BeamForces& forces);

// REQ-008b-06, solid polygon only: the stresses at a point (y, z) of the
// drawing, and the point of largest von Mises over the mesh (its corner and
// mid-side nodes, in each triangle). Without a solid polygon, only the
// normal stress.
[[nodiscard]] PointStress stressAt(const SectionSolution& solution, const BeamForces& forces,
                                   const Eigen::Vector2d& point);
[[nodiscard]] PointStress largestVonMises(const SectionSolution& solution,
                                          const BeamForces& forces);

// The normal stress at a point (y, z) of the local axes of the bar, from the
// centroid: for any section, the generic one included.
[[nodiscard]] double normalStress(const SectionProperties& section, const BeamForces& forces,
                                  const Eigen::Vector2d& point);

// Internal forces at both ends from the end forces of beamEnds() (forces
// that the nodes apply on the bar, on the centroid dofs).
void endForces(const BeamData& beam, const BeamVector& forces, BeamForces& start, BeamForces& end);

// REQ-008b-19, 008d-07: the same for an exact beam, from the local dofs of
// its ends and the forces that the nodes apply on its flexible length
// (design 008b §5.3).
void exactEndForces(const BeamData& beam, bool planar, const StateBarVector& ends,
                    const StateBarVector& forces, BeamForces& start, BeamForces& end);

} // namespace fem::core
