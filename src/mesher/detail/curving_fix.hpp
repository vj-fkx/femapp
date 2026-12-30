#pragma once

// Feature 029, T07 (design §5.2 to 5.4): the higher-order nodes of an
// elevated mesh moved to their targets on the geometry, the inner ones
// smoothed, the elements checked, the bad ones fixed by a local search or
// sent back to the chord.

#include "detail/curved_placement.hpp"

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>

#include <cstdint>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

struct CurvingReport
{
    std::int32_t onGeometry = 0;   // mid-edge and centre nodes moved onto the geometry
    std::int32_t straightened = 0; // curved edges sent back to the chord (REQ-029-06)
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::vector<geom::EntityId> straightItems{}; // the drawing items they lie on, in order
    bool cancelled = false;                      // the mesh did not change
};

// REQ-029-06 (design §5.3): the scaled Jacobian of an element of `type`
// from all its nodes, in Gmsh order: the least over the greatest det J at
// the natural coordinates of its nodes and at the points of its full
// integration rule (core::integrationRule). The det J of an area element is
// measured about the unit normal of the polygon of its corners (which the
// curving never moves), so that the chord element is positive. Not positive
// when the element is inverted somewhere; at most 1.
[[nodiscard]] double curvedScaledJacobian(core::ElementType type,
                                          std::span<const geom::Vec3> nodes);

// REQ-029-05, 11 (design §5.1, 5.2): the displacement of every node of
// `mesh` from where it is (the chord): the targets for their nodes; zero for
// the vertices and off a band of two element layers around the nodes that
// move; inside it, the mid-edge nodes without a target after 10 Jacobi
// iterations of the mean of the higher-order nodes of their elements; then
// the face and element centres without a target, as the Serendipity element
// interpolates them (a face: 1/2 of its mid nodes, the corners staying; a
// Hex27: 1/4 of its 12 mid nodes). Empty when `stop` is requested.
[[nodiscard]] std::vector<geom::Vec3> smoothedDisplacements(const core::Mesh& mesh,
                                                            const PlacementTargets& targets,
                                                            const std::stop_token& stop,
                                                            int threads);

// REQ-029-05 to 07, 09 (design §5.2 to 5.4): the higher-order nodes of the
// elevated `mesh` (at the chord) moved by smoothedDisplacements; then every
// element of a quadratic type checked: it passes when its
// curvedScaledJacobian is at least 0.2, or at least that of its chord
// element when that one is below 0.2. Those that fail, in index order: a
// pattern search on their mid-edge nodes without a target or held at the
// chord (PlacementTargets::chord; steps of +-h/4 along the axes, h the
// shortest edge, halved up to 5 times, a step kept when it raises the worst scaled Jacobian of the
// elements of the node and fails none that passed; up to 3 rounds); if still failing, all their
// higher-order nodes back to the chord, the neighbours they change checked
// again. Ends because the chord mesh passes. Writes the mesh only at the
// end; on `stop`, nothing changes and the report says it was cancelled.
// The same mesh with any `threads` (0: all cores).
[[nodiscard]] CurvingReport applyCurving(core::Mesh& mesh, const PlacementTargets& targets,
                                         const std::stop_token& stop, int threads);

// REQ-029-01 to 09, 11 (design §4, §5.4; ADR 0028): the higher-order nodes
// of an elevated mesh (at the chord) onto the geometry of `drawing`: the
// placementTargets, then applyCurving. Imported meshes never come here (no
// map: nothing moves). The same result with any `threads` (0: all cores);
// on `stop`, nothing changes and the report says it was cancelled.
[[nodiscard]] CurvingReport curveToGeometry(const geom::Drawing& drawing, core::Mesh& mesh,
                                            const LineMeshMap& map, const std::stop_token& stop,
                                            int threads);

} // namespace fem::mesher::detail
