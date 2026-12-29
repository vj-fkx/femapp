#pragma once

// Feature 037 (design §4.5): the skins that meshSurfaces made of the solids of
// tetrahedra, filled, each solid on its own, on the nodes of the skins.

#include <fem/geom/drawing.hpp>
#include <fem/mesher/mesh_progress.hpp>
#include <fem/mesher/surface_mesher.hpp>
#include <fem/mesher/sweep_mesher.hpp>
#include <fem/mesher/tetra_mesher.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace fem::mesher::detail {

struct TetraSolids
{
    // By solid (item k here: items[first + k]). The connectivity has global
    // nodes: the fixed ones, those of the skins, then mesh.nodes. leftOut:
    // the solids without a skin or that could not be filled.
    SweepMesh mesh;
    std::vector<TetraSummary> summaries; // of the solids filled, in order
    std::vector<std::size_t> refused;    // the solids that a finer skin may help
    bool cancelled = false;
};

// REQ-037-03 to 05, 09: the solids items[first ..] of `skins`; `sizes` has the
// target of each inside. The same for any number of threads. Reports the
// stage Tetrahedra (solids done of total) and 0 .. 1.
[[nodiscard]] TetraSolids fillSolids(std::span<const SurfaceItem> items, std::size_t first,
                                     const SurfaceMesh& skins,
                                     std::span<const geom::Vec3> fixedNodes,
                                     std::span<const double> sizes, int threads,
                                     const MeshProgress& progress);

// Takes the items from `first` on out of `skins`, and the nodes that neither
// what is left nor `solids` use; the numbers in both follow.
void dropSkins(SurfaceMesh& skins, std::size_t first, std::size_t fixedCount, TetraSolids& solids);

} // namespace fem::mesher::detail
