#pragma once

// Feature 010 (design §5.6; REQ-010-09, 22): the symbols of the model for
// the viewport: the supports, the nodal masses (REQ-033-09), the loads of the active load case or
// combination and the local axes of the beams. On the mesh, from the model
// built (node positions); without a mesh, from the entities of the drawing
// that items target, so that they show before MESH.

#include <fem/core/mesh.hpp>
#include <fem/core/model.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/render/symbols.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>
#include <fem/setup/document.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace fem::app {

// REQ-010-09: the local axes of none, of the bars of `axesOf`, or of all.
enum class AxesShown : std::uint8_t { None, Selected, All };

struct SymbolOptions
{
    AxesShown axes = AxesShown::None;
    // Selected: the bars of these targets (the viewport selection).
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    setup::Targets axesOf{};
    // REQ-035-12: the shell assignment whose normal (z) and local x axis are
    // drawn, a few per face: the one selected in the tree.
    std::optional<setup::ItemId> shellAxesOf{};
    // REQ-012-03: false while a result is shown: the supports and
    // the masses stay, the loads go.
    bool loadsShown = true;
    // REQ-012-16: the reactions of the result shown (reactionSymbols).
    std::vector<render::ArrowSymbol> reactionForces{};
    std::vector<render::MomentSymbol> reactionMoments{};
    // NOLINTEND(readability-redundant-member-init)
};

[[nodiscard]] render::SymbolSet buildSymbols(const setup::Document& document,
                                             const geom::Drawing& drawing,
                                             const setup::MeshContext& mesh,
                                             const SymbolOptions& options);

// REQ-035-04: the loads of the shells of `model` on `mesh`, as buildSymbols
// draws them: an arrow at the centroid of each element with a pressure
// (against the normal, already flipped) or a traction, the force along each
// side loaded, and the moment about the sides as a few arcs of each load.
[[nodiscard]] render::SymbolSet shellLoadSymbols(const core::Mesh& mesh, const core::Model& model);

// REQ-012-03, 16: the symbols of the model `base` (built with the loads and
// without reactions) as the display of a result shows them: without the
// loads when they are hidden, with the reactions. No rebuild of the model.
[[nodiscard]] render::SymbolSet withResults(const render::SymbolSet& base,
                                            const SymbolOptions& options);

// REQ-012-16: the reactions of a linear or second-order result at its
// supported nodes: one arrow per force component and one arc per moment
// component that is not negligible (1e-9 of the largest of its kind), in
// the sense of the reaction, the arrow ending at the node. Nothing for a
// buckling result. REQ-034-15: of a transient result, those of `instant`.
struct ReactionSymbols
{
    std::vector<render::ArrowSymbol> forces;
    std::vector<render::MomentSymbol> moments;
};
[[nodiscard]] ReactionSymbols reactionSymbols(const setup::AnalysisResult& result, int instant = 0);

} // namespace fem::app
