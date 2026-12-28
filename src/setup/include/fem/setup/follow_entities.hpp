#pragma once

// Feature 017 (design §4.4, §5.8; ADR 0015): the targets of the model follow
// the lineage of a drawing edit.

#include <fem/geom/drawing.hpp>
#include <fem/setup/document.hpp>

#include <span>
#include <utility>
#include <vector>

namespace fem::setup {

// REQ-017-30, and the open question on end details: what the caller warns
// about.
struct FollowReport
{
    // JOIN: absorbed entities with items of their own, not those of the
    // one kept.
    std::vector<geom::EntityId> lostAssignments;
    // Split entities named by an end connection, a rigid offset or a warping
    // end: those act at the ends of the bar, now at the ends of each piece.
    std::vector<geom::EntityId> endDetails;
    // REQ-026-23: the solids of which an assigned face was lost; REQ-035-06:
    // and those (or the surfaces) of which an assigned edge was.
    std::vector<geom::EntityId> lostFaces{}; // NOLINT(readability-redundant-member-init)

    [[nodiscard]] bool empty() const noexcept
    {
        return lostAssignments.empty() && endDetails.empty() && lostFaces.empty();
    }
};

struct Followed
{
    DocumentEdit edit; // empty when no target names the entities
    FollowReport report;
};

// REQ-017-29 to 31 (design §5.8), the derivations in order:
//  - Piece: the new piece goes at the end of the entities of every item
//    that names the entity split;
//  - Joined: the absorbed entities leave every target;
//  - Bridge: the new entity goes into the items that name both.
//  - Reversed (REQ-024-10): edge i of a loop of n edges of the region, in
//    the region edge targets, becomes n - 1 - i, n read in `drawing` (the
//    drawing after the edit; without it, nothing is remapped).
//  - Faces (REQ-026-23): the solid face targets of from[0] become the matching
//    ones of `entity`; all of them are read as they were before the edit. A
//    face that no derivation keeps stays once as kLostFace. The surface edge
//    targets of from[0] stay once as kLostEdge (REQ-035-06): its edges are
//    numbered anew.
// `copies` (DrawingEdit::copies): a copy of a solid, of a surface or of a
// swept region goes into the items that name the original, with the same
// faces and edges (REQ-026-23, REQ-035-06);
// the copies of other entities do not. They need `drawing`.
// Each item changed is one removed and added again, in the order of the
// document. Each id is reported once, in the order met.
[[nodiscard]] Followed
followEntities(const Document& document, std::span<const geom::Derivation> derived,
               const geom::Drawing* drawing = nullptr,
               std::span<const std::pair<geom::EntityId, geom::EntityId>> copies = {});

} // namespace fem::setup
