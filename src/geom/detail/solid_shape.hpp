#pragma once

// Feature 019b (design §5.1, ADR 0018): the OpenCASCADE side of a solid.
// Only the .cpp files that use OpenCASCADE include this header.

#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/solid_record.hpp>
#include <fem/geom/sweep.hpp>

#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Solid.hxx>

#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

namespace fem::geom {

// Immutable: made once from a valid solid. The caches are filled on first
// use, under a mutex (a project is read on a worker thread, 014).
class SolidShape
{
public:
    explicit SolidShape(TopoDS_Solid solid)
        : m_solid(std::move(solid))
    {}

    // T08 (design §5.8): the record of the solid, and a hash of it for ==.
    struct Described
    {
        tl::expected<SolidRecord, RecordProblem> record;
        std::size_t hash = 0;
    };
    // A solid read from `described`, which it keeps: written again, it
    // gives the same numbers (reading a direction back normalizes it, and
    // the last bit may change).
    SolidShape(TopoDS_Solid solid, Described described)
        : m_solid(std::move(solid))
        , m_described(std::move(described))
    {}

    [[nodiscard]] const TopoDS_Solid& solid() const noexcept { return m_solid; }
    [[nodiscard]] const Box& box() const;
    [[nodiscard]] const SolidSummary& summary() const;
    // The edges that show, as curves of the drawing, and as OpenCASCADE
    // has them (the same index).
    [[nodiscard]] std::span<const EdgeShape> edges() const;
    [[nodiscard]] std::span<const TopoDS_Edge> occtEdges() const;
    [[nodiscard]] const SolidMesh& mesh() const;
    // REQ-019b-30: the isolines for `count` (1 to kMaxIsolines).
    [[nodiscard]] std::span<const EdgeShape> isolines(int count) const;
    [[nodiscard]] const Described& described() const;
    // REQ-026-01 to 03: solidSweeps (detail/occt_sweep.cpp).
    [[nodiscard]] const tl::expected<std::vector<SweepShape>, SweepRefusal>& sweeps() const;

private:
    TopoDS_Solid m_solid;
    mutable std::mutex m_mutex;
    mutable std::optional<Box> m_box;
    mutable std::optional<SolidSummary> m_summary;
    void makeEdges() const; // under the mutex
    mutable bool m_hasEdges = false;
    mutable std::vector<EdgeShape> m_edges;
    mutable std::vector<TopoDS_Edge> m_occtEdges;
    mutable std::optional<SolidMesh> m_mesh;
    mutable int m_isolineCount = 0;
    mutable std::vector<EdgeShape> m_isolines;
    mutable std::optional<Described> m_described;
    mutable std::optional<tl::expected<std::vector<SweepShape>, SweepRefusal>> m_sweeps;
};

namespace detail {

// The maps of TopExp (the TopTools names are deprecated in OCCT 8).
using ShapeMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using ShapeAncestors = NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>,
                                                  TopTools_ShapeMapHasher>;

// REQ-019b-02: the solid of a shape made by an operation: a solid, or a
// compound or a composite solid of exactly one; oriented outward (the
// infinite point outside) and valid (BRepCheck_Analyzer). Invalid else.
[[nodiscard]] SolidResult<SolidEntity> solidOf(const TopoDS_Shape& shape);

} // namespace detail

} // namespace fem::geom
