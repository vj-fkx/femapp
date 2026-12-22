#pragma once

// Feature 019b (design §5.1, ADR 0018): the OpenCASCADE side of a solid.
// Feature 027 (design §5.1, ADR 0026): and of a surface, an open shell.
// Only the .cpp files that use OpenCASCADE include this header.

#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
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

// Immutable: made once from a valid solid, or (027) from a valid open
// shell. The caches are filled on first use, under a mutex (a project is
// read on a worker thread, 014).
class SolidShape
{
public:
    explicit SolidShape(TopoDS_Solid solid)
        : m_root(std::move(solid))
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
        : m_root(std::move(solid))
        , m_described(std::move(described))
    {}

    // REQ-027-01: an open shell (a TopoDS_Shell, or a compound of one), as
    // detail::surfaceOf checks it; with its record when read from one.
    struct OpenShell
    {
    };
    SolidShape(OpenShell /*tag*/, TopoDS_Shape shell)
        : m_root(std::move(shell))
        , m_open(true)
    {}
    SolidShape(OpenShell /*tag*/, TopoDS_Shape shell, Described described)
        : m_root(std::move(shell))
        , m_open(true)
        , m_described(std::move(described))
    {}

    // The solid; only for a solid (throws std::logic_error for a surface).
    [[nodiscard]] const TopoDS_Solid& solid() const;
    // The solid or the open shell.
    [[nodiscard]] const TopoDS_Shape& root() const noexcept { return m_root; }
    // A surface (027), not a solid.
    [[nodiscard]] bool open() const noexcept { return m_open; }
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
    // An open shell cannot be swept (NotSweepable).
    [[nodiscard]] const tl::expected<std::vector<SweepShape>, SweepRefusal>& sweeps() const;
    // REQ-027-14, 31 (design §5.3): the faces and edges for the mesher,
    // made by detail::makeShellTopology.
    [[nodiscard]] const ShellTopology& topology() const;

private:
    TopoDS_Shape m_root;
    bool m_open = false;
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
    mutable std::shared_ptr<const ShellTopology> m_topology;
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

// REQ-027-01 (design §5.1): the surface of a shape: its faces (sewn with
// BRepBuilderAPI_Sewing when they come loose) in exactly one connected,
// open shell, valid (BRepCheck_Analyzer) and of an area above 0. Invalid
// else (also for a closed shell).
[[nodiscard]] SolidResult<SurfaceEntity> surfaceOf(const TopoDS_Shape& shape);

// REQ-027-14, 31 (design §5.3): the topology of a solid or of an open shell
// without OpenCASCADE (detail/occt_face_geometry.cpp). Not under the mutex
// of the shape: it may use its caches.
[[nodiscard]] ShellTopology makeShellTopology(const SolidShape& shape);

} // namespace detail

} // namespace fem::geom
