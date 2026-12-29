#pragma once

// Feature 029, T05 (design §1, §5.1; ADR 0028): the geometry the higher-order
// nodes of an elevated mesh go onto, read from the drawing through the
// public headers of geom (no OpenCASCADE, ADR 0026): the border curves of
// the regions, the faces and edges of the surfaces and skins, and the sweep
// of every swept element; with a cache per corner node (the parameter on a
// curve, the (u, v) on a face, the coordinates of the sweep).

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/sweep.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// The linear type of the family of a 2D or 3D type (Tri3, Quad4, Tet4, Hex8,
// Wedge6, Pyramid5), whose vertices are the first nodes of `type` and whose
// elevationEdges number its mid-edge nodes; none for the other families.
[[nodiscard]] std::optional<core::ElementType> linearTypeOf(core::ElementType type) noexcept;

// The curves of the edges of a region (or of the section of a sweep), one
// per edge in the order of the loops, as geom::regionCurves gives them.
struct LookupCurves
{
    std::vector<std::unique_ptr<geom::Curve>> curves;
    std::vector<int> loopStart; // the flat index of the first edge of each loop

    // The flat index of (loop, edge), or -1 when there is no such edge.
    [[nodiscard]] int flatIndex(int loop, int edge) const noexcept;
    // Null when there is no such edge.
    [[nodiscard]] const geom::Curve* curve(int loop, int edge) const noexcept;
};

// REQ-029-02: a face of a surface or of the skin of a solid of kind Surface,
// one per LineMeshMap::surfaceFaces (same index).
struct ShellFaceSource
{
    geom::EntityId entity{};
    int face = -1;
    const geom::ShellTopology* topology = nullptr; // cached in the entity's shape
    // The face's surface; null when the face is not in the topology.
    const geom::FaceSurface* surface = nullptr;
    std::vector<int> edges; // the non-degenerate TopoEdges of its loops, sorted
};

// REQ-029-03: a sweep that some elements were meshed by (ElementOrigin::segment).
struct SweepSource
{
    geom::EntityId entity{};
    int segment = 0;
    geom::SweepShape shape;
    LookupCurves section; // the curves of shape.section
    double height = 0.0;  // shape.height(), computed once
};

// A parameter of a corner node on a curve (a flat index of LookupCurves, or
// the index of a TopoEdge).
struct CurveParameter
{
    int curve = -1;
    double t = 0.0;
};

// Where a corner node is in a sweep. `onAxis`: on the axis of a revolution,
// where the fraction is any (sweepChart gives 0).
struct SweepCorner
{
    geom::SweepCoordinates coordinates;
    bool onAxis = false;
};

// Built once per mesh; immutable afterwards, so safe to read from many
// threads. The drawing must outlive it (it points into the entity shapes).
class GeometryLookup
{
public:
    // Nothing is looked up when the map does not cover the mesh (an imported
    // mesh). `threads` 0 is all cores; the result does not depend on it.
    // When `stop` is requested, cancelled() is true and the caches may be
    // incomplete.
    GeometryLookup(const geom::Drawing& drawing, const core::Mesh& mesh, const LineMeshMap& map,
                   const std::stop_token& stop, int threads);

    // Whether `map` covers `mesh` (an element and a node origin each).
    [[nodiscard]] static bool mapCovers(const core::Mesh& mesh, const LineMeshMap& map) noexcept;

    [[nodiscard]] bool cancelled() const noexcept { return m_cancelled; }
    // The distance within which a node is taken to lie on a curve or face.
    [[nodiscard]] double tolerance() const noexcept { return m_tolerance; }
    // Whether the node is a vertex of a 2D or 3D element.
    [[nodiscard]] bool isCorner(core::NodeIndex node) const noexcept;

    // (1) REQ-029-01: the curves of a region of the drawing (null for an
    // unknown id or an entity that is not a region).
    [[nodiscard]] const LookupCurves* regionCurves(geom::EntityId region) const noexcept;
    // The parameter of a corner node on the curve of map.borders[node][border]
    // (closestPoint, within tolerance()); none when it is not on it.
    [[nodiscard]] std::optional<double> borderParameter(core::NodeIndex node,
                                                        std::size_t border) const noexcept;

    // (2) REQ-029-02: the shell faces, and the one of an element (-1: none).
    [[nodiscard]] std::span<const ShellFaceSource> shellFaces() const noexcept
    {
        return m_shellFaces;
    }
    [[nodiscard]] int shellFaceOf(core::ElementIndex element) const noexcept;
    // REQ-037-11: the faces of solids of tetrahedra (also in shellFaces) with
    // the element edge a-b, once per element face on it.
    void solidFacesOf(core::NodeIndex a, core::NodeIndex b, std::vector<int>& out) const;
    // The (u, v) of a corner node of an element of the face (FaceSurface::
    // project, hinted by a corner of the same element projected before).
    [[nodiscard]] std::optional<geom::Vec2> faceUv(int shellFace,
                                                   core::NodeIndex node) const noexcept;
    // The parameters of a corner node on the face's boundary on the TopoEdges
    // of the face it lies on (curve = the TopoEdge index), by edge.
    [[nodiscard]] std::span<const CurveParameter> shellEdgeParameters(int shellFace,
                                                                      core::NodeIndex node) const;

    // (3) REQ-029-03: the sweeps, and the one of a swept element (-1: none).
    [[nodiscard]] std::span<const SweepSource> sweeps() const noexcept { return m_sweeps; }
    [[nodiscard]] int sweepOf(core::ElementIndex element) const noexcept;
    // sweepChart of a corner node of an element of the sweep.
    [[nodiscard]] std::optional<SweepCorner> sweepCorner(int sweep,
                                                         core::NodeIndex node) const noexcept;
    // The section curve (flat index) of the wall face an element edge or a
    // quadrilateral element face of the sweep lies on; none off the walls.
    [[nodiscard]] std::optional<int> wallCurve(int sweep, core::NodeIndex a,
                                               core::NodeIndex b) const noexcept;
    [[nodiscard]] std::optional<int>
    wallCurve(int sweep, std::array<core::NodeIndex, 4> corners) const noexcept;
    // The parameter of the section point of a corner node on a wall on the
    // section curve of that wall.
    [[nodiscard]] std::optional<double> sectionParameter(int sweep, int curve,
                                                         core::NodeIndex node) const noexcept;

    // Records of the caches, public for the implementation's helpers.
    struct NodeKey
    {
        std::int32_t source = 0;
        core::NodeIndex node = 0;
        friend auto operator<=>(const NodeKey&, const NodeKey&) = default;
    };
    struct UvEntry
    {
        NodeKey key;
        geom::Vec2 uv = geom::Vec2::Zero();
        bool valid = false;
    };
    struct ParametersEntry
    {
        NodeKey key;
        std::size_t first = 0; // in m_shellParameters
        std::size_t count = 0;
    };
    struct CornerEntry
    {
        NodeKey key;
        SweepCorner corner;
        bool valid = false;
    };
    struct WallEdge
    {
        std::int32_t sweep = 0;
        std::array<core::NodeIndex, 2> nodes{}; // sorted
        int curve = -1;
        friend auto operator<=>(const WallEdge&, const WallEdge&) = default;
    };
    // An edge of an element face on a face of a solid of tetrahedra.
    struct SolidEdge
    {
        std::array<core::NodeIndex, 2> nodes{}; // sorted
        std::int32_t face = -1;                 // into shellFaces()
        friend auto operator<=>(const SolidEdge&, const SolidEdge&) = default;
    };
    struct WallFace
    {
        std::int32_t sweep = 0;
        std::array<core::NodeIndex, 4> nodes{}; // sorted
        int curve = -1;
        friend auto operator<=>(const WallFace&, const WallFace&) = default;
    };
    struct SectionEntry
    {
        std::int32_t sweep = 0;
        int curve = -1;
        core::NodeIndex node = 0;
        double t = 0.0;
        bool valid = false;
    };

private:
    void buildRegions(const geom::Drawing& drawing, const core::Mesh& mesh, const LineMeshMap& map,
                      const std::stop_token& stop);
    void buildShells(const geom::Drawing& drawing, const core::Mesh& mesh, const LineMeshMap& map,
                     const std::stop_token& stop);
    void buildSweeps(const geom::Drawing& drawing, const core::Mesh& mesh, const LineMeshMap& map,
                     const std::stop_token& stop);

    double m_tolerance = 0.0;
    int m_threads = 0;
    bool m_cancelled = false;
    std::vector<bool> m_corner;

    std::vector<geom::EntityId> m_regionIds; // sorted
    std::vector<LookupCurves> m_regionCurves;
    std::vector<std::size_t> m_borderOffsets; // per node + 1, into m_borderParameters
    std::vector<double> m_borderParameters;   // NaN: not on the curve

    std::vector<ShellFaceSource> m_shellFaces;
    std::vector<std::int32_t> m_elementShell;
    std::vector<SolidEdge> m_solidEdges;     // sorted
    std::vector<UvEntry> m_uv;               // sorted by key
    std::vector<std::int32_t> m_nodeUvStart; // per node + 1, into m_nodeUv
    std::vector<std::int32_t> m_nodeUv;      // into m_uv, by node
    std::vector<ParametersEntry> m_shellParameterIndex;
    std::vector<CurveParameter> m_shellParameters;

    std::vector<SweepSource> m_sweeps;
    std::vector<std::int32_t> m_elementSweep;
    std::vector<CornerEntry> m_sweepCorners;     // sorted by key
    std::vector<std::int32_t> m_nodeCornerStart; // per node + 1, into m_nodeCorners
    std::vector<std::int32_t> m_nodeCorners;     // into m_sweepCorners, by node
    std::vector<WallEdge> m_wallEdges;           // sorted
    std::vector<std::uint8_t> m_wallNode;        // per node: in some wall edge
    std::vector<WallFace> m_wallFaces;           // sorted
    std::vector<SectionEntry> m_sections;        // sorted by (sweep, curve, node)
};

} // namespace fem::mesher::detail
