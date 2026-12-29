#pragma once

#include <fem/geom/command_input.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/ucs.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::geom {

// What the command line asks for; translated by the application (REQ-005-04).
enum class PromptId : std::uint8_t {
    Command,            // no command running
    Point,              // POINT
    FirstPoint,         // LINE, PLINE
    NextPoint,          // LINE, PLINE
    SelectObjects,      // MOVE, COPY, ERASE
    BasePoint,          // MOVE, COPY
    SecondPoint,        // MOVE
    SecondPointOrEnter, // COPY
    // CIRCLE (REQ-016-07)
    CenterPoint,
    Radius,
    Diameter,
    FirstDiameterPoint,
    SecondDiameterPoint,
    FirstCirclePoint,
    SecondCirclePoint,
    ThirdCirclePoint,
    // ARC (REQ-016-08)
    ArcStart,
    ArcSecond,
    ArcEnd,
    ArcCenter,
    IncludedAngle,
    ChordLength,
    ArcRadius,
    TangentDirection,
    // ELLIPSE (REQ-016-09); its center is CenterPoint
    AxisEnd,
    OtherAxisEnd,
    OtherHalfAxis,
    StartAngle,
    EndAngle,
    // RECTANG (REQ-016-11)
    FirstCorner,
    OtherCorner,
    // POLYGON (REQ-016-12)
    SideCount,
    PolygonCenter,
    PolygonRadius,
    EdgeStart,
    EdgeEnd,
    // SPLINE (REQ-016-10)
    FirstFitPoint,
    NextFitPoint,
    FirstControlPoint,
    NextControlPoint,
    SplineDegree,
    SplineMethod,
    // PLINE in arc mode (REQ-016-13); the first arc asks TangentDirection
    ArcSegmentEnd,
    ArcSegmentSecond,
    ArcSegmentThird,
    // ROTATE and SCALE (REQ-017-06, 08); they start with SelectObjects and
    // BasePoint, and the second point of a reference is SecondPoint
    RotationAngle,
    ReferenceAngle,
    NewAngle,
    ScaleFactor,
    ReferenceLength,
    NewLength,
    // MIRROR (REQ-017-07)
    MirrorFirst,
    MirrorSecond,
    EraseSource, // also OFFSET Erase
    // OFFSET (REQ-017-10); the second point of a distance is SecondPoint
    OffsetDistance,
    OffsetObject,
    OffsetSide,
    ThroughPoint,
    // TRIM and EXTEND (REQ-017-14, 15); the edges are SelectObjects
    TrimObject,
    ExtendObject,
    FenceFirst,
    FenceSecond,
    // FILLET and CHAMFER (REQ-017-19, 20); the RECTANG Fillet and Chamfer
    // ask FilletRadius, ChamferFirst and ChamferSecond too (REQ-017-23)
    FirstObject,
    SecondObject,
    PolylineObject,
    FilletRadius,
    ChamferFirst,
    ChamferSecond,
    ChamferLength,
    ChamferAngle,
    // ARRAYRECT (REQ-017-24); a point at ColumnSpacing starts the cell, whose
    // other corner is OtherCorner
    Columns,
    ColumnSpacing,
    Rows,
    RowSpacing,
    Levels,
    LevelSpacing,
    // ARRAYPOLAR (REQ-017-25)
    ArrayCenter,
    Items,
    FillAngle,
    RotateItems,
    // The modes of a hot grip (REQ-017-33, 36); Base point asks BasePoint
    GripStretch,
    GripMove,
    GripRotate,
    GripScale,
    GripMirror,
    // MEASUREGEOM (REQ-018-02): Distance, Radius, Angle, Area or Exit; the
    // Distance asks FirstPoint and SecondPoint, like DIST
    MeasureOption,
    // Radius (REQ-018-02), DIMRADIUS, DIMDIAMETER (REQ-018-10): a pick
    SelectArcOrCircle,
    // Angle (REQ-018-02), DIMANGULAR (REQ-018-09): a pick, or Enter for the
    // vertex and two points
    SelectArcLineOrVertex,
    SecondLine,
    AngleVertex,
    AngleFirstEnd,
    AngleSecondEnd,
    // AREA (REQ-018-03)
    AreaFirstCorner,
    AreaNextCorner,
    AreaObject,
    // DIMLINEAR, DIMALIGNED (REQ-018-07, 08); Enter at FirstOrigin picks
    // the object (SelectObject)
    FirstOrigin,
    SecondOrigin,
    SelectObject,
    DimensionLine, // also where the text of a radius or a diameter goes
    ArcLocation,   // DIMANGULAR
    DimText,       // option Text: the text, "<>" for the measure
    TextAngle,     // option Angle
    DimRotation,   // DIMLINEAR Rotated
    // DIMREASSOCIATE (REQ-018-24): the dimensions are SelectObjects; then a
    // point for each origin (Enter: the next)
    ReassociateOrigin,
    // UCS (REQ-019-02 to 05): the origin or an option (Enter: World); the
    // new origin (Origin, 3point, ZAxis; Enter: the current one); the point
    // on +X and on the +Y side (3point); the entity (Object); the angle
    // about an axis (X, Y, Z; Enter: 90); the point on +Z (ZAxis; Enter:
    // the current Z); Named: Restore, Save, Delete or ?, then a name, and
    // whether to replace a UCS of that name
    UcsOrigin,
    UcsNewOrigin,
    UcsXAxisPoint,
    UcsXYPoint,
    UcsObject,
    UcsRotation,
    UcsZAxisPoint,
    UcsNamedOption,
    UcsName,
    UcsReplace,
    // PLAN (REQ-019-10): Current (Enter), World or Named, then the name
    PlanOption,
    PlanName,
    // REGION (REQ-019-13, 15): the objects are SelectObjects, with the
    // option KeepSources, which asks Yes or No. SUBTRACT (REQ-019-16): the
    // regions to keep are SelectObjects, then the ones to take away.
    RegionKeepSources,
    SelectRegionsToSubtract,
    // BOX and WEDGE (REQ-019b-03, 05): the corners are FirstCorner (option
    // Center, which asks CenterPoint) and OtherCorner (options Cube and
    // Length); Cube and Length ask SideLength, Length then SideWidth; then
    // SolidHeight (option 2Point: FirstPoint and SecondPoint).
    SideLength,
    SideWidth,
    SolidHeight,
    // CYLINDER, CONE, SPHERE and TORUS (REQ-019b-04, 05): CenterPoint, then
    // Radius (option Diameter: Diameter); the height of CYLINDER and CONE
    // is SolidHeight, with Axis endpoint (AxisEndpoint) and, for CONE, Top
    // radius (TopRadius); the tube of TORUS is TubeRadius (option Diameter:
    // TubeDiameter).
    AxisEndpoint,
    TopRadius,
    TubeRadius,
    TubeDiameter,
    // EXTRUDE (REQ-019b-07): the profiles are SelectObjects, the height
    // SolidHeight (option Direction: FirstPoint and SecondPoint). REVOLVE
    // (REQ-019b-08): the axis start (options Object, which asks AxisObject,
    // and X, Y, Z), AxisEndpoint and the angle (Enter: 360).
    AxisStart,
    AxisObject,
    RevolveAngle,
    // SLICE (REQ-019b-13): the solids are SelectObjects; the start point
    // (options Object, which asks SliceObject, XY, YZ and ZX, which ask
    // SlicePlanePoint, and 3points), SecondPoint and ThirdPoint; the side.
    SliceStart,
    ThirdPoint,
    SlicePlanePoint,
    SliceObject,
    SliceSide,
    // FILLETEDGE and CHAMFEREDGE (REQ-019b-14, 15): an edge, or a chain of
    // them (option Chain; Edge goes back); Enter applies. Radius asks
    // FilletRadius, Distance ChamferFirst and ChamferSecond.
    SelectEdge,
    SelectEdgeChain,
    // ISOLINES (REQ-019b-30): the number per direction (Enter keeps it).
    Isolines,
    // MESHREGION (REQ-021-20, 22; design 021 §5.10): "Select regions"; the
    // options "[Corners/Divisions/Type] <exit>"; "Corner 1 or [Auto]" to
    // "Corner 3 or [Auto]", and "Corner 4 or [Auto] <three corners>"; the
    // divisions along direction 1 (option Auto) and along direction 2; the
    // element type, "[Quad/Tri] <Quad>".
    SelectRegions,
    MeshRegionOption,
    MeshCorner1,
    MeshCorner2,
    MeshCorner3,
    MeshCorner4,
    MeshDivisions1,
    MeshDivisions2,
    MeshElementType,
    // REQ-022-15 (design 022 §5.11): the mesh method, "[Free/Structured]"
    // (Enter keeps each region's); the element size, a number > 0 or
    // "[Auto]" (Enter keeps each region's).
    MeshMethod,
    MeshSize,
    // MESHSOLID (REQ-026-17, 18): "Select solids"; its options "[Size/
    // Element/Method/Layers/Grading/Sweep] <exit>"; the size (MeshSize), the
    // element "[Hexahedra/Prisms]", the method (MeshMethod), the number of
    // layers or "[Auto]", the grading "[None/Start/End/Both]" and its ratio,
    // the mode "[Auto/Extrusion/Revolution]" and its direction, by two points
    // (SweepDirectionStart, then SecondPoint) or "[Auto]".
    SelectSolids,
    MeshSolidOption,
    MeshSolidElement,
    MeshLayers,
    MeshGrading,
    MeshGradingRatio,
    MeshSweepMode,
    SweepDirectionStart,
    // MESHSWEEP (REQ-026-05, 18): SelectRegions; "[Extrusion/Revolution/
    // Layers/Grading/Remove] <exit>"; SolidHeight (option Direction, by
    // FirstPoint and SecondPoint); AxisStart, AxisEndpoint, RevolveAngle.
    MeshSweepOption,
    // EXTRUDE and REVOLVE (REQ-027-03): what to make, "[Solid/Surface]"
    // (option Mode).
    CreationMode,
    // EDGESURF (REQ-027-04): the four curves, one at a time.
    EdgeSurfCurve1,
    EdgeSurfCurve2,
    EdgeSurfCurve3,
    EdgeSurfCurve4,
    // PLANESURF (REQ-027-05): the first corner (option Object, which asks
    // SelectObjects) and the other corner.
    PlaneSurfFirstCorner,
    PlaneSurfOtherCorner,
    // EXTRACTFACES (REQ-027-06): the faces of solids, Enter ends.
    SelectFaces,
    // MESHSURFACE (REQ-027-12): "Select surfaces"; "[Size/Element/Method]
    // <exit>"; the element "[Quad/Tri]" (MeshElementType), the method and
    // the size as MESHREGION. MESHSOLID (REQ-027-13): the mesh type
    // "[Sweep/Surface]".
    SelectSurfaces,
    MeshSurfaceOption,
    MeshSolidKind,
    // MESHORDER (REQ-028-13, REQ-029-10): "Element order
    // [Linear/Quadratic/Family] (Enter keeps it)"; Family asks "Quadratic
    // family [Serendipity/Lagrange] (Enter keeps it)" (MeshFamily).
    MeshOrder,
    MeshFamily,
};

// Options of a prompt, typed by their letter (REQ-005-16, 17).
enum class OptionId : std::uint8_t {
    Undo,            // U
    Close,           // C
    Diameter,        // D (CIRCLE)
    TwoPoint,        // 2P (CIRCLE)
    ThreePoint,      // 3P (CIRCLE)
    Center,          // C (ARC)
    End,             // E (ARC)
    Angle,           // A (ARC)
    Length,          // L (ARC: the chord)
    Radius,          // R (ARC)
    Direction,       // D (ARC)
    Arc,             // A (ELLIPSE, PLINE)
    Inscribed,       // I (POLYGON)
    Circumscribed,   // C (POLYGON)
    Edge,            // E (POLYGON)
    Method,          // M (SPLINE)
    Fit,             // F (SPLINE)
    ControlVertices, // CV (SPLINE)
    Degree,          // D (SPLINE)
    Line,            // L (PLINE in arc mode)
    SecondPoint,     // S (PLINE in arc mode)
    Reference,       // R (ROTATE, SCALE)
    Copy,            // C (ROTATE, SCALE)
    Yes,             // Y (MIRROR)
    No,              // N (MIRROR, OFFSET Erase)
    Through,         // T (OFFSET)
    Erase,           // E (OFFSET)
    Fence,           // F (TRIM, EXTEND); their Undo is U
    Polyline,        // P (FILLET, CHAMFER); FILLET Radius is R, CHAMFER Angle A
    Distance,        // D (CHAMFER)
    Fillet,          // F (RECTANG)
    Chamfer,         // C (RECTANG)
    BasePoint,       // B (grips)
    Exit,            // X (grips, MEASUREGEOM, AREA); their Copy is C and Reference R
    // REQ-018-02, 03: MEASUREGEOM Distance (D), Radius (R), Angle (A) and
    // Area (AR); AREA Object (O), Add area (A) and Subtract area (S)
    Area,
    Object,
    AddArea,
    SubtractArea,
    // REQ-018-07, 08: the dimension line: Text (T), Angle (A) and, in
    // DIMLINEAR, Horizontal (H), Vertical (V) and Rotated (R)
    Text,
    Horizontal,
    Vertical,
    Rotated,
    // REQ-019-02, 05, 10: UCS World (W), Origin (O), 3point (3P, as
    // ThreePoint), Object (OB), View (V), X, Y, Z, ZAxis (ZA), Previous (P)
    // and Named (NA); Named Restore (R), Save (S), Delete (D) and ? (the
    // list); PLAN Current (C), World (W) and Named (NA)
    World,
    Origin,
    ObjectPlane,
    View,
    AxisX,
    AxisY,
    AxisZ,
    ZAxis,
    Previous,
    Named,
    Restore,
    Save,
    Delete,
    List,
    Current,
    // REQ-019-15: REGION keeps the entities it made loops of (K).
    KeepSources,
    // REQ-019b-03: BOX and WEDGE Cube (C) and Length (L); their Center is C
    // and the 2Point of the height 2P (TwoPoint).
    Cube,
    SideLength,
    // REQ-019b-04: CYLINDER and CONE Axis endpoint (A) and, for CONE, Top
    // radius (T); their Diameter is D.
    AxisEndpoint,
    TopRadius,
    // REQ-019b-13: SLICE XY, YZ, ZX and keep Both sides (B); its Object is
    // O and its 3points 3 (ThreePoint).
    PlaneXY,
    PlaneYZ,
    PlaneZX,
    BothSides,
    // REQ-019b-14, 15: FILLETEDGE and CHAMFEREDGE Chain (C); back to one
    // Edge (E); their Radius is R and Distance D.
    Chain,
    // REQ-021-20: MESHREGION Corners (C), Divisions (D) and Type (T); Auto
    // (A) at the corners and the divisions; the types Quad (Q) and Tri (T).
    Corners,
    Divisions,
    ElementType,
    Auto,
    Quad,
    Tri,
    // REQ-022-15: MESHREGION Method (M, the OptionId of SPLINE) and Size
    // (S); the methods Free (F) and Structured (S).
    Size,
    Free,
    Structured,
    // REQ-026-18: MESHSOLID and MESHSWEEP: Element (E), Layers (L), Grading
    // (G) and Sweep (W); Hexahedra (H) and Prisms (P); None (N), Start (S),
    // End (E) and Both (B); Extrusion (E), Revolution (R) and Remove (X).
    Element,
    Layers,
    Grading,
    SweepMode,
    Hexahedra,
    Prisms,
    GradeNone,
    GradeStart,
    GradeEnd,
    GradeBoth,
    Extrusion,
    Revolution,
    RemoveSweep,
    // REQ-027-03: EXTRUDE and REVOLVE Mode (MO), Solid (SO) and Surface
    // (SU); REQ-027-13: MESHSOLID Type (T) of the mesh, Sweep (SW) and
    // Surface (SU).
    Mode,
    ModeSolid,
    ModeSurface,
    MeshKind,
    KindSweep,
    KindSurface,
    KindTetrahedra, // REQ-037-01: Tetrahedra (T)
    // REQ-028-13: MESHORDER Linear (L) and Quadratic (Q).
    OrderLinear,
    OrderQuadratic,
    // REQ-029-10: MESHORDER Family (F), then Serendipity (S) and Lagrange (L).
    OrderFamily,
    FamilySerendipity,
    FamilyLagrange,
};

// Messages for the history (REQ-005-08 and the results of the commands).
enum class MessageId : std::uint8_t {
    InvalidInput,
    UnknownCommand,
    NoPreviousPoint,
    NeedTwoSegments,
    NothingSelected,
    PointsCreated,
    LinesCreated,
    PolylineCreated,
    EntitiesMoved,
    EntitiesCopied,
    EntitiesErased,
    CirclesCreated,
    ArcCreated,
    EllipseCreated,
    RectangleCreated,
    PolygonCreated,
    SplineCreated,
    // A construction refused (REQ-016-06), one per ConstructionError.
    ZeroLength,
    Collinear,
    Coincident,
    BadRatio,
    TooFewPoints,
    OutOfPlane,
    BadSides,
    BadAngle,
    // REQ-016-25: `count` entities on locked or hidden layers left out of
    // an edit.
    LockedSkipped,
    // REQ-017-06 to 08: `count` entities rotated, scaled or mirrored.
    EntitiesRotated,
    EntitiesScaled,
    EntitiesMirrored,
    // REQ-017-10, 13: `count` offsets made; the refusals of OffsetError
    // (ZeroDistance is ZeroLength).
    OffsetCreated,
    OffsetVanishes,
    NotPlanar,
    OnTheCurve,
    // REQ-017-14, 15, 18: `count` entities trimmed or extended; the
    // refusals of TrimError; Undo with nothing left to undo.
    EntitiesTrimmed,
    EntitiesExtended,
    NoCut,
    OneCutOnClosed,
    NotExtendable,
    NoBoundary,
    NothingToUndo,
    // REQ-017-19 to 23: the refusals of CornerError; with Polyline,
    // `count` corners made and `count` corners too short to make.
    NotCoplanar,
    Parallel,
    TooLarge,
    NotSupported,
    NotAdjacent,
    CornersFilleted,
    CornersChamfered,
    CornersTooShort,
    // REQ-017-24, 25: `count` copies made; an array of more than 1 000 000
    // new entities refused.
    ArrayCreated,
    TooManyCopies,
    // REQ-017-26 to 28: `count` polylines exploded and `count` other
    // entities left as they were; `count` entities joined into one and
    // `count` left out of the JOIN.
    Exploded,
    NotExploded,
    Joined,
    JoinLeftOut,
    // REQ-018-22: `count` dimensions let go of an entity (or a point) that
    // is gone.
    Disassociated,
    // REQ-018-01 to 05: the measurements, in `values` (lengths in the units
    // of the drawing, angles in degrees, areas in square units):
    // DistanceMeasured {distance, dx, dy, dz, angle in XY, angle from XY};
    // RadiusMeasured {radius, diameter}; AngleMeasured {angle};
    // AreaMeasured {area, perimeter}; AreaTotal {total}. ClosedByChord: the
    // area of an open entity, closed by its chord.
    DistanceMeasured,
    RadiusMeasured,
    AngleMeasured,
    AreaMeasured,
    AreaTotal,
    ClosedByChord,
    NoArea,    // fewer than three points, or all on a line
    NotACurve, // not an entity that is measured or dimensioned so
    // REQ-018-07 to 10: a dimension made; `values` {measure, kind}: the
    // measure (degrees for an angular one) and the DimensionKind.
    DimensionCreated,
    // REQ-018-16: `count` dimensions left out of the edit.
    DimensionsSkipped,
    // REQ-018-24: `count` origins associated again; `count` dimensions
    // that let go of their entities.
    DimensionsReassociated,
    DimensionsDisassociated,
    // REQ-019-03 to 05: the points of 3point or ZAxis are coincident or on
    // a line; the entity of Object has no plane; no UCS to go back to; a
    // name refused (UcsRefusal); no named UCS of that name (in `names`);
    // the named UCS, in `names`.
    UcsPointsInvalid,
    UcsObjectNotPlanar,
    NoPreviousUcs,
    UcsNameInvalid,
    UcsNameReserved,
    UcsNameTaken,
    UcsUnknown,
    UcsList,
    // REQ-019-13 to 17, 20, 26. RegionsCreated {loops, regions};
    // RegionsLeftOut {not plane, crossing themselves, crossing others,
    // open, branched}, entities by reason; `count` sources kept for their
    // assignments; `count` entities that are not regions left out of a
    // boolean or of MASSPROP; `count` regions left out of an edit;
    // MassProperties {area, perimeter, box min x, y, max x, y, centroid x,
    // y, Ixx, Iyy, Ixy, radius x, y, I1, I2, axis 1 x, y, axis 2 x, y}, in
    // the frame of MASSPROP.
    RegionsCreated,
    RegionsLeftOut,
    NoRegionsCreated,
    RegionSourcesKept,
    NotRegionsSkipped,
    RegionsNotCoplanar,
    RegionBooleanEmpty,
    RegionBooleanFailed,
    MassProperties,
    RegionsSkipped,
    // REQ-019b-03 to 06: `count` solids made; a measure of zero is
    // ZeroLength; the tube of a torus not smaller than its radius.
    SolidsCreated,
    TubeTooLarge,
    // REQ-019b-09: ProfilesLeftOut {open, not planar, crossing themselves,
    // not a closed curve or region, direction in the plane, axis out of the
    // plane, axis across the profile, failed in the kernel}, entities by
    // reason.
    ProfilesLeftOut,
    // REQ-019b-11, 12: a boolean of regions and solids together refused;
    // `count` entities that are not solids left out of a boolean of
    // solids; the result empty (the solids removed); the kernel failed.
    MixedBoolean,
    NotSolidsSkipped,
    SolidBooleanEmpty,
    SolidBooleanFailed,
    // REQ-019b-13: `count` solids cut, and `count` the plane does not cut.
    SolidsSliced,
    SolidsNotSliced,
    // REQ-019b-14 to 16: `count` edges rounded or cut off; a radius or a
    // distance too large is TooLarge.
    EdgesFilleted,
    EdgesChamfered,
    // REQ-019b-17: SolidMassProperties {mass, volume, surface area, box
    // min x, y, z, max x, y, z, centroid x, y, z, moments of inertia X, Y,
    // Z, products of inertia XY, YZ, ZX, radii of gyration X, Y, Z,
    // principal moments I, J, K, then their directions (x, y, z of I, of J,
    // of K)}, in the current UCS; a selection of regions and solids
    // together is MixedBoolean.
    SolidMassProperties,
    // REQ-019b-22: `count` solids left out of an edit (OFFSET, TRIM,
    // EXTEND, FILLET, CHAMFER, JOIN, EXPLODE).
    SolidsSkipped,
    // REQ-019b-30: the number of isolines is not a whole number of 0 to
    // 2047; `count` isolines per direction set.
    BadIsolines,
    IsolinesSet,
    // REQ-021-20, 22, 23 (design 021 §5.10): MESHREGION. Corners with more
    // than one region chosen; a corner picked off the outer loop; the
    // divisions not a whole number of 1 or more; `count` regions changed;
    // `count` regions with holes (not meshed structured); a region whose
    // corners are not 3 or 4, `values` {corners found}.
    MeshCornersOneRegion,
    MeshCornerOffBoundary,
    BadDivisions,
    MeshOptionsSet,
    MeshRegionHoles,
    MeshCornersFound,
    // REQ-022-15: the mesh size not a number greater than 0.
    BadSize,
    // REQ-026-05, 17, 18: the options of `count` solids set; `count` solids
    // that cannot be swept, or not in the mode and direction chosen; the
    // sweep of `count` regions set, or removed; `count` regions left out: the
    // direction in their plane, the axis out of their plane, the axis
    // crossing them; a grading ratio under 1.
    SolidMeshOptionsSet,
    SolidsNotSweepable,
    SweepModeMissing,
    SweepsSet,
    SweepsRemoved,
    SweepDirectionInPlane,
    SweepAxisOutOfPlane,
    SweepAxisCrosses,
    BadGradingRatio,
    // REQ-027-03 to 06, 10, 12: `count` surfaces made; `count` surfaces
    // left out of an edit (as SolidsSkipped); `count` entities that are not
    // surfaces left out; the options of `count` surfaces set; EDGESURF
    // refused: not four curves, a gap between them, a degenerate curve, the
    // kernel failed; `count` faces extracted.
    SurfacesCreated,
    SurfacesSkipped,
    NotSurfacesSkipped,
    SurfaceMeshOptionsSet,
    EdgeSurfCount,
    EdgeSurfGap,
    EdgeSurfDegenerate,
    EdgeSurfFailed,
    FacesExtracted,
    // REQ-028-13: MESHORDER made the element order linear, or quadratic.
    MeshOrderLinear,
    MeshOrderQuadratic,
    // REQ-029-10: MESHORDER made the quadratic family Serendipity, or Lagrange.
    MeshFamilySerendipity,
    MeshFamilyLagrange,
};

struct Prompt
{
    PromptId id = PromptId::Command;
    std::vector<OptionId> options;
};

struct Message
{
    MessageId id = MessageId::InvalidInput;
    int count = 0;
    // REQ-018-01 to 05: what was measured. The {} lets designated
    // initializers leave it out without the -Wmissing-field-initializers of g++.
    std::vector<double> values{}; // NOLINT(readability-redundant-member-init)
    // REQ-019-05: the names of the named UCS of a message.
    std::vector<std::string> names{}; // NOLINT(readability-redundant-member-init)
};

// What to draw while a command runs (REQ-005-18, 28, 29).
struct Preview
{
    std::optional<std::pair<Vec3, Vec3>> rubberBand; // from the last point to the cursor
    std::vector<Entity> ghosts;                      // entities being built or moved
};

// The values an edit command remembers from one run to the next, in the
// session and not in the project (design 017 §4.3).
struct EditDefaults
{
    double offsetDistance = 1.0; // OFFSET (REQ-017-10)
    double filletRadius = 0.0;   // FILLET (REQ-017-19)
    double chamferFirst = 0.0;   // CHAMFER Distance (REQ-017-20)
    double chamferSecond = 0.0;
    double chamferLength = 0.0;       // CHAMFER Angle: the length on the first
    double chamferAngleDeg = 0.0;     // and the angle from it, in degrees
    bool chamferByAngle = false;      // which of the two the CHAMFER uses
    double rectangFillet = 0.0;       // RECTANG Fillet (REQ-017-23)
    double rectangChamferFirst = 0.0; // RECTANG Chamfer
    double rectangChamferSecond = 0.0;
    int arrayColumns = 4; // ARRAYRECT (REQ-017-24)
    int arrayRows = 3;
    int arrayLevels = 1;
    double arrayColumnSpacing = 1.0;
    double arrayRowSpacing = 1.0;
    double arrayLevelSpacing = 1.0;
    int polarItems = 6; // ARRAYPOLAR (REQ-017-25)
    double polarFillAngleDeg = 360.0;
    bool polarRotateItems = true;

    friend bool operator==(const EditDefaults&, const EditDefaults&) = default;
};

namespace detail {
class DraftCommand;
} // namespace detail

// Runs one drafting command at a time on a drawing (REQ-005-06, 07, 15 to
// 18, 27 to 31). Entities appear in the drawing as soon as they are made;
// each finished command is reported as one DrawingEdit, a single undo step.
// Each command is its own state machine (design 016 §5.5).
class CommandSession
{
public:
    explicit CommandSession(Drawing& drawing);
    CommandSession(const CommandSession&) = delete;
    CommandSession& operator=(const CommandSession&) = delete;
    CommandSession(CommandSession&&) = delete;
    CommandSession& operator=(CommandSession&&) = delete;
    ~CommandSession();

    [[nodiscard]] bool isActive() const noexcept;
    [[nodiscard]] std::optional<CommandName> activeCommand() const noexcept;
    [[nodiscard]] Prompt prompt() const;
    // REQ-016-20: what the prompt asks for.
    [[nodiscard]] InputKind inputKind() const;
    [[nodiscard]] bool wantsPoint() const;
    [[nodiscard]] bool wantsSelection() const;
    // The previous point of the running command: rubber band, ortho and
    // direct distance start from it.
    [[nodiscard]] std::optional<Vec3> referencePoint() const;

    // A running command is finished first (as with Esc). With a selection
    // given, MOVE, COPY and ERASE skip "Select objects".
    void start(CommandName name, std::span<const EntityId> preselected = {});
    // A line typed on the command line. `cursorDirection` is used by a
    // single number (direct distance).
    void feedText(std::string_view text, const Vec3& cursorDirection = Vec3::UnitX());
    // REQ-018-19: `anchor` is what the point snapped to (from the snap of
    // the cursor); a typed point has none.
    void feedPoint(const Vec3& point, const std::optional<Anchor>& anchor = std::nullopt);
    // REQ-019-15: whether an entity has an assignment of the model (010),
    // which REGION then keeps; the app installs it (none: no entity has).
    void setKeepEntity(std::function<bool(EntityId)> keep);
    // REQ-019-07 (design 019 §5.2): what the app knows of the view, from
    // which the work plane comes.
    void setViewOrientation(const ViewOrientation& view) noexcept;
    [[nodiscard]] const ViewOrientation& viewOrientation() const noexcept { return m_view; }
    // REQ-019-07, 08: the XY of the current UCS; in the World, the plane of
    // the standard view, or the XY (workPlaneOf).
    [[nodiscard]] WorkPlane workPlane() const;
    // The objects selected so far, while "Select objects" is asked.
    void feedSelection(std::span<const EntityId> ids);
    // REQ-017-14 to 22: the entity under a click and the ray of the click,
    // while inputKind() is Pick; the second fence point while it is Ray.
    // At any other prompt (or with an entity not in the drawing) they are
    // refused with InvalidInput and change nothing.
    void feedPick(EntityId entity, const Ray& ray);
    void feedRay(const Ray& ray);
    // REQ-017-33: a grip of the selection clicked with no command running
    // (one running is cancelled first). `selection` are the selected
    // entities, `grip` the point of the grip clicked; the grips there of
    // the editable ones become hot, and the edit of the grip runs as a
    // command (Enter and Space go through its modes, cancel() ends it).
    // Nothing happens when no such grip is there.
    void startGrip(std::span<const EntityId> selection, const Vec3& grip);
    [[nodiscard]] bool gripActive() const noexcept;
    void enter();
    void cancel();

    [[nodiscard]] Preview preview(const std::optional<Vec3>& cursor) const;
    // REQ-019b-14, 15: the edges picked so far by FILLETEDGE or CHAMFEREDGE,
    // drawn by the app as highlighted curves (the preview of the command).
    [[nodiscard]] std::span<const EdgeShape> pickedEdges() const;
    // The values the edit commands remember between runs.
    [[nodiscard]] const EditDefaults& editDefaults() const noexcept;

    // Drained by the caller after every call.
    [[nodiscard]] std::vector<Message> takeMessages();
    [[nodiscard]] std::vector<DrawingEdit> takeFinishedEdits();
    // UNDO, REDO, LAYER or DIMSTYLE: the application acts, as it owns the
    // undo history and the panels (REQ-016-24, REQ-018-26). PLAN: the
    // camera, looking at the UCS of takePlanRequest (REQ-019-10).
    [[nodiscard]] std::optional<CommandName> takeApplicationRequest();
    [[nodiscard]] std::optional<Ucs> takePlanRequest();

private:
    class SessionContext;

    void finish();
    // What the running command applied so far becomes one undo step.
    void endStep();
    void settle(bool finished);

    Drawing& m_drawing;
    std::unique_ptr<detail::DraftCommand> m_running;
    std::optional<CommandName> m_command;
    bool m_grip = false;                      // the running command is the edit of a grip
    std::optional<CommandName> m_lastCommand; // repeated by Enter (REQ-005-06)
    std::optional<Anchor> m_pointAnchor;      // of the point being fed (REQ-018-19)
    ViewOrientation m_view;                   // REQ-019-07
    std::optional<Vec3> m_lastPoint;          // last point given, for @ between commands
    DrawingEdit m_edit;                       // everything the running command changed
    std::size_t m_applies = 0;                // the applies of the running command
    EditDefaults m_defaults;                  // remembered by the edit commands

    std::vector<Message> m_messages;
    std::vector<DrawingEdit> m_finished;
    std::optional<CommandName> m_applicationRequest;
    std::optional<Ucs> m_planRequest;
    std::vector<Ucs> m_ucsHistory;              // REQ-019-04: the UCS before, the last at the back
    std::function<bool(EntityId)> m_keepEntity; // REQ-019-15
};

} // namespace fem::geom
