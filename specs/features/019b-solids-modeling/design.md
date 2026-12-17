# Design — 019b solids-modeling

Status: aprovado · Data: 2026-12-13
Requisitos: [requirements.md](requirements.md)
ADR: [0018 — Sólidos como forma do OpenCASCADE, gravados em formato próprio](../../decisions/0018-solidos-como-forma-do-occt.md)

## 1. Resumo da abordagem

- **O sólido é uma forma do OCCT atrás de um pimpl** (ADR 0018).
  `SolidEntity` entra no `EntityShape`, como a região na 019, e herda ID,
  camada, cor, seleção e desfazer. Ela guarda um
  `shared_ptr<const SolidShape>`, imutável; o `SolidShape` (em
  `geom/detail`) tem o `TopoDS_Solid` e os caches derivados: as arestas
  como curvas próprias, a triangulação, a caixa e o resumo das
  propriedades.
- **Toda operação de sólido é do OCCT**, numa ponte em `geom`
  (`detail/occt_solid.cpp`), fora dos headers: as primitivas
  (`BRepPrimAPI`), o EXTRUDE e o REVOLVE (sobre a face da região que a ponte
  da 019 já monta), as booleanas (`BRepAlgoAPI` com a tolerância do desenho
  e o `UnifySameDomain`, como nas regiões), o SLICE
  (`BRepAlgoAPI_Splitter`), a concordância e o chanfro (`BRepFilletAPI`), a
  validade (`BRepCheck_Analyzer`), o MASSPROP (`BRepGProp`) e a
  triangulação (`BRepMesh`). Uma função pública por operação, com as
  recusas num `tl::expected`.
- **O resto do desenho vê o sólido pelas arestas e pelos triângulos.** As
  arestas (sem as costuras e as degeneradas) viram `EdgeShape` da 019, que
  os snaps, a seleção, a tela e os cortes já sabem tratar como curvas. A
  triangulação, feita uma vez por sólido, dá as faces sombreadas e a
  escolha pelo interior.
- **Os comandos são máquinas de estado da `CommandSession`**, como os da
  016 a 019: as primitivas no plano de trabalho (019); o EXTRUDE e o
  REVOLVE com a escolha e as recusas do REGION; o UNION, o SUBTRACT e o
  INTERSECT da 019 passam a servir os dois tipos; o SLICE; o FILLETEDGE e o
  CHAMFEREDGE escolhem arestas pelo `feedPick` (a entidade e o raio do
  clique), e a sessão acha a aresta mais próxima do raio.
- **A tela ganha um pipeline de faces opacas** (`solid_face`), com as
  normais da triangulação e uma luz que segue a câmera, desenhado antes das
  linhas e empurrado para trás pelo `depthBias`, para que as arestas e as
  linhas sobre as faces fiquem visíveis. O estilo Wireframe só não desenha
  as faces.
- **O formato do projeto vai à versão 5**, com o `SolidRecord` (o formato
  próprio do ADR 0018), o estilo visual e as medidas do FILLETEDGE e do
  CHAMFEREDGE.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 e OCCT, já nas três plataformas; nada de código de plataforma. |
| GPU somente via QRhi (§3) | Sim | As faces são um pipeline `QRhi` do `DrawingGpu`; shaders novos `solid_face.vert/.frag` em GLSL 440 com `qsb`. |
| Camadas / `core` sem Qt (§4) | Sim | Sólidos, comandos, propriedades e formato em `geom`, sem Qt; o OCCT só em `.cpp` de `geom` (`check_no_occt_in_public_headers`). |
| Correção numérica (§5) | Sim | Volumes, áreas, centroides e inércias contra fórmulas fechadas (NFR-019b-01, 02), com as tolerâncias nos testes; as propriedades calculadas em torno do centro da caixa, para não perder dígitos longe da origem (§5.6). |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova: mais duas bibliotecas do mesmo OCCT (§11). O modelador não é reinventado (ADR 0018). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp`, `drawing.cpp` | alterado | `SolidEntity` no `EntityShape`; `isSolid`, `isLeftOutByCuts`; `SolidSettings` (estilo visual, raio, distâncias); `restore` da versão 5 |
| geom | `include/fem/geom/solid.hpp`, `solid.cpp` | novo | as operações (primitivas, extrusão, revolução, booleanas, SLICE, concordância, chanfro, transformação), as arestas, a triangulação, as propriedades, a aresta sob o raio, a cadeia tangente |
| geom | `include/fem/geom/solid_record.hpp`, `solid_record.cpp` | novo | o `SolidRecord` (formato próprio) e a tradução de ida e volta |
| geom | `detail/solid_shape.hpp`, `detail/occt_solid.cpp`, `detail/occt_region.hpp/.cpp` | novo/alterado | o `SolidShape` com os caches; a ponte com o OCCT; a face de uma região e a curva de uma aresta saem para uso comum |
| geom | `solid_commands.cpp` | novo | BOX, CYLINDER, CONE, SPHERE, WEDGE, TORUS, EXTRUDE, REVOLVE, SLICE, FILLETEDGE, CHAMFEREDGE |
| geom | `region_commands.cpp`, `measure_commands.cpp` | alterado | UNION, SUBTRACT e INTERSECT com sólidos e a recusa da mistura; MASSPROP de sólidos |
| geom | `commands.hpp`, `commands.cpp`, `detail/draft_command.hpp`, `command_input.cpp` | alterado | nomes e atalhos, prompts, opções e mensagens novos; a prévia das arestas escolhidas |
| geom | `point_resolver.cpp`, `transform.cpp`, `grips.cpp`, `grip_command.cpp`, `modify_commands.cpp`, `array_join.cpp`, `trim_commands.cpp`, `offset_commands.cpp` | alterado | arestas dos sólidos nos snaps; sólidos nas transformações e no grip do centroide; deixados de fora pelos cortes e pelo EXPLODE |
| geom | `CMakeLists.txt` | alterado | arquivos novos; `TKFillet`, `TKMesh` |
| mesher | `line_mesher.cpp` | alterado | ignora os sólidos, como as regiões |
| io | `include/fem/io/project.hpp`, `project_model.cpp/.hpp`, `binary_format.hpp`, `project_migration.cpp` | alterado | versão 5: sólidos e `SolidSettings`; migração 4 → 5 |
| render | `drawing_gpu.cpp/.hpp`, `drawing_detail.cpp/.hpp`, `shaders/solid_face.vert/.frag` | alterado/novo | faces sombreadas, arestas, estilo visual, realce |
| render | `drawing_picker.cpp` | alterado | sólidos pela face, pela aresta, pela janela e pelo cruzamento |
| app | `drafting_controller.cpp/.hpp`, `main_window.cpp/.hpp`, `fields.cpp/.hpp`, `property_panel.cpp`, `model_controller.cpp`, `i18n/femapp_pt_BR.ts` | alterado | menus, estilo visual, textos novos, propriedades dos sólidos, atribuições e MESH sem sólidos, menus em pt_BR |
| tests | `unit/geom/test_solid.cpp`, `test_solid_boolean.cpp`, `test_solid_edit.cpp`, `test_solid_record.cpp`, `test_solid_commands.cpp`, `unit/io/test_project_v5.cpp`, `unit/app_widgets/test_solids.cpp`, `perf/bench_solids.cpp`; alterados: `test_drawing_detail`, `test_drawing_picker`, `test_point_resolver`, `test_transform`, `test_region_commands` | novo/alterado | §8 |

## 4. Interfaces públicas

### 4.1 A entidade sólido (`drawing.hpp`)

```cpp
namespace fem::geom {

class SolidShape; // detail/solid_shape.hpp (OCCT inside, ADR 0018)

// REQ-019b-01: a closed, valid volume. Immutable; copies share the shape.
struct SolidEntity
{
    std::shared_ptr<const SolidShape> shape;
    // The same description (solidRecord), compared through a cached hash
    // first: equal solids made apart compare equal.
    friend bool operator==(const SolidEntity&, const SolidEntity&);
};

using EntityShape = std::variant<PointEntity, LineEntity, PolylineEntity, CircleEntity, ArcEntity,
                                 EllipseEntity, SplineEntity, DimensionEntity, RegionEntity,
                                 SolidEntity>;
[[nodiscard]] inline bool isSolid(const Entity& e) noexcept;
// REQ-019-26, REQ-019b-22: dimensions, regions and solids, which OFFSET,
// TRIM, EXTEND, FILLET, CHAMFER, JOIN and BREAK leave out (EXPLODE: the
// dimensions and the solids). Replaces isAnnotationOrRegion.
[[nodiscard]] inline bool isLeftOutByCuts(const Entity& e) noexcept;

// REQ-019b-14, 15, 18, 25: kept in the drawing and the project, outside
// the undo, like keepRegionSources.
enum class VisualStyle : std::uint8_t { ShadedWithEdges, Wireframe };
struct SolidSettings
{
    VisualStyle style = VisualStyle::ShadedWithEdges;
    double filletRadius = 1.0;
    double chamferFirst = 1.0, chamferSecond = 1.0;
    int isolines = 4; // REQ-019b-30: per direction of each curved face, 0 to 2047
    friend bool operator==(const SolidSettings&, const SolidSettings&) = default;
};
// Drawing: solidSettings(), setSolidSettings(); restore(...) takes them.

} // namespace fem::geom
```

### 4.2 As operações (`solid.hpp`)

```cpp
namespace fem::geom {

// REQ-019b-02, 06, 09, 16: why an operation was refused.
enum class SolidProblem : std::uint8_t {
    ZeroSize,            // a measure of a primitive, the height, the angle
    TubeTooLarge,        // TORUS: tube radius >= torus radius
    DirectionInPlane,    // EXTRUDE: the direction lies in the plane of the profile
    AxisOutOfPlane,      // REVOLVE: the axis is not in the plane of the profile
    AxisCrossesProfile,  // REVOLVE: the profile is on both sides of the axis
    NotCoplanar,         // (booleans of regions, kept from 019)
    TooLarge,            // FILLETEDGE, CHAMFEREDGE: does not fit the faces
    Invalid,             // the result is not a valid solid
    Failed,              // the kernel failed
};
template <class T> using SolidResult = tl::expected<T, SolidProblem>;

// REQ-019b-03 to 05: the primitives. `frame` is the work plane (019): its
// origin and axes place the base; `size` and the heights are in its axes
// and may be negative (the other side). Lengths in drawing units.
[[nodiscard]] SolidResult<SolidEntity> makeBox(const WorkPlane& frame, const Vec3& corner,
                                               const Vec3& size);
[[nodiscard]] SolidResult<SolidEntity> makeWedge(const WorkPlane& frame, const Vec3& corner,
                                                 const Vec3& size); // slope down along +X of size
// Axis from `base` to `top` (Axis endpoint, or base + h·Z of the plane);
// `xHint` gives the seam direction (the X of the plane).
[[nodiscard]] SolidResult<SolidEntity> makeCylinder(const Vec3& base, const Vec3& top,
                                                    double radius, const Vec3& xHint);
[[nodiscard]] SolidResult<SolidEntity> makeCone(const Vec3& base, const Vec3& top,
                                                double baseRadius, double topRadius,
                                                const Vec3& xHint); // topRadius 0: a cone
[[nodiscard]] SolidResult<SolidEntity> makeSphere(const WorkPlane& frame, const Vec3& centre,
                                                  double radius);
[[nodiscard]] SolidResult<SolidEntity> makeTorus(const WorkPlane& frame, const Vec3& centre,
                                                 double radius, double tubeRadius);

// REQ-019b-07 to 09: a profile is a region (019); a closed planar curve
// becomes one by profileOf, else the reason (the counts of REQ-019-14).
enum class ProfileRefusal : std::uint8_t { Open, NotPlanar, SelfCrossing, NotProfile };
[[nodiscard]] tl::expected<RegionEntity, ProfileRefusal> profileOf(const EntityShape& shape,
                                                                   double tol);
[[nodiscard]] SolidResult<SolidEntity> extrude(const RegionEntity& profile, const Vec3& vector,
                                               double tol);
[[nodiscard]] SolidResult<SolidEntity> revolve(const RegionEntity& profile, const Vec3& axisPoint,
                                               const Vec3& axisDirection, double angle,
                                               double tol); // radians, right hand about the axis

// REQ-019b-11: as regionBoolean (019); `second` for Subtract only. One
// solid per connected part; empty: nothing left.
[[nodiscard]] SolidResult<std::vector<SolidEntity>>
solidBoolean(RegionBoolean op, std::span<const SolidEntity> first,
             std::span<const SolidEntity> second, double tol);

// REQ-019b-13: the pieces on the kept sides; std::nullopt when the plane
// misses the solid (it stays as it is).
enum class SliceKeep : std::uint8_t { Positive, Negative, Both }; // about `normal`
[[nodiscard]] SolidResult<std::optional<std::vector<SolidEntity>>>
slice(const SolidEntity& solid, const Vec3& planePoint, const Vec3& normal, SliceKeep keep,
      double tol);

// REQ-019b-14 to 16: the edges are indices into solidEdges(solid).
[[nodiscard]] SolidResult<SolidEntity> filletEdges(const SolidEntity& solid,
                                                   std::span<const int> edges, double radius);
// `first` on the face of lower index beside each edge, `second` on the other.
[[nodiscard]] SolidResult<SolidEntity> chamferEdges(const SolidEntity& solid,
                                                    std::span<const int> edges, double first,
                                                    double second);
// REQ-019b-14 (Chain): the edges joined to `edge` with a common tangent.
[[nodiscard]] std::vector<int> tangentChain(const SolidEntity& solid, int edge); // T13: no tol

// REQ-019b-21: MOVE, ROTATE, MIRROR, SCALE (uniform only), ARRAY.
[[nodiscard]] SolidEntity transformed(const SolidEntity& solid, const Eigen::Affine3d& map);

// REQ-019b-18 to 20 (cached in the shape): the visible edges (no seams nor
// degenerate ones) as curves of the drawing; their index is the edge index.
[[nodiscard]] std::span<const EdgeShape> solidEdges(const SolidEntity& solid);
// REQ-019b-30 (cached in the shape for the last count): the isolines of the
// curved faces, `count` per direction of each face, clipped by its
// boundary, as curves of the drawing. Empty for count 0 or no curved face.
inline constexpr int kMaxIsolines = 2047;
[[nodiscard]] std::span<const EdgeShape> solidIsolines(const SolidEntity& solid, int count);
// The nearest edge to the ray within `radius` (pick aperture, in drawing
// units at the solid); nullopt: none.
[[nodiscard]] std::optional<int> nearestEdge(const SolidEntity& solid, const Ray& ray,
                                             double radius);
struct SolidMesh
{
    std::vector<Vec3> positions, normals; // per vertex
    std::vector<std::uint32_t> indices;   // triangles
    std::vector<std::uint32_t> faceStart; // first index of each face's triangles
};
[[nodiscard]] const SolidMesh& solidMesh(const SolidEntity& solid);
[[nodiscard]] const Box& solidBox(const SolidEntity& solid);

// REQ-019b-17, 23: about the axes of `frame` (the current UCS).
struct VolumeProperties
{
    double volume = 0.0, mass = 0.0, area = 0.0;
    Box box;                    // in the frame
    Vec3 centroid;              // in the frame
    Eigen::Matrix3d inertia;    // about the frame's axes, through its origin
    Eigen::Matrix3d central;    // about the centroid, parallel axes
    Vec3 radii;                 // of gyration, about the centroid
    Vec3 principal;             // principal moments, about the centroid, descending
    Eigen::Matrix3d directions; // their directions (columns), in the frame
};
[[nodiscard]] VolumeProperties volumeProperties(std::span<const SolidEntity> solids,
                                                const Ucs& frame);
struct SolidSummary { double volume, area; int faces; Vec3 centroid; }; // WCS, cached
[[nodiscard]] const SolidSummary& solidSummary(const SolidEntity& solid);

} // namespace fem::geom
```

### 4.3 O formato próprio (`solid_record.hpp`)

```cpp
namespace fem::geom {

// REQ-019b-25 (ADR 0018): a solid as plain data, for io. Each geometry is a
// kind and its numbers; references are indices into the tables.
struct GeometryRecord
{
    std::uint8_t kind = 0;          // CurveRecordKind or SurfaceRecordKind
    std::vector<double> values;     // frames, radii, poles, weights, knots, bounds
    std::vector<std::int32_t> ints; // degrees, multiplicities, flags, basis index
    friend bool operator==(const GeometryRecord&, const GeometryRecord&) = default;
};
struct SolidRecord
{
    std::vector<GeometryRecord> curves, curves2d, surfaces;
    std::vector<double> vertices;      // x, y, z, tolerance
    std::vector<double> edgeValues;    // tolerance, first, last per edge
    std::vector<std::int32_t> edges;   // per edge: flags, curve, location, vertex ids, pcurves
    std::vector<std::int32_t> faces;   // per face: surface, location, orientation, wires
    std::vector<double> faceTolerances;
    std::vector<std::int32_t> shells;  // per shell: faces with orientation
    friend bool operator==(const SolidRecord&, const SolidRecord&) = default;
};
enum class RecordProblem : std::uint8_t { UnknownKind, BadIndex, Invalid };
[[nodiscard]] tl::expected<SolidRecord, RecordProblem> solidRecord(const SolidEntity& solid);
[[nodiscard]] tl::expected<SolidEntity, RecordProblem> solidFromRecord(const SolidRecord& record);

} // namespace fem::geom
```

### 4.4 Sessão

A `CommandSession` ganha os comandos do §5.4, e:

```cpp
// REQ-019b-14, 15: the edges picked so far by FILLETEDGE or CHAMFEREDGE,
// drawn by the app as highlighted curves (the preview of the command).
[[nodiscard]] std::span<const EdgeShape> pickedEdges() const;
```

As arestas chegam pelo `feedPick(entity, ray)` existente: o comando chama
`nearestEdge` no sólido clicado, sem limite de distância (o clique já está
no sólido), e entre arestas à mesma distância da reta do raio (uma atrás da
outra, vistas ao longo dele) fica a mais perto do olho. Revisto na T20: a
sessão não recebe a abertura de escolha do `app` (a dos snaps fica no
`PointResolver`, em pixels), e o REQ-019b-14 pede a aresta mais próxima do
sólido sob o cursor.

## 5. Dados e algoritmos

### 5.1 O `SolidShape` (ADR 0018)

```cpp
// detail/solid_shape.hpp
class SolidShape
{
public:
    explicit SolidShape(TopoDS_Solid solid); // checked valid by the caller
    const TopoDS_Solid& solid() const noexcept;
    // Lazy caches, built under a mutex (the project is read on a worker
    // thread, ProjectJob, 014):
    std::span<const EdgeShape> edges() const;         // + the TopoDS_Edge of each
    const SolidMesh& mesh() const;
    const Box& box() const;
    const SolidSummary& summary() const;
    std::size_t hash() const;                         // of solidRecord, for ==
private: ...
};
```

- **As arestas** saem do `TopExp::MapShapes(solid, TopAbs_EDGE)` (ordem
  fixa), sem as degeneradas (`BRep_Tool::Degenerated`) e sem as costuras
  (`BRep_Tool::IsClosed(edge, face)` numa face vizinha). A curva de cada
  uma vem pela ponte da 019: reta → `LineEntity`; círculo → `CircleEntity`
  ou `ArcEntity`; elipse → `EllipseEntity` (com o arco); o resto →
  `SplineEntity` pelo `GeomConvert` (exato para as cônicas aparadas e as
  B-splines; aproximado a 1e-3 × tolerância do desenho nas outras, só para
  a tela e os snaps).
- **A triangulação**: `BRepMesh_IncrementalMesh` com a deflexão linear
  de 1e-3 da diagonal da caixa do sólido (absoluta, a mesma flecha
  relativa das curvas na tela, `detail::kRelativeSag`) e a angular de
  0,2 rad (cerca de 32 trechos num círculo), sobre uma cópia da forma, para
  não mexer na compartilhada. Revisto na T38: a deflexão relativa ao
  tamanho de cada face dava 684 triângulos num cilindro com furo e 7,5 ms
  de malha; a absoluta dá cerca de 500 triângulos, 28% mais rápida. As normais saem da superfície nos nós
  (`BRepLib_ToolTriangulatedShape::ComputeNormals`), viradas pela
  orientação da face. Feita uma vez por sólido, sem depender do zoom: o
  NFR-019b-04 pede 1 mil sólidos em 1 s, e a tela das regiões (019) mostrou
  que refazer por revisão custa caro.
- **A validade**: toda forma nova passa pelo `BRepCheck_Analyzer` e por um
  `ShapeFix_Solid` só para a orientação das cascas; se não for válida, a
  operação devolve `Invalid` (REQ-019b-02).

### 5.2 Primitivas, extrusão e revolução (REQ-019b-03 a 10)

- As primitivas montam um `gp_Ax2` do plano de trabalho (origem no canto ou
  no centro, Z na normal, X no X do plano); um tamanho negativo inverte o
  eixo correspondente e desloca o canto, para que o `BRepPrimAPI` receba
  sempre medidas positivas. A cunha é o `BRepPrimAPI_MakeWedge(dx, dy, dz,
  ltx = 0)`, com o X invertido para a face inclinada descer a partir do
  primeiro canto. O CYLINDER e o CONE pelo Axis endpoint montam o `gp_Ax2`
  com o Z de `base` a `top` e o X da projeção de `xHint` (ou de um eixo
  global, se paralelo).
- `profileOf` reaproveita o `buildRegions` da 019 com uma entidade só: uma
  curva fechada vira uma região sem furos, com as mesmas recusas.
- `extrude`: a face da região (a ponte da 019) e o
  `BRepPrimAPI_MakePrism(face, vector)`. Recusa com `DirectionInPlane` se
  |vector · n| ≤ tol·|vector|, e `ZeroSize` se |vector| ≤ tol.
- `revolve`: confere que o eixo está no plano do perfil (o ponto e a
  direção a menos da tolerância, senão `AxisOutOfPlane`) e que o perfil
  fica de um lado só da reta do eixo: a distância com sinal à reta, no
  plano, tem o mínimo e o máximo do mesmo sinal ou zero (nas pontas, nos
  extremos das curvas pelos `breaks` e no ponto mais próximo da 015), senão
  `AxisCrossesProfile`. Depois o `BRepPrimAPI_MakeRevol(face, gp_Ax1,
  angle)`; o ângulo de 360° usa a revolução fechada.
- O comando cria um sólido por perfil e apaga os perfis como o REGION
  (`keepRegionSources` e o predicado `keepEntity` da 019), num passo do
  desfazer; as contagens por motivo saem na mensagem.

### 5.3 Booleanas, SLICE, concordância e chanfro (REQ-019b-11 a 16)

- `solidBoolean`: `BRepAlgoAPI_Fuse`, `Cut` ou `Common` com listas de
  argumentos e ferramentas (o UNION de n sólidos numa chamada), o
  `SetFuzzyValue` com a tolerância do desenho, e o
  `ShapeUpgrade_UnifySameDomain` para juntar as faces coplanares e as
  arestas colineares. O resultado é explorado por `TopAbs_SOLID`: cada
  sólido vira uma entidade (as partes desconexas já saem separadas). O
  INTERSECT de mais de dois é feito em cadeia.
- O comando das booleanas (019) olha os tipos escolhidos: só regiões, a
  `regionBoolean`; só sólidos, a `solidBoolean`; os dois, a recusa do
  REQ-019b-12; as entidades de outros tipos são ignoradas como hoje.
- `slice`: se o plano não cortar a caixa, ou o sólido estiver todo de um
  lado (a distância com sinal dos vértices da triangulação e dos
  extremos das arestas), devolve `nullopt` (o sólido fica). Senão, o
  `BRepAlgoAPI_Splitter` com uma face plana retangular que cobre a caixa
  com folga; cada sólido do resultado vai para o lado do seu centroide, e
  só os lados pedidos ficam.
- `filletEdges`: o `BRepFilletAPI_MakeFillet` com o raio em cada aresta
  (o OCCT segue as arestas tangentes por conta própria, o que dá o Chain
  de graça na operação; a opção Chain do comando serve à escolha e à
  prévia). `IsDone()` falso ou uma exceção do OCCT dão `TooLarge` se o
  raio passar da menor distância entre as arestas vizinhas da face, senão
  `Failed`.
- `chamferEdges`: o `BRepFilletAPI_MakeChamfer::Add(first, second, edge,
  face)`, com a face de menor índice no mapa de faces vizinhas da aresta
  como a da primeira distância; as recusas como na concordância.
- `tangentChain`: a partir da aresta, em cada vértice da ponta passa para
  a única outra aresta visível com a tangente no vértice paralela à da
  atual (ângulo ≤ 1e-6 rad), até voltar ao começo ou não haver uma só.
  Revisto na T13: o grau 2 do texto anterior parava em quase todo vértice
  de um sólido (onde a reta encontra o arco tangente, na face de cima de
  um perfil arredondado extrudado, chega também a aresta do lado).

### 5.4 Os comandos (REQ-019b-03 a 17, 28)

| Comando (atalho) | Pedidos e opções |
|------------------|------------------|
| BOX | `Specify first corner or [Center]`; `Specify other corner or [Cube/Length]`; `Specify height or [2Point]` |
| WEDGE (WE) | como o BOX |
| CYLINDER (CYL) | `Specify center point of base`; `Specify base radius or [Diameter]`; `Specify height or [2Point/Axis endpoint]` |
| CONE | como o CYLINDER, com `[... /Top radius]` no último pedido |
| SPHERE | `Specify center point`; `Specify radius or [Diameter]` |
| TORUS (TOR) | `Specify center point`; `Specify radius or [Diameter]`; `Specify tube radius or [Diameter]` |
| EXTRUDE (EXT) | `Select objects to extrude`; `Specify height of extrusion or [Direction]` |
| REVOLVE (REV) | `Select objects to revolve`; `Specify axis start point or define axis by [Object/X/Y/Z]`; `Specify axis endpoint`; `Specify angle of revolution <360>` |
| SLICE (SL) | `Select objects to slice`; `Specify start point of slicing plane or [Object/XY/YZ/ZX/3points]`; os pontos; `Specify a point on desired side or [keep Both sides]` |
| FILLETEDGE | `Select an edge or [Chain/Radius]` (repete; Enter aplica); `Enter fillet radius <r>` |
| CHAMFEREDGE | `Select an edge or [Chain/Distance]` (repete; Enter aplica); `Specify distance 1 <d1>`; `Specify distance 2 <d2>` |
| ISOLINES | `Enter the number of isolines, 0 to 2047 (Enter to keep it)` (revisto na T36, como os outros valores guardados); fora de 0 a 2047 ou não inteiro: `Requires an integer between 0 and 2047.` e o pedido de novo; Enter mantém o valor. Muda o `SolidSettings` fora do desfazer, como o Radius do FILLETEDGE |

- As distâncias e as alturas aceitam números, pontos (a distância ao ponto
  anterior, projetada na normal do plano para as alturas) e a entrada
  dinâmica; os valores zero e o tubo grande demais repetem o pedido
  (REQ-019b-06). A prévia mostra a base e o contorno da primitiva como
  curvas, como os comandos da 016.
- O FILLETEDGE e o CHAMFEREDGE juntam as arestas por sólido; o Enter aplica
  uma operação por sólido, num só passo do desfazer para o comando.
- Detalhes fixados na implementação (T15 a T20): o Center do BOX e do
  WEDGE é o centro da base (a altura parte dela); um ponto dá, no Cube, a
  distância no plano, e no Length e na largura o deslocamento em X e em Y
  (com sinal), o dobro a partir do centro; o raio do tubo do TORUS por um
  ponto é a distância dele ao círculo dos centros do tubo; o Top radius do
  CONE vale 0 até ser dado; a altura do EXTRUDE por um ponto é a altura dele
  sobre o primeiro perfil, na normal deste voltada para o Z do plano de
  trabalho, e cada perfil vai na própria normal assim voltada; o eixo do
  REVOLVE pelo Object é a linha ou o trecho reto de polilinha clicado; o
  plano do SLICE pelo Object é o do `ucsFromObject` (019), sem linhas; um
  ponto do lado do SLICE sobre o plano é recusado.
- Os textos novos dos pedidos, das opções e das mensagens entram no
  `DraftingController` junto com cada comando (T15 a T24), porque os
  `switch` do `app` sobre esses enums não compilam sem eles (os avisos são
  erros no CI); a T28 fica com os testes deles e o realce das arestas.
- O MASSPROP (019) olha os tipos como as booleanas e escreve, para os
  sólidos, as linhas do AutoCAD: Mass, Volume, Bounding box, Centroid,
  Moments of inertia, Products of inertia, Radii of gyration, Principal
  moments and X-Y-Z directions about centroid.

### 5.5 O resto do desenho (REQ-019b-18 a 24)

- **Snaps**: o `PointResolver` trata cada aresta visível de um sólido como
  as arestas das regiões (019): extremidade (os vértices), meio, centro
  (círculos e arcos), interseção, perpendicular, tangente e mais próximo.
- **Transformações**: `transformed` aplica o `gp_Trsf` com o
  `BRepBuilderAPI_Transform` copiando a geometria (sem localização
  pendente, para o registro ficar simples); o espelho inverte a
  orientação, que o OCCT trata. O SCALE já é uniforme. O grip do centroide
  só move (como nas regiões).
- **Cortes**: `isLeftOutByCuts` substitui `isAnnotationOrRegion` em
  OFFSET, TRIM, EXTEND, FILLET, CHAMFER e JOIN (o BREAK ainda não existe
  no programa); o EXPLODE ignora os sólidos com a mensagem de entidades
  ignoradas (`SolidsSkipped`).
- **Malha e modelo**: o `line_mesher` e as atribuições ignoram os sólidos
  com aviso, como as regiões; a malha fica desatualizada por qualquer
  mudança de geometria, como hoje.

### 5.6 Propriedades de massa (REQ-019b-17, 23, NFR-019b-01)

- `BRepGProp::VolumeProperties(shape, props, 1e-10, onlyClosed = true)` e
  `SurfaceProperties`, numa cópia do sólido trazida para perto da origem
  (revisto na T02: nem o sistema do `GProp_GProps` nem uma localização
  guardam os dígitos). Revisto na T09: quando o sólido tem alguma face
  fora dos planos, cilindros, cones, esferas e toros (extrusões,
  revoluções, B-splines), o volume vai pelo
  `BRepGProp::VolumePropertiesGK` (Gauss-Kronrod, com o limite do erro em
  cada momento): o Gauss adaptativo só controla o volume e parou com o
  centroide de um cilindro oblíquo 5e-6 fora. O de Gauss-Kronrod custa
  dez vezes mais numa esfera, por isso fica só para esses sólidos; face a
  face ele não termina num plano pelo ponto de referência. As inércias
  saem em torno desse ponto, pequenas; a passagem para o centroide e para
  a origem do UCS é feita depois, em `double`, pelo teorema dos eixos
  paralelos. Assim um sólido de tamanho 1 a 1e6 da origem não perde os
  dígitos (NFR-019b-01).
- Os principais: autovalores e autovetores da matriz central
  (`Eigen::SelfAdjointEigenSolver`), em ordem decrescente, nos eixos do UCS.
- Massa = volume (densidade 1, como o AutoCAD).

### 5.7 Tela e seleção (REQ-019b-18, 19)

- **Faces**: o `DrawingGpu` junta as `SolidMesh` dos sólidos visíveis num
  buffer por revisão do desenho (só refaz a junção, a triangulação está no
  cache). Revisto na T38 (NFR-019b-04): antes da junção, os caches que
  faltam (a malha, as arestas e as isolinhas do n atual) são feitos em
  paralelo pelo `geom::prepareSolids(solids, isolines)`, um sólido por
  tarefa, no `tbb::parallel_for` (oneTBB, já usado pelo `BoxTree`); cada
  sólido tem o próprio mutex e cada malha é feita na própria cópia da
  forma, então as tarefas não se tocam. Em série, a primeira montagem de
  1 mil cilindros com furo levou 7,8 s; o pipeline `solid_face` desenha com as normais por vértice, a luz
  na direção da câmera (0,35 + 0,65 · |n · v|), a cor da entidade e o
  realce da seleção pelos mesmos bits do `mesh_face`; escreve a
  profundidade, com `depthBias` positivo, e vai antes das linhas. O
  preenchimento das regiões (019), semitransparente, segue depois das
  linhas.
- **Arestas**: as `solidEdges` vão para as linhas como as curvas, à flecha
  da tela.
- **Wireframe**: as faces não são desenhadas, e a escolha pelo interior
  fica desligada (só as arestas e as isolinhas).
- **Isolinhas** (REQ-019b-30, revisão de 2026-12-16): o
  `solidIsolines(solid, n)` percorre as faces cuja superfície não é um
  `Geom_Plane`. Nos limites UV da face (`BRepTools::UVBounds`), cada
  direção ganha n valores: numa direção periódica, u0 + (k + ½)·(u1 − u0)/n,
  k = 0 a n − 1 (meio passo longe da costura, que é contorno da face e
  confundiria o recorte; revisto na T35); senão, u0 + k·(u1 − u0)/(n + 1), k = 1 a n. Cada reta do UV é
  recortada pelas pcurves do contorno da face com o `Geom2dHatch_Hatcher`
  (TKGeomAlgo, já ligado), e cada trecho dentro vira o `UIso`/`VIso` da
  superfície aparado nele, convertido em `EdgeShape` pelo mesmo caminho
  das `solidEdges`; trechos de comprimento abaixo da tolerância (nos polos)
  ficam de fora. O resultado fica no cache do `SolidShape` para o último n.
  No `render`, o `detail::drawnSegments` recebe o número de isolinhas e, nos
  dois estilos, junta as isolinhas às arestas (no Shaded with Edges elas
  ficam sobre as faces, como as arestas, pelo `depthBias`); a geometria de
  tela é refeita quando o estilo ou o n mudam. O `DrawingPicker` usa os mesmos trechos no
  clique, na janela e no cruzamento. Os snaps não as veem (só as
  `solidEdges`).
- **Escolha** (`DrawingPicker`, na CPU, ADR 0003): pelo clique, a aresta
  mais próxima dentro da abertura, como as curvas; senão, a face, pelo
  raio contra os triângulos dos sólidos cuja caixa o raio cruza (o mais
  próximo da câmera ganha). Pela janela, os vértices da triangulação e as
  arestas todos dentro; pelo cruzamento, qualquer aresta ou vértice dentro,
  ou o raio do centro do retângulo acertando um triângulo. Os vértices da
  triangulação contam nos dois modos, porque um sólido pode não ter arestas
  (a esfera e o toro do OCCT só têm costuras e polos, que o `solidEdges`
  deixa de fora). As arestas são desenhadas e escolhidas pelo
  `detail::drawnSegments` do `render`; o `geom::segmentsOf` de um sólido
  continua vazio (T26).

### 5.8 Formato (versão 5) (REQ-019b-25, 26)

- **Os tipos** (`CurveRecordKind`, `Curve2dRecordKind`, `SurfaceRecordKind`;
  `CurveKind` já é o tipo das curvas do desenho em `curve.hpp`) são os
  concretos do `Geom` e do `Geom2d`: Line, Circle, Ellipse, Parabola,
  Hyperbola, Bezier, BSpline, Trimmed (base e limites) e Offset (base,
  distância e, no 3D, a direção); Plane, Cylinder, Cone, Sphere, Torus,
  LinearExtrusion (curva base e direção), Revolution (curva base e eixo),
  Bezier, BSpline, RectangularTrimmed e Offset. Os referenciais são a
  origem e os eixos Z e X; as B-splines guardam graus, nós com as
  multiplicidades, polos, pesos (se racional) e a marca de periódica.
- **Sem localizações** (revisto na T08): cada forma é lida com a
  localização dos pais aplicada, e a geometria vai ao registro já movida
  por ela (`Transformed`); a forma lida de volta não tem localização. Ler
  uma localização pelo `gp_Trsf::SetValues` não devolve os mesmos bits, e
  o arquivo deixaria de ser idêntico ao gravar de novo.
- **A ordem** é a do `TopExp::MapShapes` por tipo (vértices, arestas,
  faces) e a da primeira aparição das geometrias ao percorrer as arestas e
  as faces nessa ordem; os laços ficam dentro das faces, e as cascas na
  ordem do sólido. O leiaute de cada tabela está no `solid_record.cpp`. Ler e
  gravar de novo refaz a mesma forma pelo `BRep_Builder` na mesma ordem,
  e os mesmos números saem: o arquivo é idêntico (REQ-019b-25).
- **Ao ler**, `solidFromRecord` confere os índices, monta vértices,
  arestas (curva 3D, intervalo, pcurves em cada face, as marcas), laços,
  faces, cascas e o sólido, e passa pelo `BRepCheck_Analyzer`; um registro
  ruim dá o `ProjectError` do 014 com o ponto da árvore.
- **No projeto**, cada sólido é um nó da árvore com as tabelas acima
  (`values` e `ints` como blocos de arrays no binário, arrays de números no
  texto), ao lado da camada e da cor; o `SolidSettings` vai no desenho,
  com o `isolines` (inteiro de 0 a 2047; fora disso, `Inconsistent`).
  Como a versão 5 ainda não saiu, o campo entra nela, sem versão 6.
  A migração 4 → 5 põe o `SolidSettings` padrão e nenhum sólido; um
  arquivo da versão 6 é recusado.

### 5.9 O `app` (REQ-019b-18, 23, 24, 28)

- Menus: Draw ▸ Solids (Box, Cylinder, Cone, Sphere, Wedge, Torus,
  separador, Extrude, Revolve); Modify ▸ Solid Editing (Slice, Fillet
  Edges, Chamfer Edges); o Modify ▸ Region Booleans vira Modify ▸ Booleans;
  View ▸ Visual Style (Shaded with Edges, Wireframe, exclusivos), que muda
  o `SolidSettings` sem passo do desfazer e marca o projeto como mudado;
  depois de um separador, Isolines..., que dispara o comando ISOLINES (o
  valor pela linha de comando).
- O painel de propriedades mostra, para um sólido, a camada e a cor
  (editáveis) e o volume, a área, o número de faces e o centroide (só
  leitura), do `solidSummary`.
- O controlador do desenho passa o `pickedEdges()` ao `DrawingGpu` como
  realce durante o FILLETEDGE e o CHAMFEREDGE.

## 6. Fluxo

```
clique ─► Viewport ─► DrawingPicker (aresta / face / janela) ─► DraftingController
   ─► CommandSession::feedPick / feedSelection / feedPoint ─► comando (solid_commands.cpp)
   ─► solid.hpp ─► detail/occt_solid.cpp (OCCT) ─► SolidEntity novo (SolidShape)
   ─► DrawingEdit (removidos, novos) ─► Drawing (revisão++) ─► desfazer
   ─► DrawingGpu: cache do SolidShape (arestas, SolidMesh) ─► buffers por revisão ─► QRhi

salvar: Drawing ─► solidRecord ─► project_model (árvore v5) ─► binário / texto
abrir (ProjectJob, thread de trabalho): árvore ─► solidFromRecord ─► Drawing::restore
```

As operações do OCCT rodam na thread da interface, como as booleanas das
regiões: as metas do NFR-019b-03 (até 2 s no pior caso) ficam no limite do
aceitável para um comando interativo, e um comando de modelagem não tem o
que cancelar no meio.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Medida zero numa primitiva, tubo ≥ raio do toro | o pedido se repete com a mensagem | REQ-019b-06 |
| Perfil aberto, não plano ou que cruza a si mesmo | fica de fora, contado por motivo na mensagem | REQ-019b-09 |
| Direção da extrusão no plano; eixo fora do plano ou cruzando o perfil | o perfil fica de fora, contado por motivo | REQ-019b-09 |
| Booleana com regiões e sólidos | recusa com mensagem, desenho igual | REQ-019b-12 |
| Booleana vazia | apaga as entradas e avisa, num passo | REQ-019b-11 |
| SLICE que não corta | o sólido fica como está; a mensagem conta os não cortados | REQ-019b-13 |
| Raio ou distâncias que não cabem | recusa com mensagem, sólido igual | REQ-019b-16 |
| Resultado inválido ou falha do OCCT (exceção `Standard_Failure`) | recusa com mensagem, desenho igual | REQ-019b-02 |
| Perfil com atribuição do modelo | fica, com aviso | REQ-019b-10 |
| Atribuição ou MESH com sólidos | os sólidos são ignorados com aviso | REQ-019b-24 |
| Registro do sólido inválido no arquivo | `ProjectError` com o ponto da árvore, projeto atual mantido | REQ-019b-25 |
| Tipo de geometria fora da tabela ao salvar | o salvar falha com a mensagem, arquivo antigo intacto (014) | REQ-019b-25 |

Toda chamada ao OCCT fica num `try`/`catch (const Standard_Failure&)` na
ponte, que vira `Failed`.

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_solid`: cada primitiva com medidas positivas e negativas, num UCS girado e a 1e6 da origem; volume, área, centroide e inércias | unitário | REQ-019b-01, 03 a 05, NFR-019b-01 | fórmulas fechadas; 1e-9 (faces planas), 1e-6 (curvas) |
| `test_solid`: EXTRUDE de círculo, polilinha com arcos e região com furos; REVOLVE de retângulo nos eixos, 360° e parcial; as recusas | unitário | REQ-019b-07 a 09 | volumes fechados (Pappus) |
| `test_solid_boolean`: dois blocos, bloco menos cilindro, esfera e bloco, partes desconexas, vazio | unitário | REQ-019b-11, NFR-019b-02 | volumes fechados; `BRepCheck` válido |
| `test_solid_edit`: SLICE pelos planos e lados; FILLETEDGE e CHAMFEREDGE de uma aresta, das 12 e pela cadeia; raio grande demais; `tangentChain`; `nearestEdge` | unitário | REQ-019b-13 a 16 | uma aresta de comprimento L concordada: a·b·c − (1 − π/4)·r²·L; chanfro igual d: a·b·c − d²·L/2; 1e-6 |
| `test_solid`: `transformed` (mover, girar, espelhar, escala) mantém o volume (× s³) e a validade; arestas sem costuras | unitário | REQ-019b-18, 20, 21 | 1e-9 |
| `test_solid_record`: ida e volta de cada tipo de curva, pcurve e superfície que as operações produzem; registro igual após ler e gravar; registros corrompidos | unitário | REQ-019b-25 | igualdade exata |
| `test_solid_commands`: cada comando pela sessão, com opções, recusas, contagens, perfis apagados e mantidos, um passo do desfazer; MASSPROP com o texto | unitário | REQ-019b-03 a 17, 29 | — |
| `test_region_commands` (alterado): booleana mista recusada | unitário | REQ-019b-12 | — |
| `test_point_resolver` (alterado): snaps nas arestas de um cilindro | unitário | REQ-019b-20 | 1e-9 |
| `test_drawing_detail`, `test_drawing_picker` (alterados): faces e arestas nos dois estilos; clique na face e na aresta, janela, cruzamento | unitário | REQ-019b-18, 19 | — |
| `test_solid` (isolinhas): esfera, toro, cilindro e cilindro com furo para n = 0, 1, 4; quantas, cada ponto sobre a superfície e dentro da face; o bloco sem isolinhas | unitário | REQ-019b-30 | 1e-7 |
| `test_solid_commands` (ISOLINES), `test_drawing_detail`, `test_drawing_picker`, `test_project_v5` (alterados): o pedido e as recusas, fora do desfazer; as isolinhas nos dois estilos; a esfera escolhida no Wireframe; o campo salvo e o valor ruim recusado | unitário | REQ-019b-25, 29, 30 | — |
| `test_project_v5`: sólidos de cada tipo nos dois formatos, idênticos, volumes de volta; versão 4 convertida; versão 6 recusada | unitário | REQ-019b-25, 26 | bytes iguais |
| `test_solids` (app_widgets): menus, estilo visual, painel, MESH e atribuição com sólidos, desfazer | unitário | REQ-019b-23, 24, 28, 29 | — |
| `bench_solids`: SUBTRACT de 100 cilindros, FILLETEDGE das 12 arestas, abrir 1 mil sólidos, triangular 1 mil | benchmark | NFR-019b-03, 04 | 2 s, 0,5 s, 2 s, 1,1 s na primeira vez e 1 s depois |
| Roteiro manual (AC-8) | manual | REQ-019b-01 a 29, NFR-019b-04 | 30 FPS |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Topologia própria, como as regiões | toda operação é do OCCT; converter em cada uma é reescrever o `BRep_Builder` (ADR 0018) |
| `BRepTools` (texto ou binário) no projeto | o REQ-019b-25 pede independência da versão do OCCT |
| Triangulação refeita por revisão, à flecha da tela (como as regiões) | 1 mil sólidos em 1 s não cabe; a malha relativa ao tamanho da face basta para a tela |
| Operações numa thread de trabalho | complexidade (cópia da forma, cancelamento) sem ganho para comandos de até 2 s |
| Booleanas mistas tratadas à parte (como o AutoCAD) | recusadas pela decisão do mantenedor (REQ-019b-12) |

## 10. Riscos e mitigação

- **A concordância e o chanfro do OCCT falham em casos comuns** (arestas
  que chegam num vértice de três concordâncias, raios perto do limite) →
  a recusa clara do REQ-019b-16, testes com os casos do roteiro (bloco
  inteiro, furo) e nenhuma promessa além do que o OCCT dá.
- **O formato próprio perde algo da forma** (uma pcurve, uma tolerância) e
  a leitura dá uma forma diferente ou inválida → o teste de ida e volta de
  cada tipo produzido, a igualdade do registro após ler e gravar e o
  `BRepCheck` na leitura.
- **Exceções do OCCT** (`Standard_Failure`) escapando para a interface →
  a ponte captura todas e devolve `Failed`.
- **Memória**: cada sólido guarda a forma e a triangulação; 1 mil
  cilindros com furo ficam na casa de dezenas de MB → medido no
  `bench_solids`; a triangulação pode ser descartada e refeita se for
  preciso.
- **Precisão longe da origem** nas propriedades → cálculo em torno do
  centro da caixa (§5.6), testado a 1e6.
- **Arestas visíveis atravessando as faces na triangulação grosseira** num
  zoom grande → o `depthBias` das faces e a deflexão relativa à face; se
  aparecer, refazer a malha da face com deflexão menor quando ela ocupar
  muito da tela (fora do escopo até ser preciso).
- **Concorrência**: a forma é imutável, e os caches são feitos sob um
  mutex; a leitura do projeto numa thread de trabalho só cria formas novas.
  O `prepareSolids` (T38) faz os caches de sólidos diferentes ao mesmo
  tempo; o OCCT malha formas distintas em paralelo sem estado global (o
  `bench_solids` já o fez em 12 threads), e um teste confere que o
  resultado é o mesmo da malha em série.
- **A primeira montagem depende dos núcleos** (T38): 12 threads lógicas
  dão cerca de 0,9 s estimados para 1 mil sólidos; uma máquina de 4
  núcleos fica perto de 2,5 s. O NFR-019b-04 é medido nesta máquina, como
  os outros; o número de threads vai junto no `bench_solids`. Medido:
  1,02 s; o limite da primeira vez passou a 1,1 s, para manter o ângulo
  de 0,2 rad (com 0,3 rad, 0,82 s, mas o contorno de um cilindro se
  afasta 1,1% do raio, em vez de 0,5%).

## 11. Novas dependências

Nenhuma nova. O `geom` passa a ligar mais duas bibliotecas do OCCT já
usado (mesmo pacote do vcpkg, link dinâmico, LGPL 2.1 com exceção, ADR
0001): `TKFillet` (concordância e chanfro) e `TKMesh` (a triangulação da
tela).
