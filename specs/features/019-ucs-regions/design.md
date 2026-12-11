# Design — 019 ucs-regions

Status: aprovado · Data: 2026-12-11
Requisitos: [requirements.md](requirements.md)
ADR: [0017 — Regiões com laços próprios, booleanas pelo OpenCASCADE](../../decisions/0017-regioes-com-lacos-proprios.md)

## 1. Resumo da abordagem

- **O UCS é um sistema de eixos guardado no `Drawing`.** `Ucs` (origem e
  eixos X e Y ortonormais, Z = X × Y) tem as conversões entre o UCS e o
  WCS. O `Drawing` guarda o UCS atual, fora do desfazer (REQ-019-11), e a
  lista de UCS com nome, com IDs estáveis e mudanças pelo `DrawingEdit`,
  como as camadas (REQ-019-34). O histórico do Previous fica na
  `CommandSession`, só na sessão.
- **Um plano de trabalho único para tudo.** `WorkPlane` (origem e
  `PlaneFrame`) sai de uma regra só (§5.2): o XY do UCS atual; no World, o
  plano da vista padrão (018) pela origem, ou o XY. A `CommandSession` o
  calcula da orientação da vista que o `app` lhe passa e o dá aos
  comandos; o `PointResolver` o recebe para o cursor, a grade, o ortogonal
  e o polar; as entidades planas e as cotas tomam dele a normal e o X.
- **A entrada de coordenadas passa pelo UCS.** `parseInput` ganha o
  prefixo `*` (WCS); `resolvePoint` recebe o `Ucs` e converte absolutas,
  relativas e polares. A entrada dinâmica (016) usa o mesmo caminho.
- **A câmera ganha uma torção** (rotação em torno da direção de vista),
  para que o PLAN ponha o +X do UCS para a direita em qualquer plano
  (REQ-019-10). A órbita e as vistas padrão zeram a torção.
- **A região é uma entidade própria** (ADR 0017): normal e laços de
  arestas, cada aresta uma forma de curva do desenho com um sentido. Ela
  entra no `EntityShape`, como a cota na 018, e herda ID, camada, cor,
  seleção e desfazer. O REGION acha os laços e os furos sobre as curvas
  da 015; a área e o MASSPROP saem do teorema de Green; a tela usa uma
  triangulação própria. **Só as booleanas usam o OpenCASCADE**, numa ponte
  em `geom` (`detail/occt_region.cpp`), fora dos headers.
- **O formato do projeto vai à versão 4**, com as regiões, os UCS e a
  opção de manter as origens; a torção da câmera entra no JSON de vista do
  `app` (014), que não tem versão própria.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 e OCCT, já nas três plataformas; nada de código de plataforma. |
| GPU somente via QRhi (§3) | Sim | O preenchimento das regiões e o ícone do UCS são pipelines `QRhi` do `DrawingGpu`; shaders novos `region_fill.vert/.frag` em GLSL 440 com `qsb`. |
| Camadas / `core` sem Qt (§4) | Sim | UCS, regiões, comandos, triangulação e medições em `geom`, sem Qt; o OCCT só em `.cpp` de `geom` (`check_no_occt_in_public_headers`). |
| Correção numérica (§5) | Sim | Transformações e propriedades contra fórmulas fechadas (NFR-019-01, 02), com as tolerâncias nos testes. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova: mais bibliotecas do mesmo OCCT (§11). As booleanas não são reinventadas (ADR 0017). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/ucs.hpp`, `ucs.cpp` | novo | `Ucs`, `NamedUcs`, `WorkPlane`, conversões, `ucsFrom*`, regras dos nomes, edições dos UCS com nome |
| geom | `include/fem/geom/drawing.hpp`, `drawing.cpp` | alterado | `RegionEntity` no `EntityShape`; `isRegion`; UCS atual e com nome; `keepRegionSources`; `DrawingEdit` com os UCS; `restore` da versão 4 |
| geom | `include/fem/geom/region.hpp`, `region.cpp` | novo | laços (achar, orientar, aninhar), validação, `regionCurves`, triangulação, área, perímetro e propriedades (MASSPROP) |
| geom | `detail/occt_region.hpp`, `occt_region.cpp` | novo | a ponte com o OCCT: faces, booleanas, leitura do resultado |
| geom | `region_commands.cpp`, `ucs_commands.cpp` | novo | REGION, UNION, SUBTRACT, INTERSECT, MASSPROP; UCS e PLAN |
| geom | `command_input.hpp/.cpp`, `dynamic_input.cpp` | alterado | prefixo `*`; `resolvePoint` com o `Ucs`; nomes e atalhos novos |
| geom | `point_resolver.hpp/.cpp` | alterado | o `WorkPlane` no lugar de z = 0; grade, ortogonal e polar nos eixos dele; as arestas das regiões como curvas |
| geom | `commands.hpp`, `commands.cpp`, `detail/draft_command.hpp` | alterado | `setViewOrientation`, `workPlane()`, histórico do UCS, prompts, opções e mensagens novos, pedido de PLAN |
| geom | `draw_commands.cpp`, `pline_command.cpp`, `dimension.cpp`, `dimension_commands.cpp` | alterado | as entidades planas e as cotas no `WorkPlane` |
| geom | `transform.cpp`, `grips.cpp`, `grip_command.cpp`, `modify_commands.cpp`, `array_join.cpp`, `trim_commands.cpp`, `offset_commands.cpp`, `measure.cpp`, `measure_commands.cpp`, `curve.cpp`, `entity_piece.cpp`, `fillet_chamfer.cpp`, `trim_extend.cpp`, `offset.cpp` | alterado | regiões nas transformações, no grip do centroide, no EXPLODE, na AREA; deixadas de fora pelos cortes |
| geom | `CMakeLists.txt` | alterado | arquivos novos; `TKGeomAlgo`, `TKBO`, `TKBool`, `TKShHealing` |
| mesher | `line_mesher.cpp` | alterado | ignora as regiões, como as cotas |
| io | `include/fem/io/project.hpp`, `project_model.cpp/.hpp`, `binary_format.hpp`, `project_migration.cpp` | alterado | versão 4: regiões, UCS, `keepRegionSources`; migração 3 → 4 |
| render | `include/fem/render/camera.hpp`, `camera.cpp` | alterado | torção; `setPlanView`; `workPlanePoint` num plano dado |
| render | `drawing_gpu.cpp/.hpp`, `drawing_detail.cpp/.hpp`, `shaders/region_fill.vert/.frag` | alterado/novo | preenchimento semitransparente e bordas das regiões; ícone do UCS |
| render | `drawing_picker.cpp` | alterado | regiões pelo interior, pela janela e pelo cruzamento |
| app | `drafting_controller.cpp/.hpp` | alterado | orientação da vista e plano do cursor para a sessão; textos novos; PLAN; coordenadas no UCS |
| app | `ucs_model.cpp/.hpp`, `ucs_panel.cpp/.hpp` | novo | o painel de UCS com nome (REQ-019-33) |
| app | `main_window.cpp/.hpp`, `fields.cpp/.hpp`, `property_panel.cpp`, `model_controller.cpp`, `view_state.cpp`, `i18n/femapp_pt_BR.ts` | alterado | menus, dock, propriedades das regiões, atribuições e MESH sem regiões, torção na vista salva, menus em pt_BR |
| tests | `unit/geom/test_ucs.cpp`, `test_ucs_commands.cpp`, `test_region.cpp`, `test_region_boolean.cpp`, `test_region_commands.cpp`, `unit/io/test_project_v4.cpp`, `unit/app_widgets/test_regions.cpp`, `perf/bench_regions.cpp`; alterados: `test_command_input`, `test_point_resolver`, `test_camera`, `test_drawing_detail`, `test_drawing_picker`, `test_dimension_commands`, `test_draw_commands` | novo/alterado | §8 |

## 4. Interfaces públicas

### 4.1 UCS e plano de trabalho (`ucs.hpp`)

```cpp
namespace fem::geom {

// REQ-019-01: an origin and right-handed orthonormal axes, in the WCS.
struct Ucs
{
    Vec3 origin = Vec3::Zero();
    Vec3 x = Vec3::UnitX();
    Vec3 y = Vec3::UnitY();
    [[nodiscard]] Vec3 z() const { return x.cross(y); }
    [[nodiscard]] bool isWorld(double tol) const;          // origin and axes of the WCS
    [[nodiscard]] Vec3 toWorld(const Vec3& local) const;    // a point
    [[nodiscard]] Vec3 toLocal(const Vec3& world) const;
    [[nodiscard]] Vec3 directionToWorld(const Vec3& local) const; // a vector
    friend bool operator==(const Ucs&, const Ucs&) = default;
};

enum class UcsId : std::uint32_t {};

// REQ-019-05: a saved UCS.
struct NamedUcs
{
    UcsId id{};
    std::string name;
    Ucs ucs;
    friend bool operator==(const NamedUcs&, const NamedUcs&) = default;
};

// REQ-019-07, 08 (design §5.2): where the cursor falls and the plane of the
// new planar entities and dimensions.
struct WorkPlane
{
    Vec3 origin = Vec3::Zero();
    PlaneFrame axes; // x: the reference of angles and of "horizontal"
};

// What the app knows of the view (design §5.2): the standard view, if any,
// and the screen axes in the WCS (right, up, toward the viewer).
struct ViewOrientation
{
    std::optional<StandardPlane> standard;
    Vec3 right = Vec3::UnitX();
    Vec3 up = Vec3::UnitY();
    Vec3 toward = Vec3::UnitZ();
};

[[nodiscard]] WorkPlane workPlaneOf(const Ucs& current, const ViewOrientation& view, double tol);

// REQ-019-02, 03: the options of the UCS command; std::nullopt when the
// points are coincident or collinear, or the entity is not planar.
[[nodiscard]] std::optional<Ucs> ucsFrom3Points(const Vec3& origin, const Vec3& onX,
                                                const Vec3& onXY, double tol);
[[nodiscard]] std::optional<Ucs> ucsFromZAxis(const Ucs& current, const Vec3& origin,
                                              const Vec3& onZ, double tol);
[[nodiscard]] std::optional<Ucs> ucsFromObject(const Ucs& current, const Entity& entity,
                                               double tol);
[[nodiscard]] Ucs ucsFromView(const Ucs& current, const ViewOrientation& view);
[[nodiscard]] Ucs ucsRotated(const Ucs& current, int axis, double degrees); // 0 X, 1 Y, 2 Z

// REQ-019-05, 34: the named UCS changes, as edits (the rules of the layer
// names; "World" reserved); one undo step each.
enum class UcsRefusal : std::uint8_t { EmptyName, BadName, NameTaken, Reserved, UnknownUcs };
[[nodiscard]] tl::expected<DrawingEdit, UcsRefusal> saveUcs(Drawing&, std::string_view name,
                                                            const Ucs& ucs); // replaces one of that name
[[nodiscard]] tl::expected<DrawingEdit, UcsRefusal> renameUcs(const Drawing&, UcsId,
                                                              std::string_view name);
[[nodiscard]] tl::expected<DrawingEdit, UcsRefusal> deleteUcs(const Drawing&, UcsId);

} // namespace fem::geom
```

`Drawing` ganha:

```cpp
[[nodiscard]] const Ucs& currentUcs() const noexcept;
void setCurrentUcs(const Ucs& ucs) noexcept; // REQ-019-11: no revision, no undo
[[nodiscard]] std::span<const NamedUcs> namedUcs() const noexcept; // by id
[[nodiscard]] const NamedUcs* findUcs(UcsId) const;
[[nodiscard]] const NamedUcs* findUcs(std::string_view name) const; // capitals aside
[[nodiscard]] UcsId nextUcsId() noexcept;
[[nodiscard]] bool keepRegionSources() const noexcept;  // REQ-019-15 (DELOBJ)
void setKeepRegionSources(bool keep) noexcept;          // saved, not undone
// restore() of version 4: + named, current, keepRegionSources
```

e o `DrawingEdit` ganha `ucsRemoved` e `ucsAdded` (`std::vector<NamedUcs>`),
aplicados e revertidos como as camadas.

### 4.2 A entidade região (`drawing.hpp`, `region.hpp`)

```cpp
// REQ-019-12 (ADR 0017): a piece of the boundary of a region.
using EdgeShape = std::variant<LineEntity, ArcEntity, CircleEntity, EllipseEntity, SplineEntity>;
struct RegionEdge
{
    EdgeShape shape;
    bool reversed = false; // walked from the end to the start of the curve
    friend bool operator==(const RegionEdge&, const RegionEdge&) = default;
};
using RegionLoop = std::vector<RegionEdge>; // closed: each edge ends where the next starts

struct RegionEntity
{
    Vec3 normal = Vec3::UnitZ();
    // loops[0]: the outer one, counterclockwise about the normal; the rest
    // holes, clockwise (design §5.4).
    std::vector<RegionLoop> loops;
    friend bool operator==(const RegionEntity&, const RegionEntity&) = default;
};

using EntityShape = std::variant<PointEntity, LineEntity, PolylineEntity, CircleEntity, ArcEntity,
                                 EllipseEntity, SplineEntity, DimensionEntity, RegionEntity>;
[[nodiscard]] inline bool isRegion(const Entity& e) noexcept;
```

```cpp
// region.hpp
namespace fem::geom {

// REQ-019-13, 14: what REGION found.
struct RegionBuild
{
    std::vector<RegionEntity> regions;
    std::vector<EntityId> used; // the entities that became loops
    std::size_t loops = 0;
    // REQ-019-14: the entities left out, by reason.
    std::size_t notPlanar = 0, selfCrossing = 0, crossing = 0, open = 0, branched = 0;
};
[[nodiscard]] RegionBuild buildRegions(const Drawing& drawing, std::span<const EntityId> ids);

// The curves of the edges, in the order and sense of the loops (snaps,
// picking, EXPLODE): one Curve per edge.
[[nodiscard]] std::vector<std::unique_ptr<Curve>> regionCurves(const RegionEntity& region);
// REQ-019-25: an entity per edge (a CircleEntity edge stays a circle).
[[nodiscard]] std::vector<EntityShape> explodedRegion(const RegionEntity& region);

// REQ-019-21, 22 (design §5.6): triangles within `sag` of the curves.
[[nodiscard]] std::vector<std::array<Vec3, 3>> regionTriangles(const RegionEntity& region,
                                                               double sag);

// REQ-019-19, 20 (design §5.5): in the frame `frame` (origin and axes in
// the plane of the regions).
struct AreaProperties
{
    double area = 0.0;
    double perimeter = 0.0;
    Box box;                  // in the frame
    Eigen::Vector2d centroid; // in the frame
    double ixx = 0.0, iyy = 0.0, ixy = 0.0; // about the axes of the frame
    double icx = 0.0, icy = 0.0, icxy = 0.0; // about the centroid, parallel axes
    double radiusX = 0.0, radiusY = 0.0;    // of gyration, about the centroid
    double i1 = 0.0, i2 = 0.0;              // principal, about the centroid, i1 >= i2
    Eigen::Vector2d axis1, axis2;           // their directions, in the frame
};
// std::nullopt when the regions are not coplanar.
[[nodiscard]] std::optional<AreaProperties> areaProperties(std::span<const RegionEntity> regions,
                                                           const WorkPlane& frame, double tol);
// The frame of MASSPROP: the UCS when the regions lie in its XY, else the
// system of the first region (planeFrame of its normal) at the WCS origin
// projected on its plane.
[[nodiscard]] WorkPlane massPropFrame(const RegionEntity& first, const Ucs& ucs, double tol);

// REQ-019-16 to 18: the booleans (OCCT inside, ADR 0017).
enum class RegionBoolean : std::uint8_t { Union, Subtract, Intersect };
enum class BooleanProblem : std::uint8_t { NotCoplanar, Failed };
[[nodiscard]] tl::expected<std::vector<RegionEntity>, BooleanProblem>
regionBoolean(RegionBoolean op, std::span<const RegionEntity> first,
              std::span<const RegionEntity> second, double tol); // second: Subtract only

} // namespace fem::geom
```

### 4.3 Entrada, resolvedor e sessão

```cpp
// command_input.hpp
struct AbsolutePoint { Vec3 point = Vec3::Zero(); bool world = false; }; // "*x,y[,z]"
struct PolarPoint { double distance = 0.0; double angleDeg = 0.0; bool relative = false;
                    bool world = false; };
// REQ-019-06: absolute points in `ucs` (in the WCS with "*"); relative
// deltas and polar angles in its axes.
[[nodiscard]] std::optional<Vec3> resolvePoint(const ParsedInput& input,
                                               const std::optional<Vec3>& last,
                                               const Vec3& direction, const Ucs& ucs);

// point_resolver.hpp: the plane replaces z = 0 (REQ-019-07).
[[nodiscard]] std::optional<ResolvedPoint> resolve(const Drawing&, const ScreenView&,
                                                   const DraftingSettings&,
                                                   const std::optional<Vec3>& last,
                                                   const WorkPlane& plane) const;

// commands.hpp
enum class CommandName : std::uint8_t { /* ... */ Ucs, Plan, Region, Union, Subtract,
                                        Intersect, MassProp, UcsManager };
// Replaces setWorkPlane(optional<StandardPlane>) of 018.
void setViewOrientation(const ViewOrientation& view) noexcept;
[[nodiscard]] WorkPlane workPlane() const; // design §5.2
// PLAN (REQ-019-10): the UCS to look at, with takeApplicationRequest() == Plan.
[[nodiscard]] std::optional<Ucs> takePlanRequest();
```

`DraftCommand` troca `workPlane()` (a vista padrão) por `WorkPlane
workPlane() const` e ganha `const ViewOrientation& view() const`. O
`dimensionPlane(view)` da 018 passa a receber o `WorkPlane`.

### 4.4 Câmera (`camera.hpp`)

```cpp
// REQ-019-10: a rotation about the direction of view, radians; orbit,
// setStandardView and setPose without it zero it; pan and zoom keep it.
[[nodiscard]] double twist() const noexcept;
void setPose(const Vec3& target, double yaw, double pitch, double distance, double twist = 0.0);
// Looks at the XY of `ucs` from its +Z, its +X to the right, framing `bounds`.
void setPlanView(const Vec3& origin, const Vec3& x, const Vec3& y, const Aabb& bounds);
// The point under `pixel` on the plane (origin, normal); replaces the Z = 0
// of workPlanePoint (anchorPoint uses the work plane the app gives it).
[[nodiscard]] std::optional<Vec3> planePoint(const Vec2& pixel, const Vec3& origin,
                                             const Vec3& normal) const;
```

`standardView()` devolve `std::nullopt` com torção diferente de zero.

## 5. Dados e algoritmos

### 5.1 Coordenadas no UCS (REQ-019-06, NFR-019-01)

- `toWorld(p) = origin + p.x·x + p.y·y + p.z·z`; `toLocal(w) = [x y z]ᵀ(w −
  origin)`. As matrizes não são guardadas: os eixos são unitários e
  ortogonais por construção (cada `ucsFrom*` ortonormaliza por Gram-Schmidt
  e confere a destreza).
- Absoluta: `toWorld(p)`, ou `p` com `*`. Relativa: `last +
  directionToWorld(d)`. Polar: a direção `(cos a, sin a, 0)` no UCS
  (com `*`, no WCS). Distância direta: a direção do cursor, já no mundo.
- O `#` da entrada dinâmica (016) segue absoluto **no UCS**; os campos da
  entrada dinâmica mostram e leem coordenadas do UCS.
- Longe da origem (1e6), a conversão subtrai a origem antes de projetar,
  o que mantém o erro relativo em 1e-12 (NFR-019-01).

### 5.2 O plano de trabalho (REQ-019-07, 08)

```text
workPlaneOf(ucs, view):
  se ucs não é o World:            origem = ucs.origin, eixos = (ucs.x, ucs.y, ucs.z)
  senão se view.standard:          o plano da 018 pela origem do WCS:
                                   Top/Bottom XY, Front/Back XZ, Left/Right YZ,
                                   x e y como na tela (dimensionPlane da 018)
  senão:                           XY do WCS
```

- O cursor cai nesse plano (o `app` usa `Camera::planePoint` e o
  `PointResolver` recebe o plano). Com ortogonal ou polar e um ponto
  anterior, o plano passa pelo ponto anterior (paralelo), como hoje o z
  do último ponto.
- A grade arredonda as coordenadas no plano (`toLocal`, arredonda x e y,
  `toWorld`); o ortogonal escolhe o eixo x ou y do plano; o polar mede os
  ângulos a partir do x do plano, em torno da normal.
- O plano no World com uma vista padrão muda o comportamento da 005 na
  vista Front (hoje o cursor não acha o plano z = 0 de lado): agora ele cai
  no XZ, o que a 018 já fazia para as cotas.
- Entidades: CIRCLE, ARC (centro), ELLIPSE, RECTANG, POLYGON e os arcos da
  PLINE tomam a normal do plano; RECTANG e POLYGON tomam também o x. ARC
  por três pontos e as entidades por pontos 3D (LINE, PLINE reta, SPLINE)
  não mudam. As cotas tomam o plano inteiro (normal e x); a origem do
  plano da cota segue a primeira origem (018).

### 5.3 O comando UCS e o PLAN (REQ-019-02 a 05, 10)

- Máquina de estados como os outros comandos (016): o pedido inicial tem
  as opções; um ponto dado ali é o Origin; Enter vazio é o World. Cada
  mudança guarda o UCS anterior no histórico (até 10, descartando o mais
  velho) e chama `Drawing::setCurrentUcs`; o Previous desempilha.
- **Object** (`ucsFromObject`): círculo, arco e elipse: origem no centro,
  Z na normal, X para o início (arco), para o eixo maior (elipse) ou o X
  de `planeFrame` (círculo); polilinha plana: origem no primeiro vértice,
  X para o segundo; linha: origem na ponta inicial, X ao longo dela, Z o
  Z atual ortogonalizado (recusada se paralela a ele); spline plana:
  origem no primeiro ponto de controle, X para o segundo; região: a
  normal, origem no início da primeira aresta, X ao longo dela; cota: o
  plano dela. Ponto, polilinha ou spline não planas: recusa.
- **View**: X = `view.right`, Y = `view.up`, a origem atual.
- **Named**: Save, Restore, Delete, "?" (a lista sai numa mensagem com os
  nomes). Save e Delete viram `DrawingEdit` da sessão (um passo do
  desfazer); o Save de um nome existente pergunta Yes/No.
- **PLAN**: Current, World e Named (pelo nome). A sessão emite o pedido
  `Plan` com o UCS; o `app` chama `Camera::setPlanView` com a caixa do
  desenho.
- **Torção da câmera**: a direção de vista é −Z do UCS, dando yaw e pitch
  da câmera turntable; a torção é o ângulo, em torno da direção de vista,
  entre o "direita" da turntable e o X do UCS. A matriz de vista aplica a
  torção depois do `lookAt`. Com o Z do UCS vertical, o yaw sozinho resolve
  e a torção fica zero.

### 5.4 Achar os laços e montar as regiões (REQ-019-13 a 15)

1. **Candidatas**: linhas, polilinhas, círculos, arcos, elipses e splines
   escolhidos, editáveis. Pontos, cotas e regiões saem da contagem.
2. **Fechadas**: círculo, elipse inteira, polilinha fechada e spline
   fechada são um laço cada. A polilinha vira arestas `LineEntity` e
   `ArcEntity` (os bulges, pela normal dela).
3. **Cadeias**: as pontas das abertas são agrupadas por tolerância (uma
   grade de hash com célula = 10 × tolerância e vizinhança de 27 células).
   Em cada componente: algum nó com grau ≠ 2 → `branched` (ou `open`, se
   grau 1); senão um ciclo, que vira laço ligando as arestas pelas pontas,
   com `reversed` onde preciso. As pontas coincidentes são soldadas no
   ponto médio só na região (as entidades de origem não mudam).
4. **Plano**: a normal pelo método de Newell sobre as amostras do laço (as
   pontas e 8 pontos por aresta curva); o laço é plano se todas as
   amostras ficam a menos da tolerância do desenho do plano → senão
   `notPlanar`.
5. **Cruzamentos**: autointerseção de cada curva (`selfIntersections`) e
   interseção dos pares de arestas não vizinhas (e dos vizinhos fora da
   ponta comum), pelos pares do `BoxTree` → `selfCrossing`. Entre laços
   coplanares, qualquer interseção → os dois laços `crossing`.
6. **Aninhamento**: os laços coplanares (mesmo plano, a menos da
   tolerância) são ordenados pela área absoluta, decrescente; cada um
   procura, entre os maiores, o menor que contém um ponto dele (ponto no
   polígono da aproximação por flecha). Profundidade par → contorno
   externo de uma região nova; ímpar → furo do pai.
7. **Orientação**: a área com sinal no plano da normal (Green, §5.5) põe
   o contorno anti-horário e os furos horários, invertendo a ordem e o
   `reversed` das arestas quando preciso. A normal da região é a do plano
   de trabalho quando paralela (o sinal dela), senão a de Newell.
8. **Origens** (REQ-019-15): saem do desenho as entidades de `used`, menos
   as que têm atribuição do modelo. Como `geom` não conhece o modelo, o
   comando recebe da sessão o predicado `keepEntity(EntityId)` que o `app`
   instala (o mesmo caminho dos avisos de atribuições da 017); a mensagem
   `RegionSourcesKept` traz a contagem.

Complexidade: O(n log n) nas pontas e nos pares do `BoxTree`, mais o
aninhamento O(L² · m) no pior caso para L laços (com a caixa de cada laço
como filtro, perto de O(L log L) nos desenhos reais) — NFR-019-03.

### 5.5 Área e propriedades (REQ-019-19, 20, NFR-019-02)

No sistema do plano (`toLocal` 2D), pelo teorema de Green sobre os laços
orientados:

```text
A   = ½ ∮ (x dy − y dx)        Sx = ∬ y dA = −½ ∮ y² dx     Sy = ∬ x dA = ½ ∮ x² dy
Ixx = ∬ y² dA = −⅓ ∮ y³ dx      Iyy = ∬ x² dA = ⅓ ∮ x³ dy     Ixy = ∬ xy dA = ½ ∮ x² y dy
```

- Retas: Gauss-Legendre de 2 pontos (exato até o grau 3).
- Arcos, círculos, elipses e splines: Gauss-Legendre de 16 pontos por
  trecho entre os `breaks`, subdividindo até a mudança relativa ficar
  abaixo de 1e-13 (a `measure.cpp` da 018 já faz isso para a área; o
  integrando passa a ser um parâmetro).
- Perímetro: a soma dos comprimentos (015).
- Centroide `(Sy/A, Sx/A)`; eixos paralelos pelo centroide; principais
  pelos autovalores do tensor 2×2; raios de giração `√(I/A)`.
- Várias regiões coplanares: as integrais somam; não coplanares → recusa.

### 5.6 Tela e seleção (REQ-019-21, 22)

- **Triangulação** (`regionTriangles`): cada laço aproximado por flecha
  (a `sag` da tela, como as curvas); os furos ligados ao contorno por
  pontes (a ponte do vértice mais à direita do furo ao vértice visível do
  contorno, como em Eberly); corte de orelhas O(n²) no plano do laço. É
  feita uma vez por revisão e por entidade, no `drawing_detail`.
- **GPU**: um pipeline de triângulos novo, `region_fill`, com mistura
  alfa (0,25), escrita de profundidade desligada e um pequeno deslocamento
  de profundidade para trás (`depthBias`), desenhado depois das linhas:
  as linhas no mesmo plano ficam visíveis (REQ-019-21). As bordas vão no
  pipeline de linhas, como as curvas. Selecionada, a região é realçada
  pelas bordas e o preenchimento usa a cor de realce.
- **Clique**: as bordas como curvas (`segmentsOf` da região = os trechos
  das arestas); o interior pelo raio do clique no plano da região e o ponto
  no polígono com furos (distância 0, como o texto das cotas na 018).
- **Janela**: todos os trechos das bordas dentro. **Cruzamento**: algum
  trecho dentro ou cortando o retângulo, ou o centro do retângulo dentro
  do interior projetado.

### 5.7 Snaps, edição e o resto do desenho (REQ-019-23 a 28)

- `PointResolver::refresh` adiciona uma `CachedCurve` por aresta da
  região, com a `EntityId` da região: extremidade, meio, centro,
  interseção, perpendicular, tangente e mais próximo valem sem mudança. Os
  snaps não dão âncora de cota nas regiões (`anchorAt` devolve nada,
  REQ-019-24).
- `transformed` (017): cada aresta pelo mesmo caminho das entidades; a
  normal pela parte linear; num espelho, a orientação de cada laço é
  refeita (§5.4, passo 7).
- Grip: `Grip::Kind::Centroid`, no centroide (§5.5), só move.
- EXPLODE: `explodedRegion`, com a camada e a cor da região; sem
  linhagem (as regiões não têm atribuições).
- OFFSET, TRIM, EXTEND, FILLET, CHAMFER, JOIN e BREAK: o filtro `isDimension`
  da 018 vira `isAnnotationOrRegion` nos mesmos pontos, com a mesma
  mensagem `EntitiesIgnored`.
- AREA Object e MEASUREGEOM Area: `areaProperties` de uma região.
- Malha (009) e atribuições (010): o `line_mesher` e o `targetsFrom` do
  `ModelController` ignoram as regiões, com a mensagem `RegionsIgnored`.
  A `geometryRevision` (018) avança com as regiões, por serem geometria
  (REQ-019-28).

### 5.8 Booleanas pelo OCCT (REQ-019-16 a 18, ADR 0017)

1. **Coplanaridade**: as normais paralelas (sinais à parte) e a distância
   entre os planos abaixo da tolerância → senão `NotCoplanar`.
2. **Para o OCCT**: cada aresta vira `TopoDS_Edge` (`GC_MakeSegment`,
   `Geom_Circle`/`Geom_Ellipse` aparados nos ângulos, `Geom_BSplineCurve`
   com nós, pesos e multiplicidades da `SplineEntity`); os laços viram
   `TopoDS_Wire` (`BRepBuilderAPI_MakeWire`, que liga as pontas a menos da
   tolerância), e a região uma `TopoDS_Face` no `gp_Pln` (contorno e
   furos).
3. **Operação**: `BRepAlgoAPI_Fuse` / `Cut` / `Common` com todas as faces
   da primeira lista como argumentos e as da segunda como ferramentas (a
   UNION com uma lista só funde todas); `SetFuzzyValue` com a tolerância
   do desenho; depois `ShapeUpgrade_UnifySameDomain` (arestas e faces).
4. **De volta**: cada `TopoDS_Face` do resultado vira uma `RegionEntity`:
   `BRepTools::OuterWire` e os outros fios, as arestas na ordem do
   `BRepTools_WireExplorer`, o tipo pela `GeomAdaptor_Curve` (reta, círculo
   — inteiro ou arco —, elipse, B-spline; outro tipo pelo
   `GeomConvert::CurveToBSplineCurve`), o sentido pela orientação da
   aresta, e a orientação final pelo §5.4 passo 7.
5. Um resultado vazio devolve a lista vazia; uma exceção do OCCT
   (`Standard_Failure`) ou `HasErrors()` → `Failed`.

O comando apaga as regiões de entrada e insere as do resultado (camada e
cor da primeira escolhida), num `DrawingEdit`.

### 5.9 Formato (versão 4) (REQ-019-29, 30)

- Entidade `"type": "region"`: `"normal"` e `"loops"`, cada laço uma lista
  de arestas `{ "reversed": bool, ...a forma }`, com a forma escrita como
  a entidade correspondente (os mesmos campos de linha, arco, círculo,
  elipse e spline da versão 2).
- `"drawing"` ganha `"ucs": {"current": {...}, "named": [{"id", "name",
  "origin", "x", "y"}], "lastId"}` e `"keepRegionSources": bool`.
- No binário, os mesmos campos na árvore e os `double` nos blocos, como
  as outras entidades (014).
- Migração 3 → 4: só acrescenta `ucs` (World, lista vazia) e
  `keepRegionSources: false`. Versão 5 ou mais → `NewerFormat`.
- A torção da câmera entra no JSON de vista do `app` (`"twist"`), lido
  como 0 quando falta.

### 5.10 O `app` (REQ-019-09, 27, 32, 33)

- O `DraftingController` passa à sessão um `ViewOrientation` a cada
  mudança de câmera (no lugar do `syncWorkPlane` da 018) e usa
  `Camera::planePoint` com o plano da sessão para o cursor.
- **Ícone do UCS**: três segmentos (X vermelho, Y verde, Z azul) com
  rótulos, desenhados pelo `DrawingGpu` num tamanho fixo de 60 px, na
  origem do UCS quando ela se projeta a mais de 60 px das bordas; senão
  no canto inferior direito (o inferior esquerdo é do gizmo dos eixos,
  002). No World, um "W" ao lado do ícone.
- A barra de status mostra `toLocal` do cursor, com a unidade do modelo.
- **Painel de UCS** (`UcsModel`/`UcsPanel`), como o das camadas: nome
  (editável), origem e eixos (leitura); botões Set Current, Delete; o
  atual em negrito ("World" e "Unnamed" quando não é um com nome).
- **Propriedades** (`fields`): para regiões, camada e cor editáveis; área,
  perímetro, número de furos e centroide (no UCS) só leitura.
- **Menus**: Tools ▸ UCS (World, Origin, 3 Point, Object, View, Previous,
  Named UCS...), View ▸ Plan View (Current UCS, World), Draw ▸ Region,
  Modify ▸ Region Booleans (Union, Subtract, Intersect), Tools ▸ Inquiry ▸
  Region/Mass Properties; os nomes em pt_BR no `.ts`.

## 6. Fluxo

```text
câmera muda ─▶ DraftingController ─▶ session.setViewOrientation(view)
mouse move  ─▶ camera.planePoint(pixel, session.workPlane()) ─▶ PointResolver.resolve(..., plane)
texto       ─▶ parseInput ─▶ resolvePoint(input, last, dir, drawing.currentUcs())
UCS ...     ─▶ UcsCommand ─▶ drawing.setCurrentUcs (fora do desfazer) │ saveUcs → DrawingEdit
PLAN        ─▶ takeApplicationRequest()==Plan ─▶ camera.setPlanView(ucs, bounds)
REGION      ─▶ buildRegions ─▶ DrawingEdit (regiões + origens) ─▶ mensagens com as contagens
UNION ...   ─▶ regionBoolean (OCCT) ─▶ DrawingEdit
salvar      ─▶ io v4 (regiões, UCS, keepRegionSources); vista com twist
```

Tudo roda na thread da interface, como os outros comandos; o NFR-019-03
mantém o REGION e as booleanas abaixo de 1 s.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| 3point ou ZAxis com pontos coincidentes ou colineares | `UcsPointsInvalid`; repete o pedido | REQ-019-03 |
| Object numa entidade não plana, num ponto, ou numa linha paralela ao Z | `UcsObjectNotPlanar`; repete | REQ-019-03 |
| Previous sem histórico | `NoPreviousUcs` | REQ-019-04 |
| Nome de UCS vazio, inválido, "World", tomado (no renomear) ou inexistente | `UcsRefusal` → mensagem; nada muda | REQ-019-05 |
| REGION sem laço válido | `NoRegionsCreated` com as contagens por motivo | REQ-019-14 |
| Origens com atribuição | ficam; `RegionSourcesKept` com a contagem | REQ-019-15 |
| Booleana não coplanar | `RegionsNotCoplanar`; nada muda | REQ-019-17 |
| Booleana vazia | apaga as entradas; `RegionBooleanEmpty`; um passo do desfazer | REQ-019-17 |
| Falha do OCCT | `RegionBooleanFailed`; nada muda | REQ-019-16 |
| MASSPROP de regiões não coplanares | `RegionsNotCoplanar` | REQ-019-20 |
| Regiões num MESH ou numa atribuição | ignoradas; `RegionsIgnored` | REQ-019-28 |
| Cortes (OFFSET, TRIM...) em regiões | ignoradas; `EntitiesIgnored` | REQ-019-26 |
| Projeto da versão 5 | `NewerFormat` | REQ-019-30 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_ucs`: conversões, `ucsFrom*` (destreza, ortonormalidade, recusas), longe da origem e girado nos três eixos | unitário | REQ-019-01 a 03, NFR-019-01 | 1e-12 relativo |
| `test_ucs`: UCS com nome (regras dos nomes, substituir, desfazer) | unitário | REQ-019-05, 34 | — |
| `test_command_input`: `*`, absolutas, relativas e polares num UCS girado; entrada dinâmica | unitário | REQ-019-06 | 1e-12 |
| `test_ucs_commands`: cada opção pela sessão, Previous (10), "?" e o UCS fora do desfazer | unitário | REQ-019-02 a 05, 11 | — |
| `test_point_resolver`: cursor, grade, ortogonal e polar num UCS inclinado; no World com a vista Front | unitário | REQ-019-07 | 1e-12 |
| `test_draw_commands`, `test_dimension_commands`: CIRCLE, RECTANG, POLYGON, ARC e DIMLINEAR num UCS inclinado | unitário | REQ-019-08 | 1e-12 |
| `test_camera`: torção, `setPlanView` (X à direita, Z para o olho), órbita zera, pan e zoom mantêm | unitário | REQ-019-10 | 1e-12 |
| `test_region`: laços de círculo, polilinha com bulges, cadeia de linhas e arcos invertidos, retângulo com dois furos, ilha num furo; as recusas e as contagens | unitário | REQ-019-12 a 14 | — |
| `test_region`: área, perímetro, centroide, momentos e principais de retângulo, círculo, anel, L, polígono com furo, setor | verificação | REQ-019-19, 20, NFR-019-02 | fórmulas fechadas, 1e-9 |
| `test_region_boolean`: UNION de dois retângulos com borda comum, SUBTRACT de um círculo (arco preservado), INTERSECT de dois círculos (lente), resultado em duas partes, vazio, não coplanar | verificação | REQ-019-16 a 18, NFR-019-02 | áreas exatas, 1e-9; tipos das arestas |
| `test_region_commands`: REGION apaga, mantém pela opção, mantém pela atribuição; booleanas e MASSPROP pela sessão; EXPLODE; transformações e espelho; grip; os cortes ignoram | unitário | REQ-019-15 a 17, 20, 24 a 26, 34 | — |
| `test_drawing_detail`, `test_drawing_picker`: triângulos (área = área da região a 1e-3 com a flecha), clique fora e dentro do furo, janela, cruzamento | unitário | REQ-019-21, 22 | — |
| `test_point_resolver`: snaps nas bordas das regiões | unitário | REQ-019-23 | — |
| `test_project_v4`: regiões e UCS nos dois formatos, idênticos; migração da versão 3; versão 5 recusada | unitário | REQ-019-29, 30 | igualdade |
| `test_regions` (app): menus, painel de UCS, propriedades, MESH e atribuição com regiões, malha desatualizada, ícone e coordenadas no UCS, PLAN | widgets | REQ-019-09, 27, 28, 32, 33 | — |
| `bench_regions`: REGION de 10 mil trechos em 1 mil laços; booleana de 2 × 1 mil trechos; montagem da geometria de 1 mil regiões | benchmark | NFR-019-03, 04 | ≤ 1 s, ≤ 1 s |
| Roteiro manual (AC-10) | manual | REQ-019-01 a 34, NFR-019-04 | 30 FPS |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Região como `TopoDS_Face` atrás de um pimpl | Conversões em toda operação comum; o projeto preso ao formato do OCCT (ADR 0017). |
| Booleanas próprias | Exatidão e robustez nos toques e tangências seriam uma feature à parte (ADR 0017). |
| Câmera livre (quaternion) no lugar da torção | Muda a órbita turntable da 002 e a vista salva; a torção resolve o PLAN com uma mudança local. |
| UCS atual no `DrawingEdit` (desfeito como no AutoCAD) | Decisão do mantenedor (REQ-019-11): estado de trabalho, com o Previous. |
| Cursor no XY do World em todas as vistas | O REQ-019-07 pede o plano da vista padrão no World; a vista Front passa a ter cursor. |
| Triangulação da seção do `core` (ADR 0005) | Ela refina e cria nós de meio de aresta para a análise; a tela só precisa do corte de orelhas, e `geom` não depende de `core`. |

## 10. Riscos e mitigação

- A ponte com o OCCT erra o sentido de arestas ou de furos → testes de ida
  e volta de cada tipo de aresta, as áreas com sinal conferidas depois de
  cada booleana, e a reorientação do §5.4 passo 7 sempre aplicada.
- O OCCT devolve arestas partidas ou curvas de outro tipo → o
  `UnifySameDomain` e a conversão para B-spline; os testes conferem os
  tipos esperados (arcos preservados).
- Mudar o plano do cursor quebra testes da 005 e da 016 na vista Front →
  os testes que dependem dele são revistos na mesma tarefa, e o
  comportamento novo fica nos critérios.
- A triangulação por orelhas é O(n²) → a flecha da tela limita os
  vértices; o benchmark mede 1 mil regiões (NFR-019-04).
- Linhas no plano da região somem atrás do preenchimento → profundidade
  sem escrita, desenhado depois das linhas, com `depthBias` (§5.6); teste
  manual (AC-10).
- Build mais pesado com mais bibliotecas do OCCT → elas já vêm no pacote
  do vcpkg instalado; o CI tem cache binário.

## 11. Novas dependências

Nenhuma dependência nova. O `geom` passa a ligar mais quatro bibliotecas do
OpenCASCADE já usado (LGPL 2.1 com exceção, dinâmico, ADR 0001):
`TKGeomAlgo`, `TKBO`, `TKBool` e `TKShHealing`, todas presentes no pacote
do vcpkg atual. A verificação de link dinâmico do `CMakeLists.txt` de
`geom` passa a cobrir as quatro.
