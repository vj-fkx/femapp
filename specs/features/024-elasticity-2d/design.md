# Design — 024 elasticity-2d

Status: aprovado · Data: 2026-12-18
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

- **`core`** ganha o elemento `PlaneElement` (`Tri3`, `Quad4` padrão e com
  modos incompatíveis; plano de tensão, plano de deformação, axissimétrico),
  uma formulação a mais no `assemble` paralelo que já existe (006). As
  cargas de borda e as molas de borda **viajam nos dados do elemento** (os
  lados do elemento que estão na borda): o elemento as soma na sua matriz e
  no seu vetor, sem caminho novo de montagem (ADR 0023). As molas nos nós
  entram na diagonal do sistema montado. O `StaticResult` ganha as tensões
  e deformações por elemento (pontos de Gauss e nós do elemento) e as
  forças nas molas.
- **`setup`** ganha o item `PlaneAssignment` (material, estado, espessura,
  formulação), o item `SpringItem` (molas nos nós e nas bordas), as ações
  `EdgeLoad` e `PlaneInitialStrain`, e um novo tipo de alvo, a **borda de
  região** `{região, laço, lado}`. O `buildModel` leva a borda aos lados dos
  elementos e aos nós da malha atual pelo mapa da malha do desenho
  (`DrawingMeshMap::borders`), a cada análise: a carga sobrevive a cada nova
  malha (REQ-024-10).
- **`mesher`** passa a marcar `loop` e `edge` também nos nós da borda da
  malha estruturada (hoje só a livre os marca).
- **`geom`** informa a inversão dos laços num espelhamento
  (`Derivation::Kind::Reversed`) para os alvos de borda seguirem o lado
  certo.
- **`render`** ganha a `PlaneScene` (os triângulos dos elementos 2D com um
  valor e um deslocamento por canto de elemento, não compartilhado: serve
  à média nos nós e ao por elemento) e a sua camada, no molde da
  `SectionScene` da 013; o picker ganha a escolha de face.
- **`app`**: menus e diálogos de atribuição 2D, molas e carga de borda; a
  escolha de lados de região no viewport; as grandezas novas no dock
  Results com a média/por elemento; a consulta; as forças nas molas.
- **`io`**: projeto versão 8 (itens novos, alvos de borda, as bordas do mapa
  da malha, as tensões no resultado); o `.vtu` com as tensões.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 padrão, Eigen e Qt Widgets; nada de plataforma. |
| GPU somente via QRhi (§3) | Sim | A `PlaneLayer` usa QRhi e um par de shaders `plane.vert/frag` no molde de `section.*`; a troca de grandeza e de média só reenvia os valores (30 FPS, REQ-G-20). |
| Camadas / `core` sem Qt (§4) | Sim | Elemento, tensões, médias e grandezas em `core`; alvos e montagem do modelo em `setup`; `render` só conhece `core`. A análise roda na thread da 011. |
| Correção numérica (§5) | Sim | Patch tests, modos de corpo rígido, simetria, e os benchmarks com tolerâncias (NFR-024-02) em testes de verificação. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova. O solver direto da 006 basta: medido em 2026-12-18, 200 344 GDL de `Quad4` em 4,4 s em Release (assembly, fatoração, solução, reações), dentro dos 10 s do NFR-024-01. |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| core | `include/fem/core/plane.hpp`, `plane.cpp` | novo | `PlaneState`, `QuadFormulation`, `PlaneStress` (σx, σy, τxy, σz), derivadas (principais, von Mises, Tresca), matriz D (REQ-024-01, 05) |
| core | `include/fem/core/plane_element.hpp`, `plane_element.cpp` | novo | `PlaneData`, `PlaneSide`, `PlaneElement` (K, f, condensação dos modos incompatíveis, lados com carga e mola), `planeResult` (REQ-024-01 a 05, 11, 14) |
| core | `include/fem/core/model.hpp`, `model.cpp` | alterado | `PlaneAssignment`, `EdgeLoad`, `EdgeSpring`, `NodalSpring`, `PlaneInitialStrain`, `Model::inactive`; `resolve` com a dimensão do grupo (REQ-024-01, 04, 11 a 14) |
| core | `model_validation.cpp`, `detail/model_validation.hpp` | alterado | Checagens 2D: material, ν, espessura, plano XY, x ≥ 0, um só estado, barras só no plano de tensão; os elementos inativos (REQ-024-08, 09, 15, 16) |
| core | `static_analysis.cpp`, `detail/static_stages.hpp` | alterado | Conjunto 2D no `prepare`, eixo do axissimétrico, molas nos nós na diagonal, recuperação das tensões e das forças nas molas (REQ-024-13, 14, 16) |
| core | `include/fem/core/static_analysis.hpp` | alterado | `StaticResult::planes`, `springForces`, `springMoments` (REQ-024-14, 16) |
| core | `include/fem/core/plane_fields.hpp`, `plane_fields.cpp` | novo | `PlaneQuantity`, valores por canto de elemento, média nos nós por atribuição, extremos (REQ-024-17 a 19) |
| core | `second_order.cpp`, `buckling.cpp` | alterado | Recusam modelos com elementos 2D (fora do escopo; mensagem clara) |
| geom | `include/fem/geom/drawing.hpp`, `transform.cpp` | alterado | `Derivation::Kind::Reversed` num espelhamento de região (REQ-024-10) |
| mesher | `drawing_mesher.cpp` | alterado | `loop`/`edge` nos nós da borda da malha estruturada (REQ-024-10) |
| setup | `include/fem/setup/document.hpp`, `document.cpp` | alterado | `RegionEdgeTarget`, `Targets::regionEdges`; `PlaneAssignmentItem`, `SpringItem`; ações `EdgeLoad`, `PlaneInitialStrain` (REQ-024-06, 10 a 14) |
| setup | `build.hpp`, `build.cpp` | alterado | `MeshContext::map` vira `DrawingMeshMap`; bordas → lados e nós; pressão/tração linear por lado; linhas na borda sem barra → inativas; questões novas (REQ-024-06, 10 a 15) |
| setup | `follow_entities.cpp`, `editing.cpp`, `convert.cpp` | alterado | `Reversed` remapeia os lados; `assign` dos itens 2D; unidades das grandezas novas (REQ-024-06, 10, 23) |
| setup | `analysis.hpp/.cpp` | alterado | O estado do modelo no `AnalysisResult` (nomes axissimétricos) e as atribuições por elemento para a média (REQ-024-18) |
| render | `include/fem/render/plane_scene.hpp`, `plane_scene.cpp` | novo | Triângulos dos elementos 2D, canto → elemento/nó, deslocamentos, arestas (REQ-024-17, 20) |
| render | `plane_layer.hpp/.cpp`, `shaders/plane.vert/.frag`, `shaders/plane_edge.*` | novo | Desenho com valores por canto, faixas, deformada (REQ-024-17, 20) |
| render | `result_picker.*`, `viewport.*`, `scene_renderer.cpp` | alterado | Escolha de face 2D; `setPlaneScene`, `setPlaneValues`; desenho no modo resultado (REQ-024-19, 20) |
| render | `region_edge_pick.hpp/.cpp` | novo | Escolha do lado de região mais próximo do cursor (REQ-024-10) |
| app | `plane_text.hpp/.cpp` | novo | Nomes dos estados, das formulações, das grandezas (com os nomes do axissimétrico), das molas (REQ-024-23) |
| app | `model_dialogs.*`, `fields.*`, `model_tree.cpp`, `symbol_builder.cpp`, `property_panel.cpp`, `model_controller.*`, `main_window.*` | alterado | Atribuição 2D, molas, carga de borda, alvo por lado, símbolos, verificação (REQ-024-06, 07, 10 a 14) |
| app | `result_view.*`, `result_display_settings.*`, `results_model.*`, `results_panel.*` | alterado | Grandezas 2D, média/por elemento, consulta, extremos, tabela de tensões, forças nas molas (REQ-024-17 a 20) |
| io | `project.hpp`, `project_migration.cpp`, `project_model.*`, `project_mesh.*`, `project_results.cpp`, `binary_format.hpp` | alterado | Versão 8 (REQ-024-22) |
| io | `vtu_export.cpp` | alterado | Tensões por célula e médias por ponto (REQ-024-21) |
| tests | `unit/core/test_plane_*.cpp`, `verification/test_elasticity_2d_*.cpp`, `unit/setup/test_build_plane.cpp`, `unit/render/test_plane_scene.cpp`, `unit/app/…`, `unit/io/…`, `perf/bench_elasticity_2d.cpp` | novo | §8 |

## 4. Interfaces públicas

```cpp
// core/plane.hpp
namespace fem::core {
enum class PlaneState : std::uint8_t { PlaneStress, PlaneStrain, Axisymmetric };
enum class QuadFormulation : std::uint8_t { IncompatibleModes, Standard };

// In-plane x, y (axisymmetric: r, z axial) and the out-of-plane component
// (plane strain: sigma_z; axisymmetric: sigma_theta; plane stress: 0).
struct PlaneTensor { double xx = 0, yy = 0, xy = 0, zz = 0; };

struct Principal { double s1, s2, s3; double angle; }; // s1 >= s2 >= s3; angle of s1 in plane
[[nodiscard]] Principal principal(const PlaneTensor& stress) noexcept;
[[nodiscard]] double vonMises(const PlaneTensor& stress) noexcept;
[[nodiscard]] double tresca(const PlaneTensor& stress) noexcept; // s1 - s3 of the three

// 3x3 (plane) or 4x4 (axisymmetric, xx yy xy zz) constitutive matrix.
[[nodiscard]] Eigen::Matrix4d elasticity(PlaneState state, double e, double nu) noexcept;
}

// core/model.hpp (additions)
struct PlaneAssignment {                 // REQ-024-01, 02, 06
    ElementTarget elements;              // groups of dimension 2
    PlaneState state = PlaneState::PlaneStress;
    std::string material;
    double thickness = 1.0;              // plane stress only
    QuadFormulation quad = QuadFormulation::IncompatibleModes;
};
struct ElementSide {                     // side k: vertices k, k+1 (mod n)
    ExternalId element = 0;
    int side = 0;
    friend bool operator==(const ElementSide&, const ElementSide&) = default;
};
enum class EdgeAxes : std::uint8_t { Global, NormalTangent }; // outward normal, tangent = z x n
struct EdgeLoad {                        // REQ-024-11: force per area
    std::vector<ElementSide> sides;
    EdgeAxes axes = EdgeAxes::Global;
    std::vector<Eigen::Vector2d> start;  // per side, at its first vertex
    std::vector<Eigen::Vector2d> end;    // per side, at its second vertex
};
struct EdgeSpring {                      // REQ-024-14: force / length / displacement
    std::vector<ElementSide> sides;
    EdgeAxes axes = EdgeAxes::Global;
    Eigen::Vector2d stiffness = Eigen::Vector2d::Zero();
};
struct NodalSpring {                     // REQ-024-14
    NodeTarget nodes;
    Eigen::Vector3d translational = Eigen::Vector3d::Zero(); // kx, ky, kz
    Eigen::Vector3d rotational = Eigen::Vector3d::Zero();    // where a rotation dof exists
};
struct PlaneInitialStrain {              // REQ-024-04
    ElementTarget elements;
    PlaneTensor strain;                  // eps_x, eps_y, gamma_xy, eps_theta
};
// Model gains: planeAssignments, edgeLoads, edgeSprings, nodalSprings,
// planeInitialStrains, and `inactive` (ElementIds): elements that take no
// part (the unassigned lines on region borders, REQ-024-10).
[[nodiscard]] Expected<std::vector<ElementIndex>>
resolve(const Mesh& mesh, const ElementTarget& target, int dimension); // groups of that dimension

// core/static_analysis.hpp (additions to StaticResult)
struct PlaneResult {                     // REQ-024-05; empty (count 0) for other elements
    std::uint8_t corners = 0;            // 3 or 4
    std::array<PlaneTensor, 4> stress{}; // at the element's corners (extrapolated)
    std::array<PlaneTensor, 4> strain{}; // total strains at the corners
    PlaneTensor centroidStress{};
};
// StaticResult: std::vector<PlaneResult> planes;            // per element
//               std::vector<Eigen::Vector3d> springForces;   // per node, force on the springs
//               std::vector<Eigen::Vector3d> springMoments;
//               std::optional<PlaneState> planeState;

// core/plane_fields.hpp
enum class PlaneQuantity : std::uint8_t {
    Sxx, Syy, Sxy, Szz, S1, S2, S3, VonMises, Tresca, Exx, Eyy, Gxy, Ezz };
enum class Averaging : std::uint8_t { Nodal, Element };
struct PlaneField {                      // one value per element corner, in PlaneScene order
    std::vector<float> values;
    Extreme min, max;                    // value, element, corner
};
[[nodiscard]] PlaneField planeField(const StaticResult& result, std::span<const ElementIndex> elements,
                                    std::span<const std::int32_t> group, // per element: its assignment
                                    PlaneQuantity quantity, Averaging averaging, int threads = 0);
[[nodiscard]] double planeValueAt(const StaticResult&, ElementIndex, const Eigen::Vector2d& xi,
                                  PlaneQuantity, Averaging, /*nodal tables*/ ...);

// setup/document.hpp (additions)
struct RegionEdgeTarget {                // REQ-024-10
    geom::EntityId region{};
    int loop = 0;                        // 0 outer, then holes
    int edge = 0;                        // index in the loop
    friend bool operator==(const RegionEdgeTarget&, const RegionEdgeTarget&) = default;
};
// Targets gains std::vector<RegionEdgeTarget> regionEdges (empty() and == cover it).
struct PlaneAssignmentItem { ItemId id{}; Targets targets; core::PlaneAssignment data; };
struct SpringItem {                      // not in a load case, like a support
    ItemId id{}; Targets targets;
    core::EdgeAxes axes = core::EdgeAxes::Global; // edges only
    Eigen::Vector3d translational = Eigen::Vector3d::Zero(); // nodes: force/length; edges: force/length^2
    Eigen::Vector3d rotational = Eigen::Vector3d::Zero();    // nodes only
};
struct EdgeLoad {                        // Action: pressure or traction on edges
    enum class Kind : std::uint8_t { Pressure, Traction } kind = Kind::Pressure;
    core::EdgeAxes axes = core::EdgeAxes::Global; // traction only
    Eigen::Vector2d start = Eigen::Vector2d::Zero(); // pressure: x = p
    Eigen::Vector2d end = Eigen::Vector2d::Zero();
    bool linear = false;                 // false: end = start
};
// Action gains EdgeLoad and core::PlaneInitialStrain; Item gains
// PlaneAssignmentItem and SpringItem.

// geom/drawing.hpp
// Derivation::Kind::Reversed: the loops of `entity` were reversed (MIRROR);
// edge i of a loop with n edges is now n - 1 - i.

// render/plane_scene.hpp
class PlaneScene {                       // REQ-024-17, 20
public:
    [[nodiscard]] std::span<const Vec3f> positions() const;     // per corner, relative to origin()
    [[nodiscard]] std::span<const Vec3f> displacements() const; // per corner
    [[nodiscard]] std::span<const std::uint32_t> triangles() const; // corner indices
    [[nodiscard]] std::span<const core::ElementIndex> elements() const; // per element, corner range
    [[nodiscard]] std::span<const core::NodeIndex> cornerNodes() const;
    [[nodiscard]] std::span<const std::uint32_t> edges() const; // element outlines
    [[nodiscard]] Vec3d origin() const;
};
[[nodiscard]] std::unique_ptr<PlaneScene> buildPlaneScene(const core::StaticResult&);
// result_picker: std::optional<PlanePick{element, xi, node}> pickPlane(scene, scale, camera, pixel);
// region_edge_pick: std::optional<setup-free RegionEdgePick{region, loop, edge}>
//     pickRegionEdge(const geom::Drawing&, const Camera&, const Vec2& pixel, double tolerancePx);
```

## 5. Dados e algoritmos

### 5.1 Elemento

- **Deformações.** ε = (εx, εy, γxy[, εθ]) = B u, com u = (u₁, v₁, …). No
  axissimétrico, x = r, εθ = u/r; a integração usa dV = 2π r dA, e as forças
  nodais do usuário são da volta inteira (REQ-024-01, 12).
- **D.** Plano de tensão: E/(1−ν²)[1 ν 0; ν 1 0; 0 0 (1−ν)/2], × t na
  integração. Plano de deformação: E/((1+ν)(1−2ν))[1−ν ν 0; ν 1−ν 0; 0 0
  (1−2ν)/2], por unidade de espessura. Axissimétrico: o 4×4 com a linha de
  εθ.
- **Tri3.** Uma quadratura de 1 ponto (exata nos planos); no axissimétrico,
  3 pontos (o termo u/r não é constante).
- **Quad4 padrão.** 2×2 Gauss.
- **Quad4 com modos incompatíveis (QM6, Taylor–Beresford–Wilson 1976).**
  Quatro GDL internos α: u_inc = (1−ξ²) α₁ + (1−η²) α₂ (e o mesmo em v). As
  derivadas dos modos usam o Jacobiano do centro J₀, com o fator det J₀ /
  det J; e o B_inc de cada ponto é **corrigido pela média ponderada pelo
  volume** (B_inc − ∫B_inc dV / V), o que dá ∫ B_inc dV = 0 e o patch test,
  nos três estados (no axissimétrico, o termo εθ dos modos também entra na
  média). Condensação estática no elemento: K = K_uu − K_uα K_αα⁻¹ K_αu, f
  igual. As cargas térmicas e iniciais entram nos dois blocos. Na
  recuperação, α = −K_αα⁻¹ (K_αu u − f_α), e as deformações incluem os
  modos.
- **Temperatura e deformação inicial.** σ = D (ε − ε₀). ε₀ = αΔT (1, 1, 0)
  no plano de tensão; no plano de deformação, ε₀ = (1+ν) αΔT (1, 1, 0) no
  plano e σz = ν(σx+σy) − E α ΔT; no axissimétrico, αΔT (1, 1, 0, 1). A
  deformação inicial do usuário soma a ε₀ (no plano de deformação, a parte
  fora do plano é zero). f = ∫ Bᵀ D ε₀ dV.
- **Peso próprio.** f = ∫ Nᵀ ρ g dV (só x e y de g; z ignorado).
- **Lados.** `PlaneData::sides[4]` guarda, por lado, a tração (início, fim,
  eixos) e a rigidez da mola (eixos). Integração de Gauss com 2 pontos
  (exata para a tração linear numa aresta reta; 3 no axissimétrico, pelo
  fator r). Normal para fora calculada dos vértices na ordem do elemento,
  com o sinal da área (os elementos da 021/022 são anti-horários, mas um
  importado horário também dá a normal certa). Mola: K_s = ∫ Nᵀ R ᵀ k R N
  ds (× 2π r no axissimétrico; no plano de deformação, por unidade de
  espessura).
- **Tensões nos nós do elemento.** Tri3: as do ponto. Quad4: dos 4 pontos
  de Gauss, extrapolação bilinear (ξ' = √3 ξ). Centroide: a média dos
  pontos.
- **Por que nos dados do elemento** (ADR 0023): o `assemble` paralelo por
  cor de nós já é seguro; dar aos lados um caminho próprio pediria outra
  coloração. Um lado de borda pertence a um só elemento.

### 5.2 Molas nos nós e eixo

- `NodalSpring` soma k à diagonal do sistema dos GDL livres (o padrão de
  esparsidade já tem a diagonal). Um GDL prescrito com mola: a mola não
  muda nada no sistema e a força nela entra nos resultados. Sem o GDL no nó
  (mola em θ sem viga): questão da verificação.
- Força na mola, por nó: k u (nos nós) + K_s u dos lados com mola,
  somadas no nó (`springForces`). A reação dos apoios não inclui as molas.
- Axissimétrico: nós com |x| ≤ 1e-9 × (tamanho do modelo) recebem u = 0
  prescrito automaticamente (REQ-024-13); a reação ali sai, como qualquer
  reação, mas o nó não entra em `supported`.

### 5.3 Validação (REQ-024-08, 09, 15, 16)

Por `PlaneAssignment`: material existe, E > 0, ν em (−1, 0,5) — no plano de
deformação e no axissimétrico, ν < 0,5 estrito; espessura > 0; elementos só
`Tri3`/`Quad4` (os outros 2D: "not supported until 028"); todos os nós com
z = 0 (tolerância 1e-9 × tamanho); no axissimétrico, x ≥ −tolerância. Um só
`PlaneState` entre as atribuições. Barras com atribuições 2D: só com
`PlaneStress`, e só `Truss2D`/`Beam2D`. `inactive` não precisa de dono.
`checkUnassigned` e `checkNode` passam a aceitar os nós de elementos 2D.
Molas: rigidez ≥ 0; lados que não existem; elementos que não são 2D.

### 5.4 Alvo por borda de região (REQ-024-10)

- **Guardado:** `{região, laço, lado}` no `Targets`. Segue a região pelo
  id: MOVE, ROTATE, SCALE, STRETCH e as alças não mudam índices. MIRROR
  inverte os laços: o comando de transformação emite
  `Derivation::Reversed`, e `followEntities` troca o lado i por n−1−i em
  todos os alvos dessa região. Booleanas e EXPLODE recriam regiões com ids
  novos: os alvos ficam `MissingEntity` (aviso no painel, como hoje).
- **Resolvido a cada análise** (`buildModel`): os nós da malha cujo
  `DrawingMeshMap::borders` tem `{região, laço, lado}`; os lados de
  elemento da região (`map->elements[e].entity == região`) com os dois
  vértices nesses nós. Um lado com índice fora do laço atual (a região
  perdeu arestas por uma edição) dá `UnknownEdge`. Uma borda sem nós dá
  `EntityNotMeshed`.
- **Variação linear:** a posição de cada vértice ao longo da borda, a
  fração s ∈ [0, 1] do comprimento de arco da curva da borda (projeção do
  nó na `edgeShape`), dá o valor; cada lado recebe os valores dos seus dois
  vértices. O "início" da borda é o início da aresta no sentido do laço.
- **Pressão:** tração NormalTangent (−p, 0) (positiva empurra para dentro).
- **Malha estruturada:** o mesher passa a pôr `loop = 0` e `edge` nos nós
  da borda, pelo lado (`side`) e a posição dos cantos (`LoopPlace`): cada
  nó de borda fica nas arestas cuja curva passa por ele (tolerância 1e-9 ×
  tamanho); um nó num vértice do laço fica nas duas.
- **Linhas sobre a borda:** os elementos de linha de uma entidade sem
  `BarAssignment` cujos nós estão todos em bordas de região vão para
  `Model::inactive` (não dão rigidez nem erro). Linhas sem atribuição fora
  das bordas continuam um erro.
- **Escolha no viewport:** no modo de escolha de borda (diálogos de carga
  de borda e de mola de borda, e um filtro "Region edges" na seleção), o
  `pickRegionEdge` dá o lado mais próximo do cursor, dentro de 6 px, entre
  as regiões visíveis; os lados escolhidos ficam destacados.

### 5.5 Resultados (REQ-024-17 a 20)

- `PlaneScene`: um canto por canto de elemento (não compartilhado), dois
  triângulos por `Quad4` (diagonal 0-2), arestas de contorno por elemento.
  100 mil `Quad4` → 400 mil cantos, ~12 MB na GPU.
- **Por elemento:** o valor do canto é o do elemento naquele nó. **Média
  nos nós:** a média, por nó e por grupo (o índice da `PlaneAssignment` do
  elemento), dos valores dos elementos do grupo que tocam o nó; os cantos
  recebem a média do seu grupo. As derivadas (principais, von Mises,
  Tresca) são calculadas **antes** da média (de cada tensor do elemento),
  como fazem os programas comerciais por padrão.
- Troca de grandeza ou média: `planeField` em várias threads, sem refazer a
  cena (NFR-024-01: ≤ 0,5 s).
- A consulta: `pickPlane` acha o triângulo sob o cursor na forma deformada,
  as coordenadas ξ e o nó mais próximo; o rótulo mostra o elemento, o nó, a
  grandeza (média e do elemento, interpoladas) e u, v.
- Extremos: entre os cantos, com o elemento e o nó.
- Forças nas molas: rótulos como as reações, ligados pela mesma opção.
- Grandezas no dock: as de deslocamento (já existem) e as de
  `PlaneQuantity`, só quando o resultado tem elementos 2D. Os nomes vêm do
  estado (σr, σz, τrz, σθ no axissimétrico).
- Tabela nova no painel de resultados: "Plane stresses" (por elemento, no
  centroide: σx, σy, τxy, σz, von Mises).

### 5.6 Arquivo de projeto versão 8 (REQ-024-22)

- Itens `planeAssignment` e `spring`; ações `edgeLoad` e
  `planeInitialStrain`; `targets.regionEdges` = `[[região, laço, lado], …]`.
- Malha: o mapa guarda as `borders` (por nó, a lista de origens), no mesmo
  bloco binário das outras tabelas.
- Resultado estático: `planes` (por elemento: cantos, 2 × 4 tensores, o do
  centroide; blob de doubles), `springForces`, `springMoments`,
  `planeState`.
- Migração v7 → v8: nada a converter (os campos novos têm padrão); o mapa
  da malha v7 sem `borders` abre com as bordas vazias, e os alvos de borda
  pedem um novo MESH (`EntityNotMeshed`).

### 5.7 `.vtu` (REQ-024-21)

CellData: `stress xx|yy|xy|zz [F/L²]`, `von Mises [F/L²]` (no centroide).
PointData: os mesmos, com a média nos nós (média de todos os elementos 2D
do nó, por atribuição quando há uma só, senão a de todos, documentado no
arquivo como "nodal average").

## 6. Fluxo

```
UI (Model ▸ Plane Regions…) → PlaneAssignmentItem → Document (undo)
UI (Edge load / Spring) → escolha de lados (pickRegionEdge) → LoadItem/SpringItem
MESH → MeshRunner → DrawingMeshMap (borders com loop/edge, também estruturada)
Run → AnalysisJob (011) → buildModel: regiões → PlaneAssignment;
      bordas → ElementSide + valores por vértice; linhas na borda → inactive
    → runLinearStatic: prepare (conjunto 2D, eixo, molas) → assemble paralelo
      → diagonal + molas → Cholesky → recover (tensões em paralelo)
    → AnalysisResult (planes, springForces)
Results → prepareResult (thread): buildPlaneScene + planeField
        → Viewport::setPlaneScene / setPlaneValues; troca de média → planeField só
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Região fora do plano XY, x < 0 no axissimétrico | Verificação recusa, com a atribuição e o elemento | REQ-024-08 |
| Estados misturados | Recusa, com as atribuições | REQ-024-09 |
| Barras em plano de deformação/axissimétrico | Recusa | REQ-024-15 |
| ν fora da faixa, E ≤ 0, t ≤ 0, sem material | Recusa | REQ-024-16 |
| Elemento 2D quadrático ou de outro tipo | Recusa: "Tri6/Quad8 come with 028" | REQ-024-01 |
| Elemento de área nula ou invertido (det J ≤ 0 num ponto) | Erro da análise com o elemento | REQ-024-16 |
| Mecanismo (sem apoio suficiente) | Recusa com o nó e a direção (011) | REQ-024-16 |
| Lado de região que não existe mais | `UnknownEdge`, item inválido | REQ-024-10 |
| Borda sem malha | `EntityNotMeshed` | REQ-024-10 |
| Segunda ordem ou flambagem com 2D | Recusa clara | — |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_plane_tensor` | unitário | REQ-024-05 | principais, von Mises, Tresca à mão, 1e-12 |
| `test_plane_element` | unitário | REQ-024-01, 02 | simetria, autovalores ≥ 0, 3 modos rígidos (1 no axissimétrico), condensação; 1 e N threads iguais (NFR-024-03) |
| `test_plane_patch` | verificação | REQ-024-03 | patch test em malha distorcida, 3 estados × 3 elementos, 1e-10 |
| `test_plane_loads` | unitário | REQ-024-04, 11, 14 | tração linear, pressão, peso, ΔT (barra impedida: σ = −EαΔT, 1e-10), deformação inicial, mola de borda (faixa em apoio elástico, à mão) |
| `test_elasticity_2d_benchmarks` | verificação | NFR-024-02 | flexão pura (exata com QM6, 1e-8), Cook (25,1, 1%; ver NFR-024-02), Kirsch (3,0, 3%), Lamé (2%) plano de deformação e axissimétrico, NAFEMS LE1 (92,7 MPa, 3%) |
| `test_plane_validation` | unitário | REQ-024-08, 09, 15, 16 | mensagens |
| `test_plane_mixed` | verificação | REQ-024-15 | chapa com `Beam2D` de enrijecedor contra a solução de referência (malha fina, ou a viga com a chapa equivalente) |
| `test_plane_fields` | unitário | REQ-024-17, 18 | média por grupo sem misturar, por elemento, extremos |
| `test_build_plane` | unitário | REQ-024-06, 10 a 14 | região → elementos; borda → lados (livre e estruturada); remalha muda os lados e a carga continua; MOVE e MIRROR; linhas na borda inativas |
| `test_follow_reversed` | unitário | REQ-024-10 | n−1−i |
| `test_plane_scene` | unitário | REQ-024-17, 19, 20 | cantos, triângulos, pick |
| `test_region_edge_pick` | unitário | REQ-024-10 | lado mais próximo |
| `test_plane_ui` (app_widgets) | unitário | REQ-024-06, 07, 17 a 20, 23 | diálogos, painel, dock, consulta, traduções |
| `test_project_v8` | unitário | REQ-024-22 | ida e volta; v7 abre |
| `test_vtu_plane` | unitário | REQ-024-21 | campos |
| `bench_elasticity_2d` | benchmark | NFR-024-01 | 100 mil `Quad4` ≤ 10 s; troca ≤ 0,5 s |
| Roteiro manual | manual | AC-9 | — |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Elementos de linha de borda (Line2) para as cargas e molas | Exigiria mudar a malha (elementos que não existem no desenho) e uma coloração a mais na montagem; os lados nos dados do elemento não pedem nada disso. |
| Alvo de borda por geometria (projeção dos nós na curva) | Funciona, mas é lento e frágil com tolerâncias; o mapa da malha já sabe as bordas. Fica como reserva dentro do mesher, só para a estruturada. |
| Guardar os lados de borda na própria região (como as opções de malha) | Misturaria dados de análise no `geom`; o alvo no documento segue o padrão da 010. |
| Q4 com integração reduzida e controle de hourglass | Precisa de parâmetro de estabilização; QM6 é exato em flexão pura e passa o patch test. |
| Média das tensões antes das derivadas (von Mises das médias) | Esconde picos em juntas de materiais; a média por grupo após as derivadas é o padrão dos programas comerciais. |
| Solver iterativo agora | O direto mede 4,4 s em 200 mil GDL; o iterativo fica na 025. |

## 10. Riscos e mitigação

- **Patch test do QM6 no axissimétrico** → a correção pela média ponderada
  pelo volume, testada antes do resto (T de núcleo primeiro); se falhar,
  os modos incompatíveis entram só nos termos do plano, documentado.
- **Malha estruturada sem `edge`** → a marcação nova no mesher, com teste
  próprio; a reserva geométrica fica no mesmo lugar.
- **Mudança de `MeshContext::map` para `DrawingMeshMap`** atinge a 010, a
  011 e o io → mudança mecânica de tipo, coberta pelos testes atuais.
- **Desenho 2D no modo resultado** (hoje o resultado substitui a malha) →
  a `PlaneLayer` desenha faces e arestas junto com a `ResultLayer`.
- **Memória dos resultados** (2 × 4 tensores por elemento) → ~260 bytes
  por elemento; 100 mil elementos, 26 MB: aceitável.

## 11. Novas dependências

Nenhuma.
