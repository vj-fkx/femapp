# Design — 025 elasticity-3d

Status: aprovado · Data: 2026-12-18
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

- **`core`** ganha o `SolidElement` (`Tet4`, `Wedge6`, `Pyramid5`, `Hex8`
  padrão e com modos incompatíveis), uma formulação a mais no `assemble`
  paralelo da 006, no molde do `PlaneElement` da 024: as cargas e as molas
  de face **viajam nos dados do elemento** (as faces do elemento com algo),
  como as de borda da 024 (ADR 0023). O tensor 3D e suas derivadas ficam em
  `solid.hpp`. O `StaticResult` ganha as tensões por elemento 3D (`solids`)
  e o relatório do solver. `solid_fields.hpp` dá os valores por canto de
  elemento, como `plane_fields.hpp`.
- **Solver iterativo próprio** (`IterativeSolver`, ADR 0024): gradientes
  conjugados com Jacobi por blocos nodais, matriz cheia em CSR, produto e
  reduções em paralelo com TBB; progresso por iteração e cancelamento.
  `runLinearStatic` escolhe direto ou iterativo pela opção (automática por
  padrão).
- **`core::mesh_surface`** ganha o casamento de faces por nós e o
  crescimento de uma escolha de faces pelo ângulo entre normais.
- **`setup`** ganha o alvo **face de elemento** (`FaceTarget{elemento,
  face}`), o item `SolidAssignmentItem`, as ações `FaceLoad` e
  `SolidInitialStrain`; o `SpringItem` da 024 passa a aceitar faces. O
  `buildModel` leva grupos de superfície às faces dos elementos 3D pelos nós
  e os alvos de face aos nós (apoios); os elementos 2D e de linha sem
  atribuição de uma malha com elementos 3D ficam inativos. As configurações
  da análise ganham o solver.
- **`render`** reaproveita a `PlaneScene`/`PlaneLayer` da 024: a
  `SolidScene` é a superfície externa (um canto por canto de face, com o
  canto do elemento de cada um); o `CutScene` é a seção do plano de corte
  (triângulos com pesos entre cantos de elemento), calculada na CPU; a
  `PlaneLayer` ganha um plano de recorte (descarte no fragment shader). O
  picker ganha a escolha de face de elemento 3D e o destaque das faces.
- **`app`**: atribuição 3D, escolha de faces (com a extensão por ângulo),
  carga e mola de face, solver nas configurações, progresso com iteração e
  resíduo, grandezas 3D no dock, plano de corte, consulta e tabelas.
- **`io`**: projeto versão 9; o `.vtu` com as tensões 3D.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20, Eigen, TBB (já usados) e Qt Widgets. |
| GPU somente via QRhi (§3) | Sim | Reaproveita os shaders `plane.*` com um uniforme de recorte; o corte é calculado na CPU (ADR 0024), sem compute nem geometria. |
| Camadas / `core` sem Qt (§4) | Sim | Elementos, solver, tensões, campos, casamento de faces em `core`; alvos em `setup`; `render` conhece só `core`. |
| Correção numérica (§5) | Sim | Patch tests, modos rígidos, simetria, iterativo = direto, benchmarks com tolerâncias (NFR-025-02). |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova (ADR 0024). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| core | `include/fem/core/solid.hpp`, `solid.cpp` | novo | `SolidTensor`, principais (autovalores 3×3), von Mises, Tresca, D 6×6 (REQ-025-01, 21) |
| core | `include/fem/core/solid_element.hpp`, `solid_element.cpp` | novo | `SolidData`, `SolidFace`, `SolidElement` (K, f, modos incompatíveis condensados, faces com carga e mola), `solidResult`, `faceSpringForces` (REQ-025-01 a 05, 11, 13) |
| core | `include/fem/core/iterative_solver.hpp`, `iterative_solver.cpp` | novo | `IterativeSolver` (PCG, Jacobi por blocos, TBB, progresso, cancelamento, curvatura) (REQ-025-16, 18, 19) |
| core | `include/fem/core/model.hpp`, `model.cpp` | alterado | `SolidAssignment`, `ElementFace`, `FaceLoad`, `FaceSpring`, `SolidInitialStrain` (REQ-025-04, 06, 11, 13) |
| core | `model_validation.cpp`, `detail/model_validation.hpp` | alterado | Checagens 3D: material, ν < 0,5, só formas lineares, jacobiano, chapa em 2D de malha 3D, vigas/cascas com nó de sólido, 3D sem atribuição (aviso) (REQ-025-05, 07, 08, 15) |
| core | `static_analysis.cpp`, `detail/static_stages.hpp`, `include/fem/core/static_analysis.hpp` | alterado | Conjunto 3D no `prepare`, escolha do solver, recuperação das tensões 3D, `StaticResult::solids`, `SolverReport`; `StaticOptions::solver` (REQ-025-17, 20, 21) |
| core | `include/fem/core/run_control.hpp` | alterado | `RunProgress::residual` (REQ-025-18) |
| core | `include/fem/core/solid_fields.hpp`, `solid_fields.cpp` | novo | `SolidCorners`, `solidField` (média por atribuição ou por elemento), `solidValueAt` (REQ-025-21) |
| core | `include/fem/core/result_sampling.hpp`, `result_sampling.cpp` | alterado | `Syz`, `Szx`, `Gyz`, `Gzx` no `ResultQuantity`; `isSolidQuantity` (REQ-025-21) |
| core | `include/fem/core/mesh_surface.hpp`, `mesh_surface.cpp` | alterado | `FaceIndex` (faces por vértices ordenados → elemento, face), `matchFaces`, `growFaces` (REQ-025-09, 10) |
| core | `second_order.cpp`, `buckling.cpp` | alterado | Recusam modelos com elementos 3D |
| setup | `include/fem/setup/document.hpp`, `document.cpp` | alterado | `FaceTarget`, `Targets::faces`; `SolidAssignmentItem`; ações `FaceLoad`, `core::SolidInitialStrain`; `SpringItem` com faces (REQ-025-06, 09, 11 a 14) |
| setup | `include/fem/setup/analysis_settings.hpp` | alterado | `SolverChoice`, tolerância, iterações (REQ-025-17) |
| setup | `build.hpp`, `build.cpp`, `editing.cpp`, `convert.cpp`, `follow_entities.cpp` | alterado | Grupos de superfície → faces; faces → nós (apoios); inativos; questões `UnmatchedFaces`, `StaleFaces` (REQ-025-07 a 14) |
| setup | `analysis.cpp` | alterado | Opções do solver para o `core` (REQ-025-17) |
| render | `include/fem/render/solid_scene.hpp`, `solid_scene.cpp` | novo | `buildSolidScene` (superfície externa por canto, canto do elemento de cada vértice) (REQ-025-22) |
| render | `include/fem/render/cut_scene.hpp`, `cut_scene.cpp` | novo | `CutPlane`, `buildCutScene` (seção, pesos entre cantos), `cutValues` (REQ-025-23) |
| render | `plane_layer.*`, `shaders/plane.frag`, `viewport.*`, `scene_renderer.*` | alterado | Recorte por plano; camadas da superfície e da seção; `setSolidScene`, `setCutScene`, `setClipPlane` (REQ-025-22, 23) |
| render | `include/fem/render/face_pick.hpp`, `face_pick.cpp` | novo | Face 3D sob o cursor (superfície externa) e destaque das faces escolhidas (REQ-025-09) |
| app | `solid_text.hpp/.cpp` | novo | Nomes: formulação do `Hex8`, solver, grandezas 3D, questões (REQ-025-27) |
| app | `model_dialogs.*`, `fields.*`, `model_tree.*`, `property_panel.*`, `symbol_builder.cpp`, `model_controller.*`, `main_window.*`, `check_issues.cpp` | alterado | Atribuição 3D, escolha de faces, carga e mola de face, alvos, verificação (REQ-025-06 a 14) |
| app | `analysis_dialog`/configurações, `analysis_text.cpp`, `analysis_report` | alterado | Solver, iteração e resíduo no progresso, relatório (REQ-025-17, 18, 20) |
| app | `result_view.*`, `result_display_settings.*`, `result_display_bar.*`, `results_model.*`, `results_panel.*`, `view_state.cpp` | alterado | Grandezas 3D, plano de corte, consulta, tabelas (REQ-025-21 a 24) |
| io | `project.hpp`, `project_migration.cpp`, `project_model.*`, `project_results.cpp`, `binary_format.hpp`, `vtu_export.cpp` | alterado | Versão 9; `.vtu` (REQ-025-25, 26) |
| tests | `unit/core/test_solid_*.cpp`, `test_iterative_solver.cpp`, `test_elasticity_3d_benchmarks.cpp`, `unit/setup/test_build_solid.cpp`, `unit/render/test_solid_scene.cpp`, `test_cut_scene.cpp`, `unit/app*/test_solid_*.cpp`, `unit/io/test_project_solid.cpp`, `perf/bench_elasticity_3d.cpp` | novo | §8 |

## 4. Interfaces públicas

```cpp
// core/solid.hpp
namespace fem::core {
enum class HexFormulation : std::uint8_t { IncompatibleModes, Standard };
struct SolidTensor { double xx = 0, yy = 0, zz = 0, xy = 0, yz = 0, zx = 0; }; // strains: engineering shear
struct Principal3 { double s1, s2, s3; };           // s1 >= s2 >= s3
[[nodiscard]] Principal3 principal(const SolidTensor& s) noexcept;   // closed-form 3x3 eigenvalues
[[nodiscard]] double vonMises(const SolidTensor& s) noexcept;
[[nodiscard]] double tresca(const SolidTensor& s) noexcept;
[[nodiscard]] Eigen::Matrix<double, 6, 6> elasticity3d(double e, double nu) noexcept;
}

// core/model.hpp (additions)
struct SolidAssignment {               // REQ-025-06
    ElementTarget elements;            // groups of dimension 3
    std::string material;
    HexFormulation hex = HexFormulation::IncompatibleModes;
};
struct ElementFace {                   // local face as in elementFaces(family)
    ExternalId element = 0;
    int face = 0;
    friend bool operator==(const ElementFace&, const ElementFace&) = default;
};
enum class FaceAxes : std::uint8_t { Global, NormalTangent };
struct FaceLoad {                      // REQ-025-11: force per area, uniform
    std::vector<ElementFace> faces;
    enum class Kind : std::uint8_t { Pressure, Traction } kind = Kind::Pressure;
    Eigen::Vector3d value = Eigen::Vector3d::Zero(); // pressure: x = p (positive inward)
};
struct FaceSpring {                    // REQ-025-13: force / area / displacement
    std::vector<ElementFace> faces;
    FaceAxes axes = FaceAxes::Global;  // NormalTangent: x normal, y = z tangential (isotropic in the face)
    Eigen::Vector3d stiffness = Eigen::Vector3d::Zero();
};
struct SolidInitialStrain { ElementTarget elements; SolidTensor strain; }; // REQ-025-04
// Model gains: solidAssignments, faceLoads, faceSprings, solidInitialStrains
// (nodalSprings and inactive from 024 are reused).

// core/solid_element.hpp
struct SolidFace {                     // what acts on one face of the element
    Eigen::Vector3d traction = Eigen::Vector3d::Zero(); // global, per area
    double pressure = 0.0;             // positive inward, per area
    FaceAxes springAxes = FaceAxes::Global;
    Eigen::Vector3d spring = Eigen::Vector3d::Zero();
    [[nodiscard]] bool loaded() const noexcept;
    [[nodiscard]] bool sprung() const noexcept;
};
struct SolidData {                     // per element; empty for the others
    bool active = false;
    double e = 0, nu = 0, alpha = 0, density = 0;
    HexFormulation hex = HexFormulation::IncompatibleModes;
    double deltaT = 0.0;
    SolidTensor initialStrain;
    Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
    std::array<SolidFace, 6> faces{};
};
class SolidElement final : public ElementFormulation { /* as PlaneElement */ };
struct SolidResult {                   // REQ-025-21; corners 0 for other elements
    std::uint8_t corners = 0;          // 4, 5, 6 or 8
    std::array<SolidTensor, 8> stress{};
    std::array<SolidTensor, 8> strain{};
    SolidTensor centroidStress{};
};
[[nodiscard]] SolidResult solidResult(const ElementNodes&, const SolidData&,
                                      std::span<const Eigen::Vector3d> displacements);
[[nodiscard]] std::vector<Eigen::Vector3d> faceSpringForces(const ElementNodes&, const SolidData&,
                                      std::span<const Eigen::Vector3d> displacements); // per vertex

// core/iterative_solver.hpp (ADR 0024)
struct IterativeOptions {
    double tolerance = 1e-8;           // ||r|| / ||b||
    int maxIterations = 0;             // 0: max(1000, 10 * cbrt(n)^2) as in the design note
    int threads = 0;
    RunControl control{};              // reports Solution with iteration and residual
};
struct IterativeReport { int iterations = 0; double residual = 0.0; bool converged = false; };
class IterativeSolver final : public LinearSolver {
public:
    explicit IterativeSolver(IterativeOptions options, int blockSize = 3);
    Expected<void> factorize(const SparseMatrix& lowerTriangle) override; // builds CSR + block Jacobi
    Expected<Eigen::VectorXd> solve(const Eigen::VectorXd& rhs) const override;
    [[nodiscard]] const IterativeReport& report() const noexcept;
    [[nodiscard]] std::optional<std::int32_t> suspectEquation() const noexcept; // on pᵀKp <= 0 / stagnation
};

// core/static_analysis.hpp (additions)
enum class SolverKind : std::uint8_t { Auto, Direct, Iterative };
// StaticOptions gains: SolverKind solver = Auto; double tolerance = 1e-8; int maxIterations = 0;
struct SolverReport {                  // REQ-025-20
    SolverKind used = SolverKind::Direct; // Direct or Iterative
    std::int64_t dofs = 0;
    int iterations = 0;
    double residual = 0.0;
    double assembly = 0, factorization = 0, solution = 0, recovery = 0; // seconds
};
// StaticResult gains: std::vector<SolidResult> solids; std::vector<std::int32_t> solidGroup;
//                     SolverReport solver;
inline constexpr std::int64_t kIterativeThreshold = /* measured in T05, about 150000 */;

// core/run_control.hpp: RunProgress gains `double residual = -1.0`.

// core/result_sampling.hpp: ResultQuantity gains Syz, Szx, Gyz, Gzx after Ezz
// (kResultQuantityCount 30); isSolidQuantity(q): those four.

// core/solid_fields.hpp
struct SolidCorners { std::vector<ElementIndex> elements; std::vector<std::uint32_t> offsets;
                      std::vector<NodeIndex> nodes; };   // as PlaneCorners
[[nodiscard]] SolidCorners solidCorners(const StaticResult&);
struct SolidField { ResultQuantity quantity; Averaging averaging; std::vector<float> values;
                    PlaneExtreme min, max; };
[[nodiscard]] SolidField solidField(const StaticResult&, const SolidCorners&, ResultQuantity,
                                    Averaging, int threads = 0);
[[nodiscard]] std::optional<double> solidCornerValue(const StaticResult&, ElementIndex, int corner,
                                    ResultQuantity);

// core/mesh_surface.hpp (additions)
struct FaceRef { ElementIndex element = 0; std::uint8_t face = 0; };
class FaceIndex {                      // faces of the 3D elements by sorted vertex nodes
public:
    explicit FaceIndex(const Mesh& mesh);
    [[nodiscard]] std::optional<FaceRef> find(std::span<const NodeIndex> vertices) const; // outer first
    [[nodiscard]] bool isOuter(FaceRef) const;
};
// REQ-025-09: the outer faces reached from `seeds` across edges where the
// normals differ by at most `maxAngle` (radians).
[[nodiscard]] std::vector<FaceRef> growFaces(const Mesh& mesh, const MeshSurface& surface,
                                             std::span<const FaceRef> seeds, double maxAngle);

// setup/document.hpp (additions)
struct FaceTarget { core::ExternalId element = 0; int face = 0; auto operator<=>(...) = default; };
// Targets gains std::vector<FaceTarget> faces (stale with meshGeneration, like elements).
struct SolidAssignmentItem { ItemId id{}; Targets targets; core::SolidAssignment data; };
struct FaceLoad { core::FaceLoad::Kind kind = Pressure; Eigen::Vector3d value = Zero(); }; // Action
// Action gains FaceLoad and core::SolidInitialStrain; Item gains SolidAssignmentItem.
// SpringItem: `axes` maps to FaceAxes for faces; stiffness per area on faces.

// setup/analysis_settings.hpp
enum class SolverChoice : std::uint8_t { Auto, Direct, Iterative };
// AnalysisSettings gains: SolverChoice solver = Auto; double solverTolerance = 1e-8; int solverIterations = 0;

// render/solid_scene.hpp
// A PlaneScene of the outer faces of the 3D elements with a result; per
// vertex, the element corner it shows (an index into SolidCorners).
[[nodiscard]] std::shared_ptr<const PlaneScene> buildSolidScene(const core::StaticResult&,
                                                                const core::SolidCorners&);
// render/cut_scene.hpp
struct CutPlane { Eigen::Vector3d point; Eigen::Vector3d normal; };
class CutScene {                       // triangles of the section; per vertex
public:                                // two element corners and a weight
    const PlaneScene& scene() const;   // positions and displacements interpolated
    std::span<const std::array<std::uint32_t, 2>> corners() const;
    std::span<const float> weights() const;
};
[[nodiscard]] std::shared_ptr<const CutScene> buildCutScene(const core::StaticResult&,
                     const core::SolidCorners&, const CutPlane&, const std::atomic<bool>* cancel);
[[nodiscard]] std::shared_ptr<const std::vector<float>> cutValues(const CutScene&,
                                                                  const core::SolidField&);
// Viewport gains setSolidScene/setSolidValues, setCutScene/setCutValues,
// setClipPlane(std::optional<CutPlane>), pickSolidAt, setFaceHighlight,
// a face pick mode (signal faceClicked(FacePick, additive)).
```

## 5. Dados e algoritmos

### 5.1 Elemento

- **Deformações.** ε = (εx, εy, εz, γxy, γyz, γzx) = B u, u = (u₁, v₁, w₁,
  …). D isotrópico 6×6. Ordem dos nós e das faces: a da Gmsh
  (`elementFaces`, normais para fora).
- **Tet4:** 1 ponto. **Wedge6:** triângulo de 3 pontos × Gauss 2 na
  espessura. **Pyramid5:** funções racionais (Bedrosian) com o ápice em
  ζ = 1, integradas num hexaedro colapsado (Gauss 2×2×2 em (ξ, η, ζ) com o
  mapeamento de Duffy; o termo racional é bem definido nos pontos
  interiores). **Hex8 padrão:** 2×2×2.
- **Hex8 com modos incompatíveis (Wilson–Taylor 3D):** nove GDL internos,
  (1−ξ²), (1−η²), (1−ζ²) em cada direção; derivadas com o J₀ do centro e o
  fator det J₀ / det J; **B dos modos corrigido pela média no volume** (como
  o QM6 da 024), o que passa o patch test em malha distorcida; condensação
  estática no elemento (K 33×33 → 24×24); recuperação α = −K_αα⁻¹(K_αu u −
  f_α).
- **Temperatura, deformação inicial, peso:** ε₀ = αΔT (1, 1, 1, 0, 0, 0) +
  a deformação inicial; f = ∫ Bᵀ D ε₀ dV; f = ∫ Nᵀ ρ g dV.
- **Faces:** `SolidData::faces[6]` por face local. Gauss na face (3 pontos
  no triângulo, 2×2 no quadrilátero); normal de cada ponto pelo produto das
  derivadas da face (quadrilátero empenado correto). Pressão: −p n;
  tração: o vetor global. Mola: K_s = ∫ Nᵀ R ᵀ k R N dA, com R a base (n,
  t₁, t₂) no `NormalTangent` (k = (kn, kt, kt)).
- **Jacobiano:** det J ≤ 0 num ponto → erro nomeando o elemento (REQ-025-05).
- **Tensões nos cantos:** Hex8 dos 8 pontos por extrapolação trilinear
  (ξ' = √3 ξ); Tet4 a do ponto; Wedge6 dos 6 pontos (linear no triângulo,
  linear na espessura); Pyramid5 a média dos pontos nos cinco (constante,
  documentado). Centroide: a média dos pontos.

### 5.2 Solver (ADR 0024)

- `factorize`: do triângulo inferior (`SparseMatrix` coluna) para CSR cheio
  por linhas (simétrico), em paralelo por blocos de linhas; inversas 3×3
  dos blocos nodais da diagonal (os GDL de um nó são consecutivos no
  `DofMap`; um nó com 1 ou 2 GDL livres usa o bloco menor). Um bloco não
  positivo definido → o mesmo erro de mecanismo do direto, com o GDL.
- `solve`: PCG clássico. SpMV por blocos de linhas com `tbb::parallel_for`;
  produtos internos com `tbb::parallel_reduce` sobre blocos de tamanho fixo
  (4096) somados em ordem (determinístico por número de threads). Parada
  ‖r‖ ≤ tol ‖b‖. A cada iteração: o cancelamento; a cada 0,2 s: o
  progresso (`Solution`, iteração, resíduo relativo). pᵀKp ≤ 0 → falha
  "indefinite" com `suspectEquation` = o maior |p|; estagnação (resíduo sem
  cair 1e-3 em 2000 iterações) → falha "no convergence" com o resíduo.
- **Máximo de iterações:** 0 = automático, max(2000, 20 · n^(1/3)·10).
- **Escolha automática:** iterativo se houver elementos 3D ativos e
  GDL livres ≥ `kIterativeThreshold` (medido no T05; ponto de cruzamento
  dos dois solvers no benchmark, arredondado).
- **Mensagens:** mecanismo pelo direto como hoje; pelo iterativo, "The
  model may be a mechanism near node N, direction D (the iterative solver
  found no positive stiffness there)". Falta de convergência: "The iterative
  solver did not converge in N iterations (residual R). Check the supports
  and the mesh, or choose the direct solver."
- `SolverReport`: tempos medidos em `runLinearStatic` por etapa.

### 5.3 Faces e alvos (REQ-025-09 a 14)

- **Guardado:** `FaceTarget{elemento externo, face local}` com o
  `meshGeneration` dos `Targets` (desatualizado depois de reimportar, como
  os alvos por elemento hoje). Grupos de superfície pelo nome (`GroupTarget`
  com dimensão 2).
- **Resolvido no `buildModel`:** grupo de superfície → para cada elemento 2D
  do grupo, seus vértices → `FaceIndex::find` (preferindo a face externa);
  as que não casam contam na questão `UnmatchedFaces` (aviso, com o grupo).
  Faces → nós (os vértices e os nós de ordem alta), para apoios, recalques
  e molas de nó.
- **Escolha no viewport:** o modo de escolha de faces (diálogos de carga e
  mola de face, apoios com faces), `pickFace` dá a face externa visível sob
  o cursor (raio contra os triângulos da superfície, a mais próxima);
  Shift/Ctrl acrescenta; a opção "Extend by angle" (com o ângulo, padrão
  30°) aplica `growFaces` à escolha. Destaque das faces escolhidas por uma
  camada de triângulos com cor lisa.
- **Inativos:** numa malha com elementos 3D, os elementos 2D e de linha sem
  atribuição vão para `Model::inactive` (os 3D sem atribuição também, com
  o aviso REQ-025-08).

### 5.4 Resultados (REQ-025-21 a 24)

- `SolidCorners`: elementos com `SolidResult`, cantos na ordem local.
  `solidField`: por elemento ou média por nó e grupo (atribuição), as
  derivadas antes da média, como na 024. Em paralelo.
- `SolidScene`: as faces externas (`extractSurface` com só os elementos com
  resultado), um vértice por canto de face, com o canto do elemento;
  triângulos (quadrilátero em dois). Valores: `values[vertexCorner]`.
- **Plano de corte:** normal X/Y/Z ou um eixo do UCS, posição pelo valor ou
  pelo arraste (a alça do plano no viewport: um retângulo translúcido do
  tamanho da caixa do modelo). `buildCutScene` numa thread (o
  `ResultView` cancela o anterior): para cada elemento cuja caixa cruza o
  plano, os cantos divididos em tetraedros (Hex8: 6; Wedge6: 3; Pyramid5:
  2; Tet4: 1), a seção de cada tetraedro (marching tetrahedra), vértices com
  dois cantos do elemento e o peso; deslocamentos interpolados para a
  deformada. A superfície externa é recortada do lado positivo
  (`setClipPlane`: descarte no fragment shader com a posição
  não deformada). A troca de grandeza: `cutValues` só.
- **Consulta:** `pickSolidAt` contra a superfície e a seção; o painel de
  propriedades mostra o elemento, o centroide e os cantos (σ, von Mises).
- **Tabelas:** "Solid stresses" (por elemento, no centroide: σx, σy, σz,
  τxy, τyz, τzx, von Mises) e as forças nas molas (já da 024).

### 5.5 Projeto versão 9 (REQ-025-26)

Itens `solidAssignment`; ações `faceLoad`, `solidInitialStrain`;
`targets.faces` = `[[elemento, face], …]`; `analysis.solver`,
`solverTolerance`, `solverIterations`; resultado estático: `solids` (blob
de cantos + 17 tensores por elemento), `solidGroup`, `solver` (relatório),
só quando existem. Migração v8 → v9: nada a converter.

### 5.6 `.vtu` (REQ-025-25)

CellData: `stress xx|yy|zz|xy|yz|zx [F/L²]`, `von Mises` (centroide) para
os 3D; os 2D da 024 continuam com os seus nomes. PointData: as médias nos
nós (todos os elementos 3D do nó).

## 6. Fluxo

```
Import mesh (004) → grupos de volume/superfície
UI (Model ▸ Assign Solids…) → SolidAssignmentItem
UI (Face load / spring / support) → grupos ou faces (pickFace + growFaces)
Run → AnalysisJob → buildModel: grupos → elementos/faces; faces → nós; inativos
    → runLinearStatic: prepare (conjunto 3D) → assemble paralelo
      → escolha (auto) → SparseCholesky | IterativeSolver (progresso, Cancel)
      → recover (tensões 3D em paralelo) → SolverReport
Results → prepareResult (thread): buildSolidScene + solidField
        → Viewport::setSolidScene/Values; corte → buildCutScene (thread) → setCutScene, setClipPlane
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Elemento 3D quadrático | Recusa: "Tet10/Hex20 come with 028" | REQ-025-01 |
| det J ≤ 0 | Erro com o elemento | REQ-025-05 |
| ν ≥ 0,5, E ≤ 0, sem material | Recusa | REQ-025-06 |
| Chapa atribuída a 2D de malha 3D | Recusa com o grupo | REQ-025-07 |
| 3D sem atribuição | Aviso com a contagem e um grupo; inativos | REQ-025-08 |
| Face de grupo sem elemento 3D | Aviso `UnmatchedFaces` | REQ-025-10 |
| Alvo de face de outra malha | `StaleFaces` (como os elementos) | REQ-025-14 |
| Viga/casca com nó de sólido | Recusa com o nó | REQ-025-15 |
| Iterativo sem convergir / indefinido | Falha com o resíduo / o nó provável | REQ-025-19 |
| Cancelado | Como hoje (011) | REQ-025-18 |
| Segunda ordem ou flambagem com 3D | Recusa clara | — |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_solid_tensor` | unitário | REQ-025-21 | principais, von Mises, Tresca à mão, 1e-12 |
| `test_solid_element` | unitário | REQ-025-01, 02, 04, 05 | simetria, 6 modos rígidos, autovalores ≥ 0, condensação, faces (resultante exata), ΔT, det J |
| `test_solid_patch` | verificação | REQ-025-03 | patch em malha distorcida e mista, 5 formulações, 1e-10 |
| `test_iterative_solver` | unitário | REQ-025-16, 18, 19, NFR-025-03 | = direto 1e-6; 1 e N threads; progresso; cancelamento; indefinido; sem convergir |
| `test_solid_analysis` | unitário | REQ-025-07, 08, 13, 15, 17, 20 | inativos, molas, treliça e viga, escolha do solver, relatório |
| `test_elasticity_3d_benchmarks` | verificação | NFR-025-02 | flexão (exata 1e-8 com modos incompatíveis), Lamé 3D 2%, esfera 2%, LE10 3%, bloco aquecido 1e-10 |
| `test_solid_fields` | unitário | REQ-025-21 | média por grupo, por elemento, extremos |
| `test_face_index` | unitário | REQ-025-09, 10 | casamento, externo primeiro, `growFaces` |
| `test_build_solid` | unitário | REQ-025-06 a 14 | grupos → faces; aviso; faces → nós; inativos; desatualizado |
| `test_solid_scene`, `test_cut_scene` | unitário | REQ-025-22, 23 | superfície; seção de um cubo (área, valores lineares exatos) |
| `test_solid_ui` (app_widgets) | unitário | REQ-025-06, 09, 17, 18, 21 a 24, 27 | diálogos, escolha, dock, corte, consulta, traduções |
| `test_project_solid` | unitário | REQ-025-25, 26 | ida e volta; v8 abre; `.vtu` |
| `bench_elasticity_3d` | benchmark | NFR-025-01 | 1 milhão de GDL, tempos e memória |
| Roteiro manual | manual | AC-9 | — |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Elementos de face (Tri3/Quad4) para cargas e molas | Exigiria uma coloração a mais e elementos na malha; as faces nos dados do elemento seguem a ADR 0023. |
| Hex8 com integração reduzida e hourglass | Parâmetro de estabilização; os modos incompatíveis passam o patch test e são exatos em flexão. |
| Uma `SolidScene` e uma camada próprias | O formato da `PlaneScene` (canto, deslocamento, valor) serve igual; menos código e shaders. |
| Corte na GPU | ADR 0024. |
| Solver do Eigen / externo | ADR 0024. |

## 10. Riscos e mitigação

- **Convergência do Jacobi por blocos em 1 milhão de GDL** → medir cedo
  (T05); se passar de ~10 min, trocar para o IC(0) no mesmo lugar e
  registrar; a meta de 60 s é da 038.
- **Patch test da pirâmide** → as funções racionais reproduzem campos
  lineares; teste antes do resto; se falhar, a quadratura sobe.
- **Memória do resultado** (17 tensores por elemento, ~0,9 kB) → 330 mil
  elementos, ~300 MB: aceitável; se pesar, os cantos passam a float.
- **Corte em malha grande ao arrastar** → só os elementos cuja caixa
  cruza, em paralelo, com cancelamento do anterior.
- **Faces de grupo em malhas com nós duplicados** → `FaceIndex` pelos índices
  de nó; nós duplicados não casam e entram no aviso.

## 11. Novas dependências

Nenhuma.
