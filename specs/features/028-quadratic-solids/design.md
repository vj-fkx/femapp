# Design — 028 quadratic-solids

Status: aprovado · Data: 2026-12-22
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

1. **core:** um caminho isoparamétrico genérico (`detail/quadratic_continuum`)
   monta a rigidez, as cargas e as tensões de qualquer tipo com funções de
   forma, a partir de `evaluateGeometry` e `quadrature` (que já existem). O
   `PlaneElement` e o `SolidElement` mandam para ele os tipos quadráticos e
   guardam o código atual dos lineares (modos incompatíveis, `Pyramid5`).
   Falta só a `Pyramid13` em `shape_functions.cpp`.
2. **Resultados por nó do elemento (ADR 0027):** `PlaneResult` e
   `SolidResult` (arrays fixos de 4 e 8 cantos por elemento, inclusive nas
   barras) dão lugar a tabelas planas com deslocamento por elemento
   (`ElementTensors`), com os valores em todos os nós do elemento. Os
   "cantos" de `PlaneCorners`/`SolidCorners` e das cenas passam a ser os nós
   do elemento.
3. **Recuperação das tensões:** calculadas nos pontos de Gauss reduzidos
   (os pontos de superconvergência dos quadráticos) e levadas aos nós pelas
   funções lineares dos vértices; as mesmas para as duas integrações.
4. **mesher:** um passo final do `meshDrawing`, `elevateToQuadratic`, cria
   um nó no meio de cada aresta única da malha já unida (logo partilhado por
   todos os itens) e troca os tipos; os mapas ganham os nós novos.
5. **geom/app:** o ajuste `MeshSettings::order` do desenho, o comando
   `MESHORDER` e Tools ▸ Mesh Order; a escolha da integração nas atribuições.
6. **render:** as faces e bordas quadráticas subdivididas na geração dos
   buffers (nível 2 sempre: os próprios nós de meio; nível 4 abaixo de um
   limite de faces), nas cenas da malha, dos resultados e do corte.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 e Eigen, já usados. |
| GPU somente via QRhi (§3) | Sim | Só mais triângulos nos buffers existentes; nenhum shader novo. |
| Camadas / `core` sem Qt (§4) | Sim | Elementos no `core`, elevação no `mesher`, ajuste no `geom`. |
| Correção numérica (§5) | Sim | Patch tests, taxas de convergência e Cook, LE1, LE10, Lamé (§8). |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova; reusa funções de forma, quadraturas, `evaluateGeometry` e a montagem. |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| core | `shape_functions.cpp` | alterado | `Pyramid13` (REQ-028-02) |
| core | `include/fem/core/element_integration.hpp` | novo | `Integration`, regras por tipo, pontos de recuperação (03, 18) |
| core | `detail/quadratic_continuum.hpp/.cpp` | novo | B, D, rigidez, cargas de corpo/temperatura/deformação inicial, bordas e faces, tensões, para 2D (3 estados) e 3D (01–06, 18) |
| core | `plane_element.*`, `solid_element.*` | alterado | despacho para os quadráticos; `PlaneData::integration`, `SolidData::integration`; `faces` do `SolidData` até 6 com nós de face quadráticos (01–06) |
| core | `include/fem/core/element_tensors.hpp` | novo | `ElementTensors` (ADR 0027) (18) |
| core | `static_analysis.hpp/.cpp`, `plane_fields.*`, `solid_fields.*`, `result_sampling.*` | alterado | resultados em `ElementTensors`; os "cantos" viram nós do elemento; média com os nós de meio (18, 19) |
| core | `model.hpp` | alterado | `PlaneAssignment::integration`, `SolidAssignment::integration` (10) |
| core | `model_validation.cpp` | alterado | tipos aceitos; jacobiano nos pontos e nos nós; malha não conforme; mensagem da reduzida singular (07–09, 11) |
| core | `linear_static.cpp` | alterado | a dica da integração reduzida na falha por singularidade (08) |
| geom | `drawing.hpp/.cpp`, `mesh_order_command.cpp` (novo), `command_registry` | alterado/novo | `ElementOrder`, `MeshSettings`, `MESHORDER` com desfazer (13) |
| mesher | `detail/order_elevator.hpp/.cpp` | novo | `elevateToQuadratic` (14–16) |
| mesher | `drawing_mesher.*` | alterado | `DrawingMeshOptions::order`; o passo final; `MeshStage::Elevation`; a ordem no relatório (14, 17) |
| mesher | `quality.*` (023) | alterado | o jacobiano escalado nos nós dos quadráticos (17) |
| setup | `build.cpp`, `document.hpp` | alterado | a integração das atribuições; a ordem do desenho para o `MESH` (10, 13) |
| io | `project*.cpp`, `project_results.cpp`, `vtu_export.cpp` | alterado | versão 12; `MeshSettings`, integração; resultados por nó; tipos VTK que faltam (`Wedge18`, `Pyramid13`) (22, 24) |
| render | `detail/quadratic_faces.hpp/.cpp` (novo), `mesh_scene.cpp`, `plane_scene.cpp`, `solid_scene.cpp`, `cut_scene.cpp`, `section_scene.cpp`, pickers | novo/alterado | subdivisão das faces, bordas e do corte (20, 23) |
| app | `fields.cpp`, `model_tree`, `plane_text`, `solid_text`, `main_window.cpp`, `drafting_controller.cpp`, `line_mesh_text.cpp`, `result_*` | alterado | integração no painel e na árvore; Tools ▸ Mesh Order; textos; o clique e as tabelas com todos os nós (10, 13, 17, 21, 25) |
| tests | `unit/core/test_quadratic_*.cpp`, `verification/test_quadratic_benchmarks.cpp`, `unit/mesher/test_order_elevator.cpp`, `unit/setup/test_build_quadratic.cpp`, `unit/io/test_project_v12.cpp`, `unit/render/test_quadratic_faces.cpp`, `unit/app_widgets/test_quadratic_ui.cpp`, `perf/bench_elasticity_3d.cpp` | novo/alterado | §8 |

## 4. Interfaces públicas

```cpp
// core/element_integration.hpp
namespace fem::core {
// REQ-028-03: Full by default; Reduced only where it exists (else Full).
enum class Integration : std::uint8_t { Full, Reduced };
[[nodiscard]] bool hasReducedIntegration(ElementType type) noexcept; // Quad8/9, Hex20/27, Wedge15/18
// The rule of a quadratic type (§5.2); the linear types keep theirs.
[[nodiscard]] std::span<const QuadraturePoint> integrationRule(ElementType type,
                                                              Integration integration,
                                                              bool axisymmetric = false);
// REQ-028-18: where the stresses are computed before going to the nodes
// (§5.3), and the matrix that takes them to every node of the element.
struct RecoveryRule
{
    std::span<const QuadraturePoint> points;
    Eigen::MatrixXd toNodes; // nodeCount x points.size()
};
[[nodiscard]] const RecoveryRule& recoveryRule(ElementType type);
}

// core/element_tensors.hpp (ADR 0027)
namespace fem::core {
// Per element, values at every node of the element (local order) and one at
// its centroid; elements without them have an empty range.
template <class Tensor> struct ElementTensors
{
    std::vector<std::uint32_t> offsets; // per element; one more at the end
    std::vector<Tensor> stress;         // per element node
    std::vector<Tensor> strain;         // total strains, per element node
    std::vector<Tensor> centroidStress; // per element (zero where empty)
    [[nodiscard]] std::uint32_t count(ElementIndex e) const;
    [[nodiscard]] std::span<const Tensor> stressOf(ElementIndex e) const;
    [[nodiscard]] std::span<const Tensor> strainOf(ElementIndex e) const;
};
using PlaneTensors = ElementTensors<PlaneTensor>;
using SolidTensors = ElementTensors<SolidTensor>;
}

// core/static_analysis.hpp (changed)
struct StaticResult {
    // ...
    PlaneTensors planes;  // was std::vector<PlaneResult>
    SolidTensors solids;  // was std::vector<SolidResult>
};

// core/plane_element.hpp, solid_element.hpp (changed)
struct PlaneData { /* ... */ Integration integration = Integration::Full; };
struct SolidData { /* ... */ Integration integration = Integration::Full; };
// The stresses of one element at all its nodes and its centroid, appended
// to `out` (REQ-028-18); replaces planeResult/solidResult.
Expected<void> appendPlaneResult(const ElementNodes&, const PlaneData&,
                                 std::span<const Eigen::Vector2d> u, PlaneTensors& out);
Expected<void> appendSolidResult(const ElementNodes&, const SolidData&,
                                 std::span<const Eigen::Vector3d> u, SolidTensors& out);
// sideSpringForces / faceSpringForces return std::vector (up to 27 nodes).

// core/model.hpp (changed)
struct PlaneAssignment { /* ... */ Integration integration = Integration::Full; };
struct SolidAssignment { /* ... */ Integration integration = Integration::Full; };

// geom/drawing.hpp
enum class ElementOrder : std::uint8_t { Linear, Quadratic };
struct MeshSettings { ElementOrder order = ElementOrder::Linear; };
// Drawing::meshSettings() / setMeshSettings(), as an edit with undo
// (like the dim styles: a DrawingChange recorded by the command).

// mesher/detail/order_elevator.hpp
namespace fem::mesher::detail {
struct ElevationReport { std::int32_t midNodes = 0; };
// REQ-028-14 to 16: a node at the middle of every edge of the 2D and 3D
// elements (Line2 untouched), shared by every element that has the edge;
// the types become Tri6, Quad8, Tet10, Hex20, Wedge15, Pyramid13; the map's
// nodes, borders and faces follow.
[[nodiscard]] ElevationReport elevateToQuadratic(core::Mesh& mesh, LineMeshMap& map,
                                                 const std::stop_token& stop, int threads);
}
// mesher/drawing_mesher.hpp: DrawingMeshOptions::order (from the drawing),
// MeshStage::Elevation, DrawingMeshReport::order.

// render/detail/quadratic_faces.hpp
namespace fem::render::detail {
// REQ-028-20: a face of a quadratic element (Tri6, Quad8, Quad9) as
// level x level small triangles: positions and parameters of the
// sub-vertices, to evaluate fields with the face's shape functions.
struct FaceSubdivision { std::vector<Eigen::Vector2d> xi; std::vector<std::array<int, 3>> tris; };
[[nodiscard]] const FaceSubdivision& faceSubdivision(core::ElementType faceType, int level);
[[nodiscard]] int subdivisionLevel(std::size_t quadraticFaces) noexcept; // 4 or 2 (§5.6)
}
```

## 5. Dados e algoritmos

### 5.1 Elementos

Para todos os tipos quadráticos, nos pontos da regra:
`evaluateGeometry(nodes, ξ)` dá det J e ∂N/∂x; a matriz B de cada nó é a
da 024 (2D: εx, εy, γxy e, no axissimétrico, εθ = u/r com r = Σ Nᵢxᵢ) ou a
da 025 (3D: as seis componentes); D é a mesma dos lineares (estado plano,
axissimétrico ou 3D). `K = Σ Bᵀ D B · detJ · w` (·t no plano de tensão;
·2πr no axissimétrico, como na 024). As cargas: `f = Σ Nᵀ b detJ w` (corpo),
`Σ Bᵀ D ε₀ detJ w` (temperatura e deformação inicial), integradas pela
regra completa mesmo com a reduzida (REQ-028-05). Um det J ≤ 0 num ponto é
o erro que nomeia o elemento (como nos lineares).

**Bordas (2D):** o lado `s` do elemento vai do vértice `s` ao seguinte, com
o nó de meio do lado no meio (a ordem Gmsh: Tri6 nós 3, 4, 5 nos lados
0, 1, 2; Quad8/9 nós 4–7). A borda é uma `Line3`; a tração (linear do
início ao fim, como na 024) e as molas integram com 3 pontos de Gauss nas
funções da `Line3` (REQ-028-06). **Faces (3D):** as faces de
`elementFaces(family)` ganham os nós de meio (e o central do `Quad9` nas
faces do `Hex27`/`Wedge18`): uma tabela por tipo com os nós locais da face
na ordem de `Tri6`/`Quad8`/`Quad9`; pressão, tração e molas integram com a
regra da face (grau 4). A resultante é exata (teste).

**`Pyramid13`:** as funções racionais de Bedrosian (1992) no elemento de
referência do Gmsh (base [−1, 1]², ápice (0, 0, 1)), com as derivadas
analíticas e o limite no ápice; testes de partição da unidade, delta de
Kronecker, completude linear e compatibilidade das faces com `Tet10`
(triângulos) e `Hex20` (base).

### 5.2 Regras de integração

| Tipo | Completa | Reduzida |
|------|----------|----------|
| `Tri6` | 3 pontos (grau 2); axissimétrico 6 pontos (grau 4) | — |
| `Quad8`, `Quad9` | 3×3 | 2×2 |
| `Tet10` | 14 pontos (grau 5) | — |
| `Hex20`, `Hex27` | 3×3×3 | 2×2×2 |
| `Wedge15`, `Wedge18` | 6 pontos no triângulo × 3 | 3 × 2 |
| `Pyramid13` | a regra de pirâmide colapsada de 27 pontos | — |

O `Tet10` usa 14 pontos (grau 5, pesos positivos) e não os 4 de grau 2:
com os 4, o patch test falha (~1e-3) assim que os nós de meio saem do meio
ou as arestas curvam (a 029 as curva); com 14 passa na precisão de máquina,
a ~4 vezes o custo por elemento (decidido pelo mantenedor em 2026-12-22).

A reduzida do `Quad8` e do `Hex20` tem modos espúrios que não se propagam
numa malha de mais de um elemento; a do `Quad9` e do `Hex27`, modos que se
propagam. O design não proíbe: a falha por singularidade nomeia a
reduzida (REQ-028-08) e o painel diz "Reduced (may show spurious modes)".

### 5.3 Recuperação das tensões (REQ-028-18)

As tensões são calculadas dos deslocamentos nos **pontos de recuperação**
de cada tipo (os de Barlow, a regra reduzida): `Tri6` 3 pontos, `Quad8/9`
2×2, `Tet10` 4, `Hex20/27` 2×2×2, `Wedge15/18` 3×2, `Pyramid13` os 5 da
regra de grau 2. Um campo linear (as funções dos vértices do tipo linear
correspondente; na pirâmide, o ajuste por mínimos quadrados de a + bx + cy
+ dz) passa por eles e é avaliado em **todos os nós** do elemento:
`toNodes` é pré-calculada por tipo. O centroide é a média dos pontos. O
resultado não depende da integração escolhida, e é exato para um campo de
tensões linear (teste). Os lineares seguem como hoje (cantos = nós).

### 5.4 Resultados por nó do elemento (ADR 0027)

`ElementTensors` guarda por elemento o deslocamento (`offsets`) do seu
primeiro nó. Hoje cada elemento do modelo, barra inclusive, ocupa
`std::array<…, 8>` × 2 (768 B no 3D); com 27 nós seriam 2,6 kB. Com as
tabelas, só os elementos 2D e 3D ocupam, e só os nós que têm. `PlaneCorners`
e `SolidCorners` mantêm o nome e a forma (offsets por elemento) e passam a
listar todos os nós do elemento; `planeField`/`solidField`, a média nos nós
(agora com os de meio, REQ-028-19), os extremos, o clique e as tabelas
(REQ-028-21) só leem os novos intervalos. `interpolateCorners` vira
`interpolateNodes(type, values, ξ)` pelas funções de forma do tipo.

### 5.5 Elevação (REQ-028-13 a 17)

`elevateToQuadratic` roda depois da união de nós do `meshDrawing`:

1. Para cada elemento 2D/3D linear, as arestas locais (tabelas por tipo, na
   ordem Gmsh dos nós de meio) dão chaves (min, max) de nós; uma ordenação
   paralela (TBB) e um `unique` dão as arestas únicas: O(E log E).
2. Um nó novo por aresta, no meio reto dos dois cantos; a tabela aresta →
   nó; cada elemento ganha os nós na ordem do tipo quadrático. Os nós novos
   ficam depois dos antigos (nada é renumerado).
3. **Mapa:** `NodeOrigin` do nó novo = as entidades comuns aos dois cantos;
   `borders` = os `BorderOrigin` comuns aos dois cantos, cada um **só** se
   a aresta for lado de um único elemento 2D da região daquela borda (uma
   corda interna nunca vira borda; o lado comum de duas regiões vizinhas
   guarda as bordas das duas).
   As faces (`SolidFaceOrigin::faces`, `FaceRef`) e as superfícies
   (`SurfaceFaceOrigin::elements`) já apontam para elementos e faces, e
   alcançam os nós novos sem mudança (REQ-028-16).
4. As linhas (`Line2`) e os pontos ficam; os grupos de elementos idem.

Como a malha já está unida, uma aresta comum a regiões, sólidos e
superfícies é uma só chave, e o nó de meio é partilhado (REQ-028-15). O
custo é linear na malha; NFR-028-04 (≤ 20%) é medido no `bench_sweep` e no
`bench_surface` com `--order quadratic`.

A qualidade (023) usa `nodalScaledJacobian`, que já existe para os tipos
com funções de forma; o relatório diz "Element order: quadratic".

### 5.6 Subdivisão no render (REQ-028-20, 23)

As faces externas de elementos quadráticos (as da `mesh_surface`, que hoje
ignora os nós de ordem maior) passam a carregar os nós da face. Na geração
dos buffers, cada face vira `level × level` subdivisões: nível 2 usa
exatamente os nós (cantos, meios e, no `Quad8`, o centro avaliado), nível 4
avalia as funções da face nos subvértices. Posição = Σ Nᵢ(xᵢ + s·uᵢ)
(deformada), valor = Σ Nᵢ vᵢ dos valores nodais do elemento (ou da média).
`subdivisionLevel` = 4 até 250 mil faces quadráticas, 2 acima: com 1 milhão
de nós (~250 mil `Tet10`, ~100 mil faces externas) dá 1,6 milhão de
triângulos no nível 4, dentro do que a 025 já desenha a 30 FPS. As bordas
viram 2 (ou 4) segmentos. O picking mapeia o triângulo ao elemento (o
mapa por triângulo já existe). No corte (025), cada elemento quadrático é
dividido em subelementos lineares (`Tet10` → 8 `Tet4`; `Hex20/27` → 8
`Hex8` com os nós de face e o central avaliados; `Wedge15/18` → 8 `Wedge6`;
`Pyramid13` → 6 `Pyramid5` + 4 `Tet4`) que passam pelo corte atual.

### 5.7 Verificação (REQ-028-07, 09, 11)

- Tipos aceitos: os de REQ-028-01/02; os outros de ordem > 1 recusados com
  "only linear and quadratic (Tri6, Quad8, …) elements are supported".
- Jacobiano: det J nos pontos da regra completa **e** o jacobiano escalado
  nos nós (`nodalScaledJacobian` ≤ 0) recusam, nomeando o elemento.
- Não conforme: as arestas (pares de cantos) dos quadráticos num conjunto;
  uma aresta de elemento linear que esteja nele é um aviso, com a contagem
  e um elemento de exemplo.
- Singular com reduzida: quando o solver direto acha pivô nulo ou o
  iterativo acha K não positiva definida e alguma atribuição usa a
  reduzida num tipo que a tem, a mensagem ganha "Reduced integration can
  leave spurious modes; try Full integration."

### 5.8 Projeto, versão 12 (REQ-028-24)

`drawing.meshSettings.order` ("Linear"/"Quadratic"), `integration`
("Full"/"Reduced") nas atribuições 2D e 3D, e os resultados como
`ElementTensors` (offsets e tensores por nó). A versão 11 abre com Linear,
Full e os resultados de cantos copiados para as tabelas (cantos = nós nos
lineares). A 13 é recusada como nova demais.

## 6. Fluxo

`MESH` → `meshDrawing` (barras, regiões, varreduras, superfícies, união) →
se a ordem for Quadrática, `elevateToQuadratic` (etapa Elevation) →
qualidade → mapa e relatório → `setup` monta o modelo com a integração das
atribuições → validação (§5.7) → montagem paralela (o `Assembler` atual,
com `PlaneElement`/`SolidElement` despachando para o caminho quadrático) →
solver → `appendPlaneResult`/`appendSolidResult` em paralelo por blocos
(offsets pré-calculados pela contagem de nós) → cenas do render com a
subdivisão.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| det J ≤ 0 num ponto ou num nó | recusa nomeando o elemento | REQ-028-07 |
| tipo de ordem > 2 ou `Pyramid14` | recusa com a lista dos aceitos | REQ-028-09 |
| aresta comum a linear e quadrático sem o nó de meio | aviso com contagem e exemplo | REQ-028-11 |
| singular com integração reduzida | a mensagem do solver ganha a dica | REQ-028-08 |
| "Reduced" num tipo sem reduzida | vale Full; o painel mostra a escolha em cinza | REQ-028-10 |
| cancelamento durante a elevação | a malha não muda; "cancelled" | REQ-028-14 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `Pyramid13`: partição, Kronecker, completude, faces | unitário | 02 | 1e-12 |
| patch test, todas as formas × integrações × estados, malhas distorcidas e nós de meio deslocados (até 20% da aresta), misturas da mesma ordem | verificação | 04 | 1e-10 relativo |
| forças consistentes: tração uniforme numa borda `Line3` dá 1/6, 2/3, 1/6; pressão numa face `Tri6` dá 0 nos cantos e 1/3 nos meios; `Quad8` −1/12 e 1/3 | unitário | 06 | 1e-12 |
| corpo, temperatura e deformação inicial: resultante e solução exata de uma barra livre aquecida | verificação | 05 | 1e-10 |
| recuperação exata para tensão linear (flexão pura num `Quad8`/`Hex20`) | verificação | 18 | 1e-9 |
| convergência: solução manufaturada suave, malhas 2–16, taxas L2 e energia | verificação | NFR-01 | ≥ 2,8 / ≥ 1,8 |
| Cook (`Quad8`, 8×8) 23,96; LE1 (`Quad8`, `Tri6`) σyy(D) 92,7 MPa; LE10 (`Hex20`, `Tet10`) σyy(D) −5,38 MPa; Lamé (`Quad8` axissimétrico, `Tet10`); balanço com uma camada (`Quad8`/`Hex20` reduzida) | verificação | NFR-02 | 1%, 2%, 3%, 1%, 1% |
| reduzida singular (um `Hex27` com 2×2×2 e poucos apoios): a mensagem | unitário | 08 | — |
| validação: jacobiano em nó, tipos recusados, aviso não conforme | unitário | 07, 09, 11 | — |
| setup: malha `.msh` com cada tipo; a integração por atribuição; barra em nó de meio | integração | 09–12 | — |
| elevação: regiões vizinhas, sólidos que se tocam, superfície sobre sólido varrido, bordas só externas, contagem de nós = V + arestas, cancelamento, 1 e várias threads iguais | unitário | 13–16 | exato |
| qualidade nos quadráticos e a ordem no relatório | unitário | 17 | — |
| `ElementTensors`: offsets, média nos nós com meios | unitário | 18, 19 | — |
| subdivisão: nível 2 e 4, valores nos nós iguais aos do elemento, deformada, corte de um `Tet10` | unitário (render) | 20 | 1e-6 |
| o clique e as tabelas com todos os nós; integração no painel com desfazer; MESHORDER e o menu | widgets | 10, 13, 21 | — |
| `.vtu` de cada tipo (ordem de nós do VTK) e valores por nó | unitário (io) | 22 | — |
| projeto v12 ida e volta; v11 abre; v13 recusada | unitário (io) | 24 | — |
| traduções | widgets | 25 | — |
| `bench_elasticity_3d hex20|tet10`, `bench_sweep`/`bench_surface --order quadratic` | desempenho | NFR-03, 04 | números em `tasks.md` |
| roteiro manual (AC-8) e 30 FPS | manual | 23 | — |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Arrays fixos de 27 nós em `PlaneResult`/`SolidResult` | 2,6 kB por elemento, também nas barras: 2,6 GB num milhão de elementos. |
| Extrapolar dos pontos da regra completa com as funções quadráticas | Oscila (mínimos quadrados de 20 parâmetros em 27 pontos) e o `Tet10` tem só 4 pontos; os pontos de Barlow dão o campo mais preciso e não dependem da integração. |
| Uma classe nova de elemento por tipo | Código repetido; o caminho isoparamétrico genérico serve a todos com as tabelas por tipo. |
| Elevar cada item antes da união | Os nós de meio de itens vizinhos não coincidiriam por construção; depois da união uma aresta é uma chave só. |
| Ordem por item (região, sólido) | Itens que se tocam com ordens diferentes dariam malha não conforme; um ajuste do desenho evita isso. |
| Subdividir no shader (tessellation) | Não existe em todos os backends do QRhi; a subdivisão na CPU é portátil. |

## 10. Riscos e mitigação

- `Pyramid13` com funções racionais singulares no ápice → limite analítico
  no ápice, regra de integração sem ponto no ápice, testes de faces.
- A mudança de `PlaneResult`/`SolidResult` toca muitos módulos → tarefa
  própria e primeira (ADR 0027), com os testes atuais da 024/025 como
  rede; nada de comportamento novo nela.
- Montagem do `Hex20` lenta (60×60, 27 pontos) → B esparsa explorada,
  kernels sem alocação; NFR-028-03 mede.
- Condicionamento pior do PCG nos quadráticos → o pré-condicionador atual
  (025) medido; se não convergir no limite, o automático escolhe o direto
  abaixo do limite de GDL (sem mudança de regra) e o benchmark registra.
- 30 FPS com nível 4 → limite de faces em `subdivisionLevel`, medido no
  roteiro (AC-8).

## 11. Novas dependências

Nenhuma.
