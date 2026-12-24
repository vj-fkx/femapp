# Design — 029 quadratic-meshing

Status: aprovado · Data: 2026-12-22
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

1. **Colocação depois da elevação (ADR 0028):** a elevação da 028
   (`elevateToQuadratic`, depois da união) continua criando um nó por aresta
   no meio da corda; um passo novo, `curveToGeometry`, move então cada nó de
   meio que está sobre a geometria para o ponto certo. Como a malha já está
   unida, cada aresta é um nó só, e REQ-029-04 vale por construção.
2. **Três fontes de geometria**, todas já no `geom` e sem OpenCASCADE no
   `mesher` (ADR 0026): as curvas das bordas das regiões (`regionCurves`);
   as faces e arestas das superfícies e peles (`shellTopology`:
   `FaceSurface`, `TopoEdge::curve`); e, nos sólidos e regiões varridos, a
   "carta da varredura" (`SweepShape`: ponto da seção × fração da
   varredura, `sweepPoint`). O mapa diz, por elemento, de que item ele vem;
   nas varreduras, `ElementOrigin::segment` passa a dizer qual das
   varreduras do item.
3. **Interior e correção:** os deslocamentos dos nós da fronteira passam
   aos nós de meio internos por suavização de Jacobi numa faixa de duas
   camadas de elementos (REQ-029-05); os elementos ruins são corrigidos
   por busca local nos nós internos e, se não der, devolvidos à corda
   (REQ-029-06), o que sempre termina porque a malha de corda é a linear.
4. **Lagrange:** a elevação ganha a família; os nós de centro de face e de
   elemento são criados no mesmo passo (no ponto que a Serendipity
   interpola) e seguem a geometria pelo mesmo `curveToGeometry`.
5. **`Pyramid14`:** as funções da `Pyramid13` menos uma bolha racional da
   base, que vale a função central do `Quad9` na base e zero nas faces
   triangulares; segue o caminho quadrático genérico da 028.
6. **render:** o nível de subdivisão passa a ser por face, pelo afastamento
   dos nós de meio em relação à face dos cantos; o nível de cada aresta é o
   menor das faces que a usam, e as faces encaixam os vértices do contorno
   nas arestas de nível menor, sem frestas; um orçamento de triângulos
   rebaixa primeiro as faces menos curvas.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20, Eigen e TBB, já usados. |
| GPU somente via QRhi (§3) | Sim | Só a quantidade de triângulos por face muda; nenhum shader novo. |
| Camadas / `core` sem Qt (§4) | Sim | Geometria no `geom`, colocação no `mesher`, `Pyramid14` no `core`; o `mesher` só usa as interfaces do `geom` (sem OpenCASCADE, ADR 0026). |
| Correção numérica (§5) | Sim | Taxas de convergência da área e do volume, Kirsch e Lamé (§8); a malha nunca sai com jacobiano não positivo. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova; reusa `closestPoint`, `parameterAtLength`, `FaceSurface::project`, `sweepPoint` e `nodalScaledJacobian`. |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| core | `shape_functions.cpp` | alterado | `Pyramid14` racional (REQ-029-12) |
| core | `element_integration.cpp`, `detail/quadratic_continuum.cpp`, `solid_element.cpp`, `model_validation.cpp` | alterado | `Pyramid14` aceita: regra, recuperação, faces com `Quad9` na base (12) |
| geom | `drawing.hpp/.cpp`, `mesh_order_command.cpp` | alterado | `ElementFamily` em `MeshSettings`; opção Family no `MESHORDER` (10) |
| geom | `include/fem/geom/sweep.hpp`, `sweep.cpp` | alterado | `sweepChart`: a inversa de `sweepPoint` (ponto da seção, fração) (03) |
| mesher | `detail/order_elevator.hpp/.cpp` | alterado | a família; nós de centro de face e de elemento (10, 11) |
| mesher | `detail/curved_placement.hpp/.cpp` | novo | `curveToGeometry`: alvos, suavização, correção, volta à corda (01–09, 11) |
| mesher | `detail/geometry_lookup.hpp/.cpp` | novo | as três fontes: curvas das regiões, faces das cascas, cartas das varreduras, com cache por nó de canto (01–03) |
| mesher | `drawing_mesher.*` | alterado | `DrawingMeshOptions::family`; `ElementOrigin::segment` = índice da varredura; a etapa `MeshStage::Curving`; o relatório (07, 10) |
| setup | `document.hpp`, `build.cpp` | alterado | a família do desenho para o `MESH` (10) |
| io | `gmsh_reader.cpp`, `vtu_export.cpp`, `project*.cpp` | alterado | `Pyramid14` no `.msh` (tipo 14) e no `.vtu` (`VTK_LAGRANGE_PYRAMID`); versão 13 com a família (13, 17) |
| render | `detail/quadratic_faces.hpp/.cpp`, `detail/adaptive_levels.hpp/.cpp` (novo), `mesh_scene.cpp`, `plane_scene.cpp`, `solid_scene.cpp`, `cut_scene.cpp`, pickers | novo/alterado | níveis por face, orçamento, arestas sem frestas, corte da `Pyramid14` (13–16) |
| app | `main_window.cpp`, `drafting_controller.cpp`, `line_mesh_text.cpp`, `femapp_pt_BR.ts` | alterado | Tools ▸ Mesh Order com a família; o relatório; textos (07, 10, 18) |
| tests | §8 | novo/alterado | — |

## 4. Interfaces públicas

```cpp
// geom/drawing.hpp (changed)
namespace fem::geom {
// REQ-029-10: the family of the quadratic elements (ignored when Linear).
enum class ElementFamily : std::uint8_t { Serendipity, Lagrange };
struct MeshSettings
{
    ElementOrder order = ElementOrder::Linear;
    ElementFamily family = ElementFamily::Serendipity;
    friend bool operator==(const MeshSettings&, const MeshSettings&) = default;
};
}

// geom/sweep.hpp (new function)
namespace fem::geom {
// REQ-029-03: where a point of the swept solid comes from: the point of the
// section plane and the fraction of the motion (sweepPoint inverted).
// Revolution: the angle about the axis over sweep.angle, in [0, 1] (the
// full turn's seam taken as 0 or 1 by `nearFraction`); Extrusion: along
// the vector. Nothing when the point is off the swept range by more than
// `tolerance`.
struct SweepCoordinates { Vec3 section; double fraction = 0.0; };
[[nodiscard]] std::optional<SweepCoordinates>
sweepChart(const SweepShape& sweep, const Vec3& point, double nearFraction, double tolerance);
}

// mesher/detail/order_elevator.hpp (changed)
namespace fem::mesher::detail {
// Serendipity: as in 028. Lagrange: Quad4 Quad9, Hex8 Hex27, Wedge6 Wedge18,
// Pyramid5 Pyramid14 (Tri and Tet as Serendipity).
[[nodiscard]] std::optional<core::ElementType> elevatedType(core::ElementType type,
                                                           geom::ElementFamily family) noexcept;
struct ElevationReport
{
    std::int32_t midNodes = 0;    // mid-edge nodes added
    std::int32_t centreNodes = 0; // REQ-029-11: face and element centres (Lagrange)
    bool cancelled = false;
};
// REQ-029-11: Lagrange also adds one node per quadrilateral face (shared
// by the elements that have it) and one per Quad9 and Hex27, at the point
// the Serendipity element interpolates there.
[[nodiscard]] ElevationReport elevateToQuadratic(core::Mesh& mesh, LineMeshMap& map,
                                                 geom::ElementFamily family,
                                                 const std::stop_token& stop, int threads);
}

// mesher/detail/curved_placement.hpp (new)
namespace fem::mesher::detail {
struct CurvingReport
{
    std::int32_t onGeometry = 0;   // mid-edge and centre nodes moved onto the geometry
    std::int32_t straightened = 0; // curved edges sent back to the chord (REQ-029-06)
    std::vector<geom::EntityId> straightItems; // the drawing items they lie on, in order
    bool cancelled = false;        // the mesh did not change
};
// REQ-029-01 to 09, 11: the higher-order nodes of an elevated mesh onto the
// geometry of `drawing` (region borders, surfaces and skins, swept solids
// and regions), the inner ones smoothed, the bad elements fixed or sent back
// to the chord. Imported meshes never come here (no map). The same result
// with any `threads`; on `stop`, nothing changes.
[[nodiscard]] CurvingReport curveToGeometry(const geom::Drawing& drawing, core::Mesh& mesh,
                                            const LineMeshMap& map,
                                            const std::stop_token& stop, int threads);
}

// mesher/drawing_mesher.hpp (changed)
// DrawingMeshOptions::family; MeshStage::Curving (after Elevation);
// DrawingMeshReport::{centreNodes, onGeometry, straightened, straightItems}.
// ElementOrigin::segment of an element of a swept item: the index of its
// SweepShape in sweepShapes(item) (was 0; regions and surfaces keep 0).

// render/detail/adaptive_levels.hpp (new)
namespace fem::render::detail {
inline constexpr int kMaxFaceLevel = 8;
inline constexpr double kSagTolerance = 2e-3;              // of the face size
inline constexpr std::size_t kTriangleBudget = 3'000'000;  // REQ-029-15
// REQ-029-14, 15: the level of every quadratic face from the sag of its
// higher-order nodes (positions already deformed when drawing the deformed
// shape); then the budget, lowering the flattest faces first.
struct FaceLevels
{
    std::vector<std::uint8_t> face; // per face, 1..kMaxFaceLevel
    std::vector<std::uint8_t> edge; // per unique edge: the least of its faces
};
[[nodiscard]] FaceLevels adaptiveLevels(std::span<const FaceNodes> faces,
                                        std::span<const Eigen::Vector3f> positions,
                                        std::size_t budget = kTriangleBudget);
}
// render/detail/quadratic_faces.hpp (changed): faceSubdivision(type, level)
// for level 1..kMaxFaceLevel; snapToEdge(...) puts the outline sub-vertices
// of a side on the coarser polyline of its edge (§5.7).
```

## 5. Dados e algoritmos

### 5.1 Alvos: onde cada nó de ordem alta pode ir (REQ-029-01 a 03)

Para cada nó de meio da aresta (a, b), em paralelo por aresta, na ordem de
prioridade abaixo; o primeiro alvo que se aplica vale (o mesmo nó nunca
tem duas posições, REQ-029-04):

1. **Borda de região** — `borders` do nó novo não vazio (a 028 já põe ali
   só as arestas que são lado de um elemento da região): a curva
   `regionCurves(region)` da (loop, edge). Os parâmetros dos cantos vêm de
   `closestPoint`, calculados uma vez por nó de canto (cache). O meio é
   `parameterAtLength(curve, ta, L/2)` com L = `length(curve, ta, tb)`;
   numa curva fechada, dos dois arcos entre ta e tb vale o de meio mais
   perto do meio da corda. Tolerância: o comprimento até o ponto difere de
   L/2 em no máximo 1e-9·L.
2. **Aresta de face de casca** — a aresta está em elementos de uma face de
   superfície/pele (`SurfaceFaceOrigin`) e é lado de um só elemento dessa
   face (ou de elementos de duas faces): a `TopoEdge` em que os dois cantos
   estão (`closestPoint` na curva da aresta, dentro de
   `ShellTopology::tolerance`); o meio por comprimento de arco, como em 1.
3. **Seção de varredura** — elemento de um item varrido (`segment` dá a
   `SweepShape`): os cantos passam pela `sweepChart` a (pₐ, fₐ), (p_b, f_b).
   - Mesma fração (aresta na camada) e pₐ, p_b sobre a mesma borda da seção
     (a aresta é lado de um único elemento da face da parede): o meio por
     comprimento de arco na curva da seção, levado por `sweepPoint(·, f)`
     (a varredura é rígida e preserva comprimentos).
   - Mesmo ponto da seção (aresta ao longo da varredura): `sweepPoint(p,
     (fₐ + f_b)/2)` — reto na extrusão, sobre o arco na revolução, também
     no interior do sólido (REQ-029-03).
   - Diagonal numa parede (fração e ponto diferentes, as duas pontas na
     mesma borda da seção): (s, f) médios, s o comprimento de arco na seção.
   - Na camada, fora das bordas curvas da seção (aresta interna da
     seção movida rigidamente): o alvo é o meio da corda, que já é o ponto
     exato, desde que nenhuma aresta do elemento na mesma camada esteja
     sobre uma borda curva da seção; se estiver, fica sem alvo e recebe a
     suavização (§5.2). Sem isso, a suavização misturava nela o arco da
     revolução e a tirava do lugar (decidido pelo mantenedor em
     2026-12-24).
4. **Interior de face de casca** — a aresta está numa face de casca e não
   na borda dela: `FaceSurface::project` dos cantos (com o (u, v) do canto
   vizinho como dica; cache por canto), o meio de (u, v) — numa superfície
   periódica, pela menor diferença módulo o período — e `point(uv)`.
5. Nenhum: o nó fica na corda e recebe a suavização (§5.2).

Os nós de centro (Lagrange, REQ-029-11): de uma face de casca, o (u, v)
médio dos quatro cantos na superfície; de uma face externa de varredura, a
carta com (s, f) médios; os demais (faces internas, `Quad9` planos,
centros de `Hex27`) não têm alvo e são recolocados, depois de §5.2, no
ponto que a Serendipity interpola dos nós da face ou do elemento
(`x_c = −¼ Σ cantos + ½ Σ meios` na face; a fórmula do `Hex20` em 0 no
centro do hexaedro), o que acompanha a curvatura das arestas.

Bordas retas e faces planas dão o mesmo ponto da corda (a curva de uma
linha e a carta de uma extrusão são afins), e uma malha importada não tem
mapa (REQ-029-08). Os cálculos são funções puras por aresta: o resultado
não depende do número de threads (REQ-029-09).

### 5.2 Suavização do interior (REQ-029-05)

δᵢ = (posição no alvo − meio da corda) nos nós com alvo; δ = 0 nos nós de
canto (a malha linear não se move). Os nós de meio sem alvo numa faixa de
**duas camadas** de elementos em volta dos nós com δ ≠ 0 recebem 10
iterações de Jacobi: δᵢ ← média de δ sobre os nós de ordem alta dos
elementos que contêm i (vizinhos de aresta e de face), com δ fixo nos nós
com alvo e δ = 0 nos nós fora da faixa. Jacobi (e não Gauss–Seidel) para
ser determinístico em paralelo; custo linear na faixa.

### 5.3 Verificação e correção (REQ-029-06)

Um elemento **passa** quando o det J é positivo em todos os nós e em todos
os pontos da regra completa e o jacobiano escalado (mínimo/máximo do det J
nesses pontos) é pelo menos **0,2**, ou, se o elemento de corda (a malha
linear) já estiver abaixo de 0,2, pelo menos o dele. Os que não passam,
em ordem de índice:

1. **Correção:** busca de padrão nos nós de meio **sem alvo** (ou presos à corda numa
   varredura, §5.1) do elemento
   e dos vizinhos que os partilham, nó a nó: passos de ±h/4 nas três
   direções (h a menor aresta do elemento), cortados ao meio até 5 vezes,
   aceitando o passo que melhora o pior jacobiano escalado do conjunto;
   até 3 voltas.
2. **Volta à corda:** se ainda não passar, os nós de ordem alta do
   elemento voltam à corda (δ = 0), com eles as arestas curvas partilhadas
   pelos vizinhos; os vizinhos afetados voltam à fila. O item do desenho
   da aresta entra em `straightItems`.

Termina: no pior caso tudo volta à corda, que reproduz o elemento linear
(a malha linear passou pela qualidade da 023). Os elementos ruins são
poucos; a fila é sequencial para ser determinística, e a verificação
inicial é paralela (como a de `model_validation`).

### 5.4 Fluxo e parada (REQ-029-09)

`curveToGeometry` trabalha numa cópia das posições dos nós de ordem alta;
olha o `stop` entre as etapas (alvos, suavização, verificação, correção) e
a cada bloco paralelo; só escreve na malha no fim. Parado, a malha fica a
elevada de corda e o `MESH` devolve `Cancelled` como na 023.

### 5.5 Família Lagrange (REQ-029-10, 11)

`elevateToQuadratic` com Lagrange: além das arestas, as faces
quadrilaterais locais (tabelas por tipo, ordem Gmsh) dão chaves dos quatro
cantos ordenados; ordenação paralela e `unique` dão as faces únicas, um nó
por face (partilhado), depois um nó por `Quad9` e por `Hex27`. Os nós
novos ficam depois dos de meio. `NodeOrigin` de um nó de face: as entidades
comuns aos quatro cantos. As `SolidFaceOrigin` e `SurfaceFaceOrigin` já
apontam para elementos e faces, e alcançam os nós novos (como na 028).

### 5.6 `Pyramid14` (REQ-029-12, 13)

No elemento de referência do Gmsh (base [−1, 1]², ápice (0, 0, 1)):

    b(ξ, η, ζ) = (1 − ζ − ξ)(1 − ζ + ξ)(1 − ζ − η)(1 − ζ + η) / (1 − ζ)²
    N₁₃ (centro da base) = b
    Nᵢ = Nᵢ^(Pyramid13) − cᵢ b,  cᵢ = Nᵢ^(Pyramid13)(0, 0, 0)

com cᵢ = −¼ nos cantos da base, ½ nos meios da base e 0 nos demais.
Em ζ = 0, b = (1 − ξ²)(1 − η²), a função central do `Quad9`; nas faces
triangulares (ξ = ±(1 − ζ) ou η = ±(1 − ζ)) b = 0, logo as faces
triangulares são as da `Pyramid13` (compatíveis com o `Tet10` e o
`Wedge18`) e a base é o `Quad9` (compatível com o `Hex27` e o `Wedge18`).
Σcᵢ = 1 dá a partição da unidade, e a completude linear vem da
`Pyramid13` (Σcᵢxᵢ = x do centro). No ápice, o limite analítico (b → 0).
Integração e recuperação: as da `Pyramid13` (27 pontos colapsados; os 5
pontos de grau 2). Corte: 6 `Pyramid5` + 4 `Tet4`, com o nó central da
base usado no lugar do avaliado. `.msh`: tipo Gmsh 14. `.vtu`: o VTK não
tem pirâmide quadrática de 14 nós; vai como `VTK_LAGRANGE_PYRAMID` (74)
de ordem 2 (14 pontos: 5 vértices, 8 meios, o centro da base), com a
tabela de ordem do VTK num teste.

### 5.7 Render adaptativo (REQ-029-14 a 16)

**Nível por face:** a flecha `d` = maior distância de um nó de ordem alta
da face à interpolação linear (bilinear no quadrilátero) dos cantos; h = a
maior corda da face. A flecha de um trecho quadrático dividido em n é
≈ d/n², logo `n = clamp(ceil(sqrt(d / (kSagTolerance·h))), 1, 8)`. Na
deformada, as mesmas contas com as posições deformadas. Face plana com os
nós no meio: nível 1 (os triângulos dos cantos) na vista da malha; nas
cenas de resultados (cores e deformada) o mínimo é 2, para que as cores
mostrem os valores nos nós de meio (REQ-028-20). A deformada é animada no
shader: as cenas de resultados usam o maior entre o nível da forma não
deformada e o da deformada pelo fator automático.

**Orçamento (REQ-029-15):** triângulos = Σ n² (×2 nos quadriláteros). Acima
de `kTriangleBudget` (3 milhões; a 025 desenha 1,6 milhão a 30 FPS com
folga e o roteiro AC-9 confirma), as faces são ordenadas pela flecha
relativa d/h (ordenação paralela) e as menos curvas vão ao nível 1, em
ordem, até caber; se ainda não couber, as restantes têm o nível limitado
igualmente.

**Sem frestas (REQ-029-16):** o nível de cada aresta é o **menor** das
faces que a usam (com o maior, a face mais grossa desenharia cordas retas
onde a vizinha segue a curva, e haveria fresta; decidido pelo mantenedor
em 2026-12-23); uma face é subdividida no seu nível, e os sub-vértices de um
lado cuja aresta tem nível menor são postos sobre a poligonal da aresta
(interpolação linear entre os pontos dela). Os pontos das arestas são
sempre calculados por `edgePoint` na direção canônica (do nó de menor
índice ao de maior), logo as duas faces dão os mesmos números. As bordas
desenhadas usam a poligonal da aresta; o picking usa os mesmos triângulos
(o mapa triângulo → elemento existe). O picking de faces da 025
(`pickFace`) usa o nível próprio de cada face, sem o orçamento e sem o
encaixe nas arestas: refazer os níveis da superfície a cada clique seria
caro, e a diferença é uma fração da flecha.

Custo: uma passada pelas faces (flecha), uma pelas arestas (mínimo) e, só
acima do orçamento, uma ordenação: dentro de 1,5 vez a subdivisão fixa
(NFR-029-04), medido no `bench_quadratic_scene`.

### 5.8 Projeto, versão 13 (REQ-029-17)

`drawing.meshSettings.family` ("Serendipity"/"Lagrange"); resultados da
`Pyramid14` em `ElementTensors` sem mudança de formato. A versão 12 abre
com Serendipity; a 14 é recusada como nova demais.

### 5.9 Comando e menu (REQ-029-10)

`MESHORDER`: "Element order [Linear/Quadratic/Family] <atual>:"; Family
pergunta "Quadratic family [Serendipity/Lagrange] <atual>:". Tools ▸ Mesh
Order ganha, após um separador, Serendipity e Lagrange (exclusivos). As
duas mudanças são uma edição com desfazer (`DrawingEdit::meshSettings`).
Relatório: "%n mid-edge node(s) on the geometry." e, se houver, "%n curved
edge(s) kept straight to keep the elements valid: <itens>."

### 5.10 Tensões nos nós por recuperação em patch (emenda de 2026-12-24)

O benchmark de Lamé (NFR-029-02) mostrou que a média nos nós dos valores
de cada elemento (o campo linear pelos pontos de Barlow da 028, §5.3 do
design da 028) erra 11% com 4 elementos no quarto de volta, mesmo com 16
através da parede, embora as tensões nos pontos errem 0,02%: um campo
linear por elemento em componentes cartesianas não acompanha a variação
em 22,5°. Um ajuste quadrático por elemento pelos pontos da regra completa
passou em Lamé, mas levou a NAFEMS LE10 (`Hex20`) de 1,2% a 3,8% (o
polinômio extrapola mal no canto da borda). O mantenedor pediu uma
recuperação mais sofisticada: a **recuperação superconvergente em patch**
(SPR, Zienkiewicz–Zhu, 1992).

- **Onde:** só na média nos nós (`Averaging::Nodal`) dos elementos
  quadráticos 2D e 3D (exceto as pirâmides, que seguem com a média). Os
  valores por elemento (`Averaging::Element`, o clique, as tabelas) e a
  recuperação por elemento da 028 não mudam; os lineares também não.
- **Pontos de amostragem:** os pontos de recuperação de cada elemento (os de
  Barlow, `recoveryRule`), onde as tensões são superconvergentes. Os
  valores ali saem exatos das tabelas por nó já guardadas (o campo linear
  da 028 interpola os pontos: `Tri6` 3, `Quad8/9` 4, `Tet10` 4, `Hex20/27`
  8, `Wedge15/18` 6), sem mudar o formato do projeto.
- **Patch:** para cada nó de vértice e cada grupo da média (o mesmo
  `solidGroup`/`planeGroup` de hoje), os elementos quadráticos do grupo que
  contêm o vértice. Cada componente do tensor (e εθ/σθ no axissimétrico) é
  ajustada por mínimos quadrados a um polinômio **quadrático completo nas
  coordenadas globais**, centrado no vértice e escalado pelo tamanho do
  patch (6 termos em 2D, 10 em 3D), por QR com pivoteamento; com menos
  pontos que 1,5 vez os termos, ou posto deficiente, o ajuste é linear; com
  menos pontos que os termos lineares, o patch não dá ajuste.
- **Valores nos nós:** cada nó do elemento (vértices, meios, centros de face
  e de elemento) recebe a média das avaliações, nele, dos ajustes dos
  patches que o contêm e que têm ajuste quadrático; se nenhum, dos lineares;
  se nenhum, a média dos valores dos elementos (o de hoje). Assim os nós da
  borda, cujos patches são pequenos, recebem os ajustes dos patches
  interiores vizinhos (o tratamento usual do SPR).
- **Quando:** calculado em paralelo no fim da análise e na abertura do
  projeto, guardado no `StaticResult` como tensores por nó do elemento (os
  mesmos offsets de `ElementTensors`) e lido pelos campos nodais; as
  grandezas derivadas (von Mises, principais) saem do tensor recuperado. O
  resultado é o mesmo com qualquer número de threads (soma em ordem fixa).
- **Teste:** exato para um campo de tensões quadrático nas coordenadas
  globais numa malha distorcida; Lamé 3D com `Hex20`, 4 elementos no quarto
  de volta (e quantos forem precisos através da parede, a REQ não fixa)
  com as tensões nos nós dentro de 1%; os benchmarks da 028 (Cook, LE1,
  LE10, Lamé) seguem dentro dos limites.

**Elementos lineares (pedido do mantenedor em 2026-12-24):** todas as
medidas de tensão dos benchmarks (024, 025, 028 e 029) passam a ser feitas
nos nós, como o programa mostra (`Averaging::Nodal`), com as tolerâncias de
cada requisito. Os benchmarks lineares (024: Kirsch, Lamé plano e
axissimétrico, LE1; 025: Lamé 3D, esfera oca, LE10) são medidos primeiro
com a média de hoje; se algum não passar nos nós, a SPR vale também para os
lineares: pontos de amostragem superconvergentes (`Tri3` e `Tet4` o
centroide; `Quad4`, `Hex8` e `Wedge6` os pontos de Gauss 2×2, 2×2×2 e 3×2),
polinômio **linear** completo nas coordenadas globais (3 termos em 2D, 4 em
3D), as mesmas regras de patch, de borda e de grupos; a `Pyramid5` segue com
a média.

## 6. Fluxo

`MESH` → `meshDrawing` (barras, regiões, varreduras com `segment` =
índice da varredura, superfícies, união) → se Quadrática:
`elevateToQuadratic(family)` (etapa Elevation) → `curveToGeometry` (etapa
Curving: alvos em paralelo → suavização → verificação paralela → correção
sequencial → escrita) → qualidade → relatório → setup → análise (a 028,
com a `Pyramid14`) → cenas com `adaptiveLevels`.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| canto que não se projeta na curva ou na face (fora da tolerância) | o nó fica sem alvo (suavizado) | REQ-029-01–03 |
| elemento invertido ou distorcido pela curvatura | correção; senão volta à corda e entra no relatório | REQ-029-06, 07 |
| parada durante a colocação | a malha não muda; `Cancelled` | REQ-029-09 |
| projeto versão 14 | recusado como mais novo | REQ-029-17 |
| `Pyramid14` com det J ≤ 0 | recusa nomeando o elemento (validação da 028) | REQ-029-12 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| meio sobre linha, arco, círculo (inclusive cruzando a costura), elipse, spline, polilinha com arco | unitário (mesher) | 01 | 1e-9·L no comprimento |
| superfície e pele: meios internos no (u, v) médio, meios de borda na curva, superfície periódica | unitário | 02 | 1e-9 |
| varredura: parede curva, arco de revolução no interior, extrusão reta | unitário | 03 | 1e-9 |
| duas regiões com borda curva comum, superfície ligada a varredura, sólidos tocando numa face curva: um nó, sobre a geometria | unitário | 04 | exato |
| furo pequeno em malha grossa: nenhum invertido; caso que só passa com a correção; caso com volta à corda e o relatório | unitário | 05–07 | — |
| borda reta, face plana, `.msh` importado: posições iguais às da 028 | unitário | 08 | exato |
| 1 e várias threads iguais; parada | unitário | 09 | exato |
| taxas: disco (`Tri6`, `Quad8`), cilindro e esfera (`Tet10`, `Hex20`) com 4 refinamentos | verificação | NFR-01 | ≥ 3,5 |
| `MESHORDER` Family, menu, desfazer | unitário (geom), widgets | 10 | — |
| Lagrange: nós de face partilhados, centros, sobre a geometria; malha mista `Hex27`/`Wedge18`/`Pyramid14` conforme | unitário | 11 | exato |
| `Pyramid14`: partição, Kronecker, derivadas por diferenças, faces iguais às do `Quad9`/`Tri6`, patch test | unitário/verificação | 12 | 1e-12 / 1e-10 |
| `.msh` tipo 14, `.vtu` ordem VTK, corte, render da `Pyramid14` | unitário (io, render) | 13 | — |
| níveis: face plana 1, arco de 90° no nível esperado, deformada | unitário (render) | 14 | exato |
| orçamento: as menos curvas caem primeiro; total ≤ orçamento | unitário (render) | 15 | — |
| faces vizinhas de níveis diferentes: vértices comuns iguais bit a bit; bordas e picking | unitário (render) | 16 | exato |
| projeto v13 ida e volta; v12 abre com Serendipity; v14 recusada | unitário (io) | 17 | — |
| traduções | widgets | 18 | — |
| Kirsch (`Quad8`, 8 no quarto do furo) e Lamé (`Hex20`, 4 no quarto de volta), com a corda registrada | verificação (setup) | NFR-02 | 2%, 1% |
| `bench_sweep`/`bench_surface` com bordas curvas; `bench_quadratic_scene` adaptativo × fixo | desempenho | NFR-03, 04 | números em `tasks.md` |
| roteiro manual (AC-9) e 30 FPS | manual | 14, 15 | — |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Colocar na geometria dentro de cada mesher, antes da união | Itens vizinhos calculariam o mesmo nó duas vezes, com risco de dois pontos; depois da união é um nó só (ADR 0028). |
| Projeção ortogonal do meio da corda na curva | Não dá o meio por comprimento de arco e degenera em arcos grandes; o comprimento de arco é o que a REQ-029-01 pede. |
| Suavização por elasticidade linear (resolver um sistema) | Mais robusta em malhas muito grossas, mas exige montar e resolver; a faixa com Jacobi mais a correção e a volta à corda garantem a validade a custo linear. |
| Otimização global dos nós internos | Fora de escopo (requisitos §6); a busca local cobre os casos dos testes. |
| `.vtu` da `Pyramid14` como `VTK_QUADRATIC_PYRAMID` sem o nó central | Perde o nó e os valores nele; o tipo Lagrange do VTK guarda os 14. |
| Nível de subdivisão por elemento (e não por face) | Faces de um elemento grande e pouco curvo ficariam finas à toa; e a costura entre elementos continuaria precisando das arestas. |
| Aumentar a tolerância global para caber no orçamento | Tira detalhe também das faces muito curvas; a REQ-029-15 pede rebaixar as menos curvas primeiro. |

## 10. Riscos e mitigação

- `FaceSurface::project` lento ou falhando perto das costuras → dica do
  canto vizinho, cache por nó de canto, e o nó sem alvo é suavizado (nunca
  erro); medido no `bench_surface` (NFR-029-03).
- Malhas grossas em furos pequenos geram muitas voltas à corda → o
  relatório nomeia os itens; os testes do furo pequeno fixam o comportamento.
- `sweepChart` ambígua na costura de uma volta completa → `nearFraction`
  do canto vizinho da mesma aresta escolhe 0 ou 1.
- Leitores de `.vtu` sem suporte ao `VTK_LAGRANGE_PYRAMID` → o ParaView 5.10+
  lê; o teste fixa a ordem dos nós pela documentação do VTK.
- 30 FPS com o orçamento de 3 milhões → o orçamento é uma constante,
  ajustada no roteiro AC-9.

## 11. Novas dependências

Nenhuma.
