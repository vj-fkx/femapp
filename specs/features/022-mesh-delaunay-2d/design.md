# Design — 022 mesh-delaunay-2d

Status: aprovado · Data: 2026-12-18
Requisitos: [requirements.md](requirements.md) · ADR: [0021](../../decisions/0021-malha-livre-padrao-e-borda-fixa.md)

## 1. Resumo da abordagem

Um gerador novo no `mesher`, `freeRegionMesh`, faz a malha livre de uma
região num plano 2D local:

1. a **borda** já dividida (pelo `meshDrawing`, uma vez por trecho, para
   casar com as vizinhas e as barras);
2. a **triangulação de Delaunay** incremental (Bowyer–Watson) com os
   predicados exatos de Shewchuk, as **restrições** (laços e barras
   internas) recuperadas por trocas de aresta, e a limpeza do lado de fora
   e dos furos;
3. o **refinamento** de Ruppert/Chew (circuncentros, divisão dos segmentos
   invadidos, cascas concêntricas nos cantos agudos) guiado por um
   **campo de tamanho** graduado;
4. com `Quad`: a **recombinação** gulosa em pares e a **divisão** de todo
   elemento em quadriláteros;
5. a **suavização** de Laplace que não piora nenhum elemento.

O `meshDrawing` da 021 é reorganizado: ele decide o método de cada região,
recusa as sobreposições, divide as bordas de todas as regiões livres em
**trechos** comuns (uma divisão por trecho, partilhada pelas vizinhas, pelas
estruturadas e pelas barras), malha as regiões em paralelo e liga as barras
aos nós delas pelas âncoras da 021. O padrão das regiões passa a Livre; o
projeto vai à versão 7.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 puro; os predicados pedem `-ffp-contract=off` no GCC/Clang (§10) |
| GPU somente via QRhi (§3) | Sim | Nada de render novo: `Tri3` e `Quad4` já são desenhados |
| Camadas / `core` sem Qt (§4) | Sim | Tudo em `mesher` e `geom`; o `app` só chama |
| Correção numérica (§5) | Sim | Predicados exatos; testes de Delaunay restrito, ângulo e conformidade em milhares de polígonos |
| Simplicidade / dependências (§7) | Sim | Os predicados de Shewchuk (domínio público) já estão na stack da arquitetura §1; nada de biblioteca nova |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp` | alterado | `RegionMethod`, `RegionMeshOptions::method` e `size` |
| mesher | `detail/predicates.hpp/.cpp` | novo | `orient2d`, `incircle` exatos (Shewchuk) |
| mesher | `detail/cdt.hpp/.cpp` | novo | Triangulação de Delaunay restrita (estrutura, inserção, restrições, limpeza) |
| mesher | `detail/size_field.hpp/.cpp` | novo | Campo de tamanho graduado de uma região |
| mesher | `detail/refine.hpp/.cpp` | novo | Refinamento de Ruppert/Chew |
| mesher | `detail/quad_split.hpp/.cpp` | novo | Recombinação, divisão em `Quad4`, suavização |
| mesher | `include/fem/mesher/free_mesher.hpp`, `free_mesher.cpp` | novo | `freeRegionMesh`: borda → malha de uma região |
| mesher | `include/fem/mesher/transfinite_mesher.hpp`, `transfinite_mesher.cpp` | alterado | Lados pares (`evenSides`); `RegionMesh` comum |
| mesher | `detail/region_border.hpp/.cpp` | novo | Os trechos de borda comuns, a sobreposição |
| mesher | `include/fem/mesher/drawing_mesher.hpp`, `drawing_mesher.cpp` | alterado | O método por região, os trechos, as barras internas, o relatório |
| io | `project_model.cpp`, `project_migration.cpp`, `project.hpp`, `binary_format.hpp` | alterado | Versão 7 |
| geom | `mesh_region_command.cpp`, `commands.hpp` | alterado | Opções Método e Tamanho |
| app | `fields.cpp`, `line_mesh_text.cpp`, `drafting_controller.cpp`, `i18n/femapp_pt_BR.ts` | alterado | Painel, relatório, textos |
| tests | `unit/mesher/test_predicates.cpp`, `test_cdt.cpp`, `test_free_mesher.cpp`, `test_drawing_mesher.cpp`, `perf/bench_delaunay.cpp`, … | novo/alterado | — |

## 4. Interfaces públicas

```cpp
// geom/drawing.hpp (ADR 0020, 0021)
enum class RegionMethod : std::uint8_t { Free, Structured };   // REQ-022-01
struct RegionMeshOptions {
    std::vector<Vec3> corners{};
    std::optional<std::array<int, 2>> divisions = std::nullopt;
    RegionElement element = RegionElement::Quad;
    RegionMethod method = RegionMethod::Free;                  // REQ-022-01
    std::optional<double> size = std::nullopt;                 // REQ-022-02, > 0
    friend bool operator==(const RegionMeshOptions&, const RegionMeshOptions&) = default;
};

// mesher/transfinite_mesher.hpp
struct TransfiniteOptions {
    std::optional<double> size; double tolerance; int threads;
    // 022 (§5.6): the sides that a free Quad region shares; the direction
    // class of each gets an even number of divisions.
    std::vector<std::array<geom::Vec3, 3>> evenSides{};        // ends and middle
};
// The mesh of one region, structured or free (replaces RegionGrid in meshDrawing).
struct RegionMesh {
    std::vector<geom::Vec3> nodes;
    std::vector<core::ElementType> types;
    std::vector<std::vector<std::int32_t>> elements;
    // Per node: where it lies (§5.9): -1 inside; else the index of the
    // border place in `places`.
    std::vector<std::int32_t> place;
    std::vector<BorderPlace> places;      // {loop, edge, side, onBar}
    double minAngle = 0.0;                // degrees, over all elements
};
[[nodiscard]] RegionMesh meshOfGrid(const TransfinitePlan&, const PlannedRegion&, const RegionGrid&);

// mesher/free_mesher.hpp
struct BorderNode { geom::Vec3 point; std::int32_t place = -1; };
// A border run between two fixed nodes: a piece of one curve, already
// divided (REQ-022-05, 11, 12).
struct BorderRun {
    std::vector<std::int32_t> nodes;      // indices into FreeInput::nodes, in order
    std::int32_t curve = -1;              // index into FreeInput::curves; -1 straight
    std::vector<double> at;               // curve parameter of each node
    bool frozen = false;                  // shared or carrying a bar: no Steiner point
    bool hole = false;                    // on an inner loop
};
struct FreeInput {
    geom::PlaneFrame frame;               // the plane of the region
    std::vector<BorderNode> nodes;
    std::vector<std::shared_ptr<const geom::Curve>> curves;
    std::vector<BorderRun> loops;         // closed runs of the loops (inner flagged `hole`)
    std::vector<BorderRun> bars;          // runs of the bars inside (constraints, not borders)
    std::vector<std::int32_t> points;     // nodes of the points inside
    SizeField size;                       // §5.3
    RegionElement element = RegionElement::Tri;
    double tolerance = 1e-9;
};
enum class FreeFailure : std::uint8_t { Inverted, TooManyPoints, Degenerate, Cancelled };
[[nodiscard]] tl::expected<RegionMesh, FreeFailure>
freeRegionMesh(const FreeInput& input, const std::stop_token& stop = {});

// mesher/drawing_mesher.hpp
struct BorderOrigin { geom::EntityId region{}; int side = -1; int loop = 0; int edge = -1; };
struct RegionMeshSummary { ... ; geom::RegionMethod method; int elements; double minAngle; };
struct RegionMeshReport { ...; std::vector<std::pair<geom::EntityId, RegionLeftOut>> fellBack{}; };
enum class RegionLeftOut : std::uint8_t { Holes, TooFewCorners, TooManyCorners, Inverted,
                                          Degenerate, TooManyPoints };
struct DrawingMeshError { enum class Kind { ..., Overlap }; ... };   // REQ-022-14
```

`freeRegionMesh` e `SizeField` são públicos para os testes e para a 027
(malha de faces), mas só o `meshDrawing` monta a `FreeInput` a partir do
desenho.

## 5. Dados e algoritmos

### 5.1 Os predicados (`detail/predicates`, NFR-022-02)

Porte em C++ de `orient2d` e `incircle` adaptativos do `predicates.c` de
J. R. Shewchuk (domínio público), com a nota de origem no arquivo. As
constantes (`epsilon`, `splitter`, limites de erro) vêm de uma inicialização
`constexpr` para `double` IEEE. Sem `long double`, sem FMA: a unidade é
compilada com `-ffp-contract=off` (GCC/Clang) e `/fp:precise` (MSVC). Um
`static_assert` confere `std::numeric_limits<double>::is_iec559`.

### 5.2 A triangulação de Delaunay restrita (`detail/cdt`)

- **Dados**: os pontos em `Vec2` (coordenadas no `PlaneFrame` da região,
  em torno de um ponto do plano; os predicados são exatos, e uma
  translação para a origem da caixa arredondaria os pontos novos na volta,
  quebrando o Delaunay perto de cantos de 1° — nota da implementação, T03);
  triângulos em vetores paralelos `v[3]`, `n[3]` (vizinho oposto a
  cada vértice) e um byte de bandeiras por aresta (`constrained`,
  `border`); um índice de segmento por aresta restrita (para a curva e a
  barra). Um triângulo envolvente de três pontos distantes (10⁴ × a caixa)
  some no fim.
- **Inserção**: Bowyer–Watson. Os pontos da borda entram numa ordem de
  Hilbert (determinística); a localização anda de triângulo em triângulo a
  partir do último criado (`orient2d`). A cavidade cresce por `incircle` e
  **não atravessa arestas restritas** (inserção restrita). Um ponto a menos
  de `tolerance` de um vértice existente é o mesmo vértice.
- **Restrições**: depois da borda, cada segmento (de laço ou de barra)
  é recuperado por trocas de aresta (Sloan 1993): as arestas que o cruzam
  vão para uma fila e são trocadas quando o quadrilátero é convexo; um
  vértice sobre o segmento (colinear exato, `orient2d == 0`) divide o
  segmento. Depois, a legalização de Lawson restaura o Delaunay restrito.
- **Dentro e fora**: uma inundação a partir do triângulo envolvente que
  conta as travessias de arestas de **laço** (as de barra não contam):
  ímpar é dentro. Os de fora e dos furos saem.

Complexidade esperada O(n log n) com a ordem de Hilbert.

### 5.3 O campo de tamanho (`detail/size_field`, REQ-022-02, 06)

`h_r` é o tamanho da região (o dela, o do MESH ou a diagonal da caixa / 20).
O campo é

```
h(x) = min( h_r , min_s ( h_s + 0.3 · |x − s| ) )
```

sobre amostras `s` da borda e das barras internas, cada uma com
`h_s = min(h_r, k_s, p_s)`:

- **curvatura** `k_s`: num arco ou curva de raio `R`, `R · π/8` (no máximo
  22,5° de arco por elemento; um círculo pequeno fica com ≥ 16 elementos);
- **proximidade** `p_s = d/2`, `d` a distância à borda mais próxima que não
  é vizinha: os segmentos do mesmo laço a menos de `2d` de comprimento de
  arco ficam de fora (assim um canto não conta), e o ponto achado tem de
  estar do lado de dentro (`(q − s)·n_s > 0`);
- **lados curtos**: as amostras ficam a no máximo `h_r/4` umas das outras
  e todo vértice do laço é amostra, logo um lado de comprimento `L` dá
  `p_s ≤ L` pelos vizinhos do outro lado do canto quando o canto é agudo,
  e a divisão (§5.4) dá ao menos um elemento.

A inclinação 0,3 dá a razão de 1,3 entre vizinhos (REQ-022-06). A consulta
usa um `BoxTree` das amostras, com o raio `(h_r − h_min)/0.3`.

### 5.4 Os trechos de borda (`detail/region_border`, REQ-022-11, 12)

Para as regiões livres:

1. Os **pontos de corte** de cada aresta de laço: os vértices dela, os
   vértices de outras regiões sobre ela, as pontas dos lados das
   estruturadas sobre ela, as pontas, vértices e cruzamentos de barras com
   ela, os pontos do desenho sobre ela.
2. As arestas cortadas viram **trechos**; trechos iguais (as pontas e os
   pontos a 1/4, 1/2 e 3/4, nos dois sentidos, como na 021) são um só,
   com as regiões donas.
3. Um trecho **congelado** (`frozen`) é partilhado por duas regiões,
   fica sobre o lado de uma estruturada, ou tem uma barra ao longo dele.
4. A **divisão** de cada trecho: sobre um lado estruturado, os nós dele
   entre as pontas (as pontas são puxadas como as das barras, §5.5 da
   021; senão `PartialContact`); senão, `n = max(1, ⌈∫ ds/h⌉)` com `h` o
   menor dos campos das donas, e os nós a passos iguais de `∫ ds/h`
   (integral numérica de Simpson ao longo da curva).
5. Se uma dona é livre de elemento `Quad`, `n` sobe a par (§5.7).

As regiões em sobreposição (REQ-022-14): pares do `BoxTree` das caixas; um
cruzamento próprio dos laços (o `intersect` das curvas, não nas pontas) ou
um ponto de dentro de uma (o centroide de um triângulo da sua triangulação
grosseira — barato: o da borda) dentro da outra é `Overlap`.

### 5.5 As barras internas (REQ-022-13)

Antes das regiões, um `meshLines` sem âncoras e com um elemento por trecho
dá o esqueleto das barras: os trechos já cortados nos cruzamentos. Os
trechos (ou partes) dentro de uma região livre viram `BorderRun` de barra,
divididos pelo campo de tamanho como os trechos da borda, mas **não**
congelados: o refinamento pode dividi-los. Os pontos do desenho dentro dela
viram nós. Depois da malha, as arestas restritas de barra dão, como na
021, as âncoras do `meshLinesAnchored` (pares de vizinhos): os elementos da
barra são as arestas da malha. Numa região estruturada as barras de dentro
seguem soltas (REQ-021-12).

### 5.6 O refinamento (`detail/refine`, REQ-022-05)

Uma fila FIFO de triângulos ruins, determinística:

- **ruim**: `R / ℓ_min > √2` (ângulo mínimo < 20,7°) ou **grande**:
  `R > 1.15 · h(c) / √3`, `c` o circuncentro;
- **ponto**: o circuncentro; se ele **invade** (fica no círculo diametral
  de) um segmento que pode ser dividido, divide-se o segmento no meio do
  parâmetro da curva (o nó fica sobre ela) — ou, se o segmento toca um
  canto do contorno de menos de 60°, no raio potência de 2 a partir do
  canto (cascas concêntricas); se invade um segmento **congelado**, o
  triângulo fica como está (como o `-Y` do Triangle);
- os triângulos que tocam um canto agudo (< 60°) só são divididos se
  forem grandes;
- **limite**: 50 milhões de pontos por região (`TooManyPoints`) e um tamanho
  mínimo de `tolerance · 100`; o `stop_token` é olhado a cada 4096
  inserções.

**Emenda proposta ao REQ-022-05** (descoberta neste design): os
triângulos junto de um trecho congelado não podem receber pontos na borda,
então o ângulo mínimo de 20° não é garantido neles. A emenda acrescenta à
exceção do REQ-022-05: "nem os que tocam um trecho de borda partilhado com
outra região ou com uma barra". Os testes (NFR-022-04) medem quantos
ficam abaixo, e o relatório dá o menor ângulo.

### 5.7 Os quadriláteros (`detail/quad_split`, REQ-022-08)

1. A borda de uma região `Quad` é dividida **no tamanho final** `h` e com
   número par de segmentos por trecho (§5.4, item 5); a triangulação
   grosseira usa os nós pares e o campo `2h`, e guarda o nó ímpar de cada
   segmento como o seu **meio fixo**. Um trecho não congelado pode ser
   dividido no refinamento; o meio da parte nova é o meio do parâmetro.
2. **Recombinação**: para cada aresta interna não restrita, a qualidade do
   quadrilátero dos dois triângulos, `q = 1 − max_k |θ_k − 90°| / 90°`
   (0 se não convexo); as arestas em ordem de `q` decrescente (empate:
   menores índices de nó), e um par se junta se os dois estão livres e
   `q ≥ 0,3`.
3. **Divisão**: um `Quad4` em quatro (meios das arestas e centro), um
   `Tri3` em três (meios e centroide). Os meios das arestas internas são
   partilhados por um mapa de arestas; os da borda são os meios fixos ou o
   ponto da curva no meio do parâmetro; os das barras, o meio do parâmetro
   da barra.
4. Os lados de uma estruturada que uma livre `Quad` partilha entram em
   `TransfiniteOptions::evenSides`: a classe de direção deles fica com
   divisões pares (sobe 1). Divisões próprias ímpares nessa classe são um
   `DivisionConflict`.

### 5.8 A suavização (REQ-022-09)

Cinco passadas de Laplace sobre os nós internos que não estão em barra
nem são pontos do desenho, em ordem de índice: o nó vai para a média dos
vizinhos só se o pior elemento em volta (ângulo mínimo para `Tri3`, `q` para
`Quad4`) não piora e nenhum fica invertido. Depois, a conferência: um
elemento de área com sinal ≤ 10⁻¹² × a média é `Inverted` (REQ-022-10).

### 5.9 A junção (`meshDrawing`, REQ-022-11 a 19)

```
1. método de cada região: Free, ou Structured → regionCorners; os que
   falham viram Free com o motivo em `fellBack` (REQ-022-03)
2. sobreposição (§5.4) → Overlap
3. esqueleto das barras (§5.5)
4. lados pares (§5.7.4) e planRegions das estruturadas
5. trechos das livres (§5.4), com os nós das estruturadas
6. puxão dos nós dos lados pelas barras (021 §5.5)
7. malhas das regiões em paralelo por blocos (grade da 021 ou
   freeRegionMesh), juntadas em ordem → RegionMesh
8. meshLinesAnchored com as âncoras das estruturadas e das livres
9. fusão: candidatos = os nós das barras e os nós de borda, de barra e de
   ponto das regiões (os internos não)
10. conformidade (contato parcial pelo contorno, como na 021), soltos,
    mapa (BorderOrigin: estruturada → side; livre → loop e edge), relatório
```

O relatório por região ganha o método, o número de elementos e o menor
ângulo (REQ-022-17). O progresso: 0,05 / 0,05 / 0,05 / 0,1 / 0,05 / 0,6 /
0,05 / 0,05 nas etapas.

### 5.10 Os padrões e o projeto (REQ-022-01, 21)

- O padrão do método é `Free`. Os testes da 021 que esperam a grade passam
  a pôr `Structured` nas regiões.
- Versão 7: o corpo `"mesh"` ganha `"method": "structured"` (só fora do
  padrão) e `"size": h`. A leitura recusa um método desconhecido e um
  tamanho ≤ 0 ou não finito.
- Migrações: `fromVersion5` (5 → 6) põe `"method": "free"` em toda
  região; `fromVersion6` (6 → 7) põe `"structured"` nas que não têm
  método. Assim, um arquivo da 021 abre com a malha de antes, e um mais
  antigo, livre.

### 5.11 O MESHREGION e o painel (REQ-022-15, 16)

- `MESHREGION [Corners/Divisions/Type/Method/Size] <exit>`: `M` pede
  `[Free/Structured] <atual>`; `S` pede `Size or [Auto] <atual>` (> 0).
  Cada um é um passo de desfazer (`endStep`). Cantos e divisões continuam
  valendo numa região livre (guardados para quando ela for estruturada).
- Painel: "Mesh method" (lista Free/Structured), "Mesh size" (texto: número
  ou Auto). Com alguma região livre, "Mesh corners" e "Mesh divisions"
  ficam só leitura (papel `Data`).

### 5.12 O `app`

Os textos novos do relatório (método, elementos, menor ângulo, as que
caíram para livre, `Overlap`, `TooManyPoints`, `Degenerate`), do
MESHREGION e do painel, com pt_BR. O `LineMeshJob` não muda.

## 6. Fluxo

```
MESH ─> LineMeshJob (worker) ─> meshDrawing
          ├─ métodos, sobreposição, esqueleto das barras
          ├─ planRegions(estruturadas, evenSides)
          ├─ trechos das livres (divididos uma vez)
          ├─ em paralelo por blocos: grade | freeRegionMesh
          │     freeRegionMesh: CDT → restrições → limpeza → refine
          │                     → [Quad: recombina → divide] → suaviza
          ├─ meshLinesAnchored
          └─ fusão, conformidade, mapa, relatório
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Estruturada sem cantos, com furos ou invertida | Malha livre, motivo em `fellBack` | REQ-022-03 |
| Elemento invertido ou degenerado na livre | Região de fora (`Inverted`/`Degenerate`) | REQ-022-10 |
| Pontos demais (tamanho minúsculo) | Região de fora (`TooManyPoints`) | REQ-022-10 |
| Duas regiões sobrepostas | Erro `Overlap` com as duas e o ponto | REQ-022-14 |
| Divisões próprias ímpares num lado com uma livre `Quad` | `DivisionConflict` | REQ-022-11 |
| Ponta de trecho longe dos nós de uma estruturada | `PartialContact` | REQ-022-11 |
| Esc | `Cancelled`, a malha mostrada fica | REQ-022-18 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_predicates` | unidade | NFR-022-02 | Casos quase degenerados (pontos a 1 ulp da reta/círculo) contra aritmética racional exata (`long long` em grades inteiras) |
| `test_cdt` | unidade | REQ-022-04, NFR-022-02 | Delaunay restrito, restrições presentes, furos removidos; colineares, cocirculares (grade), 10⁴ polígonos aleatórios com semente |
| `test_size_field` | unidade | REQ-022-06 | `h` perto de furo e faixa estreita; Lipschitz 0,3 |
| `test_free_mesher` | unidade | REQ-022-05, 07 a 10 | Quadrado, chapa com 3 furos, disco, spline, canto de 10° e 1°; ângulo ≥ 20° fora das exceções; `Quad4` entre 10° e 170°; nós da borda sobre a curva |
| `test_drawing_mesher` | integração | REQ-022-01 a 03, 11 a 19 | Livres e estruturadas vizinhas, viga na borda, enrijecedor dentro, sobreposição, 1 e 8 threads, cancelamento |
| `test_project_v5` (v7) | `io` | REQ-022-21 | Ida e volta; v6 → Structured; v5 → Free |
| `test_mesh_region_command` | `geom` | REQ-022-15 | Método e tamanho, desfazer |
| `test_region_mesh` | `app` | REQ-022-16, 17, 20 | Painel, relatório, traduções |
| `bench_delaunay` | desempenho | NFR-022-01 | 1 M `Tri3` ≤ 5 s, 1 M `Quad4` ≤ 6 s, 1000 regiões ≤ 4 s |

## 9. Alternativas consideradas

- **Biblioteca pronta** (Triangle: licença não livre para uso comercial;
  CGAL: GPL; Gmsh: GPL): recusadas pela licença MIT (constituição §7).
- **Divisão e conquista de Guibas–Stolfi**: mais rápida na triangulação
  inicial, mas o refinamento domina o tempo e precisa da inserção
  incremental de qualquer jeito.
- **Recombinação ótima (Blossom-Quad)**: melhor qualidade, muito mais
  código; a divisão final deixa tudo `Quad4` de qualquer forma. Fica para
  a 023 se as métricas pedirem.
- **Borda dividida no refinamento também nos trechos partilhados**:
  exigiria refazer as vizinhas (não paralelo). Congelar os trechos
  partilhados é o que mantém as regiões independentes (ADR 0021).

## 10. Riscos e mitigação

| Risco | Mitigação |
|-------|-----------|
| Contração FMA quebrar os predicados | `-ffp-contract=off` na unidade; teste com casos a 1 ulp em todas as plataformas (CI) |
| Refinamento sem terminar (ângulos pequenos, bordas congeladas) | Cascas concêntricas; triângulos de canto agudo só por tamanho; o limite de pontos e de tamanho mínimo |
| Qualidade junto das bordas congeladas | Borda dividida pelo mesmo campo graduado; emenda ao REQ-022-05 (§5.6); o relatório dá o menor ângulo |
| Desempenho de 1 milhão numa região só (serial) | Ordem de Hilbert, localização por caminhada, vetores planos, fila sem alocação; o bench no T de desempenho |
| A mudança do padrão quebrar testes e projetos da 021 | Migração 6 → 7 para `Structured`; os testes da 021 passam a pedir `Structured` |

## 11. Novas dependências

Nenhuma. Os predicados de Shewchuk são código de domínio público,
portado para o repositório (já previsto na arquitetura §1).
