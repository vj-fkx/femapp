# Design — 021 mesh-structured-2d

Status: aprovado · Data: 2026-12-17
Requisitos: [requirements.md](requirements.md) · ADR: [0020](../../decisions/0020-opcoes-de-malha-na-regiao.md)

## 1. Resumo da abordagem

- **As opções moram na região** (ADR 0020): a `RegionEntity` ganha
  `RegionMeshOptions` (cantos escolhidos, divisões, tipo). Elas seguem as
  transformações, entram no desfazer pelo `DrawingEdit` e vão ao projeto
  com a região (versão 6).
- **Os cantos ficam em `geom`**: `regionCorners` acha os cantos
  automáticos (vira de 30° ou mais) ou projeta os escolhidos no laço, e
  parte o laço em três ou quatro **lados**. O comando MESHREGION (de
  `geom`, como os de desenho) e o `mesher` usam a mesma função.
- **O gerador fica em `mesher`** (`transfinite_mesher.cpp`), em cinco
  passos:
  1. os lados de cada região;
  2. os lados comuns entre regiões, que viram um lado só, partilhado;
  3. as divisões por classes de lados (union-find), com a propagação e os
     conflitos;
  4. os nós de cada lado por comprimento de arco, com os nós puxados para
     as pontas das barras sobre a borda;
  5. a interpolação transfinita discreta e os elementos.
- **Uma função junta tudo**: `meshDrawing` chama o gerador das regiões e
  depois o `meshLines` da 009. Este recebe os nós das bordas como
  **âncoras**: elas partem as barras como pontos, e cada trecho de barra
  entre duas âncoras vizinhas de um lado vira um elemento só. Os nós das
  duas malhas são fundidos pela tolerância do desenho, e uma checagem de
  conformidade final pega os toques parciais entre regiões.
- **No `app`**, o MESH passa a chamar `meshDrawing`. O painel de
  propriedades mostra e edita as opções, e os textos novos ganham `tr()` e
  pt_BR.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 puro em `geom` e `mesher`; nada de plataforma. |
| GPU somente via QRhi (§3) | Sim | A cena da malha (004) já desenha `Tri3` e `Quad4`; os marcadores dos cantos são pré-visualização de comando (pontos), já pela QRhi. |
| Camadas / `core` sem Qt (§4) | Sim | `geom` guarda só pontos e inteiros (ADR 0020), sem depender de `mesher`; `mesher` depende de `core` e `geom`; o MESH continua no `app`. |
| Correção numérica (§5) | Sim | Grade analítica a 1e-12 (NFR-021-02); tolerâncias explícitas (a do desenho, a de área §5.6); nada de `==` em ponto flutuante. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova. Interpolação transfinita sem suavização (023). Testes de conformidade, qualidade e degenerados (§7.4). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp` | alterado | `RegionMeshOptions` e o campo `mesh` da `RegionEntity` |
| geom | `include/fem/geom/region_corners.hpp`, `region_corners.cpp` | novo | `regionCorners`, `RegionSide`, `regionSides` |
| geom | `transform.cpp` | alterado | os cantos transformados com a região |
| geom | `region.cpp`, `detail/occt_region.cpp` | alterado | regiões novas (REGION, booleanas) com as opções padrão (já pelo construtor) |
| geom | `mesh_region_command.cpp` (+ registro em `commands.cpp`) | novo | o comando MESHREGION (`MR`) |
| geom | `include/fem/geom/messages.hpp` | alterado | os `MessageId` e `OptionId` novos |
| mesher | `include/fem/mesher/transfinite_mesher.hpp`, `transfinite_mesher.cpp` | novo | as regiões em `Quad4`/`Tri3` |
| mesher | `include/fem/mesher/drawing_mesher.hpp`, `drawing_mesher.cpp` | novo | `meshDrawing`: regiões, barras, fusão, conformidade |
| mesher | `line_mesher.cpp`, `detail/line_anchors.hpp` | alterado/novo | as âncoras das bordas (interno ao `mesher`) |
| mesher | `include/fem/mesher/mesh_progress.hpp` | novo | progresso e cancelamento |
| io | `project_model.cpp`, `project.hpp`, `project_migrations.cpp` | alterado | versão 6: `mesh` da região; migração 5 → 6 |
| app | `line_mesh_job.cpp/.hpp` | alterado | chama `meshDrawing`; o relatório e o mapa novos; cancelável |
| app | `line_mesh_text.cpp/.hpp` | alterado | o relatório e os erros das regiões; sai o `regionsIgnored` do MESH |
| app | `drafting_controller.cpp`, `main_window.cpp` | alterado | o MESH com as regiões; as mensagens do MESHREGION |
| app | `fields.cpp` | alterado | as opções no painel de propriedades |
| app | `i18n/femapp_pt_BR.ts` | alterado | as traduções |
| tests | `unit/geom/test_region_corners.cpp`, `unit/geom/test_mesh_region_command.cpp`, `unit/mesher/test_transfinite.cpp`, `unit/mesher/test_drawing_mesher.cpp`, `unit/io/test_project_*`, `unit/app_widgets/test_region_mesh.cpp`, `perf/bench_transfinite.cpp` | novo/alterado | §8 |

## 4. Interfaces públicas

```cpp
// --- geom/drawing.hpp ------------------------------------------------------
// REQ-021-03, 07, 14 (ADR 0020): the mesh options of a region.
enum class RegionElement : std::uint8_t { Quad, Tri };

struct RegionMeshOptions
{
    std::vector<Vec3> corners{};                // empty: automatic; else 3 or 4, in order
    std::optional<std::array<int, 2>> divisions; // per direction, >= 1; empty: from the size
    RegionElement element = RegionElement::Quad;
    friend bool operator==(const RegionMeshOptions&, const RegionMeshOptions&) = default;
};

struct RegionEntity
{
    Vec3 normal = Vec3::UnitZ();
    std::vector<RegionLoop> loops{};
    RegionMeshOptions mesh{};                    // REQ-021-25 (new)
    friend bool operator==(const RegionEntity&, const RegionEntity&) = default;
};

// --- geom/region_corners.hpp -----------------------------------------------
inline constexpr double kCornerAngle = std::numbers::pi / 6.0; // REQ-021-02: 30 degrees

// A place on the outer loop: the edge and the parameter of its curve.
struct LoopPlace
{
    std::size_t edge = 0;
    double t = 0.0;
    Vec3 point = Vec3::Zero();
};

struct RegionCorners
{
    enum class Source : std::uint8_t { Automatic, Picked };
    enum class Problem : std::uint8_t { None, Holes, TooFew, TooMany, PickedOffLoop };
    Source source = Source::Automatic;
    Problem problem = Problem::None;
    std::vector<LoopPlace> corners;     // 3 or 4 when problem is None, in loop order
    std::size_t automaticCount = 0;     // for the message of TooFew/TooMany
};

// REQ-021-02, 03, 04: the corners of `region`: the picked ones projected on
// the outer loop (within `tol`), else the vertices turning by kCornerAngle or
// more. PickedOffLoop falls back to the automatic ones (REQ-021-23).
[[nodiscard]] RegionCorners regionCorners(const RegionEntity& region, double tol);

// REQ-021-01, 05: a side, from one corner to the next along the outer loop:
// the pieces of edges it runs over (an edge split at a picked corner).
struct RegionSide
{
    struct Piece
    {
        EdgeShape shape;
        double from = 0.0; // parameters on the curve of `shape`, walked from -> to
        double to = 0.0;
    };
    std::vector<Piece> pieces;
    double length = 0.0;
    Vec3 start = Vec3::Zero();
    Vec3 end = Vec3::Zero();
};
[[nodiscard]] std::vector<RegionSide> regionSides(const RegionEntity& region,
                                                  const RegionCorners& corners);

// --- mesher/mesh_progress.hpp ----------------------------------------------
struct MeshProgress
{
    std::function<void(double)> report{}; // 0..1, from any thread
    std::stop_token stop{};
};

// --- mesher/transfinite_mesher.hpp -----------------------------------------
// REQ-021-17: why a region was left out.
enum class RegionLeftOut : std::uint8_t { Holes, TooFewCorners, TooManyCorners, Inverted };

struct RegionMeshSummary
{
    geom::EntityId region{};
    std::array<int, 2> divisions{};      // direction 1, direction 2 (3 sides: apex sides, base)
    bool pickedCorners = false;
    bool cornersDropped = false;         // REQ-021-23: picked corners off the loop
    bool propagated = false;             // REQ-021-09: divisions raised by a neighbour
};

struct RegionMeshReport
{
    std::vector<RegionMeshSummary> meshed;
    std::vector<std::pair<geom::EntityId, RegionLeftOut>> leftOut;
    std::vector<geom::EntityId> unlinked;  // REQ-021-12: bars and points inside a region
    std::vector<std::pair<geom::EntityId, geom::Vec3>> snapped; // REQ-021-11: bar ends a node moved to
};

// --- mesher/drawing_mesher.hpp ---------------------------------------------
struct DrawingMeshOptions
{
    LineMeshOptions lines{};               // the defaults.length is the MESH size
    std::vector<geom::EntityId> entities;  // all when empty
    int threads = 0;
};

// REQ-021-16: where a node of a region border comes from.
struct BorderOrigin
{
    geom::EntityId region{};
    int side = 0;                          // 0..3, from the first corner
};

struct DrawingMeshMap
{
    std::vector<ElementOrigin> elements;   // regions: {region, 0}
    std::vector<NodeOrigin> nodes;         // entities through the node (region border edges too)
    std::vector<std::vector<BorderOrigin>> borders; // per node; empty inside a region or on a bar
};

struct DrawingMeshReport
{
    LineMeshReport lines;
    RegionMeshReport regions;
    std::array<int, core::kElementTypeCount> elementsByType{};
};

struct DrawingMeshResult
{
    core::Mesh mesh;
    DrawingMeshMap map;
    DrawingMeshReport report;
};

struct DrawingMeshError
{
    enum class Kind : std::uint8_t {
        Nothing,            // no lines, points or meshable regions
        Lines,              // the 009 error, in `lines`
        DivisionConflict,   // REQ-021-10: regions and the side, in `conflicts`
        PartialContact,     // REQ-021-10
        BarOffNode,         // REQ-021-11: the bar and the region
        Cancelled,
    };
    Kind kind = Kind::Nothing;
    LineMeshError lines{};
    struct Conflict
    {
        geom::EntityId first{};
        geom::EntityId second{};
        geom::Vec3 at = geom::Vec3::Zero(); // a point of the side
    };
    std::vector<Conflict> conflicts;
    std::vector<geom::EntityId> regionsLeftOut; // all regions refused (with Nothing)
};

// REQ-021-01 to 18: the regions and the bars of `drawing` as one mesh.
[[nodiscard]] tl::expected<DrawingMeshResult, DrawingMeshError>
meshDrawing(const geom::Drawing& drawing, const DrawingMeshOptions& options,
            const MeshProgress& progress = {});
```

`meshLines` fica como está para quem já o usa; `meshDrawing` é o novo
caminho do MESH. O `LineMeshMap` do 010 (as atribuições pelo mapa) passa a
ser o `DrawingMeshMap`, que tem os mesmos dois vetores e mais as bordas.
Onde o `app` usa `LineMeshMap`, ele troca de tipo sem mudar a lógica.

## 5. Dados e algoritmos

### 5.1 Os cantos (`regionCorners`, REQ-021-02, 03, 04)

- **Furos**: com mais de um laço, o resultado é `Holes`.
- **Escolhidos**: para cada ponto, o ponto mais próximo no laço externo
  (`closestPoint` de cada aresta). Ele vale se ficar a menos de 10 × a
  tolerância do desenho (as transformações acumulam erro). Os cantos são
  ordenados pelo percurso do laço, começando pelo primeiro escolhido, para
  que a direção 1 vá do canto 1 ao 2, como foram escolhidos. Se um ponto
  não cair no laço, o resultado é `PickedOffLoop`, com os cantos
  automáticos.
- **Automáticos**:
  - o ângulo em cada vértice do laço é o ângulo entre a tangente de
    chegada (no fim da aresta anterior, no sentido do laço) e a de saída;
  - vértices com 30° ou mais (`kCornerAngle`, menos 1e-9) são candidatos;
  - com 3 ou 4 candidatos, eles são os cantos;
  - com menos, o resultado é `TooFew` (um círculo tem zero); com mais,
    `TooMany`. Nos dois, `automaticCount` diz quantos achou;
  - o primeiro canto automático é o primeiro candidato a partir do início
    da aresta 0.
- **Três cantos**: o canto que colapsa (o "ápice") é o de menor ângulo
  interno, isto é, o de maior virada (a ponta mais aguda). Os cantos são
  rodados para que ele seja o canto 0. Assim os lados 0 e 2 se encontram
  nele (a direção 1) e o lado 1 é a base (a direção 2).

### 5.2 Os lados (`regionSides`)

Os lados são o laço partido nos cantos. Um canto no meio de uma aresta
parte a aresta pelo parâmetro (`LoopPlace::t`), sem mudar o desenho
(REQ-021-03). Cada lado guarda as suas peças, o comprimento (a soma dos
`length(curve, a, b)`), o início e o fim.

### 5.3 Os lados comuns (REQ-021-09, 10)

Duas regiões partilham um lado quando:

- as pontas coincidem, na mesma ordem ou trocadas, a menos da tolerância;
- os comprimentos diferem menos que a tolerância;
- os pontos a 1/4, 1/2 e 3/4 do comprimento coincidem.

Os candidatos saem de um `geom::BoxTree` das caixas dos lados. Os lados
iguais viram um **lado canônico** só, com um sentido próprio; cada região
guarda o índice dele e se o percorre ao contrário.

### 5.4 As divisões (REQ-021-05 a 07, 09, 10)

- **As classes**: cada região tem duas classes, uma por direção. Na de 4
  lados, a direção 1 são os lados 0 e 2 e a direção 2, os lados 1 e 3; na
  de 3 lados, a direção 1 são os lados 0 e 2 (os do ápice) e a direção 2,
  o lado 1. Um union-find liga as classes dos lados canônicos partilhados.
- **O número de cada classe**:
  - com divisões próprias numa só região da classe (ou o mesmo número em
    todas as que têm), vale esse número;
  - com números próprios diferentes, a malha é recusada com
    `DivisionConflict`. O conflito lista o par de regiões e um ponto do
    lado que liga as duas cadeias (a aresta do union-find onde as raízes
    tinham números diferentes);
  - sem números próprios, vale o maior n = max(1, ⌈L/h − tol⌉) dos lados
    da classe, com h o tamanho do MESH e tol = 1e-9 relativo (REQ-009-06).
    Sem tamanho, n = 1;
  - uma região cujo número ficou maior que o seu próprio cálculo é marcada
    `propagated`.

### 5.5 Os nós dos lados (REQ-021-08, 11)

- **Os nós iniciais**: cada lado canônico com n divisões recebe n + 1 nós
  por comprimento de arco (`parameterAtLength` peça por peça). As pontas
  são os cantos.
- **As pontas das barras**: depois, os **pontos de ligação** das barras
  são achados. São as pontas e os vértices das linhas e polilinhas, os
  pontos, e as interseções das barras com os lados (`intersect` das
  curvas). Os que caem sobre um lado (a menos da tolerância) seguem estas
  regras:
  - se coincidir com um nó, nada muda;
  - senão, o nó interior mais próximo que ainda não foi puxado e fica a
    menos de meio elemento (a metade do menor dos dois elementos vizinhos)
    é puxado para lá. O parâmetro dele no lado muda, e a ordem dos nós no
    lado é mantida: um nó nunca passa do vizinho;
  - sem nó que sirva, o erro é `BarOffNode`, com a barra e a região.
- **A ordem**: os pontos são tratados na ordem do desenho e, numa
  entidade, na ordem dos vértices. O resultado é determinístico.
- **Os lados partilhados**: o puxão vale para o lado canônico, então as
  duas regiões o veem.
- **O relatório**: cada puxão entra em `snapped`.

### 5.6 A interpolação transfinita (REQ-021-13 a 15)

- **Os parâmetros**: com os nós dos lados (B embaixo, de 0 a n1; R à
  direita; T em cima; L à esquerda, todos orientados de modo que i cresce
  com u e j cresce com v), sB_i, sT_i, sL_j e sR_j são os parâmetros
  normalizados de comprimento de arco dos nós, de 0 a 1.
- **A interpolação discreta**, para 0 < i < n1 e 0 < j < n2:

  ```
  u = ((1 − sL_j)·sB_i + sL_j·sT_i) / (1 − (sT_i − sB_i)(sR_j − sL_j))
  v = ((1 − sB_i)·sL_j + sB_i·sR_j) / (1 − (sR_j − sL_j)(sT_i − sB_i))
  P = (1−u)·L_j + u·R_j + (1−v)·B_i + v·T_i
      − [(1−u)(1−v)·C00 + u(1−v)·C10 + (1−u)v·C01 + uv·C11]
  ```

  É a interseção das retas de parâmetro (Thompson, "Handbook of Grid
  Generation", cap. 3), que reproduz a grade exata com lados de
  distribuição não uniforme. Com distribuição uniforme, u = i/n1 e
  v = j/n2.
- **Três lados**: o lado do ápice (o lado 3, à esquerda) tem comprimento
  zero, e os seus n2 + 1 nós são o mesmo ponto, o ápice. A fórmula é a
  mesma.
- **O plano**: os lados ficam no plano da região, e P é combinação afim
  deles, então os nós ficam no plano a menos do arredondamento. Os nós
  são projetados de volta no plano (normal e um ponto do laço) para
  apagar o erro.
- **Os elementos**:
  - `Quad`: (i,j), (i+1,j), (i+1,j+1), (i,j+1), no sentido anti-horário
    em torno da normal. A ordem de B, R, T e L segue o laço externo, que
    já é anti-horário (ADR 0017);
  - `Tri`: cada quadrilátero vira dois triângulos pela diagonal mais
    curta. Num empate a 1e-12 relativo, a diagonal de (i,j) a
    (i+1,j+1), para o resultado ser determinístico;
  - `Quad` de três lados: na coluna i = 0, que encosta no ápice, cada
    quadrilátero tem dois nós iguais (o ápice) e vira um `Tri3` com os
    três nós distintos.
- **A checagem**: a área com sinal de cada elemento em torno da normal,
  (b − a) × (c − a) · n / 2 (os quadriláteros como dois triângulos), deve
  ser maior que 1e-12 × (a área da região / o número de elementos). Senão
  a região sai com `Inverted` (REQ-021-15).
- **O custo**: O(n1·n2) por região. As regiões são independentes e rodam
  em paralelo, em blocos de regiões por `std::jthread` (as `threads` das
  opções; 0 usa todos os núcleos). Os resultados são juntados na ordem do
  desenho, então são determinísticos (REQ-021-16).

### 5.7 As âncoras das barras (REQ-021-11, 12)

- **O que o `meshLines` recebe**: `detail::LineAnchors` (interno ao
  `mesher`, fora do header público) com:
  - os nós de todos os lados canônicos, que partem as peças das barras
    como os pontos do REQ-009-03, sem entrar nas `splits` do relatório;
  - os pares de âncoras vizinhas de um mesmo lado.
- **Os trechos inteiros**: um trecho de barra entre duas âncoras que
  formam um desses pares vira um elemento só (`Line2`; com `quadratic`, o
  nó do meio na curva). Assim a barra e a região usam os mesmos nós
  (REQ-021-11).
- **Barras e pontos no interior** (REQ-021-12): uma barra ou um ponto
  dentro de uma região malhada (o ponto médio de um trecho dentro do laço
  e fora da borda, pelo teste de ponto em região de `geom`) é malhado
  normalmente e entra em `unlinked`.

### 5.8 A junção e a conformidade (`meshDrawing`)

- **A ordem**:
  1. regiões escolhidas: cantos, lados, lados comuns, divisões, nós dos
     lados;
  2. o `meshLines` com as âncoras;
  3. os nós das regiões (`MeshBuilder`): primeiro os nós dos lados
     canônicos, depois os do interior, região por região;
  4. a fusão dos nós das barras e das regiões pela mesma grade de hash e
     union-find da 009 (a posição do primeiro);
  5. os elementos: as barras como na 009, depois os das regiões, na ordem
     do desenho.
- **Os grupos**: `entity <id>` para cada região, como no REQ-009-09.
- **A conformidade**: cada aresta de elemento 2D é contada por um mapa de
  pares de nós. Uma aresta contada uma vez é de borda. Se o ponto médio de
  uma aresta de borda de uma região cair no interior de uma aresta de
  borda de outra região (`BoxTree` das arestas de borda), o toque é
  parcial: o erro é `PartialContact`, com as duas regiões e o ponto.
- **O progresso**: os passos 1 a 5 têm pesos 0,1; 0,2; 0,3; 0,3; 0,1. O
  `stop_token` é olhado entre as regiões e entre os passos.

### 5.9 As transformações (REQ-021-23)

- **Os cantos seguem a região**: o `transformed` de `geom` aplica `s` a
  cada canto de `mesh.corners`. As regiões só se movem inteiras (os grips
  são o centróide, REQ-019-24), então os cantos continuam no laço.
- **As cópias** (COPY, ARRAY, a cópia do MIRROR) copiam a entidade e as
  opções com ela.
- **Opções padrão**: REGION, as booleanas e as regiões importadas (020)
  constroem `RegionEntity` com o `mesh` padrão.
- **O EXPLODE** some com a região.
- **Cantos fora do laço**: o caso "deixarem de cair sobre o laço" só
  aparece por erro numérico, e então é tratado ao malhar.
  `regionCorners` devolve `PickedOffLoop`, a malha usa os automáticos, o
  relatório marca `cornersDropped` e o console avisa. O MESHREGION também
  avisa ao mostrar os cantos. Os cantos guardados não são apagados sem
  uma edição do usuário (o MESH não muda o desenho, REQ-009-15).

### 5.10 O MESHREGION (REQ-021-20, 22)

Um comando de `geom` (`CommandSession`), como os de edição:

1. **"Select regions:"**: a seleção, só regiões; as outras entidades são
   ignoradas com aviso.
2. **"MESHREGION [Corners/Divisions/Type] <exit>:"**:
   - **Corners** pede "Corner 1 or [Auto]:" até o 3º e o 4º. "Corner 4 or
     <three corners>:" aceita Enter para ficar com três. Os pontos vêm com
     os snaps. O comando aceita um ponto só se ele cair no laço externo,
     senão "The point is not on the boundary of the region" e pede de
     novo. Com várias regiões escolhidas, Corners é recusado ("Pick the
     corners of one region at a time"). **Auto** apaga os escolhidos;
   - **Divisions** pede "Divisions along direction 1 or [Auto]:" e "...
     direction 2:", inteiros ≥ 1;
   - **Type** pede "[Quad/Tri] <Quad>:".
3. **O desfazer**: cada opção aplicada é um `DrawingEdit` com as regiões
   alteradas, um passo do desfazer.
4. **A pré-visualização** (REQ-021-22): enquanto o comando roda, os cantos
   atuais de cada região escolhida (`regionCorners`) são marcados com o
   número de cada um (1 a 4), como os marcadores de pré-visualização da
   018. Com um problema, a mensagem diz qual (furos, N cantos achados).
5. **Atalho**: `MR` (livre na tabela de comandos de `geom`).

### 5.11 O painel de propriedades (REQ-021-21)

Para uma região, o `fields.cpp` ganha três campos:

- "Mesh corners": só leitura, "Auto (4)", "Picked (3)" ou "None (6
  found)";
- "Mesh divisions": "Auto" ou "n1 × n2", editável como texto, "Auto" ou
  dois inteiros;
- "Mesh element": uma lista, Quad ou Tri.

As edições passam pelo mesmo `DrawingUndoCommand` das outras propriedades.
Com várias regiões selecionadas, os valores diferentes aparecem como
"*varies*", como já fazem os outros campos.

### 5.12 O projeto (REQ-021-25)

- **A versão**: `kProjectFormatVersion` vai a 6, e o binário também.
- **O corpo da região** ganha `"mesh"`, escrito só quando não é o padrão,
  para os arquivos ficarem iguais aos de antes quando ninguém mexe:

  ```json
  {"corners": [[x,y,z], ...], "divisions": [n1, n2], "element": "tri"}
  ```

  Cada chave é opcional. As leituras recusam:
  - um número de cantos diferente de 0, 3 e 4;
  - divisões menores que 1;
  - um tipo desconhecido (`ProjectError` com o ponto da árvore).
- **A migração 5 → 6** não muda nada: sem `"mesh"`, as opções são as
  padrão. O passo existe para a cadeia de versões.

### 5.13 O `app`

- **O `LineMeshJob`**: chama `meshDrawing` com as entidades e o tamanho do
  MESH, numa thread de trabalho, e passa a cena, o
  `DrawingMeshReport`, o `DrawingMeshMap` e a revisão. A cena já desenha
  `Tri3` e `Quad4` (004).
  - **O cancelamento**: o Esc durante o MESH cancela pelo `stop_source`
    (REQ-G-05).
- **O `line_mesh_text`**: ganha o relatório das regiões (REQ-021-17) e os
  erros novos. O `regionsIgnored` sai do MESH (REQ-021-19) e fica nas
  atribuições, até a 024.
- **Os textos**: todos em `tr()`, com a tradução pt_BR (REQ-021-24), num
  teste que confere os contextos no `.ts` como o da 020.

## 6. Fluxo

```
MESH (DraftingController) ── tamanho ──> MainWindow ──> LineMeshJob::start
   └─ worker thread: meshDrawing(drawing copy, options, progress)
        ├─ transfinite: cantos → lados → lados comuns → divisões → nós dos lados
        │                (puxados pelas pontas das barras)
        ├─ meshLines(drawing, options + âncoras)
        ├─ nós e elementos das regiões (paralelo por região, juntados em ordem)
        ├─ fusão (hash + union-find) e conformidade
        └─ DrawingMeshResult | DrawingMeshError
   └─ queued: finished(scene, report, map, revision) | failed(error)
        └─ viewport mostra; console escreve o relatório (line_mesh_text)

MESHREGION (geom CommandSession) ── opção ──> DrawingEdit ──> DrawingUndoCommand
   └─ preview: regionCorners → marcadores numerados
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Região com furo, ou sem 3–4 cantos | fora da malha, `leftOut` com o motivo; o resto é malhado | REQ-021-04 |
| Cantos escolhidos fora do laço | os automáticos, `cornersDropped`, aviso no console | REQ-021-23 |
| Elemento invertido ou de área quase zero | a região sai com `Inverted`; o resto é malhado | REQ-021-15 |
| Divisões próprias diferentes numa cadeia | `DivisionConflict` com o par e o lado; malha anterior mantida | REQ-021-10 |
| Toque em parte de um lado | `PartialContact` com o par e o ponto; malha anterior mantida | REQ-021-10 |
| Ponta de barra sobre a borda sem nó a menos de meio elemento | `BarOffNode` com a barra e a região; malha anterior mantida | REQ-021-11 |
| Nada malhável (sem barras e todas as regiões fora) | `Nothing`, com as regiões e os motivos | REQ-021-04, REQ-009-14 |
| Erro da 009 (sobreposição) | `Lines`, como antes | REQ-009-04 |
| Cancelado | `Cancelled`; malha anterior mantida | REQ-021-18 |
| MESHREGION: ponto fora do laço; Corners com várias regiões; número inválido | mensagem e o pedido de novo | REQ-021-20 |
| Projeto com `mesh` inválido | `ProjectError` com o ponto da árvore | REQ-021-25 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_region_corners`: retângulo, trapézio, setor de anel (4 cantos); triângulo (3, ápice no mais agudo); círculo (0), hexágono (6); vértice a 29° e a 31°; com furo; escolhidos no meio de uma aresta, ordem e partição dos lados; fora do laço | unitário | 01–04, 23 | exatos / tolerância do desenho |
| `test_transfinite`: grade de retângulo, paralelogramo e setor de anel em `Quad4` contra a analítica; `Tri3` pela diagonal mais curta; 3 lados com a fileira de `Tri3`; lado em spline (nós na curva); lados não uniformes após o puxão | verificação | 05, 06, 08, 13, 14, NFR-02 | 1e-12 relativo |
| Conformidade e degenerados: cada aresta interna em exatamente 2 elementos, sem nós soltos; lado quase zero, cantos quase colineares; região côncava recusada (`Inverted`) | unitário | 15, NFR-04 | áreas > 0 |
| `test_drawing_mesher`: faixa em L de regiões com lados comuns e propagação; conflito de divisões próprias; toque parcial; viga na borda com os nós comuns (contagem de elementos da barra = divisões do lado); ponta de barra puxada e longe demais; barra e ponto no interior (`unlinked`); fusão com as barras | integração | 09–12, 16, 17 | contagens exatas |
| Determinismo e cancelamento: 1 e 8 threads dão a mesma malha; stop no meio dá `Cancelled` | unitário | 16, 18 | igualdade |
| `test_mesh_region_command`: Corners (3 e 4, Auto, ponto fora), Divisions, Type, várias regiões, desfazer e refazer; os cantos após MOVE, MIRROR, SCALE, COPY; opções padrão após UNION e REGION | unitário (`geom`) | 20, 22, 23 | tolerância do desenho |
| Projeto: ida e volta das opções em texto e binário; arquivo v5 lido com as opções padrão; `mesh` inválido recusado; projeto sem opções igual byte a byte ao de antes (menos a versão) | unitário (`io`) | 25 | igualdade |
| `test_region_mesh` (app): MESH com regiões e linhas, o relatório; o painel de propriedades com desfazer; Esc cancela; textos no `.ts` | widgets | 19, 21, 24 | — |
| `bench_transfinite`: 1 região 1000 × 1000 e 1000 regiões 32 × 32 com lados comuns, o melhor de três em Release | benchmark | NFR-01 | ≤ 2 s |
| Cobertura de `mesher` | CI | NFR-03 | ≥ 80% |
| Roteiro manual (AC-8) | manual | 19–22, NFR-01 | 30 FPS |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Opções no `setup::Document` por id | Exigiria acompanhar transformações e cópias à parte (ADR 0020). |
| Cantos guardados como (aresta, parâmetro) | Quebram quando uma booleana ou um MIRROR reordena as arestas; pontos 3D transformados e projetados são robustos. |
| TFI contínua (lados parametrizados, nós interiores por u = i/n) | Não respeita os nós puxados pelas barras nem distribuições não uniformes; a discreta (§5.6) é exata para os lados dados. |
| Suavização (Laplace/Winslow) para regiões côncavas | Fica com a 023; aqui a região é recusada com o motivo (REQ-021-15). |
| Malhar as barras primeiro e forçar os nós delas nos lados | As divisões dos lados opostos precisam ser iguais; deixar as barras mandarem quebraria isso. O puxão de um nó (§5.5) liga as pontas sem mudar as contagens. |
| Um gerador único novo no lugar do `meshLines` | Reescreveria a 009 testada; as âncoras são uma extensão pequena e interna. |

## 10. Riscos e mitigação

- Regiões curvas ou côncavas dão elementos ruins sem estarem invertidos →
  a 023 traz as métricas; aqui só a recusa dos invertidos, e o usuário
  pode escolher outros cantos.
- O puxão de nós por muitas barras num lado curto pode esgotar os nós →
  erro claro `BarOffNode` com a barra; o usuário aumenta as divisões.
- Os lados comuns por comparação geométrica podem errar em lados quase
  iguais → a comparação usa pontas, comprimento e três pontos internos; a
  checagem de conformidade final pega o que escapar (`PartialContact`).
- As âncoras mexem no `meshLines` testado → elas só existem quando há
  regiões; sem regiões, os testes da 009 e da 016 devem passar sem mudança
  de resultado.
- O 1 milhão de `Quad4` em 2 s depende da fusão de nós → os nós das
  regiões já saem únicos por lado canônico; só os nós dos lados entram na
  grade de hash com as barras, não os do interior.

## 11. Novas dependências

Nenhuma.
