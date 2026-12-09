# Design — 017 drafting-edit

Status: aprovado · Data: 2026-12-08
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

A 016 deixou o desenho com sete formas, as curvas da 015 por trás de cada uma
e os comandos como máquinas de estado (`DraftCommand`). Esta feature
acrescenta quatro coisas.

1. **A geometria da edição em `geom`, como funções puras** (`modify.hpp`):
   - uma transformação de semelhança (girar, escalar, espelhar) aplicada a
     cada forma, que preserva o tipo;
   - o pedaço de uma entidade entre dois parâmetros, como entidade do mesmo
     tipo (a base do TRIM, do EXTEND e da concordância);
   - offset, trim, extend, concordância, chanfro, matriz, explodir e unir.

   Tudo usa as curvas e as interseções da 015 e da 016 (`intersect`,
   `closestPoint`), relativo a um ponto da entidade, como na 015.
2. **Os comandos novos e os grips em `geom`**, como `DraftCommand`s. Os
   grips são um comando a mais, que a sessão começa sem nome quando um grip
   é clicado. Dois tipos de entrada entram na sessão: o **pick** (a entidade
   sob o clique e o raio do clique, para o TRIM, o EXTEND, o OFFSET, a
   concordância e o chanfro) e o **raio** (os pontos da cerca do Fence).
3. **A linhagem das entidades.** O `DrawingEdit` passa a dizer de onde veio
   cada entidade nova: peças de uma entidade dividida, entidades absorvidas
   por um JOIN, a ponte (arco ou chanfro) entre duas. `geom` só descreve;
   uma função de `setup` traduz a linhagem numa `DocumentEdit` que põe as
   peças nos alvos (REQ-017-29 a 31). O `app` empurra as duas mudanças como
   um passo só do desfazer (ADR 0015).
4. **O `app` e o `render`.** O menu Modify, o modo de pick do viewport
   (clique e raio), os grips desenhados e clicados, e a mensagem dos avisos
   das atribuições. O arquivo de projeto não muda (REQ-017-39).

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 e Eigen em `geom` e `setup`; Qt Widgets no `app`. Nenhum código de plataforma. |
| GPU somente via QRhi (§3) | Sim | Os grips e a cerca são pintados pelo `SelectionOverlay`, como os marcadores de hoje. Nenhum shader novo. |
| Camadas / `core` sem Qt (§4) | Sim | Geometria, comandos e grips em `geom`; a linhagem nos alvos em `setup`, que já depende de `geom` (os alvos usam `geom::EntityId`). Nenhuma dependência nova entre módulos (ADR 0015). |
| Correção numérica (§5) | Sim | Transformações, offsets exatos, cortes, concordâncias e chanfros conferidos contra fórmulas fechadas, também transladados para 1e6 e escalados (NFR-017-01). O offset aproximado tem a tolerância medida dos dois lados (NFR-017-02). A AC-6 compara a análise das peças com a da barra inteira. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova. O offset de polilinhas segue o algoritmo conhecido (offset bruto, corte nas autointerseções, descarte pela distância), escrito aqui sobre as curvas próprias (§9). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp`, `drawing.cpp` | alterado | `Derivation` e `DrawingEdit::derived` (REQ-017-29 a 31) |
| geom | `include/fem/geom/modify.hpp` | novo | As funções puras da edição (§4.2) |
| geom | `transform.cpp` | novo | `Similarity` e `transformed` (REQ-017-05, 09) |
| geom | `entity_piece.cpp`, `nurbs_curve.cpp` | novo / alterado | `pieceOf`, `openAt` e a inserção de nós da NURBS (§5.2) |
| geom | `offset.cpp` | novo | O offset exato e o aproximado (REQ-017-11 a 13) |
| geom | `trim_extend.cpp` | novo | Cortes, `trimAt`, `extendAt` e a cerca (REQ-017-14 a 18) |
| geom | `fillet_chamfer.cpp` | novo | Concordância e chanfro, também dentro da polilinha e no RECTANG (REQ-017-19 a 23) |
| geom | `array_join.cpp` | novo | Matrizes, explodir e unir (REQ-017-24 a 28) |
| geom | `grips.cpp` | novo | `gripsOf` e `stretchGrip` (REQ-017-34, 35) |
| geom | `include/fem/geom/commands.hpp`, `commands.cpp`, `detail/draft_command.hpp` | alterado | Os pedidos, opções e mensagens novos; `feedPick`, `feedRay`, `startGrip`; `InputKind::Pick` e `Ray` |
| geom | `include/fem/geom/command_input.hpp`, `command_input.cpp` | alterado | Os nomes e atalhos novos (REQ-017-40) |
| geom | `modify_commands.cpp`, `trim_commands.cpp`, `offset_commands.cpp`, `grip_command.cpp`, `draw_commands.cpp` | novo / alterado | ROTATE, MIRROR, SCALE, ARRAYRECT, ARRAYPOLAR, EXPLODE, JOIN; TRIM, EXTEND; OFFSET, FILLET, CHAMFER; os grips; o RECTANG com Fillet e Chamfer |
| setup | `include/fem/setup/follow_entities.hpp`, `follow_entities.cpp` | novo | A linhagem nos alvos do documento, com os avisos (REQ-017-29 a 31) |
| render | `viewport.hpp/.cpp`, `selection_overlay.cpp`, `drawing_detail.hpp/.cpp` | alterado | `MouseMode::PickEntity`, o raio de um pixel, os grips (desenho e clique), a cerca |
| app | `drafting_controller.*`, `drawing_undo_command.hpp`, `model_controller.*`, `main_window.cpp` | alterado | O pick e o raio, o clique nos grips, o passo composto do desfazer, os avisos, o menu Modify |
| tests | `unit/geom/test_transform.cpp`, `test_entity_piece.cpp`, `test_offset.cpp`, `test_trim_extend.cpp`, `test_fillet_chamfer.cpp`, `test_array_join.cpp`, `test_grips.cpp`, `test_modify_commands.cpp`; `unit/setup/test_follow_entities.cpp`; `unit/app/test_drafting_edit.cpp` | novo | §8 |
| tests | `perf/bench_drafting.cpp` | alterado | O clique do TRIM e do EXTEND, a matriz grande (NFR-017-03, 04) |
| specs | `architecture.md`, `decisions/0015-linhagem-das-entidades.md` | alterado / novo | §3a, §3c, §5; o ADR |

## 4. Interfaces públicas

### 4.1 A linhagem (`drawing.hpp`)

```cpp
// REQ-017-29 to 31: where an entity added by an edit came from.
struct Derivation
{
    enum class Kind : std::uint8_t {
        Piece,  // `entity` is a new piece of `from[0]`, which was split (it keeps its id)
        Joined, // `from` were absorbed into `entity` (JOIN); they are gone
        Bridge, // `entity` joins `from[0]` and `from[1]` (FILLET, CHAMFER)
    };
    Kind kind = Kind::Piece;
    EntityId entity{};
    std::vector<EntityId> from;
};

struct DrawingEdit
{
    // ... as today ...
    std::vector<Derivation> derived{}; // ignored by apply and revert; append() concatenates
};
```

As cópias (COPY, Copy dos comandos e dos grips, MIRROR sem apagar, OFFSET
sem Erase, as matrizes) não têm linhagem: não ganham atribuições
(REQ-017-31).

### 4.2 A geometria da edição (`modify.hpp`)

```cpp
// REQ-017-05, 09: x -> s * Q * (x - base) + base + shift, Q orthogonal
// (a rotation about Z, or a reflection in a vertical plane), s > 0.
struct Similarity
{
    Eigen::Matrix3d q = Eigen::Matrix3d::Identity();
    double scale = 1.0;
    Vec3 base = Vec3::Zero();
    Vec3 shift = Vec3::Zero();

    static Similarity rotationZ(const Vec3& base, double radians);
    static Similarity scaling(const Vec3& base, double factor);
    static Similarity mirror(const Vec3& a, const Vec3& b); // the vertical plane through a, b
    [[nodiscard]] Vec3 apply(const Vec3& x) const;
    [[nodiscard]] bool reflects() const; // det(q) < 0
};
[[nodiscard]] Entity transformed(const Entity& entity, const Similarity& s, EntityId id);

// §5.2: the part of `entity` from parameter a to b of curveOf(entity), as
// an entity of the same kind (a circle gives an arc, a closed polyline an
// open one; a spline loses its fit points). On a closed entity b < a goes
// across the seam.
[[nodiscard]] EntityShape pieceOf(const Entity& entity, double a, double b);

// REQ-017-10 to 13
enum class OffsetError : std::uint8_t { ZeroDistance, Vanishes, NotPlanar, OnTheCurve };
[[nodiscard]] tl::expected<std::vector<EntityShape>, OffsetError>
offsetOf(const Entity& entity, double distance, const Vec3& side, double tol);
// Through: the distance from `through` to the curve, on its side.
[[nodiscard]] tl::expected<std::vector<EntityShape>, OffsetError>
offsetThrough(const Entity& entity, const Vec3& through, double tol);

// REQ-017-14 to 18: a pick is the entity under a click and the ray of the
// click (origin, unit direction) in the world.
struct Ray { Vec3 origin; Vec3 direction; };
[[nodiscard]] double pickParameter(const Curve& curve, const Ray& ray, double tol);

class EdgeSet; // the cutting or boundary edges, with a box index (§5.4)
struct TrimResult { std::vector<EntityShape> kept; }; // 0, 1 or 2 pieces, the first keeps the id
enum class TrimError : std::uint8_t { NoCut, OneCutOnClosed, NotExtendable, NoBoundary };
[[nodiscard]] tl::expected<TrimResult, TrimError>
trimAt(const Entity& entity, double pick, const EdgeSet& edges, double tol);
[[nodiscard]] tl::expected<EntityShape, TrimError>
extendAt(const Entity& entity, double pick, const EdgeSet& edges, double tol);
// Fence: the entities that the surface between two click rays crosses, with
// the parameter where it does (in drawing order).
[[nodiscard]] std::vector<std::pair<EntityId, double>>
fenceCrossings(const Drawing& drawing, const Ray& a, const Ray& b);

// REQ-017-19 to 23. `pickA` and `pickB` choose the parts kept.
struct ChamferSize { double first = 0.0; std::optional<double> second; std::optional<double> angle; };
struct Corner
{
    EntityShape a, b;                    // the two entities, cut or extended
    std::optional<EntityShape> bridge;   // the arc or the chamfer line (none for radius 0)
};
enum class CornerError : std::uint8_t { NotCoplanar, Parallel, TooLarge, NotSupported, NotAdjacent };
[[nodiscard]] tl::expected<Corner, CornerError>
fillet(const Entity& a, double pickA, const Entity& b, double pickB, double radius, double tol);
[[nodiscard]] tl::expected<Corner, CornerError>
chamfer(const Entity& a, double pickA, const Entity& b, double pickB, const ChamferSize& size, double tol);
// Two pieces of one polyline (adjacent), and every corner of a polyline.
[[nodiscard]] tl::expected<PolylineEntity, CornerError>
filletInside(const PolylineEntity& p, std::size_t pieceA, std::size_t pieceB, double radius, double tol);
[[nodiscard]] tl::expected<PolylineEntity, CornerError>
chamferInside(const PolylineEntity& p, std::size_t pieceA, std::size_t pieceB, const ChamferSize& size, double tol);
struct CornersDone { PolylineEntity polyline; int done = 0; int tooShort = 0; };
[[nodiscard]] CornersDone filletAll(const PolylineEntity& p, double radius, double tol);
[[nodiscard]] CornersDone chamferAll(const PolylineEntity& p, const ChamferSize& size, double tol);

// REQ-017-24, 25
struct RectArray { int columns = 1, rows = 1, levels = 1; double dx = 0, dy = 0, dz = 0; };
struct PolarArray { Vec3 center; int items = 2; double fillRadians = 2 * std::numbers::pi; bool rotate = true; };
[[nodiscard]] std::vector<Similarity> placements(const RectArray& a);  // the first is the identity
[[nodiscard]] std::vector<Similarity> placements(const PolarArray& a, const Vec3& reference);

// REQ-017-26 to 28
[[nodiscard]] std::vector<EntityShape> exploded(const PolylineEntity& p);
struct Joined
{
    EntityShape shape;             // the line, arc, circle or polyline
    std::vector<EntityId> used;    // the first is the one kept
    std::vector<EntityId> leftOut; // not linked, out of plane, or not joinable
};
[[nodiscard]] std::optional<Joined> joined(const Drawing& drawing, std::span<const EntityId> ids);

// REQ-017-34, 35
struct Grip
{
    enum class Kind : std::uint8_t { End, Mid, Vertex, Center, Quadrant, AxisEnd, FitPoint, ControlPoint, Point };
    Kind kind = Kind::End;
    std::size_t index = 0; // which end, vertex, quadrant, axis end or spline point
    Vec3 point = Vec3::Zero();
};
[[nodiscard]] std::vector<Grip> gripsOf(const Entity& entity);
[[nodiscard]] Constructed<EntityShape> stretchGrip(const Entity& entity, const Grip& grip, const Vec3& to, double tol);
```

`render::markersOf` passa a ser `gripsOf(entity)` com os pontos só: o que é
marcado é o que se pode arrastar (REQ-017-33).

### 4.3 A sessão (`commands.hpp`)

```cpp
enum class CommandName : std::uint8_t {
    // ... as today ...
    Rotate, Mirror, Scale, Offset, Trim, Extend, Fillet, Chamfer, ArrayRect, ArrayPolar, Explode, Join,
};
enum class InputKind : std::uint8_t { Point, PointFromPrevious, Number, Angle, Text, Pick, Ray };

class CommandSession
{
public:
    // ... as today ...
    // REQ-017-14 to 22: the entity under a click and the ray of the click,
    // while inputKind() is Pick; the second fence point while it is Ray.
    void feedPick(EntityId entity, const Ray& ray);
    void feedRay(const Ray& ray);
    // REQ-017-33: a grip of the selection clicked with no command running.
    // `selection` are the selected entities; `grip` the point clicked.
    void startGrip(std::span<const EntityId> selection, const Vec3& grip);
    [[nodiscard]] bool gripActive() const noexcept;
};
```

A `DraftCommand` ganha `feedPick` e `feedRay`, que por padrão recusam
(`InvalidInput`), como `feedNumber`. Os valores que se repetem de uma vez
para a outra (a distância do offset, o raio da concordância, as distâncias
do chanfro, as do RECTANG, os números da matriz) ficam num `EditDefaults`
da sessão, não no projeto.

Os pedidos, as opções e as mensagens novos entram nos enums de hoje:

| Comando (atalho) | Pedidos | Opções |
|------------------|---------|--------|
| ROTATE (RO) | Select objects → BasePoint → RotationAngle | Reference (ReferenceAngle, NewAngle), Copy |
| MIRROR (MI) | Select objects → MirrorFirst → MirrorSecond → EraseSource | Yes, No |
| SCALE (SC) | Select objects → BasePoint → ScaleFactor | Reference (ReferenceLength, NewLength), Copy |
| OFFSET (O) | OffsetDistance → OffsetObject (Pick) → OffsetSide | Through, Erase |
| TRIM (TR) | Select objects (as arestas; Enter: todas) → TrimObject (Pick) | Fence (FenceFirst, FenceSecond: Ray), Undo |
| EXTEND (EX) | Select objects (os limites) → ExtendObject (Pick) | Fence, Undo |
| FILLET (F) | FirstObject (Pick) → SecondObject (Pick) | Radius, Polyline |
| CHAMFER (CHA) | FirstObject (Pick) → SecondObject (Pick) | Distance, Angle, Polyline |
| ARRAYRECT (AR) | Select objects → Columns → ColumnSpacing → Rows → RowSpacing → Levels → LevelSpacing | (um ponto no ColumnSpacing começa a célula: o outro canto dá dx e dy) |
| ARRAYPOLAR (AP) | Select objects → ArrayCenter → Items → FillAngle → RotateItems | Yes, No |
| EXPLODE (X) | Select objects | — |
| JOIN (J) | Select objects | — |
| RECTANG | FirstCorner | + Fillet (FilletRadius), Chamfer (ChamferFirst, ChamferSecond) |
| grips | GripStretch, GripMove, GripRotate, GripScale, GripMirror | Base point, Copy, eXit; Espaço ou Enter passa ao modo seguinte |

As mensagens novas: as recusas de `OffsetError`, `TrimError` e
`CornerError`; `CornersTooShort` (com o número), `NotExploded` e
`JoinLeftOut` (com o número), `EntitiesRotated`, `Mirrored`, `Scaled`,
`OffsetCreated`, `Trimmed`, `Extended`, `ArrayCreated`, `Exploded`,
`Joined`, `TooManyCopies`.

### 4.4 Os alvos (`setup/follow_entities.hpp`)

```cpp
// REQ-017-29 to 31 (ADR 0015): the change of the targets that follows the
// derivations of a drawing edit.
struct FollowReport
{
    std::vector<geom::EntityId> lostAssignments; // JOIN: absorbed with assignments of their own
    std::vector<geom::EntityId> endDetails;      // split with end connections, offsets or warping ends
};
struct Followed
{
    DocumentEdit edit; // empty when no target names the entities
    FollowReport report;
};
[[nodiscard]] Followed followEntities(const Document& document,
                                      std::span<const geom::Derivation> derived);
```

### 4.5 `app` e `render`

- `render::MouseMode::PickEntity`: o clique escolhe a entidade sob o
  cursor (`DrawingPicker::pick`) e o viewport emite `entityPicked(id, ray)`;
  `Viewport::rayAt(pixel)` dá o raio de um pixel para a cerca.
- O viewport desenha os grips da seleção (os quadrados de hoje, com o grip
  quente cheio) e, sem comando, emite `gripClicked(point)` quando o clique
  cai a menos da abertura de um grip de uma entidade editável selecionada.
- `DraftingController::setFollowTargets(std::function<...>)`: o
  `MainWindow` liga a ele o `ModelController::followEntities`, que devolve
  o `QUndoCommand` filho com a `DocumentEdit` e o relatório.
- `DrawingUndoCommand` aceita filhos: um passo com linhagem é um comando
  pai com o do desenho (já aplicado) e o do documento (aplicado no
  primeiro redo), na ordem (REQ-017-32).

## 5. Dados e algoritmos

### 5.1 Transformações

`transformed` aplica `Similarity` a cada forma, sempre sobre os pontos
relativos à base:

- **Ponto, linha, polilinha, spline:** os pontos (vértices, pontos de
  controle e de passagem) passam por `apply`. Nós e pesos não mudam.
- **Normais:** n' = Q n. Um plano XY continua com +Z, porque Q é uma
  rotação em torno de Z ou um espelho vertical.
- **Raio e eixos:** r' = s r; o eixo maior da elipse vira s Q a.
- **Os ângulos depois de um espelho** (det Q < 0): o sentido anti-horário
  em torno de n' se inverte. Então:
  - no arco, as pontas trocam: o novo início é o ângulo, em
    `planeFrame(n')`, da imagem do fim antigo, e o novo fim é o da imagem
    do início;
  - na polilinha, os bulges trocam de sinal;
  - na elipse, o eixo menor é n' × a', que é −Q(n × a), então o parâmetro t
    vira −t: o novo início é −fim e o novo fim é −início.

  Os pontos de cada curva ficam exatamente sobre a imagem (REQ-017-09).
- **Rotação, escala e espelho** são `rotationZ`, `scaling` e `mirror`. O
  espelho usa Q = I − 2 m mᵀ, com m o vetor horizontal perpendicular à
  linha dada. SE a linha dada for vertical ou nula (os dois pontos com o
  mesmo x e y), O comando a recusa (`ZeroLength`).
- **Reference.** O ângulo é o novo menos o de referência. O fator é o novo
  comprimento sobre o de referência, e um fator ≤ tol é recusado.

**MIRROR com Yes** transforma as originais no lugar, com os mesmos IDs,
porque elas somem (REQ-017-02). Com No, as imagens são entidades novas, sem
linhagem.

### 5.2 O pedaço de uma entidade e a NURBS

`pieceOf(entity, a, b)` dá uma entidade do mesmo tipo sobre o domínio da
`curveOf`:

| Forma | Pedaço |
|-------|--------|
| Linha | `point(a)`, `point(b)` |
| Arco, círculo | O arco de ângulos a e b (o círculo vira arco) |
| Elipse | A elipse com parâmetros a e b |
| Polilinha | Os vértices entre a e b. O bulge de um trecho em arco cortado é tan(varredura'/4); uma fechada cortada abre, começando em a. |
| Spline | A inserção de nós (Boehm, em coordenadas homogêneas) em a e b até a multiplicidade p; os pontos de controle, nós e pesos entre elas. Os pontos de passagem caem: a peça vira uma spline por pontos de controle, como no AutoCAD. |

Numa entidade fechada, b < a passa pela emenda. Para a spline periódica,
ela é antes convertida em aberta presa (os nós de t0 e t1 inseridos até p).
A peça é então a junção da parte [a, t1] com a parte [t0, b], com o ponto
de controle da emenda em comum. Os dois lados têm o mesmo ponto homogêneo
ali, e a forma é a mesma; só a continuidade de representação na emenda
fica C0.

### 5.3 Offset

- **Linha.** O plano é o da linha com o ponto do lado. O deslocamento é d
  vezes a componente unitária de (lado − início) perpendicular à linha.
  Com o lado sobre a linha (a menos de tol), o offset é recusado
  (`OnTheCurve`).
- **Arco e círculo.** O raio é r + d se o lado, projetado no plano, está
  fora, ou r − d se está dentro. Com r − d ≤ tol, `Vanishes`.
- **Polilinha.** É preciso um plano: o da normal se há arcos, ou o melhor
  plano dos vértices (falha com `NotPlanar` a mais de tol), ou, numa
  polilinha colinear, o plano com o lado. O algoritmo:
  1. **Offset bruto.** Cada trecho é deslocado para o lado (o lado é o do
     trecho mais próximo do ponto dado). Retas viram paralelas, e arcos,
     concêntricos com r ± d. Um arco que some (r − d ≤ tol) sai.
  2. **Os cantos.** Dois trechos vizinhos são ligados:
     - estendendo os dois até a interseção mais próxima do vértice
       original (reta com reta, reta com círculo, círculo com círculo), o
       que faz os cantos convexos de quinas vivas (REQ-017-11);
     - quando não há interseção, por um arco de raio d em torno do
       vértice original;
     - nos vizinhos tangentes, as pontas já coincidem.
  3. **A limpeza.** Acham-se as autointerseções do offset bruto
     (`selfIntersections`, 015), e ele é dividido nelas. Sai cada parte
     cuja distância mínima à polilinha original é menor que d − tol (o
     ponto médio e as pontas, conferidos com `closestPoint`).
  4. As partes que sobram são encadeadas pelas pontas em uma ou mais
     polilinhas. Uma polilinha côncava fechada pode dar várias.

  Se nada sobra, `Vanishes`.
- **Elipse e spline.** O plano vem da normal ou do melhor plano dos pontos
  de controle (`NotPlanar` se não houver). O lado define o sinal. Os
  pontos C(t) + d N(t), com N a normal no plano, são interpolados por uma
  spline cúbica pelos pontos de passagem (`splineThroughPoints`, fechada
  se a curva for). A amostragem começa em 16 pontos por quarto do domínio
  e dobra em cada intervalo onde o ponto do meio da spline fica a mais de
  1e-6 × a diagonal da paralela exata (NFR-017-02), até 2¹⁴ pontos.
  - SE d chega ao menor raio de curvatura do lado de dentro, a paralela
    cruza a si mesma. ENTÃO o offset é recusado (`Vanishes`), como no
    círculo menor que a distância.
- **Erase = Yes:** a primeira peça do offset fica com o ID da original (é
  uma edição no lugar), e as outras são peças novas (`Derivation::Piece`).
  Com No, são cópias.

### 5.4 Trim, extend e cerca

- **As arestas** (`EdgeSet`): as entidades escolhidas ou, com Enter, todas
  as visíveis, também as de camadas bloqueadas (REQ-017-01). As escolhidas
  vêm do picker, que deixa de fora as bloqueadas. Cada aresta guarda a
  curva e a caixa num `BoxTree` montado ao começar o comando. Depois de
  cada aparada, as entidades trocadas saem do índice e as novas entram
  numa lista pequena ao lado. O índice inteiro só é refeito quando essa
  lista passa de 1024.
- **O parâmetro do clique** (`pickParameter`): o ponto da curva mais
  próximo do raio. Ele é achado nos trechos da aproximação
  (`closestPoints` segmento × segmento) e refinado por Newton na distância
  ao raio.
- **Os cortes de uma entidade X.** As interseções reais em 3D de X com cada
  aresta cuja caixa toca a de X (`intersect`, REQ-017-16). X não corta a si
  mesma. Uma sobreposição corta nas duas pontas dela. Os parâmetros são
  ordenados e fundidos a menos de tol.
- **`trimAt`:**
  - Os cortes vizinhos do clique, cₗ < t < cᵣ, delimitam a parte retirada.
    Sem corte de um lado, a parte vai até a ponta.
  - **Aberta:** ficam [t0, cₗ] e [cᵣ, t1], as que existirem. A primeira
    fica com o ID; a segunda, se houver, é uma peça nova
    (`Derivation::Piece`).
  - **Fechada:** precisa de dois cortes ou mais (`OneCutOnClosed` com
    menos), e fica `pieceOf(X, cᵣ, cₗ)`, passando pela emenda.
  - Sem nenhum corte, `NoCut`, e o comando avisa e continua.
- **`extendAt`:**
  - A ponta mais próxima do clique é estendida.
  - **A extensão:** numa linha, a reta além da ponta; num arco ou arco de
    elipse, o resto do círculo ou da elipse; numa polilinha aberta, o
    trecho da ponta, reto ou em arco.
  - O comprimento da reta é limitado à diagonal da caixa que reúne o
    desenho e a entidade.
  - O novo fim é a primeira interseção real com uma aresta além da ponta
    (mais de tol depois dela). Sem nenhuma, `NoBoundary`.
  - Spline, entidade fechada e ponto dão `NotExtendable`.
- **A cerca** é a superfície entre os dois raios. Numa vista ortográfica é
  um paralelogramo; em perspectiva, um triângulo com vértice no olho. As
  entidades que a cruzam são aparadas ou estendidas no parâmetro do
  cruzamento, em ordem de desenho, como se cada uma fosse clicada ali. O
  corte continua real em 3D; só a escolha passa pela vista.
- **Undo dentro do comando:** cada aparada é um `apply` da sessão. O Undo
  faz o `revert` da última e tira o passo da lista. O comando inteiro
  continua um passo da pilha (`foldApplies`).

### 5.5 Concordância e chanfro

- **O plano.** As duas entidades precisam estar num plano: as normais dos
  arcos paralelas, e as linhas nesse plano a menos de tol. Fora disso,
  `NotCoplanar`.
- **Linha com linha.**
  - O canto P é a interseção das retas suporte; retas paralelas dão
    `Parallel`.
  - Os lados mantidos são os dos cliques.
  - O centro do arco fica na bissetriz desse quadrante, a r / sin(θ/2) de
    P, e os pontos de tangência a r / tan(θ/2) de P, sobre cada reta.
  - Se um ponto de tangência cai além da ponta que fica, o raio não cabe
    (`TooLarge`).
- **Com arcos.** O centro é a interseção das curvas paralelas a distância
  r: retas paralelas e círculos de raio R ± r. Fica a solução cujos pontos
  de tangência estão mais perto dos cliques. Os pontos de tangência são as
  projeções do centro em cada curva.
- **Raio 0.** As duas entidades são aparadas ou estendidas até o canto,
  sem arco. O canto é a interseção mais próxima dos cliques.
- **Chanfro.** Funciona entre retas (linhas e trechos retos). Os pontos
  ficam a d₁ e d₂ de P, ou a d₁ e no ângulo α a partir da primeira.
- **Na polilinha.** Dois trechos vizinhos da mesma polilinha recebem um
  vértice novo com o bulge do arco (tan(varredura/4)) ou o trecho reto do
  chanfro. Trechos não vizinhos dão `NotAdjacent`. A opção Polyline faz o
  mesmo em cada canto entre dois trechos retos e conta os que não couberam
  (`CornersTooShort`).
- **Entre uma polilinha e outra entidade.** Só o trecho da ponta da
  polilinha pode ser usado; um trecho do meio dá `NotAdjacent`. A ponte é
  uma entidade nova, na camada da primeira escolhida, com
  `Derivation::Bridge` (REQ-017-21, 31). As duas entidades mudam no lugar.
- **Elipses e splines** dão `NotSupported` (fora de escopo).
- **RECTANG** com Fillet ou Chamfer: são os quatro cantos da polilinha
  feitos por `filletAll` ou `chamferAll`. SE algum canto não couber, ENTÃO
  o retângulo é recusado (`TooLarge`), porque um retângulo com cantos
  diferentes surpreenderia.

### 5.6 Matrizes, explodir e unir

- **ARRAYRECT:** as colocações são as translações (i dx, j dy, k dz). A
  primeira é a original e não é copiada.
- **ARRAYPOLAR:** a rotação kΔ em torno do eixo Z pelo centro, com Δ =
  ângulo/n se o ângulo for 360°, e Δ = ângulo/(n − 1) nos outros casos.
  - Sem Rotate, a cópia só é transladada: o ponto de referência (o centro
    da caixa da seleção) gira, e as entidades acompanham sem girar.
- **O limite.** Acima de 1 000 000 de entidades novas, a matriz é recusada
  (`TooManyCopies`).
- **A pré-visualização** mostra no máximo 2 000 entidades fantasmas; as
  demais aparecem quando a matriz é feita. Isso mantém a busca de snap e
  a tela dentro do NFR-016-01.
- **EXPLODE:** cada trecho vira uma `LineEntity` ou uma `ArcEntity` (o
  `arcAt(k)` com a normal da polilinha). A primeira peça fica com o ID da
  polilinha, e as outras são peças novas (`Derivation::Piece`).
- **JOIN** (`joined`), a partir da primeira escolhida:
  1. A cadeia cresce pelas duas pontas com as entidades ainda não usadas
     cuja ponta coincide (a menos de tol). Num ramo, ganha a primeira na
     ordem da seleção.
  2. **A forma do resultado:**
     - só linhas colineares dão uma linha;
     - só arcos do mesmo círculo (centro, raio e plano) dão um arco, ou um
       círculo se fecharem;
     - o resto dá uma polilinha, fechada se a cadeia fechar.
  3. **O plano.** Com arcos, a cadeia precisa ser plana: as linhas e as
     polilinhas fora do plano ficam de fora. Sem arcos, a polilinha pode
     ser 3D.
  4. **Fora do JOIN:** círculos, elipses, splines, entidades fechadas e as
     que não se ligam ficam de fora (`leftOut`).
  5. **A linhagem.** O resultado fica com o ID da primeira escolhida, e as
     outras saem (`Derivation::Joined`).

  "A primeira escolhida" é a primeira da lista da seleção: a ordem dos
  cliques, ou a ordem do desenho numa janela.

### 5.7 Grips

- **`gripsOf`:**

  | Forma | Grips |
  |-------|-------|
  | Ponto | o ponto |
  | Linha | as duas pontas e o meio |
  | Polilinha | os vértices |
  | Círculo | o centro e os quatro quadrantes (nos eixos de `planeFrame`) |
  | Arco | o centro e as duas pontas |
  | Elipse | o centro e as quatro pontas dos eixos |
  | Spline | os pontos de passagem, se houver; senão os de controle |

- **`stretchGrip`:**
  - **Linha:** a ponta muda; o meio translada a linha.
  - **Polilinha:** o vértice muda, e os bulges ficam.
  - **Arco:** a ponta se move, e o arco passa pelo ponto do meio antigo e
    pela outra ponta (`arcThreePoints`). O centro translada.
  - **Círculo:** um quadrante muda o raio para a distância ao centro, no
    plano.
  - **Elipse:** uma ponta do eixo maior muda o eixo maior (direção e
    tamanho), mantendo o menor. Uma do menor muda a razão; se ela passar
    de 1, os eixos trocam.
  - **Spline:** um ponto de passagem refaz a interpolação; um ponto de
    controle muda só o ponto.
  - Uma construção recusada mantém a entidade e mostra a mensagem.
- **A edição** é uma `DraftCommand` (`GripCommand`), começada pela sessão
  com a seleção e o ponto do grip:
  - **Os modos:** começa em esticar, e Espaço ou Enter passam a mover,
    girar, escalar, espelhar e de volta a esticar.
  - **Esticar** age em todos os grips das entidades selecionadas e
    editáveis que coincidem com o quente (a menos de tol, REQ-017-35).
  - **Os outros modos** agem em toda a seleção, com o grip como base, pelo
    `transformed` (§5.1).
  - **Copy** faz cópias a cada ponto até Enter. **Base point** troca a
    base. **Esc** cancela sem mudar nada.
  - Cada ponto aceito sem Copy encerra a edição, num passo do desfazer
    (REQ-017-37).
- **Camadas bloqueadas.** As entidades delas não são selecionáveis
  (REQ-016-25), então não mostram grips.

### 5.8 Os alvos

`followEntities` percorre os itens que têm alvos (`targetsOf`) e, para cada
derivação:

- **Piece:** a peça nova entra em cada item cujo `targets.entities` tem a
  entidade dividida. A ordem dos IDs é mantida, e a peça é acrescentada no
  fim. Se o item é uma ligação, uma excentricidade ou um empenamento de
  ponta, a entidade vai para `endDetails` (o aviso, questão aprovada).
- **Joined:** as absorvidas saem de todos os alvos. Se o conjunto de itens
  de uma absorvida difere do da que fica, ela vai para `lostAssignments`.
- **Bridge:** a entidade nova entra nos itens que têm as duas.

Cada item mudado vira um par removido e acrescentado na `DocumentEdit`, como
as edições da 010. O relatório vira mensagens na linha de comando e no
console, com os IDs.

## 6. Fluxo

```
clique (PickEntity) ─► Viewport: DrawingPicker.pick + rayAt ─► entityPicked(id, ray)
                         └─► DraftingController ─► CommandSession.feedPick(id, ray)
                                └─► TrimCommand: pickParameter ─► trimAt(EdgeSet) ─► Context.apply(edit + derived)

clique num grip (sem comando) ─► gripClicked(point) ─► CommandSession.startGrip(selection, point)
                                    └─► GripCommand (stretchGrip / transformed) ─► apply

comando encerrado ─► takeFinishedEdits ─► DraftingController
     ├─ sem linhagem: DrawingUndoCommand (como hoje)
     └─ com linhagem: pai { DrawingUndoCommand (aplicado), DocumentUndoCommand(followEntities) }
                       ─► QUndoStack.push ─► relatório ─► linha de comando e console
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Entidades de camadas bloqueadas ou invisíveis na seleção de um comando | Ficam de fora, com `LockedSkipped` e o número; as bloqueadas continuam como arestas e limites | REQ-017-01 |
| Fator de escala ≤ tol, linha de espelho vertical ou nula, ângulo ou comprimento de referência nulo | Mensagem; o pedido se repete | REQ-017-06 a 08 |
| Offset nulo, arco que some, polilinha ou spline não plana, lado sobre a curva, elipse ou spline com a distância ≥ o menor raio de curvatura do lado de dentro | `OffsetError` com a mensagem; o pedido da entidade se repete | REQ-017-13 |
| Clique sem corte, fechada com um corte só, sem limite, entidade que não estende | `TrimError` com a mensagem; o comando continua | REQ-017-18 |
| Concordância ou chanfro fora do plano, paralelas, raio ou distâncias grandes demais, trechos não vizinhos, elipse ou spline | `CornerError`; o comando pede de novo | REQ-017-22 |
| Cantos curtos na opção Polyline | Os que cabem são feitos, com `CornersTooShort` e o número | REQ-017-19, 20 |
| Matriz acima de 1 000 000 de entidades novas | `TooManyCopies`; nada é feito | REQ-017-24 |
| EXPLODE de entidades que não são polilinhas; entidades que o JOIN não liga | Ficam como estão, com a mensagem e o número | REQ-017-26, 28 |
| JOIN de entidades com atribuições diferentes; divisão de uma barra com detalhes de ponta | Feito, com o aviso e os IDs | REQ-017-30, questão aprovada |
| Grip que dá uma forma inválida (raio nulo, arco colinear) | A construção é recusada; a entidade fica | REQ-017-34 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_transform.cpp`: cada forma girada, escalada e espelhada, os pontos da curva sobre a imagem, o tipo mantido, as pontas e os bulges trocados no espelho; transladado para 1e6 | unitário | REQ-017-05, 09, NFR-017-01 | 1e-12 relativo; 1e-9 × diagonal longe da origem |
| `test_entity_piece.cpp`: `pieceOf` de cada forma, aberta e fechada, através da emenda; a inserção de nós da NURBS (pontos iguais aos da original em 200 parâmetros, também racional e periódica) | unitário | REQ-017-17, 29 | 1e-12 |
| `test_offset.cpp`: linha em 3D, arco, círculo para dentro e para fora, polilinhas com cantos convexos e côncavos, com arcos, trechos que somem e uma fechada que se divide; elipse e spline contra a paralela densa; as recusas | unitário | REQ-017-10 a 13, NFR-017-01, 02 | Exatas: 1e-9 × diagonal; aproximadas: 1e-6 × diagonal da curva |
| `test_trim_extend.cpp`: cortes de cada tipo com cada tipo, a fechada aberta por dois cortes, a divisão em duas com a linhagem, a sobreposição, curvas que só se cruzam na vista não cortam, a cerca em vista ortográfica e em perspectiva, extend de linha, arco, arco de elipse e ponta de polilinha, as recusas | unitário | REQ-017-14 a 18 | 1e-9 × diagonal |
| `test_fillet_chamfer.cpp`: linha com linha (ângulos agudos e obtusos, os quatro quadrantes pelos cliques), linha com arco, arco com arco, raio 0, dentro da polilinha, a polilinha inteira, o chanfro por distâncias e por ângulo, o RECTANG com cantos, as recusas | unitário | REQ-017-19 a 23 | Tangência: \|distância do centro − r\| ≤ 1e-9 × diagonal |
| `test_array_join.cpp`: as colocações retangular com níveis e polar com e sem Rotate; EXPLODE das polilinhas com arcos (soma dos comprimentos igual); JOIN em linha, arco, círculo, polilinha aberta, fechada e 3D, os ramos e os deixados de fora | unitário | REQ-017-24 a 28 | 1e-12 |
| `test_grips.cpp`: `gripsOf` de cada forma; esticar cada grip; os grips coincidentes juntos; os modos com Copy e Base point; Esc | unitário | REQ-017-33 a 37 | 1e-12 |
| `test_modify_commands.cpp`: as sequências de entrada de cada comando, pick e raio, as opções, os valores repetidos, um passo de desfazer, os IDs, as camadas, a linhagem de cada um e as mensagens; os testes de comandos da 005 e da 016 inalterados | unitário | REQ-017-01 a 28, 40 | Igualdade onde as contas são exatas, senão 1e-12 |
| `test_follow_entities.cpp`: Piece, Joined e Bridge sobre itens de cada tipo, a ordem dos IDs, os avisos, e o `revert` que volta o documento | unitário | REQ-017-29 a 32 | Igualdade |
| `test_drafting_edit.cpp` (app): o pórtico com seção, apoio e carga; TRIM no meio da barra, EXPLODE e JOIN pela sessão; um passo do desfazer volta o desenho e o documento; a análise das peças igual à da barra inteira | integração | REQ-017-29 a 32 (AC-6) | Deslocamentos e reações a 1e-9 relativo |
| `bench_drafting`: o clique do TRIM e do EXTEND com todas as arestas nos 100 mil trechos; a matriz 100 × 100 de 10 entidades com o passo do desfazer | desempenho | NFR-017-03, 04 | 100 ms; 2 s, em Release |
| Roteiro manual da AC-8 | manual | REQ-017-01 a 40 | — |
| `check_no_qt_includes`, `check_no_occt_in_public_headers`, cobertura | CI | REQ-017-38, NFR-017-05 | ≥ 80% |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| A biblioteca CavalierContours (MIT) para o offset de polilinhas | É 2D, com seus próprios tipos, e não trata polilinhas em planos inclinados sem conversão. O algoritmo dela (offset bruto, cortes, descarte pela distância) é o que o §5.3 segue sobre as curvas próprias, sem dependência nova. |
| O offset de elipses e splines pelo OCCT (`BRepOffsetAPI`) | O desenho não usa o OCCT (ADR 0014), e a spline aproximada pelos pontos dá a tolerância pedida. |
| `geom` mudar os alvos do documento | `geom` não pode depender de `setup`. A linhagem como dados mantém `geom` isolado e testável (ADR 0015). |
| Um evento "entidade dividida" à parte do `DrawingEdit` | Duas listas que o desfazer teria de manter juntas. Na edição, a linhagem viaja com o que ela explica. |
| O TRIM pelo ponto do clique no plano Z = 0 | Num pórtico 3D o clique numa coluna não cai no plano. O raio do clique escolhe a entidade e o ponto dela como o picker já faz. |
| A cerca pelos pontos no plano Z = 0 | O mesmo problema; a superfície entre os raios é o que o usuário vê cruzar. |
| Os grips como modo do viewport no `app` | Duplicaria os pedidos, a entrada digitada, a dinâmica e o desfazer que a sessão já tem. Como `DraftCommand`, os grips são testados sem interface. |

## 10. Riscos e mitigação

- **O offset de polilinhas tem casos difíceis** (trechos quase tangentes,
  arcos que somem, vários laços). → A limpeza pela distância à original
  decide o que fica sem regras por caso. Os testes cobrem os laços e os
  trechos que somem, e uma bateria de polilinhas aleatórias confere que
  cada ponto do resultado fica a d da original (1e-9 × diagonal).
- **O TRIM com todas as arestas em 100 mil trechos.** → O `BoxTree`
  montado uma vez por comando, com a lista ao lado para as mudanças. O
  bench mede o clique (NFR-017-03).
- **A spline aproximada pode ter muitos pontos** em curvaturas altas. → O
  limite de 2¹⁴ amostras. Acima dele, o offset é recusado com
  `Vanishes`, porque é perto do raio de curvatura que a amostragem
  cresce. O teste cobre uma elipse fina.
- **O grip do arco pela ponta** muda o raio. → É o comportamento do
  AutoCAD; o roteiro manual o confere.
- **O passo composto do desfazer** (desenho e documento) pode sair da
  ordem. → `QUndoCommand` pai com os filhos na ordem; o teste do `app`
  desfaz e refaz três vezes e compara as revisões.

## 11. Novas dependências

Nenhuma.

## 12. Histórico

- 2026-12-08: criado.
- 2026-12-08: design aprovado pelo mantenedor, com o ADR 0015.
