# Design — 015 curve-kernel

Status: aprovado · Data: 2026-12-03
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

O módulo `geom` ganha uma biblioteca própria de curvas, em C++ puro, sem Qt
e sem OpenCASCADE (ADR 0014). Ela tem quatro partes:

- **A curva.** Uma classe abstrata `Curve`, paramétrica, com duas classes
  concretas nesta feature: `LineCurve` e `PolylineCurve`, uma curva composta
  de trechos retos. `curveOf(entity)` lê uma entidade como curva.
- **Os algoritmos genéricos**, sobre qualquer `Curve`:
  - comprimento e parâmetro por comprimento;
  - ponto mais próximo;
  - interseção de duas curvas e autointerseção;
  - divisão igual ou graduada;
  - aproximação poligonal;
  - pedaço entre dois parâmetros.

  Cada um tem um **caminho rápido** para as retas, que é o código que já
  existe nas 005 e 009, apenas movido. Assim as retas dão o mesmo resultado e
  o mesmo desempenho de hoje. O caminho geral é verificado com curvas
  analíticas que só existem nos testes.
- **O índice espacial** `BoxTree`: a BVH da 009, movida do `mesher` para o
  `geom` e ganhando a busca por ponto.
- **Os usuários.** O `PointResolver`, o `meshLines`, o `segmentsOf` (que a
  tela, a seleção e o `app` usam) e o `verticesOf` passam a ler o desenho
  pelas curvas.

As entidades, o arquivo de projeto e a interface não mudam.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20 puro, Eigen e oneTBB, que já estão no projeto. |
| GPU somente via QRhi (§3) | Sim | Nada de GPU. A tela continua com os trechos de `segmentsOf`. |
| Camadas / `core` sem Qt (§4) | Sim | Tudo fica em `geom`, sem Qt. O `mesher` continua dependendo de `geom`, e nada passa a depender de `mesher`. Os headers públicos de `geom` não incluem o OCCT (REQ-015-16). |
| Correção numérica (§5) | Sim | As tolerâncias estão nos testes (§8). A interseção usa a tolerância relativa do desenho, e as contas das retas são relativas ao primeiro ponto (NFR-009-02, REQ-015-15). |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova. O `geom` passa a usar o oneTBB (ADR 0004) para os pares do índice, que já era usado no `mesher`. A §7.3 muda em parte: a camada de desenho já era própria, e agora as curvas dela também são (ADR 0014). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/curve.hpp`, `curve.cpp` | novo | `Curve`, `LineCurve`, `PolylineCurve`, `curveOf` (REQ-015-01, 07, 08, 09) |
| geom | `include/fem/geom/curve_algorithms.hpp`, `curve_length.cpp`, `curve_closest.cpp`, `curve_intersection.cpp`, `curve_division.cpp` | novo | Os algoritmos genéricos e os caminhos rápidos das retas (REQ-015-02 a 06) |
| geom | `include/fem/geom/box_tree.hpp`, `box_tree.cpp` | novo (movido de `mesher/segment_bvh.*`) | O índice espacial (REQ-015-11) |
| geom | `detail/segment_contact.hpp`, `segment_contact.cpp` | novo (movido de `mesher/segment_geometry.*`) | Os pontos mais próximos e o contato de dois trechos retos, relativos ao primeiro ponto |
| geom | `include/fem/geom/drawing.hpp`, `drawing.cpp` | alterado | `segmentsOf` e `verticesOf` sobre as curvas; `Box::overlaps` |
| geom | `include/fem/geom/point_resolver.hpp`, `point_resolver.cpp` | alterado | Os snaps pelas curvas; o `closestPoints` público dá lugar ao de `curve_algorithms.hpp` (REQ-015-12) |
| geom | `CMakeLists.txt` | alterado | Os arquivos novos; o oneTBB privado; `detail/` visível aos testes |
| mesher | `line_mesher.cpp` | alterado | As curvas, o `BoxTree`, a interseção e a divisão do `geom` (REQ-015-13) |
| mesher | `segment_bvh.*`, `segment_geometry.*`, `CMakeLists.txt` | removido / alterado | O código vai para o `geom` |
| tests | `unit/geom/test_curve.cpp`, `test_curve_algorithms.cpp`, `test_box_tree.cpp`, `test_segment_contact.cpp`, `test_curves.hpp` (curvas de teste) | novo | §8 |
| tests | `unit/mesher/test_segment_bvh.cpp`, `test_segment_geometry.cpp` | removido (viram os dois de `geom`) | |
| tests | `unit/mesher/test_line_mesher.cpp` | alterado | As impressões digitais da malha de antes (§8) |
| tests | `perf/bench_curves.cpp` | novo | O tempo dos algoritmos gerais, para referência (fora do ctest) |
| ci | `.github/workflows/ci.yml` | alterado | Cobertura de `geom` ≥ 80% (NFR-015-04) |
| specs | `architecture.md` | alterado | §3 `geom`: a biblioteca de curvas e o novo papel do OCCT |

O `render`, o `app` e o `io` não mudam: eles chamam `segmentsOf`,
`verticesOf` e os tipos de entidade, que continuam com as mesmas
assinaturas.

## 4. Interfaces públicas

```cpp
// fem/geom/curve.hpp — REQ-015-01, 07, 08, 09
namespace fem::geom {

struct Interval { double t0 = 0.0; double t1 = 1.0; };

struct CurveDerivatives
{
    Vec3 point = Vec3::Zero();
    Vec3 first = Vec3::Zero();  // dC/dt
    Vec3 second = Vec3::Zero(); // d2C/dt2
};

enum class CurveKind : std::uint8_t { Line, Polyline, Other };

class Curve
{
public:
    virtual ~Curve() = default;

    [[nodiscard]] virtual CurveKind kind() const noexcept = 0;
    [[nodiscard]] virtual Interval domain() const noexcept = 0;
    [[nodiscard]] virtual bool closed() const noexcept = 0;
    // t is clamped to the domain.
    [[nodiscard]] virtual Vec3 point(double t) const = 0;
    [[nodiscard]] virtual CurveDerivatives derivatives(double t) const = 0;
    // A box that contains the curve (not necessarily the tightest).
    [[nodiscard]] virtual Box box() const = 0;
    // The parameters, in order, where the tangent may jump (the ends
    // included); the generic algorithms never cross them inside a step.
    [[nodiscard]] virtual std::vector<double> breaks() const;
    // The same geometry on [a, b], a < b, in the domain (REQ-015-07). The
    // piece keeps the parameters of this curve.
    [[nodiscard]] virtual std::unique_ptr<Curve> piece(double a, double b) const = 0;
};

// t in [0, 1]: start + t (end - start).
class LineCurve final : public Curve { /* start(), end() */ };

// REQ-015-08, 09: the vertex k at t = k; closed: n pieces, the last back to
// the first vertex; open: n - 1 pieces.
class PolylineCurve final : public Curve
{
public:
    PolylineCurve(std::vector<Vec3> vertices, bool closed);
    [[nodiscard]] std::size_t pieceCount() const noexcept;
    [[nodiscard]] LineCurve pieceAt(std::size_t k) const;
    struct Local { std::size_t piece = 0; double t = 0.0; }; // t in [0, 1]
    [[nodiscard]] Local locate(double t) const;               // a vertex goes to the piece it starts
    [[nodiscard]] std::span<const Vec3> vertices() const noexcept;
    // ...
};

// The curve of a line or polyline; nullptr for a point.
[[nodiscard]] std::unique_ptr<Curve> curveOf(const Entity& entity);

} // namespace fem::geom
```

```cpp
// fem/geom/curve_algorithms.hpp — REQ-015-02 to 06
namespace fem::geom {

// REQ-015-02
[[nodiscard]] double length(const Curve& curve);
[[nodiscard]] double length(const Curve& curve, double a, double b);
// The t with length(curve, a, t) = s, s in [0, length(curve, a, domain.t1)].
[[nodiscard]] double parameterAtLength(const Curve& curve, double a, double s);

// REQ-015-03
struct CurveProjection { double t = 0.0; Vec3 point = Vec3::Zero(); double distance = 0.0; };
[[nodiscard]] CurveProjection closestPoint(const Curve& curve, const Vec3& p, double tolerance);

// REQ-015-04
struct CurveCrossing
{
    double first = 0.0;  // parameter on the first curve
    double second = 0.0; // parameter on the second
    Vec3 point = Vec3::Zero();
    bool firstAtEnd = false;  // within the tolerance, along the curve, of
    bool secondAtEnd = false; // an end of its domain
};
struct CurveOverlap { Interval first; Interval second; };
struct CurveIntersection
{
    std::vector<CurveCrossing> crossings; // by the parameter on the first curve
    std::vector<CurveOverlap> overlaps;
};
[[nodiscard]] CurveIntersection intersect(const Curve& a, const Curve& b, double tolerance);
[[nodiscard]] CurveIntersection selfIntersections(const Curve& curve, double tolerance);
// REQ-015-04, NFR-015-02 (§14): the meeting of two lines as intersect gives
// it, without allocating: at most one point or one shared stretch.
struct LineIntersection
{
    std::optional<CurveCrossing> crossing;
    std::optional<CurveOverlap> overlap;
};
[[nodiscard]] LineIntersection intersectLines(const LineCurve& a, const LineCurve& b,
                                              double tolerance);

// REQ-015-05: the fractions of 009 (design 009 §5.5), now in geom.
enum class Grading : std::uint8_t { TowardEnd, TowardBoth };
[[nodiscard]] std::vector<double> gradedFractions(int n, double ratio, Grading grading);
// The parameters at those fractions of the length of [a, b].
[[nodiscard]] std::vector<double> divide(const Curve& curve, double a, double b,
                                         std::span<const double> fractions);

// REQ-015-06: parameters on the curve whose chords stay within `sag` of it;
// a line gives its two ends, a polyline its vertices.
[[nodiscard]] std::vector<double> tessellate(const Curve& curve, double sag);

// The closest points of two segments, relative to a1 (from
// mesher::detail::closestPoints): used by the snaps and the tests.
struct SegmentClosest { double s = 0.0; double t = 0.0; Vec3 first; Vec3 second; double distance = 0.0; };
[[nodiscard]] SegmentClosest closestPoints(const Vec3& a1, const Vec3& b1, const Vec3& a2,
                                           const Vec3& b2);

} // namespace fem::geom
```

```cpp
// fem/geom/box_tree.hpp — REQ-015-11 (from mesher::detail::SegmentBvh)
namespace fem::geom {

[[nodiscard]] Box grown(const Box& box, double margin);
[[nodiscard]] bool overlaps(const Box& a, const Box& b); // closed boxes

class BoxTree
{
public:
    explicit BoxTree(std::span<const Box> boxes);
    [[nodiscard]] std::size_t size() const noexcept;
    void query(const Box& box, std::vector<std::int32_t>& out) const;              // sorted
    void near(const Vec3& p, double radius, std::vector<std::int32_t>& out) const; // sorted
    [[nodiscard]] std::vector<std::pair<std::int32_t, std::int32_t>> pairs(int threads = 0) const;
};

} // namespace fem::geom
```

`Grading` sai de `mesher::LineSizing` e passa a ser o `geom::Grading`, com um
`using` no `mesher` para não mudar quem o usa (`app`, `io`).

## 5. Dados e algoritmos

### 5.1 Curvas e parâmetros

- `LineCurve`: domínio [0, 1]. A caixa é a das duas pontas. Os `breaks` são
  {0, 1}.
- `PolylineCurve`: domínio [0, n] (fechada) ou [0, n − 1] (aberta). Os
  `breaks` são os vértices. `locate(t)` dá o trecho ⌊t⌋ (o último trecho
  fica com o fim) e o t local t − ⌊t⌋. A caixa é a dos vértices.
- `piece(a, b)` de uma reta é uma reta. A de uma polilinha é uma polilinha
  com os pontos em a e em b e os vértices entre eles. Pelo REQ-015-07, ela
  mantém os parâmetros: o pedaço guarda o parâmetro de cada vértice, e seu
  domínio é [a, b] (§13).
- O `kind()` permite os caminhos rápidos sem `dynamic_cast` em laço quente.

### 5.2 O caminho rápido das retas

A interseção de duas retas é o `classify` da 009 (design 009 §5.3), movido
para `geom/detail/segment_contact` sem mudar as contas. Ele dá o
`CurveIntersection`:

| `ContactKind` da 009 | `CurveIntersection` |
|----------------------|---------------------|
| `Crossing` | um `CurveCrossing` com os dois parâmetros internos |
| `TJoint` | um `CurveCrossing` com uma das pontas (`…AtEnd`) |
| `Ends` | um `CurveCrossing` com as duas pontas |
| `Overlap` | um `CurveOverlap` |
| `None` | vazio |

Entre uma polilinha e outra curva, a interseção é a de cada trecho, com os
parâmetros levados ao parâmetro da polilinha. Quando um ponto cai num
vértice e aparece em dois trechos vizinhos, os pontos a menos que a
tolerância viram um só.

Os outros caminhos rápidos das retas:
- comprimento: |b − a|;
- parâmetro por comprimento: s / |b − a|;
- ponto mais próximo: projeção limitada a [0, 1];
- divisão: as frações são os parâmetros;
- aproximação: as pontas.

### 5.3 O caminho geral

Ele vale para qualquer `Curve` de `kind() == Other`, que nesta feature só
existe nos testes (NFR-015-03).

- **Aproximação (REQ-015-06).** Cada intervalo entre dois `breaks` começa em
  4 passos iguais. Um passo [ta, tb] é dividido ao meio enquanto o ponto em
  ta + (tb − ta)·{¼, ½, ¾} ficar a mais de `sag` da corda, ou enquanto a
  tangente girar mais de 10° no passo. O limite é de 2²⁰ passos por
  intervalo. Os 4 passos iniciais evitam perder uma volta inteira que cabe
  num só passo.
- **Comprimento (REQ-015-02).** Gauss–Kronrod 7-15 adaptativo em |C′(t)|,
  por intervalo entre `breaks`. Um passo é dividido enquanto |K15 − G7| for
  maior que 1e-12 × a estimativa do total, até 30 níveis. Os testes conferem
  o erro de 1e-10 do REQ-015-02.
- **Parâmetro por comprimento.** Newton em g(t) = length(a, t) − s, com
  g′(t) = |C′(t)|, protegido por bissecção no intervalo que contém a raiz.
  Para quando |g| ≤ 1e-12 × o comprimento total.
- **Ponto mais próximo (REQ-015-03).**
  1. Aproximação com `sag` = 1e-3 × a diagonal da caixa da curva.
  2. A menor distância à corda de cada passo dá uma cota. Seguem os passos
     cuja corda fica a até cota + 2·`sag`.
  3. Em cada um, Newton em f(t) = C′(t)·(C(t) − p), com f′ = C″·(C − p) +
     |C′|², a partir do t da corda e limitado ao passo.
  4. As pontas da curva também concorrem.

  Entre distâncias a menos de `tolerance` umas das outras, vence o menor t.
- **Interseção (REQ-015-04).**
  1. As duas curvas são aproximadas com `sag` = 1e-3 × o maior lado das duas
     caixas.
  2. Cada passo vira uma caixa crescida em `sag` + `tolerance`. Um
     `BoxTree` dá os pares de passos que podem se tocar.
  3. Para cada par, Gauss-Newton em min |A(s) − B(t)|², a partir dos pontos
     mais próximos das duas cordas e limitado aos dois passos.
     *Revisão de 2026-12-12 (CI da 016 no macOS):* uma curva que
     roça a outra pode cruzá-la duas vezes no mesmo par de passos, as duas
     a menos da flecha uma da outra; as cordas não as separam, e o
     Gauss-Newton para numa delas ou na menor distância entre elas. Por
     isso, quando a distância final do par fica ≤ `sag` + `tolerance`, o
     mais curto dos dois passos (os dois contêm os pontos) é cortado em 8
     partes, e cada parte passa pelo mesmo Gauss-Newton contra o outro
     passo. Um ponto novo só conta quando as curvas se afastam mais que
     `tolerance` entre ele e os outros do par (no meio dos parâmetros), o
     que deixa uma tangência como um ponto só.
  4. Se a distância final for ≤ `tolerance`, é um ponto, que fica no meio
     de A(s) e B(t). O `…AtEnd` vale quando o comprimento até a ponta do
     domínio é ≤ `tolerance`.
  5. **Sobreposição:** quando o par tem as duas pontas de um passo de A a
     até `tolerance` de B (pelo ponto mais próximo), os passos vizinhos
     nessa condição se juntam num intervalo. Ele vira um `CurveOverlap` se
     tiver comprimento > `tolerance` e se 8 pontos igualmente espaçados nele
     ficarem a até `tolerance` de B. Os pontos dentro de uma sobreposição
     saem da lista de pontos.
  6. Pontos a menos que `tolerance` um do outro viram um só, o de menor
     parâmetro em A.
- **Autointerseção.** É o mesmo processo, com os passos da própria curva. Um
  par de passos vizinhos só conta com um ponto longe do vértice que eles
  dividem. Numa curva fechada, o primeiro e o último passo também são
  vizinhos.
- **Divisão (REQ-015-05).** As frações vêm de `gradedFractions`, que é o
  `fractionsOf` da 009 movido. Cada fração f vira `parameterAtLength(curve,
  a, f·length(curve, a, b))`. As pontas são exatamente a e b.

### 5.4 O índice

O `BoxTree` é a `SegmentBvh` da 009, que já tem a construção pelo eixo mais
longo, a busca e os pares ordenados com oneTBB, com uma busca nova:
`near(p, r)` é `query` com a caixa de p crescida em r, seguida do corte das
caixas a mais de r de p. A `Box3` do `mesher` dá lugar à `geom::Box`, que já
existe e ganha `grown` e `overlaps`. Os pares são os mesmos com 1 ou várias
threads, pela ordenação final (design 009 §5.2).

### 5.5 Os usuários

- **`segmentsOf` e `verticesOf`** passam a montar os trechos pela aproximação
  da curva (`tessellate`). Para as retas, ela dá os mesmos pontos e a mesma
  ordem de hoje. A tela, a seleção e o `app` não mudam (REQ-015-14).
- **`PointResolver` (REQ-015-12).** O cache por revisão guarda, por entidade:
  - os vértices: as pontas e os `breaks`, que são as extremidades;
  - os trechos da aproximação;
  - o meio de cada trecho da curva: `parameterAtLength` no meio do
    comprimento. Numa reta, é 0,5·(a + b), como hoje.

  A busca na tela é a mesma: a projeção dos vértices uma vez e os trechos sob
  o cursor. A interseção dos trechos sob o cursor passa a usar o
  `closestPoints` relativo (§9). O ponto oferecido é o meio dos dois pontos
  mais próximos, como hoje.
- **`meshLines` (REQ-015-13).** O passo 1 lê cada entidade por `curveOf`.
  Uma polilinha dá um `Piece` por trecho, como hoje, com o `LineCurve` do
  trecho. O passo 2 troca:
  - a `SegmentBvh` pelo `BoxTree`;
  - o `classify` pelo `intersectLines` dos dois trechos (§14), cujo
    resultado se traduz de volta para a tabela da §5.2;
  - o `interiorParameter` dos pontos sobre linhas pelo `closestPoint`, com a
    mesma regra de interior.

  O passo 4 divide cada estirão entre nós obrigatórios:
  - **reta:** pela corda entre as posições dos dois nós, `from + f·(to −
    from)`, como hoje, que dá os mesmos bits;
  - **curva** (a partir da 016): por `divide` no `piece` da curva, com os
    nós das pontas nas posições já fundidas.

## 6. Fluxo

Tudo é síncrono e sem estado global. Os algoritmos gerais não criam threads.
O `BoxTree::pairs` usa a arena de threads pedida, como hoje. O
`PointResolver` refaz o cache numa revisão nova do desenho. O `meshLines`
continua rodando na thread de trabalho da 009 e da 011.

```
Drawing ──curveOf──▶ Curve ──┬─ tessellate ─▶ segmentsOf ─▶ render, picker, app
                             ├─ breaks, length ─▶ PointResolver (endpoints, midpoints)
                             └─ intersect, closestPoint, divide ─▶ meshLines
                                      ▲
                               BoxTree (pairs, query, near)
```

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Parâmetro fora do domínio | É limitado ao domínio (pré-condição documentada) | REQ-015-01 |
| `piece(a, b)` com a ≥ b ou fora do domínio | `std::invalid_argument`: é erro de programação | REQ-015-07 |
| Curva de comprimento zero (ou trecho ≤ tolerância) | Comprimento 0; o ponto mais próximo é o início; a aproximação dá as duas pontas; na interseção, só pontos | REQ-015-02 a 06 |
| `n < 1` ou razão ≤ 0 em `gradedFractions` | `std::invalid_argument` (o `mesher` já valida as `LineSizing` antes) | REQ-015-05 |
| Newton sem convergir no caminho geral | Fica o melhor t visto, entre o ponto da corda e as iterações, e o teste de distância decide | REQ-015-03, 04 |
| Aproximação que passa de 2²⁰ passos | Para nesse limite, o que só acontece em curvas patológicas, que nenhum tipo desta feature produz | REQ-015-06 |
| Valores não finitos numa entidade | Não acontece: o desenho e o arquivo já os recusam (005, 014) | — |

## 8. Estratégia de testes

**As curvas de teste** (`tests/unit/geom/test_curves.hpp`), `kind() == Other`,
com as derivadas exatas:

- círculo de raio r em (cx, cy, cz), t ∈ [0, 2π], fechado;
- hélice: (r cos t, r sin t, c t);
- parábola: (t, t², 0);
- lemniscata de Gerono: (cos t, sin t cos t, 0), t ∈ [0, 2π], fechada, que
  se cruza na origem.

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_curve.cpp`: ponto, derivadas, caixa e `breaks` da reta, da polilinha aberta e fechada e das curvas de teste; `locate`, `piece` e `curveOf` | unitário | REQ-015-01, 07, 08, 09 | As derivadas contra diferenças centrais em 1e-6 relativo, e contra as fórmulas em 1e-12 |
| `test_curve_algorithms.cpp`, comprimento: reta e polilinha exatas; círculo 2πr, hélice 2π√(r² + c²), parábola pela fórmula fechada; pedaços; `parameterAtLength` de ida e volta | verificação | REQ-015-02 | 1e-10 relativo; retas em 1e-15 relativo |
| idem, ponto mais próximo: pontos dentro, fora e no centro do círculo (o empate dá o menor t), na hélice, nos vértices da polilinha | verificação | REQ-015-03 | Na tolerância do desenho do teste (1e-9 × diagonal) |
| idem, interseção: reta × reta (cruzamento, T, pontas, paralelas, colineares com sobreposição, reversas em 3D); reta × círculo (secante, tangente, nenhuma); círculo × círculo (dois pontos, tangentes, coincidentes com sobreposição); polilinha × reta num vértice (um ponto só); autointerseção da lemniscata e de uma polilinha em laço | verificação | REQ-015-04 | Pontos na tolerância; a tangente com a distância ≤ tolerância |
| idem, tudo o que está acima com o desenho transladado para (1e6, −1e6, 1e6) e escalado por 1e3 e por 1e-3 | verificação | REQ-015-15 | A mesma lista de pontos, na tolerância relativa |
| idem, divisão: `gradedFractions` igual ao `fractionsOf` da 009 bit a bit (os casos da 009); `divide` no círculo com as razões pedidas | unitário | REQ-015-05 | Razões em 1e-10 |
| idem, aproximação: a flecha medida entre as cordas e a curva (em 64 pontos por corda) ≤ `sag` no círculo, na hélice e na lemniscata; a reta dá 2 pontos, a polilinha os vértices | verificação | REQ-015-06 | ≤ sag |
| `test_box_tree.cpp`: os testes da `SegmentBvh` movidos, mais `near` contra força bruta em 10 mil caixas aleatórias | unitário | REQ-015-11 | Igualdade |
| `test_segment_contact.cpp`: os testes de `segment_geometry` movidos | unitário | REQ-015-04, 15 | Os de 009 |
| `test_point_resolver.cpp`, `test_drawing.cpp`, `test_line_mesher.cpp`, os testes de `render` (`drawing_gpu`, `drawing_picker`) e de `app` | regressão | REQ-015-12, 13, 14 | Sem mudar o que verificam (AC-6) |
| `test_line_mesher.cpp`, "the meshes of 009 are unchanged": uma impressão digital de cada desenho de teste da 009 (as contagens, os IDs, os grupos e a soma das coordenadas arredondada à tolerância), gravada com o código de antes desta feature, na primeira tarefa | regressão | REQ-015-13 | Igualdade |
| `test_project_file.cpp`: os exemplos da versão 1 | regressão | REQ-015-10 | Os mesmos bytes (o teste já existe) |
| `check_no_qt_includes` e um teste novo, que confere que nenhum header de `src/geom/include` inclui headers do OCCT (`*.hxx`) | estático | REQ-015-16 | — |
| `bench_drafting` e `bench_line_mesh`, antes e depois, na mesma sessão | desempenho | NFR-015-01, 02 | < 5 ms; ≤ 2 s e ≤ 10% a mais |
| `bench_curves` (só para referência): comprimento, ponto mais próximo e interseção de 10 mil pares de círculos de teste | desempenho | — | Registrado em `tasks.md` |
| Cobertura de `geom` no CI | CI | NFR-015-04 | ≥ 80% de linhas |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| As curvas do desenho no OpenCASCADE (`Geom_Curve`, `GeomAPI_ExtremaCurveCurve`, `BRepAlgoAPI_Section`) | É a decisão do ADR 0014. A tolerância é a do OCCT, não a do desenho. Criar formas para 100 mil trechos pesa no NFR-005-02 e no NFR-009-01. A depuração é difícil, e a dependência é pesada para o que as 016 a 018 precisam. |
| `std::variant` de tipos de curva no lugar da classe abstrata | As curvas de teste do NFR-015-03 não podem entrar no variant da biblioteca. Os laços quentes já usam o `kind()` e os caminhos rápidos, então o custo da chamada virtual não aparece. |
| Tudo como NURBS, inclusive retas e arcos | Perde a exatidão e a velocidade das retas e dos arcos. A NURBS entra como mais um tipo de curva, com a spline, na 016. |
| Interseção geral por recorte de Bézier | Exige a forma de Bézier de cada curva. Fica para a 016, como caminho rápido das NURBS, se a subdivisão com Gauss-Newton não bastar. |
| Dois `closestPoints` (o absoluto dos snaps e o relativo da 009) | O relativo é mais preciso longe da origem (REQ-015-15). Os snaps passam a usá-lo, e o ponto oferecido pode mudar na ordem de 1e-16 relativo, bem dentro da tolerância (§12). |
| Deixar os snaps e a malha como estão e só criar a biblioteca | Recusado nos requisitos: a 016 teria que mexer em tudo junto com as curvas novas. |

## 10. Riscos e mitigação

- **A malha ou os snaps mudam sem que se perceba.** As retas mantêm o código
  e as contas de hoje (§5.2). As impressões digitais das malhas de teste da
  009 são gravadas antes da mudança, e os testes atuais seguem iguais.
- **O desempenho cai com as chamadas virtuais e a criação das curvas.** Os
  laços quentes usam o `kind()` e os trechos (`pieceAt`), sem alocar uma
  curva por trecho. Os dois benchmarks são medidos antes e depois
  (NFR-015-01, 02).
- **O caminho geral falha em tangências e sobreposições quase exatas.** Há
  testes com tangência e coincidência, também longe da origem e escalados.
  Se as curvas da 016 mostrarem um caso difícil, a aproximação mais fina e o
  recorte de Bézier estão em §9.
- **Os 4 passos iniciais e o critério de 10° perdem detalhes de curvas
  muito onduladas.** Nenhum tipo planejado (arco, elipse, spline de grau
  baixo) chega perto disso. A 016 confere com as suas curvas.
- **O `geom` passa a ligar o oneTBB.** A dependência já é usada pelo
  `core` e pelo `mesher`, e é ligada de forma dinâmica e privada, como
  pede o ADR 0004.

## 11. Novas dependências

Nenhuma. O oneTBB passa a ser também uma dependência privada do `geom`
(ADR 0004).

## 12. Ajustes na spec (aprovados em 2026-12-03)

1. REQ-015-12 diz "os pontos oferecidos DEVEM ser os de hoje". Com o
   `closestPoints` relativo da 009, o ponto de interseção oferecido pelo
   snap pode mudar nos últimos bits. Proposta: "os de hoje, dentro da
   tolerância do desenho", como o REQ-015-13 já diz para a malha. As
   extremidades e os meios das retas continuam bit a bit.

## 13. Ajuste na T05 (aprovado em 2026-12-03)

O §5.1 diz que o pedaço de uma polilinha "guarda um deslocamento" para
manter os parâmetros da curva original. Isso só funciona quando a e b são
inteiros. Com a = 0,5, o pedaço começa em P(0,5) e o vértice seguinte está
em t = 1, a meia unidade dele, e não a uma unidade. O mesmo vale para a
reta: o §4 fixa o domínio da `LineCurve` em [0, 1], mas o pedaço [a, b] de
uma reta precisa do domínio [a, b].

Proposta:
- A `LineCurve` ganha um domínio opcional:
  `LineCurve(start, end, Interval domain = {0, 1})`, com
  `point(t) = start + (t − t0)/(t1 − t0) · (end − start)`.
- A `PolylineCurve` guarda o parâmetro de cada vértice. Por padrão, o
  vértice k fica em t = k. O pedaço [a, b] tem os vértices P(a), os
  vértices entre a e b e P(b), com os parâmetros a, os inteiros entre eles
  e b.
- O `locate(t)` continua dando o trecho e o t local em [0, 1].
- O `pieceAt(k)` continua dando o trecho k como uma reta de domínio [0, 1],
  para o caminho rápido.
- As entidades de hoje (`curveOf`) usam os parâmetros padrão, então nada
  muda para a reta e a polilinha do desenho.

## 14. Ajuste após a T16 (aprovado em 2026-12-04)

A primeira medição da T16 deu o `meshLines` em 1,295 s, contra 0,634 s antes
da feature (+104%), e a NFR-015-02 aceita no máximo 10%. A causa é o
`intersect` geral nos 2,49 milhões de pares de trechos: cada chamada monta
dois vetores de pedaços e passa pelo `finish`, que aloca o resultado. Um
experimento sem esses vetores, com o resultado montado direto, baixou para
0,87 s.

Ajuste:
- O `geom` ganha `intersectLines(a, b, tolerance)` (§4), que não aloca e
  devolve no máximo um ponto ou um trecho comum, com os mesmos valores do
  `intersect` para duas retas, bit a bit.
- O `intersect` das retas e das polilinhas usa a mesma conta, peça por peça.
  O `intersectLines` não testa antes as caixas das duas retas, como o
  `intersect` faz. Caixas separadas por mais que a tolerância já dão "sem
  contato" na conta, e o `meshLines` só pergunta pelos pares cujas caixas se
  encontram.
- Nas pontas que se tocam, o caso de mais de um milhão de pares da malha de
  teste, o par de pontas sai direto dos quatro pontos, e as marcas de ponta
  saem sem calcular comprimentos.
- O `verticesOf` e o `linesOf` da malha leem os pontos de uma reta e de uma
  polilinha direto da entidade, sem montar a curva. O resultado é o mesmo.
- O `meshLines` chama o `intersectLines` (§5.5).
- O nome é outro, e não uma sobrecarga de `intersect`, porque as chamadas de
  hoje com duas `LineCurve` passariam para a sobrecarga, que devolve outro
  tipo.

A tarefa nova é a T15a, antes da T16.
