# Tarefas — 015 curve-kernel

Status: concluído · 2026-12-04
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-015-01`; `N01`
  significa `NFR-015-01`.
- Em toda tarefa, as suítes da 001 a 014 continuam passando sem mudar o que
  verificam (AC-6). Quando um teste só muda de lugar (do `mesher` para o
  `geom`), as verificações vão junto, iguais.
- O código das retas é **movido**, não reescrito (design §5.2): as contas
  ficam as mesmas, para que os resultados fiquem os mesmos.
- Antes de cada push: o g++ 13 com `-Wall -Wextra -Wpedantic -Werror -O2` e o
  clang-tidy nos arquivos alterados. O clang-tidy 19 do Linux é mais estrito
  com `optional` (`checked()` nos testes, como na 014).

## Fase 1 — Preparação

- [x] **T01** As referências de antes da mudança:
  - Em `test_line_mesher.cpp`, o teste "the meshes of 009 are unchanged" (design
    §8). Para cada desenho de teste da 009, ele confere uma impressão digital
    gravada com o código atual: as contagens de nós e de elementos, os IDs, os
    grupos, o relatório e a soma das coordenadas arredondada à tolerância. Deve
    passar já agora.
  - `bench_drafting` e `bench_line_mesh` em Release, o melhor de três, com os
    números registrados aqui.

  Arquivos: `tests/unit/mesher/test_line_mesher.cpp`. Cobre: 13, N01, N02.

  Feito em 2026-12-03, na base 50bdcb5:
  - Oito impressões digitais: o pórtico com a ponta fora por menos que a
    tolerância, o pórtico exato com os pontos, as polilinhas e o ponto, 300
    retas que se cruzam, as ligações longe da origem e escaladas, uma
    polilinha no espaço cruzada num vértice e num trecho, a graduação por
    entidade através de um T, e os elementos quadráticos com um trecho
    menor que a tolerância. O ctest passou inteiro (683 testes).
  - Release, MSVC, Windows 11, o melhor de três:

    | Benchmark | Medida | Antes |
    |-----------|--------|-------|
    | `bench_drafting` (100 mil trechos) | snap por movimento do mouse | 2,67 ms |
    | | primeira busca (monta o cache) | 23,64 ms |
    | `bench_line_mesh` (101.817 trechos) | `meshLines` | 0,629 s |
    | | árvore / pares | 0,062 s / 0,087 s |
- [x] **T02** O contato de dois trechos vai para o `geom`:
  - `mesher/segment_geometry.*` vira `geom/detail/segment_contact.*`
    (namespace `fem::geom::detail`), sem mudar as contas;
  - o `geom/CMakeLists.txt` deixa o `detail/` visível aos testes do `geom`;
  - o `meshLines` passa a incluir o arquivo novo;
  - `test_segment_geometry.cpp` vira `tests/unit/geom/test_segment_contact.cpp`.

  Arquivos: `src/geom/detail/segment_contact.hpp/.cpp`, `src/geom/CMakeLists.txt`,
  `src/mesher/line_mesher.cpp`, `src/mesher/CMakeLists.txt`, `tests/CMakeLists.txt`.
  Cobre: 04, 15.

  Feito em 2026-12-03: o header em `src/geom/detail/` e o `.cpp` em
  `src/geom/`, como na tabela do design §3 e no padrão do `mesher`. Até a
  T14, o `mesher` enxerga o `src/geom` de forma privada para incluir o
  header. As etiquetas dos testes movidos passam de `[mesher]` a `[geom]`,
  sem mudar o que verificam. O ctest passou inteiro, e o clang-tidy não
  acusou nada nos arquivos da T01 e da T02.
- [x] **T03** O índice espacial vai para o `geom`:
  - a `SegmentBvh` vira `geom::BoxTree` (`box_tree.hpp/.cpp`) sobre a
    `geom::Box`, com `grown` e `overlaps`;
  - a busca nova `near(p, r)`;
  - o `geom` passa a ligar o oneTBB de forma privada (ADR 0004);
  - o `meshLines` usa o `BoxTree`;
  - `test_segment_bvh.cpp` vira `test_box_tree.cpp`, com o `near` comparado a
    uma busca por força bruta em 10 mil caixas aleatórias, e os pares iguais
    com 1 e com 4 threads.

  Arquivos: `src/geom/include/fem/geom/box_tree.hpp`, `src/geom/box_tree.cpp`,
  `src/geom/include/fem/geom/drawing.hpp`, `src/geom/CMakeLists.txt`,
  `src/mesher/*`, `tests/unit/geom/test_box_tree.cpp`. Cobre: 11.

  Feito em 2026-12-03: `grown` e `overlaps` são funções livres em
  `box_tree.hpp`, como na interface do design §4, e a `drawing.hpp` não
  muda. O `segmentBox` da 009 virou um auxiliar local do `meshLines` sobre
  o `grown`, com as mesmas contas. O oneTBB saiu do `mesher`, que não tem
  mais `detail/`, e entrou no `geom`. O `near` foi conferido contra a força
  bruta em 300 buscas sobre 10 mil caixas. Os pares com 1, 2 e todas as
  threads já eram conferidos no teste movido. O ctest passou inteiro, e o
  clang-tidy não acusou nada.
- [x] **T04** [P] A divisão graduada vai para o `geom`:
  - `fractionsOf` vira `geom::gradedFractions(n, ratio, grading)`, e o
    `geom::Grading` passa a ser o tipo usado pelo `mesher` (com um `using`
    em `mesher::Grading`, para que `app` e `io` não mudem);
  - um teste confere a igualdade bit a bit com os casos da 009 e recusa
    n < 1 e razão ≤ 0.

  Arquivos: `src/geom/include/fem/geom/curve_algorithms.hpp`,
  `src/geom/curve_division.cpp`, `src/mesher/line_mesher.cpp`,
  `src/mesher/include/fem/mesher/line_mesher.hpp`,
  `tests/unit/geom/test_curve_algorithms.cpp`. Cobre: 05.

  Feito em 2026-12-03: o teste compara a `gradedFractions` com uma cópia do
  `fractionsOf` da 009, bit a bit, em 216 combinações de n, razão e
  graduação. Confere também os casos da 009 feitos à mão e a recusa de
  n < 1 e de razão nula, negativa, infinita ou NaN. A `curve_algorithms.hpp`
  tem por ora só a divisão graduada; as curvas entram na T05. O ctest passou
  inteiro, e o clang-tidy não acusou nada.

## Fase 2 — As curvas e os algoritmos

- [x] **T05** A curva, com os testes primeiro:
  - `Curve`, `CurveDerivatives`, `Interval`, `CurveKind`;
  - `LineCurve` e `PolylineCurve` (`pieceAt`, `locate`, `vertices`);
  - `piece(a, b)`, que mantém os parâmetros;
  - `curveOf(entity)`;
  - as curvas de teste em `tests/unit/geom/test_curves.hpp`: círculo, hélice,
    parábola e lemniscata de Gerono, com as derivadas exatas.

  Testes (`test_curve.cpp`):
  - ponto, derivadas (contra as fórmulas em 1e-12 e contra diferenças
    centrais em 1e-6), caixa e `breaks`;
  - a polilinha aberta e a fechada: o vértice k em t = k, `locate` num
    vértice e no fim, e a fechada é fechada;
  - o pedaço, com os mesmos pontos e o mesmo domínio;
  - o ponto não tem curva.

  Arquivos: `src/geom/include/fem/geom/curve.hpp`, `src/geom/curve.cpp`,
  `tests/unit/geom/test_curves.hpp`, `tests/unit/geom/test_curve.cpp`.
  Cobre: 01, 07, 08, 09, N03.

  Feito em 2026-12-03, com o ajuste do design §13 (aprovado): a `LineCurve`
  tem um domínio opcional, e a `PolylineCurve` guarda o parâmetro de cada
  vértice, para que os pedaços mantenham os parâmetros. Como o
  `segmentsOf`, uma polilinha fechada de dois vértices não fecha. O pedaço
  de uma polilinha é aberto. A `parameters()` da polilinha foi acrescentada
  para os testes e os algoritmos. O ctest passou inteiro, e o clang-tidy
  não acusou nada.
- [x] **T06** Comprimento e parâmetro por comprimento:
  - o caminho rápido das retas e das polilinhas;
  - Gauss–Kronrod 7-15 adaptativo entre os `breaks`;
  - Newton com bissecção no parâmetro por comprimento.

  Testes:
  - o círculo (2πr), a hélice (2π√(r² + c²)) e a parábola (fórmula fechada)
    em 1e-10 relativo, também em pedaços;
  - as retas em 1e-15 relativo;
  - a ida e a volta do parâmetro por comprimento.

  Arquivos: `src/geom/curve_length.cpp`, `curve_algorithms.hpp`,
  `test_curve_algorithms.cpp`. Cobre: 02, N03.

  Feito em 2026-12-03. Os parâmetros são limitados ao domínio, [b, a] tem o
  comprimento de [a, b], e o `parameterAtLength` dá o menor t quando a curva
  fica parada (vértices repetidos de uma polilinha). A lemniscata, sem
  fórmula fechada, é conferida pela simetria. O ctest passou inteiro (697),
  e o clang-tidy não acusou nada.
- [x] **T07** [P] A aproximação poligonal:
  - a reta dá as pontas, e a polilinha os vértices;
  - o caso geral parte de 4 passos por intervalo, que se dividem pela flecha
    em ¼, ½ e ¾ e pelo giro de 10°, até 2²⁰ passos.

  Testes: a flecha medida em 64 pontos por corda ≤ `sag` no círculo, na
  hélice e na lemniscata, com três valores de `sag`.

  Arquivos: `src/geom/curve_division.cpp`, `test_curve_algorithms.cpp`.
  Cobre: 06, N03.

  Feito em 2026-12-03. Uma flecha que não é finita e positiva lança
  `std::invalid_argument`. A pior flecha medida ficou abaixo da pedida em
  todos os casos; a lemniscata é a mais justa (9,97e-7 para 1e-6). O ctest
  passou inteiro, e o clang-tidy não acusou nada.
- [x] **T08** O ponto mais próximo:
  - a projeção limitada nas retas e nas polilinhas;
  - o caso geral (design §5.3): a cota pela aproximação, Newton nos passos
    candidatos e as pontas;
  - o empate dá o menor t.

  Testes:
  - pontos dentro e fora do círculo, e no centro (o empate dá t = 0);
  - a hélice, a parábola e os vértices da polilinha;
  - os mesmos casos transladados para 1e6 e escalados.

  Arquivos: `src/geom/curve_closest.cpp`, `test_curve_algorithms.cpp`.
  Cobre: 03, 15, N03.

  Feito em 2026-12-03. Além das pontas, os `breaks` concorrem; um Newton
  que para na borda do passo com a distância ainda caindo para fora não
  concorre, para não decidir o empate. A curva de teste `Moved` (em
  `test_curves.hpp`) leva as curvas para 1e6 e as escala. O ctest passou
  inteiro, e o clang-tidy não acusou nada.
- [x] **T09** A interseção, o caminho rápido:
  - reta × reta pelo `classify` da T02, convertido para o `CurveIntersection`
    pela tabela do design §5.2;
  - a polilinha trecho a trecho, com os parâmetros levados ao da polilinha e
    os pontos repetidos no vértice juntados.

  Testes: cruzamento, T, pontas, paralelas, colineares com sobreposição e
  reversas em 3D; polilinha × reta num vértice (um ponto só); tudo também
  transladado e escalado.

  Arquivos: `src/geom/curve_intersection.cpp`, `curve_algorithms.hpp`,
  `test_curve_algorithms.cpp`. Cobre: 04, 15.

  Feito em 2026-12-03. As sobreposições de trechos vizinhos que se
  continuam viram uma; um trecho até a tolerância é um ponto; as curvas
  gerais lançam `std::logic_error` até a T10. Os testes passaram a usar
  `GENERATE` para os posicionamentos: com `SECTION` dentro de um laço, o
  Catch2 só rodava cada seção no primeiro. Isso mostrou um defeito da T08,
  corrigido aqui: longe da origem, o "melhor t visto" pela distância perdia
  a precisão, e agora vale a última iteração de Newton quando ela converge
  (o melhor t visto fica para quando não converge, design §7). O ctest
  passou inteiro, e o clang-tidy não acusou nada.
- [x] **T10** A interseção, o caminho geral e a autointerseção (design §5.3):
  - os passos da aproximação, o `BoxTree` dos pares e o Gauss-Newton;
  - as sobreposições, verificadas em 8 pontos;
  - a junção dos pontos próximos;
  - os passos vizinhos na autointerseção.

  Testes:
  - reta × círculo: secante, tangente e nenhuma;
  - círculo × círculo: dois pontos, tangentes, e coincidentes com
    sobreposição;
  - a autointerseção da lemniscata na origem e a de uma polilinha em laço;
  - tudo também transladado e escalado.

  Arquivos: `src/geom/curve_intersection.cpp`, `test_curve_algorithms.cpp`.
  Cobre: 04, 15, N03.

  Feito em 2026-12-03. O Gauss-Newton é amortecido (1e-12 do traço), para
  as tangências. A ponta de uma sobreposição dentro de um passo é achada por
  bissecção, e uma sobreposição que volta ao início de uma curva fechada é a
  curva toda. Os pontos na sobreposição, as pontas incluídas, saem da lista
  (também nas retas). Uma curva geral não tem sobreposição consigo mesma;
  a polilinha tem, trecho a trecho. O ctest passou inteiro, e o clang-tidy
  não acusou nada.
- [x] **T11** [P] A divisão de uma curva:
  - `divide(curve, a, b, fractions)`, com as frações em parâmetros pelo
    comprimento;
  - as pontas exatas;
  - nas retas, a fração é o parâmetro.

  Testes: o círculo dividido em n partes iguais e graduadas (para uma ponta e
  simétrica), com as razões dos comprimentos em 1e-10; a reta dá as frações.

  Arquivos: `src/geom/curve_division.cpp`, `test_curve_algorithms.cpp`.
  Cobre: 05, N03.

  Feito em 2026-12-04. Como no `length`, a e b são limitados ao domínio e
  postos em ordem. Num trecho de comprimento zero, a fração vira o
  parâmetro, como na reta. A polilinha e a parábola também entraram nos
  testes, com o círculo e a hélice transladados e escalados. O ctest passou
  inteiro, e o clang-tidy não acusou nada.

## Fase 3 — Os usuários

- [x] **T12** `segmentsOf` e `verticesOf` pelas curvas (design §5.5), com os
  mesmos pontos e a mesma ordem de hoje nas retas.

  Testes:
  - `test_drawing.cpp` e os testes de `render` (`drawing_gpu`,
    `drawing_picker`) e de `app` (símbolos, seções) passam sem mudança;
  - os exemplos da versão 1 seguem dando os mesmos bytes em
    `test_project_file.cpp`.

  Arquivos: `src/geom/drawing.cpp`. Cobre: 08, 10, 14.

  Feito em 2026-12-04. As retas e as polilinhas dão os pontos exatos dos
  vértices, que são os pontos do `tessellate` delas. Uma curva geral (ainda
  nenhuma entidade dá uma) é aproximada com a flecha de 1e-3 da diagonal da
  caixa, como na §5.3; seus vértices são os pontos dos `breaks`, sem repetir
  a ponta de uma curva fechada. Uma polilinha com menos de dois vértices
  segue sem trechos. O ctest passou inteiro sem mudar nenhum teste, e o
  clang-tidy não acusou nada.
- [x] **T13** Os snaps pelas curvas (design §5.5):
  - o cache por revisão com as extremidades (as pontas e os `breaks`), os
    trechos da aproximação e os meios por comprimento (0,5·(a + b) nas
    retas);
  - a interseção pelo `closestPoints` relativo;
  - o `closestPoints` relativo entra, público, em `curve_algorithms.hpp`
    (vindo da T09, aprovado em 2026-12-03: os dois têm a mesma assinatura e
    não convivem);
  - o `closestPoints` absoluto de `point_resolver.hpp` sai, e os seus testes
    passam a usar o de `curve_algorithms.hpp`.

  Testes: `test_point_resolver.cpp` sem mudar o que verifica, e um caso novo
  com o desenho transladado para 1e6, em que a interseção oferecida fica na
  tolerância.

  Arquivos: `src/geom/point_resolver.cpp`,
  `src/geom/include/fem/geom/point_resolver.hpp`,
  `tests/unit/geom/test_point_resolver.cpp`. Cobre: 12, 15.

  Feito em 2026-12-04. O `closestPoints` público é o da 009: o
  `detail::ClosestPoints` virou um apelido do `SegmentClosest`. O cache
  guarda os pontos da aproximação de cada curva, as extremidades (os pontos
  nos `breaks`, achados em ordem entre eles) e, para cada pedaço entre
  `breaks`, o meio e os trechos da aproximação ao longo dele. O meio é
  oferecido quando um desses trechos passa sob o cursor; nas retas e
  polilinhas, cada pedaço tem um trecho só, e o meio é 0,5·(a + b) como
  antes. Entraram mais dois casos: a polilinha fechada (o meio do trecho que
  fecha) e o desenho transladado, em que as extremidades e os meios saem
  bit a bit. O ctest passou inteiro, e o clang-tidy não acusou nada.
- [x] **T14** A malha de linhas pelas curvas (design §5.5):
  - `curveOf` e os trechos `pieceAt`;
  - o `intersect` em vez do `classify`, com o resultado traduzido de volta;
  - o `closestPoint`, com a regra de interior da 009, nos pontos sobre linhas;
  - nas retas, a divisão segue pela corda; o `divide` fica pronto para as
    curvas da 016.

  Testes: `test_line_mesher.cpp` sem mudança, mais as impressões digitais da
  T01 iguais.

  Arquivos: `src/mesher/line_mesher.cpp`. Cobre: 13, 15.

  Feito em 2026-12-04. Cada trecho guarda o `LineCurve` dele, sobre [0, 1].
  A tradução do `intersect` é: uma sobreposição vira o erro de antes, com
  as pontas no primeiro trecho; um ponto com nenhuma ponta marcada é um
  cruzamento; um ponto com uma ponta marcada é um T, cujo nó é a ponta (0
  ou 1) do trecho que chega; e um ponto com as duas pontas marcadas é um
  encontro de pontas, que a fusão resolve. Nos pontos sobre linhas, o
  interior segue a regra da 009 (mais longe que a tolerância das duas
  pontas, pelo comprimento). O `meshLines` não usa mais o
  `detail::classify` diretamente. Os testes da malha e as oito impressões
  digitais passaram sem mudança, o ctest passou inteiro, e o clang-tidy não
  acusou nada. O tempo fica para a T16.
- [x] **T15** [P] Os headers públicos de `geom` sem o OpenCASCADE: um teste do
  ctest, como o `check_no_qt_includes`, recusa um `#include` de `*.hxx` em
  `src/geom/include`.

  Arquivos: `cmake/CheckNoOcctInPublicHeaders.cmake`, `tests/CMakeLists.txt`.
  Cobre: 16.

  Feito em 2026-12-04: o teste `check_no_occt_in_public_headers` recusa um
  `#include` de `*.hxx` ou de `opencascade/...`; passa nos 8 headers de hoje e
  acusou as duas linhas de um header de mentira, fora do repositório.
- [x] **T15a** O `intersectLines` (design §14): a interseção de duas retas sem
  alocar, com o mesmo resultado do `intersect`; o `intersect` das retas e das
  polilinhas usa a mesma conta, e o `meshLines` passa a chamá-lo. Teste: o
  `intersectLines` igual ao `intersect`, bit a bit, em pares de retas
  aleatórios que se cruzam, se tocam nas pontas, em T e se sobrepõem, com as
  posições de teste. As impressões digitais da 009 continuam iguais.

  Arquivos: `src/geom/include/fem/geom/curve_algorithms.hpp`,
  `src/geom/curve_intersection.cpp`, `src/mesher/line_mesher.cpp`,
  `tests/unit/geom/test_curve_algorithms.cpp`. Cobre: 04, 13, N02.

  Feito em 2026-12-04, conforme o design §14:
  - o `intersectLines` não testa antes as caixas;
  - nas pontas que se tocam, o par sai direto dos quatro pontos, e as marcas
    de ponta saem sem calcular comprimentos;
  - o `verticesOf` e o `linesOf` leem direto a reta e a polilinha.

  O teste compara os dois em 2.000 pares aleatórios por posição, e eles
  batem bit a bit. As impressões digitais continuam iguais.

  Medição por commit (`bench_line_mesh`): a T12 custava uns 30 ms, e a T14
  uns 650 ms, quase todos no laço dos 2,49 milhões de pares, que tem 1,06
  milhão de pontas que se tocam. O `meshLines` foi de 1,295 s para 0,682 s.
- [x] **T16** As medições:
  - `bench_drafting` e `bench_line_mesh` em Release, o melhor de três, na
    mesma sessão que repete a medição de antes (T01);
  - `bench_curves` (novo, fora do ctest): comprimento, ponto mais próximo e
    interseção de 10 mil pares de círculos de teste, só para referência.

  Os números ficam registrados aqui.

  Arquivos: `tests/perf/bench_curves.cpp`, `tests/CMakeLists.txt`.
  Cobre: N01, N02.

  Feito em 2026-12-04: Release, MSVC, Windows 11, o melhor de três. As duas
  versões rodaram alternadas na mesma sessão: a base 50bdcb5, numa worktree
  em `build/before`, e esta.

  | Benchmark | Medida | Antes | Depois |
  |-----------|--------|-------|--------|
  | `bench_drafting` (100 mil trechos) | snap por movimento do mouse | 2,59 ms | 2,94 ms (limite: 5 ms) |
  | | primeira busca (monta o cache) | 23,1 ms | 54,4 ms |
  | `bench_line_mesh` (101.817 trechos) | `meshLines` | 0,629 s | 0,682 s (+8,4%; limite: +10% e 2 s) |
  | | árvore / pares | 0,059 s / 0,087 s | 0,068 s / 0,085 s |
  | `bench_curves` (10 mil pares de círculos) | comprimento | — | 1,01 µs cada |
  | | ponto mais próximo | — | 13,7 µs cada |
  | | interseção (13.890 pontos) | — | 80,7 µs cada |

  A primeira medição, antes da T15a, deu a malha em 1,295 s (+104%), e
  isso levou ao design §14. A primeira busca do snap ficou mais lenta, mas
  nenhuma NFR cobre esse tempo: ela só acontece quando o desenho muda.
- [x] **T17** [P] A cobertura de `geom` no CI: o passo "Coverage of geom", com
  o mínimo de 80% de linhas, como o do `mesher`.

  Arquivos: `.github/workflows/ci.yml`. Cobre: N04.

  Feito em 2026-12-04: o passo "Coverage of geom" veio logo depois do de
  `setup`, no job `coverage`, com o mesmo `gcovr`. A porcentagem só sai no
  CI, porque o gcovr não roda com o MSVC daqui. Fica para conferir no
  primeiro push.
- [x] **T18** A documentação:
  - em `architecture.md` (§3, `geom`), a biblioteca de curvas, o `BoxTree` no
    `geom` e o OpenCASCADE restrito a sólidos e STEP/IGES (ADR 0014);
  - na tabela de módulos, o oneTBB no `geom`.

  Arquivos: `specs/architecture.md`. Cobre: 16.

  Feito em 2026-12-04:
  - a stack: o OCCT agora aparece como núcleo B-rep, e as curvas são próprias;
  - a tabela de módulos: o oneTBB entrou no `geom`;
  - o §3a ganhou a camada de curvas (`Curve`, os algoritmos,
    `intersectLines` e `BoxTree`), e o OCCT ficou restrito ao B-rep, com o
    teste que confere os headers;
  - o §3b descreve a malha pelas curvas, com o tempo novo.

## Fase 4 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)

  Feito em 2026-12-04: o run 47452757013 (eec654b) passou inteiro, com
  Windows, macOS, Linux gcc, Linux clang (com o clang-tidy 19), cobertura e
  formato. O run anterior (b3e5426) só falhou no clang-tidy do Linux, que
  acusou três acessos a `std::optional` sem checagem em
  `curve_intersection.cpp`; agora com `value_or` e uma variável checada.
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`)

  Feito em 2026-12-04, nos 25 arquivos C++ que a feature mudou desde a base
  50bdcb5. O clang-format não acusou nada. O clang-tidy achou dois pontos,
  já corrigidos:
  - uma negação no `interiorParameter` (`line_mesher.cpp`), agora com um
    nome, sem mudar a regra;
  - um `push_back` no `bench_curves`.

  O `check_no_qt_includes` e o `check_no_occt_in_public_headers` passam no
  ctest.
- [x] **T92** Conferir todos os critérios de aceite de `requirements.md`

  Em 2026-12-04: os AC-1 a AC-7 foram conferidos contra os testes que os
  cobrem, e a suíte passou inteira (713 testes):
  - AC-1, `test_curve.cpp` e o comprimento e o ponto mais próximo das curvas
    de teste;
  - AC-2, as interseções de retas, polilinhas e curvas de teste e as
    autointerseções, nas quatro posições;
  - AC-3, a divisão e a aproximação;
  - AC-4, as polilinhas aberta e fechada como curvas;
  - AC-5, `test_box_tree.cpp`;
  - AC-6, a suíte e "the meshes of 009 are unchanged";
  - AC-7, os exemplos da versão 1 em `test_project_file.cpp`.

  No AC-8, os benchmarks (T16) e os headers (T15) já foram conferidos. Faltam
  a cobertura de `geom` ≥ 80% e o CI verde, que só saem depois do push.

  O primeiro CI (c74fa3d) passou no Windows e no Linux com gcc. Com o clang
  (Linux e macOS), "the meshes of 009 are unchanged" falhou só no desenho
  das 300 retas: as contagens batiam, mas o hash não. O teste da T01 punha no
  hash cada coordenada arredondada à tolerância, e não a soma, como pede o
  design §8. Uma coordenada perto da fronteira do arredondamento muda o hash
  de um compilador para outro.

  O teste agora segue o design: o hash fica só com os inteiros (IDs, tipos,
  conectividade, grupos e relatório), e a soma das coordenadas, em
  tolerâncias, é comparada dentro de uma tolerância. Os valores foram
  gravados de novo com o MSVC, onde as impressões antigas ainda eram as de
  antes da feature.

  Com isso, o clang ainda deu outro hash de inteiros nas 300 retas, com as
  mesmas contagens e a mesma soma. Um branch temporário com o código de
  antes da 015 (572741d) e o teste corrigido rodou no CI (run 47418523859).
  O clang (Linux e macOS) deu o mesmo hash `0x43C2…` que dá agora, então a
  diferença vem da 009, e a 015 não muda a malha em nenhum compilador. O
  teste grava os dois valores, conforme o compilador. A cobertura de `geom`
  passou no CI (b78e96c).

  Com o CI verde (T90), o AC-8 fecha, e todos os critérios de aceite estão
  marcados.
- [x] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada

  Feito em 2026-12-04: a 015 passou a `concluída` no roadmap (ela não tem
  roteiro manual). A documentação afetada (`architecture.md`) foi
  atualizada na T18.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-015-01 | T05 | `test_curve.cpp` |
| REQ-015-02 | T06 | `test_curve_algorithms.cpp` (comprimento) |
| REQ-015-03 | T08 | `test_curve_algorithms.cpp` (ponto mais próximo) |
| REQ-015-04 | T02, T09, T10, T15a | `test_segment_contact.cpp`, `test_curve_algorithms.cpp` (interseção) |
| REQ-015-05 | T04, T11 | `test_curve_algorithms.cpp` (frações, divisão) |
| REQ-015-06 | T07 | `test_curve_algorithms.cpp` (aproximação) |
| REQ-015-07 | T05 | `test_curve.cpp` (pedaço) |
| REQ-015-08 | T05, T12 | `test_curve.cpp`, `test_drawing.cpp` |
| REQ-015-09 | T05 | `test_curve.cpp` (`locate`, vértices) |
| REQ-015-10 | T12 | `test_project_file.cpp` (exemplos da versão 1) |
| REQ-015-11 | T03 | `test_box_tree.cpp` |
| REQ-015-12 | T13 | `test_point_resolver.cpp` |
| REQ-015-13 | T01, T14 | `test_line_mesher.cpp` (impressões digitais) |
| REQ-015-14 | T12 | `test_drawing.cpp`, testes de `render` e `app` |
| REQ-015-15 | T02, T08, T09, T10, T13, T14 | `test_curve_algorithms.cpp`, `test_point_resolver.cpp`, `test_segment_contact.cpp` |
| REQ-015-16 | T15, T18 | `check_no_occt_in_public_headers`, `check_no_qt_includes` |
| NFR-015-01 | T01, T16 | `bench_drafting` |
| NFR-015-02 | T01, T15a, T16 | `bench_line_mesh` |
| NFR-015-03 | T05 a T11 | `test_curves.hpp`, `test_curve_algorithms.cpp` |
| NFR-015-04 | T17 | CI, passo "Coverage of geom" |
