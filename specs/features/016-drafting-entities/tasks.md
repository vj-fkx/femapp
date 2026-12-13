# Tarefas — 016 drafting-entities

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-016-01`; `N01`
  significa `NFR-016-01`.
- Em toda tarefa, as suítes da 001 a 015 continuam passando sem mudar o que
  verificam. Isso vale também para as impressões digitais da malha da 009 e
  da 015 (`test_line_mesher.cpp`), salvo onde a tarefa disser o contrário.
- Antes de cada push: o g++ 13 com `-Wall -Wextra -Wpedantic -Werror -O2` e o
  clang-tidy nos arquivos alterados. O clang-tidy 19 do Linux é mais estrito
  com `optional`: use `value_or` ou um local checado.

## Fase 1 — Preparação

- [x] **T01** O desenho misto e as referências de antes:
  - `bench_drafting` e `bench_line_mesh` ganham a opção `--mixed`: 75 mil
    retas e 25 mil círculos e arcos, gerados com semente fixa. Os círculos e
    arcos só ficam disponíveis depois da T07; até lá, a opção falha com uma
    mensagem.
  - Os números de hoje (só retas) em Release, o melhor de três, registrados
    aqui.

  Arquivos: `tests/perf/bench_drafting.cpp`, `tests/perf/bench_line_mesh.cpp`.
  Cobre: N01, N02.

  Feito em 2026-12-05, na base 7cebe4c:
  - Os dois desenhos ficam em `tests/perf/mixed_drawing.hpp`. As retas
    aleatórias são as de antes do `bench_drafting`, com a mesma semente e a
    mesma ordem. O `bench_line_mesh` ganhou `--random`, que é o mesmo
    desenho de retas, para comparar com o `--mixed` na mesma escala. Hoje o
    `--mixed` termina com "the mixed drawing needs circles and arcs
    (feature 016, task T07)".
  - Release, MSVC, Windows 11, o melhor de três:

    | Benchmark | Medida | Antes |
    |-----------|--------|-------|
    | `bench_drafting` (100 mil retas) | snap por movimento do mouse | 3,15 ms |
    | | primeira busca (monta o cache) | 59,1 ms |
    | `bench_line_mesh` (o prédio, 101.817 trechos) | `meshLines` | 0,719 s |
    | `bench_line_mesh --random` (100 mil retas) | `meshLines` | 0,636 s |

    O snap e o prédio deram um pouco mais que na T16 da 015 (2,94 ms e
    0,682 s) com o mesmo código, pela variação da máquina. A comparação da
    T38 é contra estes números.
- [x] **T02** A refatoração do `CommandSession` (design §5.5):
  - a interface `DraftCommand` e o `Context` em `geom/detail`;
  - POINT, LINE, PLINE, MOVE, COPY e ERASE viram uma classe cada, com o
    mesmo comportamento;
  - `takeUndoRequest` vira `takeApplicationRequest`, e o `app` acompanha;
  - `inputKind()` por pedido.

  Os testes de comandos da 005 passam sem alteração.

  Arquivos: `src/geom/include/fem/geom/commands.hpp`, `src/geom/commands.cpp`,
  `src/geom/edit_commands.cpp`, `src/geom/detail/draft_command.hpp`,
  `src/app/drafting_controller.cpp`. Cobre: 37.

  Feito em 2026-12-05:
  - `detail/draft_command.hpp` tem a `DraftCommand` e o `Context`. Em vez
    do `feed(ParsedInput)` do design, a interface tem `optionFor`,
    `option`, `feedPoint`, `feedSelection`, `enter` e `finish`: a T02 só
    precisa disso. Os pedidos de número entram com os comandos que os usam
    (T17).
  - Os seis comandos estão em `edit_commands.cpp`: POINT, LINE e PLINE
    sobre uma base comum (os pontos, Undo e Close), e MOVE, COPY e ERASE
    numa classe só. O `CommandSession` ficou com a parte comum.
  - O `InputKind` ficou em `command_input.hpp`, ao lado da sintaxe que as
    caixas vão gerar. O `app` trata o Redo explicitamente, porque LAYER
    também vai chegar por `takeApplicationRequest`.
  - O único teste alterado foi `test_commands.cpp`, só com o nome
    `takeUndoRequest` → `takeApplicationRequest`. Os 713 testes passam, e o
    clang-tidy e o clang-format não acusam nada nos arquivos alterados.

## Fase 2 — Dados: entidades, camadas e arquivo

- [x] **T03** `planeFrame` (o *arbitrary axis* do DXF). Testes: as normais
  ±Z, ±X e ±Y, as inclinadas e as perto do limiar de 1/64, com uma base
  ortonormal e destra; com +Z, x é +X.

  Arquivos: `src/geom/include/fem/geom/plane_frame.hpp`,
  `src/geom/plane_frame.cpp`, `tests/unit/geom/test_plane_frame.cpp`.
  Cobre: 01, 02.

  Feito em 2026-12-05: quatro testes (7068 verificações), com os valores
  da referência do DXF para ±X, ±Y e −Z, os dois lados do limiar de 1/64 e
  mil normais aleatórias de qualquer comprimento. O clang-tidy e o
  clang-format não acusam nada.
- [x] **T04** As formas novas e os campos da entidade (design §4):
  - `CircleEntity`, `ArcEntity`, `EllipseEntity` e `SplineEntity`;
  - `bulges` e `normal` na `PolylineEntity`;
  - `layer` e `color` na `Entity`;
  - o `translated` para todas as formas, mantendo a camada e a cor.

  Os `std::visit` fora do `geom` passam a compilar com os tipos novos.
  Até a T07, `curveOf` devolve `nullptr` para eles e quem lê o desenho os
  ignora. Testes: o `translated` de cada forma e a cópia da camada e da cor.

  Arquivos: `src/geom/include/fem/geom/drawing.hpp`, `src/geom/drawing.cpp`,
  os `std::visit` de `io`, `render` e `app`, e
  `tests/unit/geom/test_drawing.cpp`. Cobre: 01 a 04, 23, 29.

  Feito em 2026-12-05:
  - As formas e os campos da `Entity` têm valor padrão. Assim, os
    inicializadores designados de hoje continuam completos para o g++
    (`-Wmissing-field-initializers`), e nenhum outro arquivo precisou mudar.
    Os `{}` dos vetores novos levam um `NOLINT` do
    `readability-redundant-member-init`, com o motivo no código.
  - O `verticesOf` das curvas novas devolve vazio até a T13 (antes, o caso
    sem curva supunha uma polilinha). O `writeShape` do `io` lança
    `logic_error` para elas até a T06; nenhum comando as cria antes.
  - Os 719 testes passam. O clang-tidy, o clang-format e o g++ 13 com
    `-Werror` não acusam nada nos arquivos que montam entidades.
- [x] **T05** As camadas no `Drawing` (design §4, §5.10):
  - a tabela com a camada "0", a camada atual, `nextLayerId`, `findLayer`
    por id e por nome (sem diferenciar maiúsculas), `colorOf`, `visible` e
    `editable`;
  - os campos de camada do `DrawingEdit`, com `apply`, `revert`, `append` e
    `empty`;
  - o `restore` com as camadas;
  - as funções `addLayer`, `renameLayer`, `deleteLayer`, `changeLayer`,
    `setCurrentLayer`, `assignLayer` e `assignColor`, com as recusas do
    design §7.

  Testes em `test_layers.cpp`: cada função, cada recusa, e `apply` e
  `revert` de volta à mesma revisão e aos mesmos ids.

  Arquivos: `src/geom/include/fem/geom/drawing.hpp`, `src/geom/drawing.cpp`,
  `src/geom/layers.cpp`, `tests/unit/geom/test_layers.cpp`.
  Cobre: 22 a 24, 27.

  Feito em 2026-12-05:
  - As camadas ficam na ordem dos ids (a ordem de criação), e uma camada
    apagada e desfeita volta ao seu lugar. `Layer{}` é a camada "0".
  - Os nomes perdem os brancos das pontas, e um nome só de brancos é
    `EmptyName`. A comparação ignora maiúsculas só no ASCII.
  - Lacuna do design, decidida pelo mantenedor em 2026-12-05: tornar atual
    uma camada invisível ou bloqueada a mostra e desbloqueia no mesmo passo
    do desfazer, já que a atual nunca fica escondida nem bloqueada
    (REQ-016-24).
  - O `restore` antigo, sem camadas, continua para quem o usa hoje e dá só a
    camada "0"; o `io` passa ao novo na T06.
  - O `geom` passa a usar o `tl-expected`, que já está no projeto, como pede
    a assinatura do design §4. A tabela de módulos do `architecture.md` foi
    atualizada.
  - Os 10 testes de `test_layers.cpp` passam. O clang-tidy, o clang-format e
    o g++ 13 com `-Werror` não acusam nada.
- [x] **T06** O arquivo de projeto na versão 2 (design §5.9):
  - as formas novas, os `bulges` e o `normal` só com arcos;
  - as camadas, a camada atual, e a `layer` e a `color` das entidades;
  - as recusas (camada inexistente, ids e nomes repetidos, NURBS
    inconsistente);
  - `kProjectFormatVersion` e `kBinaryFormatVersion` em 2, e
    `fromVersion1` na migração;
  - os exemplos `*_v2` em `tests/data/project`, com todas as formas e três
    camadas.

  Testes: os v2 regravados dão os mesmos bytes nos dois formatos; os v1
  abrem migrados, com a camada "0" e o mesmo conteúdo; as recusas. O teste
  do REQ-015-10 passa aos v2 (design §12).

  Arquivos: `src/io/project_model.cpp`, `src/io/project_migration.cpp`,
  `src/io/include/fem/io/project.hpp`, `src/io/binary_format.hpp`,
  `tests/unit/io/test_project_*.cpp`, `tests/data/project/`.
  Cobre: 35, 36.

  Feito em 2026-12-05:
  - A entidade é `{id, layer, color?, <forma>: {...}}`; o `readTagged`
    passou a aceitar as chaves extras que cada leitor pede. As camadas são
    `{id, name, color: [r, g, b], visible, locked}`, e o desenho ganha
    `currentLayer`.
  - Além das recusas da §5.9, a leitura recusa: a falta da camada 0 (ou um
    nome "0" fora dela), um nome vazio, uma camada atual escondida ou
    bloqueada (o `geom` supõe a atual visível e desbloqueada), um raio, uma
    razão, um eixo ou uma normal inválidos, e `bulges` em número diferente
    dos pedaços. A NURBS confere o grau (1 a 5), os pontos, o número e a
    ordem dos nós e os pesos (nenhum ou um por ponto, positivos).
  - `frame_v2.femapp` e `.femapp.json` são o pórtico com um círculo, um
    arco, um arco de elipse, duas splines (uma racional), uma polilinha com
    arcos e uma entidade com cor própria, nas camadas "Curves" (atual),
    "Splines" (bloqueada) e "Hidden" (invisível). O gerador oculto dos
    `bad_*` ficou à parte (`[generate-project-defects]`), e eles seguem na
    versão 1, abrindo migrados e falhando no mesmo ponto.
  - Os testes da 014 que supunham a versão 1 passam a usar a constante, e o
    exemplo de "circle" como forma desconhecida virou "torus".

## Fase 3 — As curvas

- [x] **T07** `ArcCurve` e o `curveOf` do círculo e do arco:
  - ponto, derivadas, domínio, fechada, caixa (com os extremos do círculo),
    `breaks` e `piece`;
  - o `CurveKind::Arc`.

  Testes contra as fórmulas, com normais +Z e inclinadas, e transladados
  para 1e6 e escalados.

  Arquivos: `src/geom/include/fem/geom/curve.hpp`, `src/geom/arc_curve.cpp`,
  `src/geom/curve.cpp`, `tests/unit/geom/test_arc_curve.cpp`.
  Cobre: 01, 05, N03.

  Feito em 2026-12-05:
  - O arco da entidade vai de `startAngle` com a varredura `arcSweep`, em
    (0, 2π]; ângulos iguais dão o círculo inteiro (o arquivo pode trazê-los;
    os comandos os recusam). O fim de um círculo é exatamente o seu início.
  - A caixa é a mais justa: as pontas e os extremos do círculo em x, y e z
    que caem no arco, calculados relativos ao centro.
  - Com o `CurveKind::Arc`, os testes de "reta" que diziam `!= Other` passam
    a nomear `Line` e `Polyline` (`curve_intersection.cpp`,
    `point_resolver.cpp`), e os `switch` mandam o arco ao caminho geral até
    a T08. A malha das linhas deixa de fora as curvas que não são retas nem
    polilinhas até a T28 (antes, a conversão para polilinha seria errada).
  - Os círculos e arcos passam a ter `segmentsOf` e `verticesOf` pela curva
    (a ponta do ângulo 0 no círculo); a T13 revisa os dois.
  - O desenho misto dos benchmarks (T01) foi completado: as mesmas retas
    nos três quartos, depois círculos e arcos alternados com a semente 42.
- [x] **T08** Os caminhos exatos dos arcos sobre uma curva só (design §5.3):
  - o comprimento e o parâmetro por comprimento;
  - o ponto mais próximo, com o caso do eixo (vence o início);
  - a divisão e a aproximação pelo passo angular.

  Testes contra as fórmulas e contra o caminho geral da 015.

  Arquivos: `src/geom/curve_length.cpp`, `src/geom/curve_closest.cpp`,
  `src/geom/curve_division.cpp`, `tests/unit/geom/test_arc_curve.cpp`.
  Cobre: 05, N03.

  Feito em 2026-12-05:
  - O comprimento é r·Δt e o parâmetro por comprimento é a + s/r. A divisão
    por frações do comprimento é a mesma por frações do ângulo.
  - O ponto mais próximo compara o ângulo da projeção (quando cai no arco)
    com as duas pontas, e o menor t vence dentro da tolerância; no eixo,
    vence o início. As distâncias são relativas ao centro.
  - A aproximação usa o passo 4·asin(√(sag/2r)), igual a 2·acos(1 − sag/r)
    mas sem a perda de precisão das flechas pequenas, limitado a π/4 e a
    2^20 passos (o limite do caminho geral).
  - Os testes comparam com as fórmulas e com o caminho geral da 015 (o arco
    embrulhado num `Moved`, que é `CurveKind::Other`). Longe da origem, a
    tolerância do ângulo leva em conta o arredondamento das coordenadas.
- [x] **T09** As interseções exatas dos arcos (design §5.3):
  - reta × arco, no plano e fora dele, com a tangência;
  - arco × arco, coplanares, concêntricos sobrepostos (com a volta em 2π) e
    em planos diferentes;
  - os `…AtEnd` com a folga.

  Testes com os casos de cada um, e o exato contra o geral em 2000 pares
  aleatórios por caso, também transladados e escalados.

  Arquivos: `src/geom/curve_intersection.cpp`,
  `tests/unit/geom/test_curve_algorithms.cpp`. Cobre: 05, N03.

  Feito em 2026-12-05:
  - Reta × arco: as raízes da quadrática no plano (o pé da perpendicular
    quando a reta está a menos da tolerância da tangência) e, fora do plano,
    o ponto onde o trecho fura o plano. Uma reta quase no plano pode chegar
    ao círculo nos dois, então os dois são tentados. Tudo relativo ao centro.
  - Arco × arco: coplanares (círculo × círculo, tangentes, concêntricos) e em
    planos que se cruzam (o círculo de a encontra o plano de b em
    ψ ± acos(c)). O mesmo círculo dá trechos compartilhados pelos ângulos;
    um trecho que passa pela emenda de um b fechado vira duas sobreposições.
  - Cada ponto candidato é polido por Gauss-Newton (até 8 passos) e para no
    primeiro par dentro da tolerância; perto da tangência o polimento não
    converge e andaria ao longo dela.
  - Perto da tangência, dois pontos podem ficar a mais que a tolerância um do
    outro com as curvas dentro dela no caminho todo: um toque, um ponto só
    (o de menor parâmetro em a), quando as curvas estão dentro da tolerância
    em sete pontos espalhados entre os dois. Um ponto só, o do meio, não
    basta: num quadrado em volta de um círculo, os meios de dois toques
    opostos coincidem por acaso. É a regra da tangência do design §5.3 estendida para
    fora do plano; o caminho geral já dava um ponto ali.
  - A segunda ponta de uma sobreposição de b fechado passou a ser julgada
    pelo comprimento entre os parâmetros, e não pela distância dos pontos.
  - Os testes comparam o exato com o geral (o arco embrulhado num `Moved`) em
    2000 pares aleatórios por caso, nas quatro colocações: mesma contagem,
    pontos a menos de 1e3·tolerância, mesmas marcas de ponta.
- [x] **T10** A polilinha com arcos:
  - os pedaços em arco no `PolylineCurve` (`straight`, `arcAt`);
  - a caixa;
  - os algoritmos por pedaço, com o caminho da reta ou do arco em cada
    um;
  - o `curveOf` com os `bulges`.

  Testes: comprimento, divisão, ponto mais próximo e interseção com arcos,
  e a polilinha sem `bulges` igual, bit a bit, à de hoje.

  Arquivos: `src/geom/include/fem/geom/curve.hpp`, `src/geom/curve.cpp`, os
  algoritmos, `tests/unit/geom/test_polyline_bulge.cpp`. Cobre: 04, 05.

  Feito em 2026-12-05:
  - O arco de cada pedaço é feito uma vez, no construtor, a partir do
    bulge: varredura 4·atan|b|, raio |corda|/(2·sen(varredura/2)), centro a
    r·cos(varredura/2) à esquerda da corda, em torno de n (ou de −n se b < 0,
    e o arco vai no sentido anti-horário em torno dessa normal). A corda é
    projetada no plano da normal. Um pedaço sem extensão fica reto.
  - Nas pontas de um pedaço em arco, `point` devolve os vértices exatos. As
    derivadas são as do arco vezes a varredura por unidade de t.
  - Bulges todos zero valem como nenhum: a polilinha é a da 015, pelo mesmo
    código. Uma polilinha fechada de dois vértices (que não fecha) ignora o
    segundo bulge, como o arquivo o grava.
  - `arcAt` devolve uma referência ao arco guardado (o design dizia por
    valor). Entraram também `hasArcs`, `bulges` e `normal`, para os
    algoritmos e o `piece`. Um pedaço de um pedaço em arco é o arco da mesma
    parte da varredura.
  - Comprimento r·varredura por pedaço; o parâmetro por comprimento continua
    linear em cada pedaço, então a divisão não mudou. Ponto mais próximo pelo
    caminho do arco em cada pedaço em arco. A aproximação usa os passos
    angulares do arco nesses pedaços, com os vértices exatos.
  - As interseções viraram uma lista de elementos (pedaço reto ou em arco,
    com o ângulo levado ao parâmetro da curva) para retas, polilinhas e
    arcos. Cada par usa o seu caminho exato da T09. A polilinha sem arcos
    passa pelo mesmo laço de antes; a junção dos toques perto da tangência só
    entra quando há arco. As auto-interseções da polilinha com arcos seguem
    a mesma regra dos vizinhos.
  - O `approximationOf` (os segmentos da tela) e o snap tratam a polilinha
    com arcos como curva. A malha das linhas a deixa de fora até a T28, como
    já faz com os círculos.
  - Os testes usam quatro colocações (z = 0 e inclinada, em 1e6, escalas
    1e3 e 1e-3). Longe da origem os vértices são arredondados, então os
    comprimentos e os parâmetros esperados têm a folga desse arredondamento.
    As interseções são comparadas com o caminho geral em 600 pares
    aleatórios por colocação.
- [x] **T11** [P] `EllipseCurve` e o `curveOf` da elipse e do arco de
  elipse. Testes:
  - o comprimento contra a série de Gauss-Kummer;
  - o ponto mais próximo contra uma busca densa;
  - a caixa exata;
  - a conversão do ângulo do comando em anomalia excêntrica.

  Arquivos: `src/geom/ellipse_curve.cpp`,
  `tests/unit/geom/test_ellipse_curve.cpp`. Cobre: 02, 05, N03.

  Feito em 2026-12-05:
  - `EllipseCurve(center, majorAxis, ratio, normal, start, sweep)`, como o
    `ArcCurve`: o `curveOf` converte o parâmetro final em varredura com o
    `arcSweep` (parâmetros iguais dão a elipse inteira, como no DXF). x vai
    ao longo do eixo maior, y = normal × x; não é o `planeFrame`, porque o
    DXF dá o eixo maior. O fim da elipse inteira é exatamente o seu início.
  - O arquivo não confere se o eixo maior é perpendicular à normal; a curva
    usa a parte do eixo que cruza a normal e recusa um eixo ao longo dela.
  - A caixa é a mais justa: cada coordenada é A·cos(t − φ), com A o
    comprimento de (a·x_i, b·y_i); os extremos entram quando caem no arco.
  - Entrou o `CurveKind::Ellipse` do design; os `switch` o mandam ao
    caminho geral da 015 (design §5.3), e as interseções exatas passaram a
    nomear reta, polilinha e arco.
  - `eccentricAnomaly(angle, ratio)` = atan2(sen θ, ratio·cos θ), levado à
    mesma volta do ângulo (a menos de π dele), para o arco de elipse da T15
    e o comando ELLIPSE da T18.
  - Os testes usam quatro colocações (z = 0 e inclinada, em 1e6, escalas
    1e3 e 1e-3): o comprimento contra Gauss-Kummer a 1e-10 relativo, para
    razões de 1 a 0,05; o ponto mais próximo contra uma busca densa refinada
    por seção áurea; a caixa contra 100 mil pontos.
- [x] **T12** [P] `NurbsCurve` e o `curveOf` da spline (design §5.2):
  - de Boor homogêneo e as derivadas racionais;
  - a periódica fechada;
  - os `breaks` nos nós múltiplos.

  Testes:
  - contra a soma das bases de Cox-de Boor;
  - as derivadas contra diferenças finitas;
  - o círculo racional contra o círculo;
  - C² na emenda da fechada.

  Arquivos: `src/geom/nurbs_curve.cpp`, `tests/unit/geom/test_nurbs_curve.cpp`.
  Cobre: 03, 05, N03.

  Feito em 2026-12-05:
  - `NurbsCurve(degree, points, knots, weights, closed)`: grau de 1 a 5,
    pontos + grau + 1 nós em ordem, pesos vazios ou positivos, um por ponto;
    o resto é recusado com `std::invalid_argument`. O domínio é [u_p,
    u_{m−p}], o que serve às duas: a aberta presa e a periódica fechada.
  - O ponto vem de de Boor nas coordenadas homogêneas (w·(P − P0), w), em
    relação ao primeiro ponto de controle. As derivadas vêm das derivadas
    das bases (Piegl e Tiller A2.3) e da regra do quociente (A4.2), até a
    segunda; acima do grau, as das bases são zero.
  - Na fechada, o fim é exatamente o início. Um pedaço é a mesma curva com
    outro domínio, aberta; assim o teste da emenda compara o fim do pedaço
    inteiro com o início.
  - Os `breaks` são as pontas e os nós internos de multiplicidade ≥ grau (no
    grau 1, todos). A caixa é a dos pontos de controle dos vãos do domínio.
  - Entrou o `CurveKind::Spline`, que vai ao caminho geral como a elipse. O
    `curveOf` cobre agora todas as formas (só o ponto dá `nullptr`).
  - Uma spline aberta cujas pontas se encontram não é fechada: o
    `verticesOf` dá um vértice em cada break (a T13 revisa).
  - Os testes usam quatro colocações e curvas aleatórias de grau 1 a 5 com
    nós internos repetidos: a soma das bases de Cox-de Boor a 1e-12 do
    tamanho, as derivadas contra diferenças centrais, o círculo racional
    (pesos √2/2) a 1e-12 do raio e de comprimento 2πr, e a periódica cúbica
    com ponto, tangente e curvatura iguais na emenda.
- [x] **T13** O desenho pelas curvas novas:
  - `segmentsOf(entity, sag)`;
  - `centersOf`;
  - o `verticesOf` das curvas novas (as extremidades);
  - o `bounds` do desenho com elas.

  Testes: a flecha respeitada por forma, os centros e as extremidades de
  cada forma.

  Arquivos: `src/geom/include/fem/geom/drawing.hpp`, `src/geom/drawing.cpp`,
  `src/geom/include/fem/geom/curve.hpp`, `tests/unit/geom/test_drawing.cpp`.
  Cobre: 05, 28, 30.

  Feito em 2026-12-05:
  - `segmentsOf(entity, sag)` aproxima as curvas pelo `tessellate` com a
    flecha pedida; retas e polilinhas retas ficam com os vértices, qualquer
    que seja a flecha. Uma flecha que não é finita e positiva é recusada com
    `std::invalid_argument`. O `segmentsOf(entity)` continua com a flecha
    relativa da 015 (1e-3 da diagonal da caixa).
  - `centersOf` (em `curve.hpp`, como no design): o centro do círculo, do
    arco e da elipse, e o de cada pedaço em arco da polilinha, em ordem;
    nada para as outras formas.
  - `verticesOf` das curvas passa a ser as extremidades: as duas pontas de
    uma curva aberta, só o início de uma fechada (o ângulo 0 do círculo, a
    ponta do eixo maior da elipse inteira). A spline aberta deixa de ganhar
    um vértice em cada break. As retas e polilinhas não mudam.
  - O `bounds` do desenho usa a caixa de cada curva: a do arco e da elipse
    são as mais justas, a da spline é a dos pontos de controle. Pontos,
    retas e polilinhas retas seguem pelos vértices, sem montar curva
    (NFR-015-02). Com isso, a tolerância do desenho também vê as curvas
    inteiras.
  - Os testes usam uma entidade de cada forma curva (inclinadas e fora da
    origem): o meio de cada corda a menos da flecha da curva, para flechas
    de 1e-1 a 1e-5, os centros, as extremidades e a caixa de um desenho com
    círculo, polilinha com arco e arco de elipse.

## Fase 4 — Construções e comandos

- [x] **T14** As construções de círculo e de arco (design §5.4):
  - círculo: centro e raio, 2P e 3P;
  - arco: três pontos; início, centro e fim, ângulo ou corda; e pelos dois
    pontos com raio (±), ângulo ou direção;
  - as recusas.

  Testes em `test_construction.cpp`, com o sentido e a normal de cada
  caso.

  Arquivos: `src/geom/include/fem/geom/construction.hpp`,
  `src/geom/construction.cpp`, `tests/unit/geom/test_construction.cpp`.
  Cobre: 06, 07, 08.

  Feito em 2026-12-05:
  - `construction.hpp` traz o `ConstructionError` inteiro e o
    `Constructed<T>` do design; as funções da elipse, spline, retângulo,
    polígono e bulge ficam para a T15 e a T16.
  - O plano (design §5.1): fora os de três pontos, o círculo e o arco têm a
    normal +Z no plano z do primeiro ponto, e os outros pontos são
    projetados nele. Nos de três pontos, a normal de (b − a) × (c − a) fica
    com n · Z > 0; num plano vertical, n · X > 0, e no plano XZ, n · Y > 0
    (limiar 1e-12 na normal unitária).
  - O arco é guardado anti-horário, com os ângulos em (−π, π]; o feito no
    sentido horário (três pontos, ângulo negativo, direção à direita) fica
    com as pontas trocadas. Um arco cujas pontas se encontram (corda ≤ tol)
    é recusado com `BadAngle`, assim como o ângulo 0, o de 360° ou NaN.
  - O sinal da corda em `arcStartCenterChord` segue o do raio em
    `arcStartEndRadius`: positivo dá o arco menor, negativo o maior, como no
    AutoCAD.
  - A recusa do raio menor que meia corda e da corda maior que o diâmetro,
    que o design não ligava a um código, usa `BadRatio` (a razão corda /
    diâmetro fora de (0, 1]). A mensagem do comando (T17) pode dizer o
    caso. A tangente ao longo da corda é `Collinear`; o raio, a corda ou a
    direção nulos são `ZeroLength`; pontos coincidentes, `Coincident`.
  - Os testes cobrem cada construção contra a geometria esperada, com o
    sentido e a normal, e cada recusa, inclusive na tolerância. Também há
    pontos aleatórios (na origem e em 1e6, escalas 1e-3 a 1e3): o círculo e
    o arco por três pontos passam pelos pontos, e os arcos por dois pontos
    terminam neles. O mesmo arco sai pelo ângulo, pelo raio e pela direção.
    O erro do ângulo nesses testes é o dos pontos sobre o raio.
- [x] **T15** As construções de elipse, retângulo, polígono e bulge:
  - a elipse pelas pontas do eixo e pelo centro, com a troca dos eixos, e o
    arco de elipse;
  - o retângulo;
  - o polígono pelo centro (inscrito e circunscrito) e por lado;
  - `tangentBulge` e `threePointBulge`, com o `OutOfPlane`.

  Testes e recusas em `test_construction.cpp`.

  Arquivos: `src/geom/construction.cpp`, `tests/unit/geom/test_construction.cpp`.
  Cobre: 06, 09, 11, 12, 13.

  Feito em 2026-12-06:
  - A elipse (normal +Z, no plano do primeiro ponto): o eixo dado e a
    metade do outro; o maior vira `majorAxis` e o `ratio` fica em (0, 1].
    Quando a metade dada é a maior, o eixo maior é a perpendicular ao eixo
    dado (+Z × eixo). Os mesmos eixos dão o círculo, com razão 1.
  - `ellipseArc` mede os ângulos a partir do eixo maior da elipse pronta
    (o parâmetro do DXF) e os guarda como anomalias excêntricas
    (`eccentricAnomaly`), anti-horários do início ao fim. Ângulos iguais (ou
    a uma volta) são recusados com `BadAngle`, e uma razão fora de (0, 1],
    com `BadRatio`.
  - O retângulo começa no primeiro canto e é anti-horário, os lados em X e
    Y; um lado ≤ tol é `ZeroLength`.
  - O polígono (3 a 1024 lados, senão `BadSides`) é anti-horário. Inscrito:
    o primeiro vértice é o ponto do raio. Circunscrito: o ponto do raio é o
    meio do primeiro lado, e o raio dos vértices é r / cos(π/n). Por lado:
    o centro fica à esquerda de a → b, a e b são os dois primeiros
    vértices, exatos. Os outros vértices giram o primeiro em torno do
    centro.
  - `tangentBulge` = tan(θ/2), θ o ângulo da tangente à corda, calculado
    como (t̂ × d) · n / (|d| + t̂ · d). A corda para trás na direção da
    tangente é `Collinear`; uma tangente ao longo da normal, `ZeroLength`.
  - `threePointBulge` = cot(α/2), α o ângulo inscrito no ponto do meio,
    calculado como (|u||v| + u · v) / |u × v|. É positivo quando o ponto
    fica à direita da corda (o arco anti-horário).
  - As duas funções de bulge projetam no plano da normal (pelo `from`). Um
    ponto fora do plano por mais de tol é `OutOfPlane`.
  - Os testes verificam cada caso contra a geometria esperada e cada
    recusa. Para os bulges, há planos inclinados aleatórios em 1e5, contra
    o `PolylineCurve`: a tangente no início e o ponto do meio sobre o arco.
    Um valor de teste de lado igual a tol arredondava para cima de tol e foi
    trocado por tol/2.
- [x] **T16** As construções das splines:
  - por pontos de passagem, aberta (Piegl e Tiller 9.2.1, o grau min(3,
    n − 1)) e fechada (periódica);
  - por pontos de controle, de grau 1 a 5, aberta e fechada;
  - as recusas.

  Testes: a curva passa pelos pontos a 1e-10 relativo; os nós e o grau.

  Arquivos: `src/geom/construction.cpp`, `tests/unit/geom/test_construction.cpp`.
  Cobre: 03, 06, 10.

  Feito em 2026-12-06:
  - Os pontos vão para o plano z do primeiro (design §5.1). Os de passagem
    ficam em `fitPoints`; os pesos ficam vazios.
  - Aberta por pontos de passagem: grau min(3, n − 1) (dois pontos: a reta
    de grau 1). Os parâmetros vêm das cordas em [0, 1] e os nós internos
    são as médias de p parâmetros (A9.1). O sistema em faixa é resolvido
    pelo `Eigen::SparseLU`, relativo ao primeiro ponto. As pontas dos
    pontos de controle são os pontos dados, exatos.
  - Fechada por pontos de passagem: a cúbica periódica, com ao menos 3
    pontos. O design fala em "nós uniformes estendidos"; os nós ficaram nos
    próprios parâmetros das cordas (u_{3+k} = t_k), estendidos uma volta
    para cada lado. Assim a curva passa pelos pontos nos nós, e o sistema
    cíclico (três termos por linha) sempre tem solução. Com nós uniformes e
    parâmetros das cordas, a condição de Schoenberg-Whitney pode falhar.
    Os n pontos de controle mais os três primeiros de novo, com o domínio
    [0, 1].
  - Pontos consecutivos a menos de tol (na fechada, também o último e o
    primeiro) são `Coincident`. Menos de 2 pontos (aberta) ou de 3
    (fechada) são `TooFewPoints`.
  - Por pontos de controle: nós inteiros. Na aberta, presos (p + 1 zeros,
    1, 2, …, n − p repetido p + 1 vezes). Na fechada, 0, 1, 2, … com os p
    primeiros pontos repetidos no fim. Menos de grau + 1 pontos (na
    fechada, distintos a mais de tol) são `TooFewPoints`. Todos a menos de
    tol do primeiro são `Coincident`. Um grau fora de 1 a 5 é condição
    prévia (`std::invalid_argument`), porque o `ConstructionError` não tem
    código para ele e a opção Degree do comando (T19) já o limita.
  - Os testes, com n de 2 a 50 pontos, na origem e em 1e6, nas escalas
    1e-3 a 1e3: a curva passa pelos pontos nos parâmetros das cordas a 1e-10
    relativo; o grau e os nós; a emenda C1 e C2 da fechada; os nós das
    splines por pontos de controle de grau 1 a 5; e cada recusa.
- [x] **T17** Os comandos CIRCLE e ARC sobre a `DraftCommand`:
  - cada forma e opção da tabela do design §5.5;
  - os números e os pontos nos pedidos de número;
  - a pré-visualização;
  - as mensagens das recusas;
  - um passo de desfazer.

  Testes em `test_draw_commands.cpp`.

  Arquivos: `src/geom/draw_commands.cpp`, `src/geom/include/fem/geom/commands.hpp`,
  `tests/unit/geom/test_draw_commands.cpp`. Cobre: 06, 07, 08, 14.

  Feito em 2026-12-06:
  - `draw_commands.cpp` tem uma base `DrawCommand`: cada passo pede um
    ponto, um número ou um ângulo. Um ponto num passo de número dá a
    distância ao ponto de referência no plano XY; num passo de ângulo, o
    ângulo polar a partir dele, em graus. O passo que completa a entidade a
    cria, ou escreve a mensagem da recusa e fica no mesmo passo. A
    pré-visualização é essa mesma construção com o cursor como entrada; sem
    entidade quando a construção é recusada.
  - A `DraftCommand` ganhou `feedNumber`. O `CommandSession` manda um
    número digitado para ela quando o `inputKind()` é Number ou Angle; nos
    pedidos de ponto, o número continua sendo a distância direta.
  - CIRCLE: centro → raio [Diameter]; 3P; 2P. ARC: três pontos;
    início, Center, fim [Angle/Length]; Center, início, fim; início, End,
    centro [Angle/Direction/Radius]. As opções aceitam a letra e a palavra
    (C, CE, CENTER…).
  - O ângulo incluído depois do centro, dado por um ponto, vai do raio do
    início ao raio do ponto, anti-horário em [0, 360), para o arco terminar
    no raio do cursor. Os outros ângulos por ponto são o polar a partir do
    ponto de referência. A direção digitada vira uma tangente do tamanho
    da corda, para a tolerância não a recusar.
  - Fora dos arquivos listados, porque os enums novos exigem:
    `CommandName` ganhou Circle e Arc (os nomes e atalhos digitados seguem
    na T22). O `parseInput` aceita dígitos seguidos de letras como palavra
    (3P, 2P); "l1" continua inválido. O `drafting_controller` ganhou os
    textos `tr()` dos pedidos, opções (agora um `optionText` por opção) e
    mensagens novos, porque o `switch` sem `default` quebraria o `-Wswitch`
    da CI. O resto da T33 (o teste dos textos, F10, os modos) continua lá.
  - `MessageId` ganhou CirclesCreated, ArcCreated e uma mensagem por
    `ConstructionError`, com `messageFor` em `detail`.
  - Os testes cobrem cada forma e opção, números e pontos nos pedidos de
    número, as recusas (no mesmo passo, sem entidade), Esc, a
    pré-visualização (e a falta dela numa construção recusada), a distância
    direta num pedido de ponto e um passo de desfazer por comando. Os
    testes de comandos e de entrada da 005 passam sem mudança.
- [x] **T18** Os comandos ELLIPSE, RECTANG e POLYGON, com as mesmas
  verificações da T17.

  Arquivos: `src/geom/draw_commands.cpp`, `tests/unit/geom/test_draw_commands.cpp`.
  Cobre: 06, 09, 11, 12, 14.

  Feito em 2026-12-06:
  - ELLIPSE: ponta do eixo [Arc/Center] → outra ponta → metade do outro
    eixo; com Center: centro → ponta do eixo → metade. A metade dada por
    um ponto é a distância ao centro no plano XY. Com Arc, depois da
    elipse válida vêm o ângulo inicial e o final, em graus a partir do eixo
    maior (T15). Por um ponto, o ângulo vai do eixo maior ao raio do ponto.
    A pré-visualização mostra a elipse inteira no ângulo inicial e o arco
    no final.
  - RECTANG: primeiro canto → outro canto.
  - POLYGON: número de lados (só digitado, um inteiro de 3 a 1024; senão
    `BadSides` no mesmo passo) → centro [Edge] → raio
    [Inscribed/Circumscribed]. O design pedia um passo
    [Inscribed/Circumscribed] antes do raio, mas a lista de `PromptId` do
    design não tem pedido para ele. As duas opções ficaram no pedido do
    raio; Inscribed é o padrão. O raio por um ponto dá o primeiro vértice
    (inscrito) ou o meio do primeiro lado (circunscrito). O raio digitado
    deixa o lado de baixo horizontal, como no AutoCAD. Edge: as duas
    pontas do lado.
  - Os pedidos, opções e mensagens novos (EllipseCreated, RectangleCreated,
    PolygonCreated) têm os textos `tr()` no `drafting_controller`, pela
    mesma razão da T17. O `Next` da base ganhou `typed`, para o POLYGON
    distinguir o raio digitado do ponto.
  - Os testes cobrem cada forma e opção, números e pontos, a troca dos
    eixos, os ângulos do arco de elipse, as recusas no mesmo passo, a
    pré-visualização e um passo de desfazer.
- [x] **T19** O comando SPLINE: Method (Fit e CV), Degree, Undo, Close e
  Enter, com as mesmas verificações da T17.

  Arquivos: `src/geom/draw_commands.cpp`, `tests/unit/geom/test_draw_commands.cpp`.
  Cobre: 06, 10, 14.

  Feito em 2026-12-06:
  - Primeiro ponto [Method] (Fit) ou [Method/Degree] (CV) → próximo ponto
    [Undo/Close], com Close a partir de 3 pontos de passagem ou de grau + 1
    pontos de controle (o C é aceito antes, e a construção diz por que não
    fecha). Enter faz a spline aberta. Sem pontos, Enter só encerra o
    comando; com pontos de menos, escreve `TooFewPoints` e espera.
  - Method pede Fit ou CV num passo de texto. O design não lista um
    `PromptId` para ele, e foi criado o `SplineMethod`. Degree pede um
    inteiro de 1 a 5 (`SplineDegree`). Outro valor é `InvalidInput`, porque
    o `ConstructionError` não tem código para o grau (T16). Enter nesses
    dois passos volta aos pontos.
  - Um ponto de passagem sobre o anterior (no plano) é recusado na hora,
    com `Coincident`, porque a spline nunca o aceitaria; pontos de controle
    repetidos são válidos.
  - A pré-visualização é a spline com o cursor como próximo ponto e, em CV,
    também o polígono de controle (sozinho enquanto faltam pontos).
  - Os textos `tr()` do `SPLINE` foram para o `drafting_controller`, como
    na T17 e na T18.
- [x] **T20** O modo arco da PLINE:
  - Arc, Line e Second pt;
  - Undo e Close no modo arco;
  - o primeiro trecho pela direção do cursor;
  - a recusa fora do plano;
  - a pré-visualização do arco.

  Os testes da PLINE da 005 continuam iguais.

  Arquivos: `src/geom/edit_commands.cpp` (ou `pline_command.cpp`),
  `tests/unit/geom/test_draw_commands.cpp`. Cobre: 04, 13, 14.

  Feito em 2026-12-06:
  - A PLINE saiu do `edit_commands.cpp` para o `pline_command.cpp`, que
    cuida dos dois modos. No modo linha o próximo ponto mostra
    [Arc/Undo/Close]; no modo arco, o fim do arco mostra
    [Line/Second pt/Undo/Close]. Cada arco é tangente ao trecho anterior,
    e o bulge vem da `tangentBulge` (T15).
  - O primeiro arco sem trecho antes dele pede a direção, como decidido
    pelo usuário ("perguntar a direção primeiro"): um prompt a mais,
    `TangentDirection`, em que um ponto dá a direção a partir do início, ou
    um número dá o ângulo em graus. Depois vem o fim do arco.
  - Second pt pede um ponto do arco e depois o fim (`ArcSegmentSecond` e
    `ArcSegmentThird`, novos prompts), com a `threePointBulge`. O arco
    seguinte continua tangente a ele.
  - Undo no meio do Second pt só descarta o segundo ponto. Fora dele, tira
    o último vértice com o seu bulge e, se sobrar um só ponto, volta a pedir
    a direção. Close no meio do Second pt é `InvalidInput`.
  - Close no modo arco fecha com um arco tangente até o primeiro ponto, e
    vale a partir de 2 pontos; no modo linha continua exigindo 3.
  - Recusas: um fim fora do plano é `OutOfPlane` e um fim para trás, na
    linha da tangente, é `Collinear`; o comando continua no mesmo passo.
  - Na pré-visualização, o arco até o cursor toma o lugar do elástico.
  - Sem nenhum arco os bulges ficam vazios, como na 005. Os testes da
    PLINE da 005 (`test_commands.cpp`) não mudaram e passam.
  - Os textos `tr()` dos novos prompts e das opções Line e Second pt foram
    para o `drafting_controller`.
- [x] **T21** As camadas nos comandos:
  - as entidades novas na camada atual;
  - MOVE, COPY e ERASE em todas as formas, com a camada e a cor;
  - as camadas bloqueadas e invisíveis fora das edições, com `LockedSkipped`;
  - o pedido LAYER ao `app`.

  Testes em `test_draw_commands.cpp` e `test_layers.cpp`.

  Arquivos: `src/geom/commands.cpp`, `src/geom/edit_commands.cpp`, os testes.
  Cobre: 22, 25, 29.

  Feito em 2026-12-06:
  - Toda entidade feita por um comando sai do `newEntity` (em
    `commands.cpp`): id novo, a camada atual e a cor da camada. POINT, LINE,
    PLINE e os comandos da 016 passaram a usá-lo, e por isso o
    `draw_commands.cpp` e o `pline_command.cpp` também mudaram.
  - MOVE, COPY e ERASE já valiam para todas as formas pelo `translated`
    (T07), que leva a camada e a cor. Os testes agora cobrem círculo, arco,
    elipse, spline e polilinha com arco: MOVE mantém o id, a camada e a cor;
    a cópia fica na camada e com a cor da original.
  - Ao confirmar a seleção (pré-seleção ou escolhida no comando), as
    entidades de camadas bloqueadas ou invisíveis saem dela, com
    `LockedSkipped` e o número delas. Sem nada restante, vem também
    `NothingSelected` e o comando acaba.
  - `CommandName::Layer` vira um pedido ao `app` pelo
    `takeApplicationRequest`, como UNDO e REDO, e cancela o comando em
    andamento. O nome digitado LAYER (LA) entra na T22, com os outros nomes,
    e o `app` ainda não faz nada com o pedido: o painel de camadas e o foco
    nele vêm na tarefa do dock.
  - O texto `tr()` do `LockedSkipped` foi para o `drafting_controller`.
  - Os testes ficaram todos em `test_draw_commands.cpp`, porque usam a
    sessão de comandos; o `test_layers.cpp` não mudou.
- [x] **T22** [P] A entrada pela linha de comando:
  - os nomes e os atalhos novos e o Tab;
  - o `#` como coordenada absoluta.

  Testes em `test_command_input.cpp`.

  Arquivos: `src/geom/include/fem/geom/command_input.hpp`,
  `src/geom/command_input.cpp`, `tests/unit/geom/test_command_input.cpp`.
  Cobre: 07 a 13, 21.

  Feito em 2026-12-06:
  - Os nomes novos, com os atalhos do AutoCAD: CIRCLE (C), ARC (A),
    ELLIPSE (EL), SPLINE (SPL), RECTANG (REC), POLYGON (POL) e LAYER (LA).
    Os atalhos da 005 continuam (CO, PO, PL...). Dentro de um comando, as
    opções do pedido vêm antes dos nomes: "C" na LINE é Close, e "A" na
    PLINE é Arc.
  - O Tab segue a ordem da tabela, com os comandos da 005 primeiro: "RE"
    continua REDO, "E" continua ERASE e "C" continua COPY; "CI" dá CIRCLE,
    "REC" dá RECTANG e "POL" dá POLYGON.
  - `#` antes de um ponto ("#x,y[,z]" ou "#d<a") o torna absoluto, igual a
    não ter prefixo. Em qualquer outra entrada (número, palavra, junto com
    `@`) o `#` é inválido.
  - Dois testes da 005 usavam "circle" como comando desconhecido
    (`test_command_input.cpp` e `test_commands.cpp`). Como CIRCLE agora
    existe, passaram a usar "hatch"; nada mais mudou neles.
  - LAYER digitado chega ao `app` como pedido (T21), que ainda não faz nada
    com ele até a tarefa do painel de camadas.

## Fase 5 — Precisão

- [x] **T23** O `PointResolver` com as curvas novas:
  - só as entidades visíveis;
  - as extremidades, os meios e as interseções de todas as curvas;
  - o pré-filtro pela esfera envolvente (design §5.6);
  - os sete modos na `DraftingSettings`, com os padrões.

  Testes em `test_point_resolver.cpp`.

  Arquivos: `src/geom/include/fem/geom/point_resolver.hpp`,
  `src/geom/point_resolver.cpp`, `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: 15, 17, 25, N01.

  Feito em 2026-12-06:
  - O cache deixa de fora as entidades de camadas invisíveis; as de camadas
    bloqueadas continuam oferecendo snaps. Mudar a visibilidade muda a
    revisão do desenho, e o cache se refaz.
  - As extremidades e os meios das curvas já vinham da 015. Os testes agora
    os conferem no círculo, no arco, na elipse, na polilinha com arco e na
    spline.
  - Interseções: entre dois trechos retos, o código de hoje. Quando uma das
    curvas sob o cursor não é reta, vale a interseção das próprias curvas
    (`intersect`, ou `selfIntersections` para a curva consigo mesma). Antes,
    as cordas vizinhas da aproximação de um círculo se tocavam nas pontas, e
    cada junta de corda sob o cursor virava um falso snap de interseção; o
    teste do círculo cobre isso.
  - O pré-filtro usa a caixa da curva (`Curve::box`), que é a "caixa" de
    que o design tira a esfera: os 8 cantos são projetados, e os pontos da
    curva só são projetados quando o retângulo dos cantos, aumentado pela
    abertura, contém o cursor. Com um canto atrás do olho, a curva é
    projetada inteira. As retas e as polilinhas retas são projetadas como
    antes.
  - No `bench_drafting` misto (Debug), cada movimento caiu de cerca de 38
    para 13 a 14 ms. Os movimentos com snap foram de 72 para 66 em 200. Com
    o pré-filtro desligado de propósito, continuam 66: a diferença vem das
    falsas interseções que sumiram, não do pré-filtro.
  - `SnapMode` ganhou Center, Perpendicular, Tangent e Nearest, com
    `kSnapModes` = 7 e os padrões do REQ-016-17 (os quatro primeiros
    ligados). Os modos novos ainda não oferecem pontos (T24 e T25). Para o
    `-Wswitch` do CI, o `selection_overlay.cpp` desenha por ora um círculo
    para eles (os marcadores próprios são da T32), e o `viewport.cpp` ganhou
    os nomes `tr()`. O menu dos modos continua com três até a T33.
- [x] **T24** Os snaps de centro e de mais próximo, com o mais próximo só
  sem outro snap. Os testes conferem os pontos exatos e a abertura.

  Arquivos: `src/geom/point_resolver.cpp`, `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: 16, 17.

  Feito em 2026-12-06:
  - O cache guarda os centros do `centersOf`, cada um com os trechos da
    aproximação de que é centro: a curva toda no círculo, no arco e na
    elipse, e só o pedaço em arco na polilinha.
  - Centro: com o cursor sobre um desses trechos, o centro é oferecido onde
    estiver, sem o limite da abertura; fora disso, só um centro dentro da
    abertura. A regra do mais perto continua, então uma extremidade, um meio
    ou uma interseção dentro da abertura ganham do centro distante. Um
    centro fora da caixa da curva (arco pequeno) também é achado, porque os
    centros são projetados à parte do pré-filtro.
  - Mais próximo: só sem nenhum outro ponto. No trecho sob o cursor mais
    perto dele na tela, o ponto correspondente na corda; numa curva não
    reta, levado à curva por `closestPoint`. No círculo ele fica sobre o
    círculo, no ângulo desse ponto da corda (não exatamente no do cursor),
    como o design manda.
  - Com o centro ligado por padrão, passar o cursor sobre um círculo dá o
    centro. Um teste da T23 que esperava nenhum snap no meio do círculo
    passou a esperar o centro.
  - `bench_drafting` misto (Debug): 14,6 ms por movimento, com 72 de 200
    movimentos com snap (66 na T23; os novos são centros).
- [x] **T25** Os snaps de perpendicular e de tangente:
  - perpendicular por Newton;
  - tangente exata nos arcos e por Newton na elipse;
  - os dois só com o ponto anterior.

  Os testes conferem os pontos exatos e os casos sem solução.

  Arquivos: `src/geom/point_resolver.cpp`, `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: 16, 17.

  Feito em 2026-12-06:
  - Os dois só agem com o ponto anterior e só nos trechos sob o cursor, e o
    ponto achado ainda precisa estar dentro da abertura.
  - Perpendicular: num trecho reto (reta, polilinha reta), o pé exato,
    apenas dentro do trecho. Nas outras curvas, Newton em
    C′(t) · (C(t) − anterior) = 0, preso ao intervalo de parâmetros do
    trecho. Os parâmetros das pontas do trecho vêm do `closestPoint` (os
    pontos da aproximação estão sobre a curva), e a partida é o parâmetro
    do meio do trecho, não o do ponto sob o cursor: num trecho tão curto a
    diferença não muda a raiz. Sem convergência, não há snap.
  - Tangente: no círculo, no arco e nos pedaços em arco, a solução exata
    pelos dois pontos de tangência, com o ponto anterior levado ao plano;
    só ficam os que estão sobre o arco. Na elipse, Newton em
    ((C(t) − anterior) × C′(t)) · n = 0, trecho a trecho. De dentro do
    círculo não há tangente. Os centros do cache (T24) passaram a guardar a
    curva e o índice do pedaço, para achar o arco.
  - Os testes conferem os pontos exatos na reta, no círculo, no arco, no
    pedaço em arco e na elipse (as tangentes de (0, 4), por fórmula), os
    pés na elipse e na spline contra o `closestPoint`, e os casos sem
    resposta: o pé fora da reta, de dentro do círculo, o ponto fora do arco
    e sem ponto anterior.
- [x] **T26** O rastreamento polar:
  - a captura pela abertura e o ângulo e a distância no `ResolvedPoint`;
  - o snap a objetos antes dele, e a grade ignorada;
  - `setOrtho` e `setPolar` exclusivos.

  Testes em `test_point_resolver.cpp`.

  Arquivos: `src/geom/include/fem/geom/point_resolver.hpp`,
  `src/geom/point_resolver.cpp`, `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: 18, 19.

  Feito em 2026-12-06:
  - `DraftingSettings` ganhou `polar`, `polarIncrementDeg` (90 por padrão),
    `setOrtho` e `setPolar`: ligar um desliga o outro, e desligar um não
    liga o outro. O `ResolvedPoint` ganhou `polar` (`PolarTrack`, com o
    ângulo em [0, 360) e a distância).
  - O polar só age sem snap a objetos, com ponto anterior e com o cursor
    fora dele. O cursor vai ao plano horizontal do ponto anterior; o
    múltiplo mais próximo da direção dá o raio; o ponto é o pé do cursor no
    raio, se esse pé estiver à frente do ponto anterior e, na tela, a até a
    abertura do cursor. Assim preso, a grade não se aplica.
  - A distância digitada segue o polar sem código novo: o `app` passa a
    direção do ponto resolvido ao `feedText`, e o teste confere o
    `resolvePoint` com essa direção.
  - O `app` ainda põe `ortho` direto; F10, o botão e o uso de `setOrtho` e
    `setPolar` ficam para a T33.
- [x] **T27** [P] A `DynamicInput`:
  - as caixas por `InputKind`, as letras como texto e o Tab com as
    travas;
  - `constrain` e `accept`, com o relativo por padrão e o `#`.

  Testes em `test_dynamic_input.cpp`, incluindo a mesma entidade que a
  linha de comando dá.

  Arquivos: `src/geom/include/fem/geom/dynamic_input.hpp`,
  `src/geom/dynamic_input.cpp`, `tests/unit/geom/test_dynamic_input.cpp`.
  Cobre: 20, 21.

  Feito em 2026-12-06:
  - A interface segue o design, com duas trocas: `lockedMask()` virou
    `locked(box)`, mais simples de usar, e entrou `empty()` (nada digitado),
    que o `app` vai usar para decidir o que o Esc faz. O `InputKind` já
    estava em `command_input.hpp` (T02).
  - Caixas: x e y (Point), distância e ângulo (PointFromPrevious), uma
    caixa (Number, Angle, Text). Só entram caracteres ASCII imprimíveis;
    espaço não. Uma letra digitada primeiro, com tudo vazio, vira uma caixa
    de texto; apagada até o fim, as caixas do pedido voltam. Depois de
    dígitos a letra fica na caixa, e "3P" e "2P" continuam valendo como
    opção.
  - Tab trava a caixa ativa (destrava se vazia) e passa à próxima; digitar
    numa caixa travada a recomeça.
  - `constrain`: x e y travados; com ponto anterior, a distância travada
    fixa o raio e o ângulo travado a direção (no plano XY, com a cota do
    cursor). Num pedido de número a caixa travada é a distância; num de
    ângulo, a direção.
  - `accept`: "x,y" e "@d<a", com as caixas vazias tiradas do cursor. Uma
    caixa com um ponto inteiro ("x,y[,z]", "d<a") é relativa ao ponto
    anterior quando ele existe, com `#` absoluto e `@` relativo (REQ-016-21).
    Nos pedidos de número, a caixa vazia dá o ponto do cursor (como um
    clique). Os números saem com `std::to_chars`, que lê de volta o mesmo
    `double` em qualquer locale.
  - O teste final desenha LINE, CIRCLE (centro e raio, e 3P) e POLYGON uma
    vez pelas linhas digitadas e outra pelas caixas, e as entidades saem
    iguais.

## Fase 6 — A malha das curvas

- [x] **T28** Os pedaços curvos no `meshLines` (design §5.8):
  - o `Piece` com a curva;
  - um pedaço por arco de polilinha e por curva;
  - as fechadas com um candidato só;
  - os pares gerais pelo `intersect`, com vários pontos e sobreposições;
  - os pontos sobre curvas;
  - o `ElementOrigin::segment` como pedaço da entidade.

  Testes: o anel cortado por retas (nós nos cruzamentos e em T) e as
  sobreposições recusadas. As impressões digitais da 009 e da 015 seguem
  iguais.

  Arquivos: `src/mesher/line_mesher.cpp`,
  `src/mesher/include/fem/mesher/line_mesher.hpp`,
  `tests/unit/mesher/test_line_mesher.cpp`. Cobre: 31, 34.
- [x] **T29** A divisão das curvas:
  - `divide` nos estirões curvos e os nós sobre a curva;
  - o nó do meio do `Line3` pelo comprimento;
  - o número de divisões pelo comprimento ao longo da curva;
  - o mínimo de três elementos na fechada, com `closedCurvesRaised`.

  Testes: arco, círculo, elipse, spline e polilinha com arcos, com `Line2`
  e `Line3`; o círculo com um só T; o determinismo com 1 e várias threads.

  Arquivos: `src/mesher/line_mesher.cpp`, `tests/unit/mesher/test_line_mesher.cpp`.
  Cobre: 31, 32, 33, 34.

  Feito em 2026-12-06 (T28 e T29 juntas, por decisão do usuário: a T28
  sozinha não teria como dividir as curvas):
  - O `Piece` ganhou o índice da curva (-1 nos retos). `shapesOf` dá um
    pedaço por trecho de polilinha (os em arco como cópia do `arcAt(k)`) e
    um pedaço para círculo, arco, elipse e spline. Os candidatos seguem os
    `verticesOf`, e a fórmula de hoje já dá um candidato só nas fechadas.
    Um pedaço curvo é ignorado com comprimento até a tolerância.
  - Reta × reta segue pelo `intersectLines`; os outros pares pelo
    `intersect`, com cada ponto tratado como os de hoje (cruzamento ou T; o
    T usa o meio do domínio para escolher a ponta). Sobreposições recusam.
    Os pontos sobre curvas usam o `closestPoint` com o comprimento ao longo
    da curva até cada ponta.
  - A numeração junta os estirões de cada entidade antes de numerar, na
    mesma ordem de antes. Nos retos, nada muda (as impressões digitais da
    009 seguem iguais). Nas curvas, nós de mesma raiz só se fundem com
    comprimento até a tolerância entre eles, para o círculo inteiro ser um
    estirão; a contagem usa o comprimento ao longo da curva; os nós saem do
    `divide`, e o do meio do `Line3` do `parameterAtLength` na metade do
    elemento.
  - REQ-016-33: a regra vale para toda entidade cujos estirões terminam
    onde começam (as fechadas, e também um arco aberto com as pontas
    fundidas, que daria um elemento com o mesmo nó nas duas pontas). Cada
    elemento a mais vai ao estirão de maior comprimento por elemento (no
    empate, o primeiro), e a entidade entra em `closedCurvesRaised`. Nas
    polilinhas retas fechadas a soma já é 3 ou mais.
  - `ElementOrigin::segment` é o pedaço da entidade; o comentário do
    header foi atualizado.
  - Testes: o anel cortado por retas (dois cruzamentos, dois T e um ponto),
    a sobreposição de arco e círculo recusada, o arco por comprimento alvo
    e graduado com `Line3`, o círculo sozinho, com um T e já dividido, a
    elipse, a spline e a polilinha com arco em `Line2` e `Line3`, e o
    determinismo com 1, 4 e todas as threads.
- [x] **T30** O arco de 180° de ponta a ponta (AC-7): desenhado, malhado com
  `Line3`, com a seção, os apoios e a carga pelo documento da 010, montado e
  resolvido. O empuxo e o momento são conferidos contra a referência do
  "two-hinged half circle arch" da 008b, nas tolerâncias daquele teste.

  Arquivos: `tests/unit/setup/test_curved_frame.cpp`, `tests/CMakeLists.txt`.
  Cobre: 34.

  Feito em 2026-12-06:
  - O arco (raio 5, de 0 a 180°) e um ponto em cada ponta para as
    rótulas; malhado com `Line3` em 2 e em 8 elementos. O documento recebe
    o aço e a seção genérica da 008b, a barra como viga 2D de Timoshenko
    com o arco exato, as rótulas (U e V) e a carga uniforme global de
    -4 kN/m; o `buildModel` monta o modelo e o `runLinearStatic` resolve.
  - A referência é a do teste da 008b (o mesmo `ArcReference`, pelo
    método das forças): o empuxo na rótula em 180°, a flecha da coroa e o
    momento na coroa (no fim do elemento que chega nela e no início do
    seguinte), com a tolerância de 1e-8 daquele teste. A flecha não era
    pedida; entrou por sair da mesma referência.
  - O `test_setup` passou a incluir `tests/unit/core`, para usar o
    `arc_reference.hpp` e o `beam_models.hpp` sem copiá-los.

## Fase 7 — Tela e interface

- [x] **T31** O desenho na tela (design §5.7):
  - a cor por `colorOf`, com o branco na cor de hoje;
  - as camadas bloqueadas esmaecidas e as invisíveis fora;
  - o buffer separado das curvas com o nível de detalhe;
  - o `DrawingPicker` sem as camadas invisíveis e bloqueadas e com as
    curvas pela flecha do clique.

  Testes do `render`: a escolha do nível e o picker com camadas.

  Arquivos: `src/render/drawing_gpu.cpp`, `src/render/drawing_picker.cpp`,
  `tests/unit/render/`. Cobre: 25, 30.

  Feito em 2026-12-07:
  - O que o `DrawingGpu` e o `DrawingPicker` dividem ficou num arquivo
    novo, privado do `render` e sem Qt: `src/render/drawing_detail.hpp` e
    `.cpp` (`straightEntity`, `pixelSizeAt`, `curveLevel`, `levelSag`,
    `boxMayBeOnScreen`, `displayColor`). Ele não estava na lista de
    arquivos; separado, dá para testar sem GPU.
  - O pixel na curva: na perspectiva, o tamanho do pixel no alvo vezes a
    profundidade do ponto da caixa mais próximo do olho sobre a distância
    (zero com o olho dentro da caixa, o que dá o nível 20); na ortográfica,
    a escala da vista. A flecha sem nível é a da 015 (1e-3 da diagonal da
    caixa da curva).
  - O `DrawingGpu` tem um segundo buffer para as curvas (tudo que não é
    ponto, reta ou polilinha sem arcos). Ele é refeito com a revisão, a
    seleção, ou quando o nível de alguma curva que pode estar na tela muda
    (os oito cantos da caixa não ficam todos além de um mesmo plano da
    vista); as outras ficam com o nível que tinham.
  - As cores: `colorOf`, com o branco da camada "0" na cor de hoje; nas
    camadas bloqueadas, a média com `kViewportBackground`; as invisíveis
    não são desenhadas. A seleção segue com a cor de realce, e os
    marcadores da seleção seguem nas pontas (os novos são da T32).
  - O `DrawingPicker` deixa de fora as camadas invisíveis e as bloqueadas
    (`editable`), no clique e no retângulo. No clique, a curva usa
    `segmentsOf(entity, sag)` com ¼ da tolerância em pixels no mundo, só se
    a caixa na tela fica a menos da tolerância do clique. No retângulo, a
    curva usa cordas de meio pixel e só se a caixa toca o retângulo; na
    janela, a curva toda tem de estar dentro (antes só as pontas contavam).
  - Testes em `tests/unit/render/test_drawing_detail.cpp`: o nível e a
    flecha (sempre até meio pixel e acima de ¼), o pixel na perspectiva e
    na ortográfica, as caixas fora da tela, as cores, e o picker com o
    círculo (clique, janela, cruzamento) e com a camada bloqueada e
    escondida.
  - Não verificado aqui: a aparência na tela e o custo do NFR-016-04, que
    ficam para o roteiro manual (T39).
- [x] **T32** Os marcadores:
  - na seleção, o centro, as pontas e os pontos de passagem ou de controle;
  - dos snaps novos;
  - a linha e o texto do rastreamento polar no `SelectionOverlay`.

  Arquivos: `src/render/drawing_gpu.cpp`, `src/render/selection_overlay.cpp`,
  `src/render/viewport.cpp`. Cobre: 17, 18, 28.

  Feito em 2026-12-07:
  - Seleção: `detail::markersOf` (em `drawing_detail`) dá as pontas (os
    `verticesOf`), o centro de círculo, arco e elipse, e os pontos de
    passagem da spline (os de controle quando ela não os tem). O
    `DrawingGpu` marca esses pontos nas entidades selecionadas.
  - Snaps: o desenho de cada marcador virou a função `snapMarkerPath`
    (para testar sem janela): círculo no centro, ângulo reto (um L com o
    quadradinho) na perpendicular, um círculo sob uma reta que o toca na
    tangente e uma ampulheta no mais próximo. Os de 005 seguem iguais.
  - Polar: `Viewport::setPolarMarker` (com `PolarMarker`: de, até, ângulo e
    distância) e `SelectionOverlay::showPolar` desenham a linha tracejada
    do ponto anterior através do cursor até a borda da vista e o texto
    "Polar: d < a°". Para ela aparecer, o `DraftingController` passou a
    chamá-lo quando o `ResolvedPoint` vem com `polar` (fora da lista de
    arquivos, mas sem isso a linha nunca seria mostrada); ela some com o
    marcador do snap. Ligar o polar (F10, o botão) segue na T33.
  - Os rótulos novos do `Viewport` (Center, Perpendicular, Tangent,
    Nearest, que vinham da T23, e o texto do polar) ganharam a tradução
    pt_BR.
  - Testes em `test_drawing_detail.cpp`: os marcadores da seleção de cada
    entidade e os sete marcadores de snap, todos diferentes e dentro do
    quadrado do marcador. A aparência na tela fica para o roteiro manual
    (T39).
- [x] **T33** Os comandos no `app`:
  - os pedidos, as opções e as mensagens novas por `tr()`;
  - F10 (POLAR) e o botão na barra de status;
  - os sete modos no menu e no diálogo de configurações, com o incremento
    polar.

  Teste do `app`: os textos de cada `PromptId` e `MessageId` existem.

  Arquivos: `src/app/drafting_controller.*`, `src/app/main_window.cpp`,
  `src/app/drafting_settings_dialog.*`, `tests/unit/app/`.
  Cobre: 07 a 19, 38.

  Feito em 2026-12-07:
  - Os textos dos pedidos, das opções e das mensagens já estavam no
    `drafting_controller` desde a T17. Agora `promptIdText`, `messageText`
    e `optionText` são públicos (estáticos), para o teste.
  - O menu Draw ganhou Circle, Arc, Ellipse, Rectangle, Polygon e Spline.
  - Tools ganhou Polar Tracking (F10), com o botão POLAR na barra de
    status. O controlador usa `setOrtho` e `setPolar` da
    `DraftingSettings`. Ligar um desliga o outro, e o menu e os botões
    acompanham pelo `settingsChanged`.
  - O submenu dos modos tem os sete, na ordem de `SnapMode`.
  - O diálogo de configurações recebe a `DraftingSettings` inteira e
    ganhou os sete modos (caixas de marcar) e o incremento polar: uma
    lista editável com 90, 45, 30, 22,5, 18, 15, 10 e 5, ou um valor
    digitado em (0, 360]. Um texto inválido mantém o incremento anterior.
    Os modos escolhidos passam pelas ações do menu, para ficarem iguais.
  - O teste ficou em `tests/unit/app_widgets/test_drafting_commands.cpp`,
    e não em `tests/unit/app/`, porque só o `test_app_widgets` compila o
    controlador e a janela. Ele confere:
    - um texto não vazio para cada `PromptId`, `MessageId` e `OptionId`,
      e opções com textos distintos;
    - o menu Draw, e um comando iniciado pelo menu;
    - F10 e o botão POLAR contra o ORTHO;
    - os sete modos do menu;
    - o diálogo (modos, incremento da lista, digitado e inválido).
  - pt_BR: só os itens novos do menu e do diálogo. Os pedidos e as
    mensagens da 016 seguem para a passada de traduções (REQ-016-38).
  - Não verificado: as teclas e o menu na tela (T39). No Windows, F10
    também abre a barra de menus; o atalho da ação deve ter prioridade,
    mas isso só se vê no roteiro.
- [x] **T34** A entrada dinâmica no `app`:
  - F12 (DYN) e o botão;
  - as teclas do viewport à `DynamicInput`;
  - Enter, Tab e Esc;
  - o eco no histórico;
  - as caixas pintadas no `SelectionOverlay`.

  Teste do `app`: uma sequência de teclas dá a entidade esperada.

  Arquivos: `src/app/drafting_controller.*`, `src/app/main_window.cpp`,
  `src/render/selection_overlay.cpp`, `tests/unit/app/`. Cobre: 20, 21, 38.

  Feito em 2026-12-07:
  - Tools ganhou Dynamic Input (F12), com o botão DYN na barra de status.
  - Com DYN ligado, o filtro de teclas do viewport passa as teclas ao
    `DraftingController::dynamicKey`:
    - os caracteres imprimíveis vão às caixas, e Backspace e Tab ficam
      nelas;
    - Enter ou Espaço mandam a linha do `accept` ao `enterText`, que a
      escreve no histórico como se fosse digitada (REQ-016-21). Com as
      caixas vazias, é o Enter de sempre;
    - uma linha que não se lê dá "Invalid input." e as caixas ficam.
    Com DYN desligado, e no pedido do MESH, as teclas seguem para a linha
    de comando como antes.
  - Esc (a ação de limpar a seleção) primeiro esvazia as caixas e, com
    elas vazias, cancela.
  - A cada passo da sessão (`sync`) as caixas recomeçam com o `inputKind`
    do pedido. Com valores travados, o `constrain` move o cursor; se ele
    sair do lugar, o snap e o polar daquele ponto são descartados.
  - As caixas aparecem com DYN ligado e um comando ativo (ou algo
    digitado), junto ao cursor: o pedido e depois as caixas. Uma caixa
    vazia mostra, em cinza, o valor do cursor: x e y, ou a distância e o
    ângulo a partir do ponto anterior. A ativa tem a borda azul, e a
    travada uma marca amarela no canto.
  - O `Viewport` ganhou `setDynamicInput` (com `DynamicBox` e
    `DynamicInputMarker`), e o `SelectionOverlay` ganhou `showDynamic` /
    `hideDynamic` e a função `dynamicInputLayout`. A constante local
    `kLabelOffsetPx` do overlay virou `kMarkerLabelOffsetPx`, por
    conflito com a de `result_display.hpp`.
  - Correção fora da lista: fechar a janela com passos de desenho para
    desfazer derrubava o programa. O `QUndoStack`, filho do controlador,
    se esvazia ao ser destruído e avisava quem estava ligado a ele, depois
    de o desenho já ter ido embora. O destrutor do `DraftingController`
    agora desliga os sinais da pilha. O primeiro teste que fechou a janela
    com uma entidade desenhada mostrou o erro.
  - Testes em `tests/unit/app_widgets/test_drafting_commands.cpp` (como na
    T33):
    - LINE por teclas: 3 Tab 4, 5 Tab 90 e #1,1, com o histórico;
    - CIRCLE pelo centro e pela caixa do raio;
    - Backspace, Tab, e Esc em dois tempos;
    - com DYN desligado, as teclas vão à linha de comando;
    - a posição das caixas (`dynamicInputLayout`);
    - fechar a janela com passos para desfazer.
  - pt_BR: só o item do menu.
  - Não verificado: o desenho das caixas na tela e o Tab no viewport real
    (T39). No Windows, F12 com um depurador ligado interrompe o programa.
- [x] **T35** O painel de camadas:
  - o `LayerModel` e o dock `LayerPanel`, com as colunas, a cor, New,
    Delete e Set Current;
  - as recusas na barra de status e no console;
  - cada mudança na pilha de desfazer;
  - o LAYER foca o dock.

  Teste do `app`: o modelo sobre um desenho, as edições e o desfazer.

  Arquivos: `src/app/layer_model.*`, `src/app/layer_panel.*`,
  `src/app/main_window.cpp`, `tests/unit/app/test_layer_model.cpp`.
  Cobre: 24, 27, 38.

  Feito em 2026-12-07:
  - `LayerModel` (`QAbstractTableModel`) com as colunas atual, nome,
    visível, bloqueada e cor. Nome por `EditRole`; atual, visível e
    bloqueada por `CheckStateRole`; a cor por `QColor`. Cada mudança chama
    a função de `geom` e, aceita, vira um passo na pilha compartilhada; uma
    edição vazia não empilha nada. O modelo segue o `indexChanged` da
    pilha (desfazer e refazer de qualquer origem).
  - As recusas saem pelo sinal `refused`, com o texto de `refusalText`
    (o número de entidades na de `HasEntities`); a janela as põe na barra
    de status e no console.
  - Uma camada nova se chama "LayerN", o primeiro N livre, e entra em
    edição do nome.
  - `LayerPanel`: a tabela e os botões New, Delete e Set Current; o duplo
    clique na cor abre o `QColorDialog`.
  - O dock "Layers" começa escondido. LAYER (ou LA, ou Draw > Layers...)
    chega ao `DraftingController` como pedido à aplicação e vira o sinal
    `layerPanelRequested`, que mostra e foca o dock. O sinal
    `drawingRestored` (um projeto aberto) refaz a tabela.
  - O `DrawingUndoCommand` foi para `drawing_undo_command.hpp`, com a
    opção de já aplicado (o comando de desenho) ou não (o painel).
  - Textos em pt_BR no `.ts`.
  - Testes: `test_layer_model.cpp` (linhas, cada edição e o desfazer
    passo a passo, as recusas sem mudança, o refresh) e, em
    `test_drafting_commands.cpp`, LAYER mostra o dock, uma recusa chega ao
    console e o UNDO desfaz a linha, a camada atual e a camada.
  - A aparência do dock fica para o roteiro da T39.
- [x] **T36** As propriedades das entidades:
  - os descritores de campo (tipo, camada, cor, dados da forma e
    comprimento);
  - os vazios quando diferem;
  - `assignLayer` e `assignColor` pela pilha.

  Teste do `app`: os campos de cada forma e de uma seleção mista.

  Arquivos: `src/app/fields.*`, `src/app/property_panel.cpp`, `tests/unit/app/`.
  Cobre: 26, 27.

  Feito em 2026-12-07:
  - `fields.hpp` ganhou `EntityField` (papel Type, Layer, Color ou Data),
    `entityFieldsOf(drawing, ids)` e `entityChoiceEdit`.
    - Type, Layer e Color primeiro; depois os dados de cada forma (ponto:
      posição; linha: início e fim; polilinha: vértices e fechada;
      círculo: centro e raio; arco: centro, raio e ângulos em graus;
      elipse: centro, eixo maior e razão; spline: grau, pontos de
      controle, pontos de passagem e fechada) e o comprimento (de
      `geom::length` sobre `curveOf`), com a unidade de comprimento.
    - Várias entidades: de um mesmo tipo, cada campo comum ou vazio; de
      tipos diferentes, só o comprimento, quando nenhuma é ponto.
    - A cor oferece ByLayer, as sete cores nomeadas do índice do AutoCAD,
      a cor própria comum (em "r, g, b") e "Other...", que abre o
      `QColorDialog` no painel.
    - Escolher a camada ou a cor vira `assignLayer` ou `assignColor`; a
      mesma escolha de novo é uma edição vazia, que não empilha nada.
  - `PropertyPanel` ganhou `setDrawing` e `showEntities`: sem item do
    modelo, mostra os campos das entidades selecionadas no desenho (a
    janela segue o `drawingSelectionChanged`). A escolha é um passo na
    pilha compartilhada, com `DrawingUndoCommand`, e o painel se refaz em
    cada desfazer ou refazer.
  - Os rótulos novos ficam em inglês: os contextos `FieldText` e
    `PropertyPanel` ainda não estão no `.ts` (os campos da 010 também
    não), então vão para a passada de traduções (REQ-016-38).
  - Testes: em `test_fields.cpp`, os campos de cada forma, uma seleção de
    dois círculos, uma mista e uma com ponto, a cor própria e as edições
    de camada e cor; em `test_drafting_commands.cpp`, uma linha
    selecionada mostra os campos, a cor escolhida na lista muda a
    entidade e o UNDO a desfaz.
  - A aparência do painel fica para o roteiro da T39.
- [x] **T37** Os outros usuários do desenho no `app`:
  - o `restore` do `DraftingController` e do `ProjectJob` com as camadas;
  - a seção desenhada com arcos aproximados (design §5.7);
  - a linha de `closedCurvesRaised` no relatório da malha.

  Testes do `app`: abrir um projeto v2 e a seção de um círculo por
  polilinha com arcos (área a 1e-4).

  Arquivos: `src/app/drafting_controller.cpp`, `src/app/project_job.cpp`,
  `src/app/section_geometry.cpp`, `src/app/line_mesh_text.cpp`,
  `tests/unit/app/`. Cobre: 33, 35, 36.

  Feito em 2026-12-07:
  - `DraftingController::restore(const geom::Drawing&, meshCurrent)` passa
    as entidades, as camadas, a camada atual e o último id ao
    `Drawing::restore` completo; antes as entidades iam todas para a camada
    "0". O `ProjectJob` não mudou: o `loadProject` já lia as camadas.
  - `solidFromPolylines` aproxima as polilinhas fechadas com arcos por
    `segmentsOf` com flecha de 1e-5 × a diagonal da caixa; as retas seguem
    com os vértices, com os mesmos bits. Duas pontas continuam sem fechar
    (regra da 015), mesmo com arcos. O design §5.7 dizia 1e-4, o que dá
    3,6e-4 de erro na área; corrigido para 1e-5 com aprovação do
    mantenedor.
  - `meshReportLines` ganhou a última linha "Closed curves raised to three
    elements: entities ..." quando `closedCurvesRaised` não está vazio.
  - Testes: `test_section_geometry.cpp` (um círculo de três arcos, sozinho e
    com um furo de quatro quartos, área a 1e-4; duas pontas com arcos
    recusadas); `test_line_mesh_text.cpp` (a linha nova);
    `test_main_window_project.cpp` (abrir `frame_v2.femapp`: as quatro
    camadas, a atual "Curves", as entidades com camada e cor).
    `test_project_restore.cpp` passa a restaurar com as camadas.
  - O texto novo do relatório fica para a passagem de tradução (REQ-016-38).

## Fase 8 — Medidas e documentação

- [x] **T38** Os benchmarks depois, em Release, o melhor de três:
  - `bench_drafting` com só retas e com `--mixed`;
  - `bench_line_mesh` com só retas e com `--mixed`.

  Os números ficam aqui, contra os da T01 e os limites do NFR-016-01 e 02.

  Arquivos: `tests/perf/`. Cobre: N01, N02.

  Feito em 2026-12-08, depois da T38a (a primeira medida, de 2026-12-07,
  deu 21,7 ms no snap do desenho misto e levou à T38a):
  - Release, MSVC, Windows 11, o melhor de três:

    | Benchmark | Medida | T01 | Agora | Limite |
    |-----------|--------|-----|-------|--------|
    | `bench_drafting` (100 mil retas) | snap por movimento, os modos padrão | 3,15 ms | 2,23 ms | 5 ms |
    | | todos os modos, com ponto anterior | — | 2,31 ms | 5 ms |
    | | primeira busca (monta o cache) | 59,1 ms | 71,4 ms | — |
    | `bench_drafting --mixed` | snap por movimento, os modos padrão | — | 3,45 ms | 5 ms |
    | | todos os modos, com ponto anterior | — | 4,42 ms | 5 ms |
    | | primeira busca (monta o cache) | — | 165,6 ms | — |
    | `bench_line_mesh` (o prédio, 101.817 trechos) | `meshLines` | 0,719 s | 0,703 s | 2 s |
    | `bench_line_mesh --random` (100 mil retas) | `meshLines` | 0,636 s | 0,599 s | 2 s |
    | `bench_line_mesh --mixed` | `meshLines` | — | 1,055 s | 4 s |

  - Todos dentro dos limites. A folga do snap misto com todos os modos é
    pequena (cerca de 12%); o que resta é sobretudo projetar os pontos das
    75 mil retas, a perpendicular nas curvas e a interseção.
  - A primeira busca das retas subiu de 59 para 71 ms já antes da T38a (a
    primeira rodada deu 68 a 75 ms): o cache da 016 monta uma curva por
    entidade. Ela só acontece quando o desenho muda.
  - As malhas foram medidas na primeira rodada (a T38a não mexe nelas).
- [x] **T38a** A busca de snap no desenho misto (NFR-016-01), que a T38
  mediu em 21,7 ms por movimento do mouse, contra 5 ms:
  - os pares de curvas da interseção juntados e depois ordenados e sem
    repetição (`sort` e `unique`), em vez da busca linear a cada par;
  - os trechos das curvas que a caixa já descartou (`mayReach`) ficam fora
    da varredura dos trechos sob o cursor;
  - numa projeção afim (a ortográfica), o `mayReach` leva a caixa à tela
    num passo (o centro e a meia-caixa pelos valores absolutos da matriz),
    em vez de projetar os oito cantos;
  - o ponto médio e o centro de cada trecho guardados por trecho, para
    achar os dos trechos sob o cursor sem percorrer todos; as marcas dos
    trechos sob o cursor apagadas pela lista da chamada anterior;
  - o `bench_drafting` mede também com todos os modos ligados e com um
    ponto anterior (perpendicular e tangente), como pede o NFR-016-01.

  Os testes do `PointResolver` passam sem alteração, mais um com a vista
  ortográfica girada. Acrescentada em
  2026-12-08, com aprovação do mantenedor.

  Arquivos: `src/geom/point_resolver.cpp`,
  `src/geom/include/fem/geom/point_resolver.hpp`,
  `tests/perf/bench_drafting.cpp`, `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: N01.

  Feito em 2026-12-08:
  - O snap do desenho misto, por movimento do mouse (Release, o melhor de
    três), passo a passo:

    | Passo | Modos padrão | Todos os modos |
    |-------|--------------|----------------|
    | Antes (T38) | 21,7 ms | — |
    | Pares por `sort` e `unique` e trechos descartados fora da varredura | 4,95 ms | 6,14 ms |
    | `mayReach` num passo na projeção afim | 4,20 ms | 5,38 ms |
    | Ponto médio e centro por trecho, marcas pela lista | 3,45 ms | 4,42 ms |

  - A busca linear de cada par de curvas em `m_pairs` custava cerca de 19
    ms: sob o cursor ficam de 200 a 500 trechos e até 900 pares.
  - A ordem das ofertas não muda (os pares, os pontos médios e os centros
    seguem a ordem dos índices), e os testes do `PointResolver` passam
    sem alteração. O teste novo usa uma vista ortográfica girada, com arcos
    em planos verticais: as pontas de todos são achadas.
- [ ] **T39** [M] Roteiro manual (AC-9 e NFR-016-04):
  - desenhar o pórtico com arco, anel, elipse, spline, retângulos e
    polígonos pelo mouse, pela linha de comando e pela entrada dinâmica;
  - os snaps novos e o rastreamento polar;
  - as camadas no painel e nas propriedades;
  - seleção, MOVE, COPY e ERASE;
  - o zoom liso;
  - salvar, reabrir e malhar;
  - os FPS com o desenho misto.

  Cobre: 07 a 30, N04.
- [x] **T40** A documentação:
  - `architecture.md`: §3a com as entidades, camadas, construções e
    comandos; §5 com o painel de camadas, as propriedades e a entrada
    dinâmica; §6 com a versão 2;
  - o README, se os atalhos mudarem.

  Arquivos: `specs/architecture.md`.

  Feito em 2026-12-08:
  - `architecture.md` §3a: as curvas novas e os caminhos exatos dos arcos,
    e um "Já implementado (feature 016)" com as entidades, as camadas, as
    construções, os comandos, os snaps e a `DynamicInput`.
  - §3b: um parágrafo sobre os pedaços curvos do `meshLines`, que o
    `design.md` §5.8 mudou e a lista da tarefa não citava.
  - §5: a barra de status com POLAR e DYN, e um item da 016 com os
    comandos, a tela, o painel de camadas, as propriedades, a entrada
    dinâmica e os outros usuários. O §6 já tinha a versão 2 (T06).
  - README: os sete comandos novos e a opção de arco da PLINE, o `#`, uma
    tabela das teclas F3, F8, F9, F10 e F12, os modos de snap, o painel de
    camadas e as propriedades, e as curvas no `MESH`.

## Fase 9 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  CI verde em `dd9f2da` (run 75, 2026-12-12), com a 016 à 019 juntas:
  Windows, macOS, Linux gcc e clang (com o clang-tidy 19), cobertura e
  formatação. Antes, as runs 73 e 74 pediram as correções registradas na
  T90 da 019 (o sinal `entityPicked` em `quint64`, o caminho geral das
  interseções e os achados do clang-tidy 19).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`) e
  `geom` sem OCCT nos headers (`check_no_occt_in_public_headers`). Cobre: 37.
  Conferido em 2026-12-12 no CI (run 75): o job de formatação e o
  clang-tidy 19 do linux-clang verdes em todo o código, e
  `check_no_qt_includes` e `check_no_occt_in_public_headers` no `ctest`
  das três plataformas.
- [x] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `geom` e `mesher` ≥ 80% no CI. Cobre: N05.
  Conferido em 2026-12-12: os AC-1 a AC-8 pelos testes da matriz de
  rastreabilidade (todos os arquivos existem e passam no CI); a cobertura de linhas do CI (run 75): `geom` 92,8%,
  `mesher` 96,8%. O AC-9 e a parte dos FPS do AC-10 ficam com o roteiro
  manual (T39), adiado; o resto do AC-10 está nos números da T38 e T38a,
  e o `bench_drafting --mixed` refeito em Release depois da revisão do
  caminho geral das interseções (019) deu 3,82 ms por movimento e 4,59 ms
  com todos os modos (limite 5 ms).
- [ ] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada
  Aguarda a T39; o roadmap já a lista entre os roteiros manuais adiados.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-016-01 | T03, T04, T07 | `test_plane_frame.cpp`, `test_drawing.cpp`, `test_arc_curve.cpp` |
| REQ-016-02 | T03, T04, T11 | `test_plane_frame.cpp`, `test_ellipse_curve.cpp` |
| REQ-016-03 | T04, T12, T16 | `test_nurbs_curve.cpp`, `test_construction.cpp` |
| REQ-016-04 | T04, T10, T20 | `test_polyline_bulge.cpp`, `test_draw_commands.cpp` |
| REQ-016-05 | T07 a T13 | `test_arc_curve.cpp`, `test_curve_algorithms.cpp`, `test_polyline_bulge.cpp`, `test_ellipse_curve.cpp`, `test_nurbs_curve.cpp`, `test_drawing.cpp` |
| REQ-016-06 | T14 a T19 | `test_construction.cpp`, `test_draw_commands.cpp` |
| REQ-016-07 | T14, T17, T22, T33 | `test_construction.cpp`, `test_draw_commands.cpp`, `test_command_input.cpp`; T39 |
| REQ-016-08 | T14, T17, T22, T33 | idem |
| REQ-016-09 | T15, T18, T22, T33 | idem |
| REQ-016-10 | T16, T19, T22, T33 | idem |
| REQ-016-11 | T15, T18, T22, T33 | idem |
| REQ-016-12 | T15, T18, T22, T33 | idem |
| REQ-016-13 | T15, T20, T22, T33 | `test_construction.cpp`, `test_draw_commands.cpp`; T39 |
| REQ-016-14 | T17 a T20 | `test_draw_commands.cpp` (pré-visualização); T39 |
| REQ-016-15 | T23 | `test_point_resolver.cpp` |
| REQ-016-16 | T24, T25 | `test_point_resolver.cpp` |
| REQ-016-17 | T23 a T25, T32, T33 | `test_point_resolver.cpp`; T39 |
| REQ-016-18 | T26, T32, T33 | `test_point_resolver.cpp`; T39 |
| REQ-016-19 | T26, T33 | `test_point_resolver.cpp`; T39 |
| REQ-016-20 | T27, T34 | `test_dynamic_input.cpp`, teste do `app` (T34); T39 |
| REQ-016-21 | T22, T27, T34 | `test_command_input.cpp`, `test_dynamic_input.cpp` |
| REQ-016-22 | T05, T21 | `test_layers.cpp`, `test_draw_commands.cpp` |
| REQ-016-23 | T04, T05 | `test_drawing.cpp`, `test_layers.cpp` |
| REQ-016-24 | T05, T35 | `test_layers.cpp`, `test_layer_model.cpp`; T39 |
| REQ-016-25 | T21, T23, T31 | `test_draw_commands.cpp`, `test_point_resolver.cpp`, testes do `render` |
| REQ-016-26 | T36 | teste do `app` (T36); T39 |
| REQ-016-27 | T05, T35, T36 | `test_layers.cpp`, `test_layer_model.cpp` |
| REQ-016-28 | T13, T32 | `test_drawing.cpp`; T39 |
| REQ-016-29 | T04, T21 | `test_drawing.cpp`, `test_draw_commands.cpp` |
| REQ-016-30 | T13, T31 | `test_drawing.cpp`, testes do `render`; T39 |
| REQ-016-31 | T28, T29 | `test_line_mesher.cpp` |
| REQ-016-32 | T29 | `test_line_mesher.cpp` |
| REQ-016-33 | T29, T37 | `test_line_mesher.cpp` |
| REQ-016-34 | T28, T29, T30 | `test_line_mesher.cpp`, `test_curved_frame.cpp` |
| REQ-016-35 | T06, T37 | `test_project_*.cpp`, teste do `app` (T37) |
| REQ-016-36 | T06, T37 | `test_project_*.cpp` |
| REQ-016-37 | T02, T91 | `check_no_qt_includes`, `check_no_occt_in_public_headers` |
| REQ-016-38 | T33 a T35 | testes do `app` (os textos por `tr()`) |
| NFR-016-01 | T01, T23, T38, T38a | `bench_drafting` |
| NFR-016-02 | T01, T38 | `bench_line_mesh` |
| NFR-016-03 | T07 a T12 | os testes das curvas, transladados e escalados |
| NFR-016-04 | T39 | roteiro manual |
| NFR-016-05 | T92 | job de cobertura no CI |
