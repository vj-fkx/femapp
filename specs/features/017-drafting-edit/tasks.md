# Tarefas — 017 drafting-edit

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-017-01`; `N01`
  significa `NFR-017-01`.
- Em toda tarefa, as suítes da 001 a 016 continuam passando sem mudar o que
  verificam, inclusive os testes de comandos da 005 e da 016 e as
  impressões digitais da malha.
- Antes de cada push: o g++ 13 com `-Wall -Wextra -Wpedantic -Werror -O2` e o
  clang-tidy nos arquivos alterados.
- As tolerâncias são as do design §8: exatas a 1e-12 relativo (1e-9 × a
  diagonal com o desenho transladado para 1e6 e escalado); o offset
  aproximado a 1e-6 × a diagonal da curva.

## Fase 1 — Base

- [x] **T01** A linhagem no `DrawingEdit` (design §4.1, ADR 0015):
  - `Derivation` (Piece, Joined, Bridge) e `DrawingEdit::derived`;
  - `append` concatena as linhagens; `apply` e `revert` as ignoram;
  - `empty()` continua olhando só as entidades e as camadas, porque uma
    linhagem sempre acompanha entidades acrescentadas ou retiradas.

  Arquivos: `src/geom/include/fem/geom/drawing.hpp`, `src/geom/drawing.cpp`,
  `tests/unit/geom/test_drawing.cpp`.
  Cobre: 29, 30, 31.

  Feito em 2026-12-08:
  - `Derivation` tem `operator==`, para os testes.
  - O `append`, além de concatenar, tira a linhagem de uma entidade que a
    edição seguinte retira de vez (uma retirada e devolvida mudada, como
    a peça aparada de novo, fica). Sem isso, um TRIM que divide e depois
    apaga a peça deixaria uma linhagem de uma entidade que não existe.
  - As linhagens podem se encadear num comando (z peça de y, y peça de x).
    A T25 precisa aplicá-las na ordem, sobre os alvos já mudados pelas
    anteriores.
  - Teste novo em `test_drawing.cpp`: a linhagem dobrada com a edição e
    ignorada pelo `apply` e pelo `revert`. 911 testes passam; clang-tidy
    e g++ limpos nos arquivos alterados.
- [x] **T02** As entradas novas da sessão (design §4.3):
  - `Ray`, `InputKind::Pick` e `InputKind::Ray`;
  - `CommandSession::feedPick` e `feedRay`, e na `DraftCommand` as
    versões padrão que recusam (`InvalidInput`), como `feedNumber`;
  - o `EditDefaults` da sessão (a distância do offset, o raio, as
    distâncias do chanfro, as do RECTANG e os números da matriz).

  Testes: um pick ou um raio fora de um pedido que os aceita dá
  `InvalidInput` e não muda o comando.
  Arquivos: `commands.hpp`, `commands.cpp`, `detail/draft_command.hpp`,
  `command_input.hpp`, `tests/unit/geom/test_draw_commands.cpp`.
  Cobre: 14, 15 (a base).

  Feito em 2026-12-08:
  - o `Ray` ficou em `command_input.hpp`, junto do `InputKind`, e não no
    `modify.hpp` do design §5 (que só nasce no T03): o `modify.hpp` o
    inclui de lá;
  - a sessão também recusa um pick de uma entidade que não está no
    desenho;
  - o `Context` ganhou `defaults()`, e a sessão, `editDefaults()` (só
    leitura); o `EditDefaults` tem `operator==`;
  - a entrada dinâmica trata `Pick` e `Ray` como `Text` (sem caixas: o que
    se digita é uma opção), e o `switch` do `drafting_controller` ganhou os
    dois casos; isso tocou `dynamic_input.cpp` e `drafting_controller.cpp`,
    fora da lista de arquivos;
  - testes novos em `test_draw_commands.cpp` (o pick e o raio recusados,
    sem comando e no LINE; os valores iniciais) e em
    `test_dynamic_input.cpp`; 914 testes, clang-tidy e g++ limpos.

## Fase 2 — A geometria da edição (`modify.hpp`)

- [x] **T03** `Similarity` e `transformed` (design §5.1):
  - `rotationZ`, `scaling`, `mirror` (a recusa da linha vertical ou nula);
  - cada forma: pontos, normais, raios, eixos; no espelho, as pontas do
    arco trocadas, os bulges com o sinal trocado, os parâmetros da elipse
    negados;
  - teste: cada forma girada, escalada e espelhada tem os pontos da curva
    (200 parâmetros) sobre a imagem dos da original, e o mesmo tipo;
    também transladada para 1e6.

  Arquivos: `src/geom/include/fem/geom/modify.hpp`, `src/geom/transform.cpp`,
  `tests/unit/geom/test_transform.cpp`.
  Cobre: 05, 09, N01.

  Feito em 2026-12-08:
  - `mirror` devolve `std::optional<Similarity>` e recebe a tolerância
    (nullopt quando os dois pontos estão a menos de tol em XY), em vez da
    `Similarity` do design §4.2: assim a recusa fica na função, e o comando
    só a traduz em `ZeroLength`;
  - no arco, as pontas novas são os ângulos, no `planeFrame` da normal
    nova, das imagens das direções antigas (o referencial novo não é a
    imagem do antigo quando a normal não é +Z); ficam em [0, 2π);
  - na elipse espelhada, os parâmetros −fim e −início são levados a
    [0, 2π) por voltas inteiras (a elipse inteira continua 0 a 2π);
  - testes: 12 formas (no plano XY, inclinadas, pela emenda, com normal
    −Z, a spline fechada), cada uma girada, escalada, encolhida, espelhada
    e girada com deslocamento, perto da origem e em 1e6: o mesmo tipo, as
    201 amostras de cada curva sobre a outra nos dois sentidos, e o
    comprimento vezes s; 918 testes, clang-tidy e g++ limpos.
- [x] **T04** A inserção de nós da NURBS (design §5.2):
  - Boehm em coordenadas homogêneas, até a multiplicidade p;
  - a periódica fechada convertida em aberta presa;
  - teste: os pontos da curva iguais aos da original em 200 parâmetros,
    também racional (o círculo de pesos √2/2) e periódica.

  Arquivos: `src/geom/nurbs_curve.cpp`, `src/geom/curve.hpp` (se o detalhe
  precisar), `tests/unit/geom/test_nurbs_curve.cpp`.
  Cobre: 17.

  Feito em 2026-12-08:
  - duas funções públicas em `curve.hpp`, sobre a `SplineEntity`:
    `insertKnot(spline, u, times)` (Piegl e Tiller A5.1, em coordenadas
    homogêneas relativas ao primeiro ponto, sem passar da multiplicidade
    p) e `clampedPart(spline, a, b)`, a parte sobre [a, b] como spline
    aberta presa, com os mesmos parâmetros; sobre o domínio inteiro, ela é
    a conversão da periódica fechada. O T05 usa a `clampedPart` no
    `pieceOf` da spline;
  - as duas descartam os pontos de passagem, e os pesos vazios continuam
    vazios;
  - testes em `test_nurbs_curve.cpp`: a cúbica racional (perto da origem
    e em 1e6) com um nó novo 1, 2, 3 e 7 vezes, um nó já existente, as
    pontas presas e fora do domínio; o círculo racional (pesos √2/2), que
    continua de raio 1 a 1e-14; a periódica aberta no domínio e partes
    dela e da aberta; os pontos iguais em 201 parâmetros a 1e-13 relativo;
    921 testes, clang-tidy e g++ limpos.
- [x] **T05** `pieceOf` de cada forma (design §5.2):
  - linha, arco, círculo (vira arco), elipse, polilinha (o bulge do trecho
    cortado; a fechada aberta a partir de a), spline (sem os pontos de
    passagem);
  - na fechada, b < a passa pela emenda;
  - teste: a peça coincide com `curveOf(entity)` em [a, b] (pontos densos)
    e tem o tipo esperado.

  Arquivos: `src/geom/entity_piece.cpp`, `tests/unit/geom/test_entity_piece.cpp`.
  Cobre: 17, 29.

  Feito em 2026-12-08:
  - `pieceOf` declarado em `modify.hpp`; recusa (`std::invalid_argument`)
    o ponto, a == b, b < a numa aberta e parâmetros fora do domínio;
  - o arco e a elipse guardam os ângulos e parâmetros novos em [0, 2π);
  - a polilinha usa os vértices exatos quando o corte cai num vértice, e o
    bulge de cada trecho cortado é tan(f · atan(bulge)), com f a fração do
    trecho; sem bulges, a peça não tem bulges;
  - a spline usa a `clampedPart` do T04; pela emenda, as duas partes
    ([a, t1] e [t0, b], esta deslocada de um período) se juntam no ponto
    de controle da emenda, com o nó de multiplicidade p; os parâmetros
    depois da emenda são os da curva mais o período (documentado);
  - o `openAt` da tabela de arquivos do design não foi preciso: `pieceOf`
    com b < a já abre uma fechada;
  - testes em `test_entity_piece.cpp`: linha, círculo inclinado, arco que
    passa de 2π, elipse inteira e parcial, polilinha aberta e fechada (com
    arcos e reta 3D), spline aberta, fechada e o círculo racional; as
    pontas, as 201 amostras nos dois sentidos e o comprimento; 926 testes,
    clang-tidy e g++ limpos.
- [x] **T06** `pickParameter` (design §5.4): o ponto da curva mais próximo
  de um raio, pelos trechos da aproximação e Newton. Teste: raios de vistas
  ortográficas e em perspectiva sobre cada forma, contra o mínimo por busca
  densa.

  Arquivos: `src/geom/trim_extend.cpp`, `tests/unit/geom/test_trim_extend.cpp`.
  Cobre: 14, 15.

  Feito em 2026-12-08:
  - `pickParameter(curve, ray, tol)` em `modify.hpp` (que passou a incluir
    `command_input.hpp` e `curve.hpp`); o raio vale como reta inteira;
  - como o `closestPoint` de 015: as pontas e quebras, os trechos da
    aproximação (flecha 1e-3 da diagonal da caixa) contra a reta como um
    segmento que atravessa a caixa, Newton nos trechos a menos de
    mínimo + 2 flechas, e o empate a menos de tol fica com o menor t (no
    eixo de um círculo, o início);
  - testes: linha, polilinha fechada com arcos, círculo inclinado, arco,
    arco de elipse e spline, cada um com 5 alvos e 3 vistas (de cima,
    ortográfica oblíqua, perspectiva), perto da origem e em 1e6, contra a
    busca densa de 100001 amostras; 928 testes, clang-tidy e g++ limpos.
- [x] **T07** `EdgeSet` e `trimAt` (design §5.4):
  - o `BoxTree` das arestas, a lista ao lado para as mudanças e o refazer
    acima de 1024;
  - os cortes reais em 3D, a sobreposição nas duas pontas, a fusão a
    menos de tol;
  - aberta: uma ou duas peças; fechada: dois cortes ou `OneCutOnClosed`;
    sem corte, `NoCut`;
  - testes: cortes de cada forma com cada forma, a divisão em duas, a
    fechada aberta, as curvas que só se cruzam na vista não cortam.

  Arquivos: `src/geom/trim_extend.cpp`, `tests/unit/geom/test_trim_extend.cpp`.
  Cobre: 14, 16, 17, 18.

  Feito em 2026-12-08:
  - `EdgeSet(edges)`, `update(removed, added)`, `size()`, `pending()` e
    `cutsOf(self, curve, tol)` em `modify.hpp`; os pontos ficam de fora (não
    têm curva); o refazer apaga as arestas mortas;
  - a fusão dos cortes é pela distância entre os pontos (a menos de tol),
    e numa fechada o último corte some se for o primeiro pela emenda;
  - numa aberta, os cortes nas pontas (a menos de tol) não contam: uma
    aresta que só toca a ponta dá `NoCut`, e a aberta fica sempre com uma
    ou duas peças (nunca zero);
  - testes: os cortes de linha, arco, círculo, elipse, polilinha com arco
    e spline entre si, sobre as duas curvas; a linha dividida em duas, as
    pontas, a sobreposição, duas arestas no mesmo ponto, a aresta na
    ponta; as curvas cruzadas só na vista; o círculo (dois cortes, pela
    emenda, um só corte) e o quadrado aberto; as arestas trocadas, ao lado
    e depois de refazer o índice (mais de 1024); 933 testes, clang-tidy e
    g++ limpos.
- [x] **T08** `extendAt` (design §5.4): linha, arco, arco de elipse e o
  trecho da ponta da polilinha (reto e em arco); o limite da reta pela
  caixa; `NoBoundary` e `NotExtendable`. Testes contra os pontos exatos.

  Arquivos: `src/geom/trim_extend.cpp`, `tests/unit/geom/test_trim_extend.cpp`.
  Cobre: 15, 16, 18.

  Feito em 2026-12-09:
  - `extendAt(entity, pick, edges, tol)` em `modify.hpp`; a ponta
    estendida é a mais próxima do clique pelo comprimento ao longo da
    curva (numa polilinha, o parâmetro engana);
  - o caminho de cada ponta é uma curva que começa nela e cresce para
    fora: a reta; o resto do círculo (o arco ao contrário é o do normal
    −n); o resto da elipse (com −n é a mesma, com t → −t); o resto do
    círculo do trecho em arco da polilinha, cujo bulge passa a
    tan(varredura nova / 4);
  - o novo fim é o primeiro corte do caminho (`cutsOf`) a mais de tol da
    ponta; no resto do círculo ou da elipse, um corte na outra ponta não
    conta, porque fecharia a entidade;
  - desvio do design: o limite da reta é a diagonal da caixa das arestas
    e da entidade (novo `EdgeSet::box()`), não a do desenho: nenhuma aresta
    fica fora dela, e `extendAt` não recebe o desenho;
  - um trecho da ponta sem comprimento também dá `NotExtendable`; nenhuma
    aresta, `NoBoundary`;
  - testes contra os pontos exatos: a linha nas duas pontas (a aresta
    atrás e a da ponta não contam), uma aresta longe, a que só cruza na
    vista; o arco nas duas pontas, a aresta pela outra ponta, o arco com
    normal −Z; o arco de elipse com +Z e −Z; a polilinha reta, a ponta
    pelo comprimento e o trecho em arco nas duas pontas; as recusas de
    ponto, círculo, elipse inteira, polilinha fechada e spline; 938
    testes, clang-tidy e g++ limpos.
- [x] **T09** `fenceCrossings` (design §5.4): a superfície entre dois raios,
  paralelogramo na ortográfica e triângulo na perspectiva; as entidades
  cruzadas com o parâmetro, em ordem de desenho. Testes nas duas vistas.

  Arquivos: `src/geom/trim_extend.cpp`, `tests/unit/geom/test_trim_extend.cpp`.
  Cobre: 14, 15.

  Feito em 2026-12-09:
  - `fenceCrossings(drawing, a, b)` em `modify.hpp`; a cerca fica no plano
    dos dois raios: raios paralelos (ortográfica) dão a faixa entre eles,
    e os outros a cunha a partir do olho (α da + β db, α e β ≥ 0), sem
    nada atrás do olho;
  - os cruzamentos são as raízes da distância com sinal ao plano, achadas
    na aproximação (troca de sinal) e refinadas por bisseção; a caixa da
    curva descarta antes o que não chega ao plano; uma curva que só toca a
    cerca não cruza;
  - só as entidades editáveis (visíveis e fora de camadas bloqueadas,
    REQ-017-01), em ordem de desenho, uma vez cada uma: o primeiro
    cruzamento ao longo da cerca, de a para b (depois da primeira aparada
    a entidade muda, e os outros parâmetros não valeriam mais);
  - dois cliques no mesmo raio não fazem cerca (lista vazia);
  - testes: a vista de cima (o círculo pelos dois sentidos da cerca, a
    linha mais alta cruzada pela vista, as camadas oculta e bloqueada, o
    ponto, o círculo tangente), a ortográfica oblíqua e a perspectiva
    (dentro, fora e atrás do olho), contra os parâmetros exatos; 941
    testes, clang-tidy e g++ limpos;
  - o `§` do comentário de `extendAt` (T08) estava gravado em cp1252;
    corrigido para UTF-8.
- [x] **T10** O offset exato de linhas, arcos e círculos (design §5.3): o
  plano da linha com o lado, r ± d, `OnTheCurve`, `Vanishes`,
  `ZeroDistance`, e `offsetThrough`. Testes contra a geometria exata, com a
  linha em 3D.

  Arquivos: `src/geom/offset.cpp`, `tests/unit/geom/test_offset.cpp`.
  Cobre: 10, 11, 13, N01.

  Feito em 2026-12-09:
  - `OffsetError`, `offsetOf(entity, distance, side, tol)` e
    `offsetThrough(entity, through, tol)` em `modify.hpp`;
    `src/geom/offset.cpp` novo;
  - linha: o deslocamento é d vezes a parte unitária de (lado − início)
    perpendicular à linha; o lado sobre a reta (também além das pontas) dá
    `OnTheCurve`;
  - arco e círculo: r + d com o lado (projetado no plano) fora, r − d
    dentro; `Vanishes` com r − d ≤ tol; o lado projetado sobre o círculo
    dá `OnTheCurve` (o design não dizia);
  - `ZeroDistance` para d ≤ tol, negativa ou não finita;
  - o design não previa o ponto: ele não tem offset e dá `Vanishes`
    (REQ-017-13: o offset não existe); uma linha sem comprimento também;
  - Through: a distância é à reta da linha (o offset passa pelo ponto) e,
    no arco e no círculo, a do ponto projetado no plano; o ponto sobre a
    curva dá `OnTheCurve`; nas outras formas, a de `closestPoint`;
  - polilinha, elipse e spline lançam `std::logic_error` até a T11 e a
    T12 (nenhum comando chama o offset ainda);
  - testes: a linha no plano XY e em 3D (paralela, a d, no plano com o
    lado, para o lado), também em 1e6 e com as escalas 1e-3 e 1e3; o
    círculo e o arco num plano inclinado, para fora e para dentro, com o
    lado fora do plano; as recusas; o Through na linha, na linha em 3D e
    no círculo; 945 testes, clang-tidy e g++ limpos.
- [x] **T11** O offset de polilinhas (design §5.3):
  1. o plano (normal, melhor plano, `NotPlanar`);
  2. o offset bruto, os cantos estendidos ou ligados por arco;
  3. a limpeza pelas autointerseções e pela distância à original;
  4. o encadeamento em uma ou mais polilinhas.

  Testes: cantos convexos e côncavos, com arcos, trechos que somem, a
  fechada côncava que se divide em duas, e uma bateria de 200 polilinhas
  aleatórias (semente fixa) em que cada ponto do resultado fica a d da
  original.
  Arquivos: `src/geom/offset.cpp`, `tests/unit/geom/test_offset.cpp`.
  Cobre: 11, 13, N01.

  Feito em 2026-12-09:
  - o offset é feito nas coordenadas 2D do plano (`planeFrame` da normal,
    com origem no primeiro vértice) e volta a 3D com essa normal;
  - o plano: a normal da polilinha se há arcos; senão o melhor plano dos
    vértices (autovetor do menor autovalor da dispersão, orientado como a
    normal da polilinha) ou, com os vértices em linha, o plano com o lado;
    `NotPlanar` com um vértice a mais de tol; o lado sobre a polilinha dá
    `OnTheCurve`; vértices todos num ponto dão `Vanishes`;
  - os cantos: a interseção das curvas suporte mais próxima do vértice
    original; sem interseção, um arco de raio d em volta dele (na volta
    de 180°, por fora). Onde arcos somem entre dois trechos, a ligação sem
    interseção segue os círculos de raio d em volta dos vértices dos arcos
    que somem (o design não dizia; uma reta ali não fica na paralela);
  - a limpeza corta o offset bruto, além das autointerseções, onde ele
    cruza a original e as fronteiras da vizinhança de raio d: as
    paralelas dos dois lados de cada trecho e os círculos de raio d nos
    vértices (com as pontas das sobreposições). Com quinas vivas, só as
    autointerseções não bastam: um trecho pode entrar na vizinhança sem
    cruzar o próprio offset. Cada parte fica toda dentro ou toda fora, e
    é conferida em 1/4, 1/2 e 3/4 (não nas pontas, que ficam exatamente a
    d e falhariam por arredondamento);
  - uma parte que repete outra (onde o offset volta sobre si) fica uma
    vez; as pontas soltas de quinas vivas (uma parte que termina onde nada
    continua quando outra sai da mesma ponta) saem antes do encadeamento;
  - o resultado junta trechos retos em linha e arcos do mesmo círculo;
  - testes: o L e o quadrado por fora e por dentro (também num plano
    inclinado em 1e6), o Through no quadrado; a fenda com meia-volta por
    fora e por dentro e sumindo, o L com concordância que cresce e que
    some (quina viva), a volta de 180°; o haltere que se divide em dois
    quadrados (e por fora fica um); as recusas; os vértices em linha em
    3D; e as 200 polilinhas aleatórias (pontos a ≥ d da original e sobre
    uma paralela ou um círculo de raio d de um vértice). Fora da suíte,
    8000 aleatórias com outras sementes também passaram.
- [x] **T12** O offset aproximado de elipses e splines (design §5.3): a
  normal no plano, a amostragem que dobra até a tolerância, a spline por
  pontos de passagem (fechada se a curva for), a recusa no raio de
  curvatura e no limite de 2¹⁴ amostras. Testes contra a paralela exata
  densa, também uma elipse fina.

  Arquivos: `src/geom/offset.cpp`, `tests/unit/geom/test_offset.cpp`.
  Cobre: 12, 13, N02.

  Feito em 2026-12-09:
  - o plano: o da elipse, ou o melhor plano dos pontos de controle da
    spline (o ajuste da polilinha virou `bestPlane`, comum aos dois;
    `NotPlanar` a mais de tol);
  - o lado: o do ponto mais próximo (`closestPoint`), pelo sinal da
    componente sobre a normal no plano (`OnTheCurve` a até tol);
  - a recusa no raio de curvatura: a maior curvatura do lado, amostrada
    entre as quebras (256 por passo) e refinada por seção áurea; recusa
    com d·κ ≥ 1;
  - os pontos C(t) + d N(t) vão para coordenadas 2D do plano antes de
    `splineThroughPoints` (que achata em Z) e a spline volta ao plano 3D;
  - a conferência de cada intervalo em 1/4, 1/2 e 3/4 (não só no meio),
    a distância à paralela exata pelo pé de Newton na curva original, com
    meta de metade do NFR-017-02 (0,5e-6 da diagonal), para dar margem
    nos pontos densos;
  - o limite de 2¹⁴: o total de amostras e o intervalo mais curto
    (domínio / 2¹⁴), para que uma quina (spline de grau 1, onde a paralela
    salta) seja recusada logo, sem milhares de iterações;
  - testes: a elipse inteira num plano inclinado, também em 1e6, para fora
    e para dentro (d = 1,5 com raio mínimo 1,6; 1,7 dá `Vanishes`); o arco
    de elipse aberto; a elipse fina (razão 0,05, raio mínimo 0,025: para
    fora 0,3, para dentro 0,02, e 0,03 dá `Vanishes`); o Through na elipse;
    a spline aberta dos dois lados e a fechada para fora e para dentro,
    inclinadas; as recusas (`Vanishes` na curva apertada e na quina,
    `OnTheCurve`, `NotPlanar`). A medida: 1000 pontos densos da paralela
    exata até a spline e da spline até a original (|distância − d|), com
    seção áurea em torno de cada mínimo local, e a distância ao plano. O
    pior caso ficou em 0,5 do limite. 953 testes, clang-tidy e g++ limpos.
- [x] **T13** Concordância e chanfro entre duas entidades (design §5.5):
  - o plano comum (`NotCoplanar`), as paralelas (`Parallel`);
  - linha com linha pelos quadrantes dos cliques; com arcos pelas
    paralelas a r; raio 0 até o canto; o chanfro por distâncias e por
    ângulo; `TooLarge`; elipses e splines dão `NotSupported`;
  - a ponta da polilinha como uma das entidades (o trecho do meio dá
    `NotAdjacent`).

  Testes: a tangência (|distância do centro − r| ≤ tol), os quatro
  quadrantes, os ângulos agudos e obtusos, as recusas.
  Arquivos: `src/geom/fillet_chamfer.cpp`, `tests/unit/geom/test_fillet_chamfer.cpp`.
  Cobre: 19, 20, 22, N01.

  Feito em 2026-12-09:
  - as funções `fillet` e `chamfer` em `modify.hpp`; cada entidade vira um
    trecho (linha, arco, ou o trecho da ponta da polilinha, com o centro do
    arco tirado do bulge) nas coordenadas 2D do plano;
  - o plano: o do arco (normais paralelas: |n × nᵢ|·R ≤ tol, centros e
    pontas das linhas a até tol), ou o das duas linhas (a normal com Z ≥ 0);
  - o raio > tol: os centros são todas as interseções das paralelas (linhas
    deslocadas para os dois lados, círculos R ± r), e fica o de pontos de
    contato mais perto dos cliques. O lado mantido de cada entidade é o
    em que ela continua o arco curto (pela tangente na ponta do arco), e
    não o do clique: com o clique entre o canto e o ponto de contato, o
    lado do clique apagaria a parte certa. Os cliques só escolhem o centro;
    nas duas linhas isso dá o quadrante dos cliques;
  - o raio 0 e o chanfro: o canto é a interseção mais perto dos cliques, e
    cada entidade fica do lado do clique; sem interseção, `Parallel` entre
    linhas e `TooLarge` com arcos (também arcos concêntricos com raio > 0);
  - escolhas além do design: o círculo dá `NotSupported` (o REQ-017-19 fala
    em linhas, arcos e trechos de polilinha); o trecho da ponta que teria
    de mover o vértice de dentro dá `NotAdjacent`; uma linha sem
    comprimento dá `TooLarge`; raio, distâncias ou ângulo negativos lançam
    `std::invalid_argument`; a mesma polilinha nas duas escolhas fica para
    o `filletInside` da T14;
  - testes: os quatro quadrantes de duas linhas cruzadas, os ângulos de 30°
    e 120° com as linhas estendidas, o raio 0, a linha com arco e arco com
    arco (centro e pontas exatos, tangência pela distância do centro a cada
    curva), o arco com linha no raio 0, o chanfro por duas distâncias, por
    uma, por ângulo e com distâncias nulas, o trecho reto e o em arco da
    ponta da polilinha (o bulge novo), e as recusas; tudo também num plano
    inclinado a 1e6.
- [x] **T14** Os cantos dentro da polilinha (design §5.5): `filletInside`,
  `filletAll` e `chamferAll`, com a contagem dos curtos, e os cantos do
  RECTANG (recusado se algum não couber). Testes: o bulge do arco
  inserido, os trechos vizinhos, `NotAdjacent`, o retângulo com cantos.

  Arquivos: `src/geom/fillet_chamfer.cpp`, `tests/unit/geom/test_fillet_chamfer.cpp`.
  Cobre: 19, 20, 21, 23.

  Feito em 2026-12-09:
  - acréscimo ao design (§4.2): `chamferInside`, o par de `filletInside`
    para o chanfro entre dois trechos da mesma polilinha, que o §5.5 e o
    REQ-017-21 pedem mas a interface não listava;
  - `filletInside`: os trechos vizinhos (também o último e o primeiro da
    fechada), no plano da normal da polilinha (`NotCoplanar`); o centro é
    o das paralelas (como na T13) cujo arco curto mantém as pontas de
    longe dos dois trechos, com os pontos de contato dentro deles, o mais
    perto do vértice; o vértice vira dois, com a peça do arco no meio
    (bulge tan(varredura/4), com o sinal da volta), e um trecho em arco
    fica no seu círculo (o bulge da parte que resta). Raio 0 deixa a
    polilinha como está;
  - `chamferInside`: só trechos retos (`NotSupported`), a primeira distância
    sobre o trecho escolhido primeiro; não precisa de plano (serve na
    polilinha 3D); `TooLarge` quando a distância passa do trecho;
  - `filletAll` e `chamferAll`: os cantos entre dois trechos retos no plano
    da normal; os colineares ficam como estão e não contam. Dois cantos
    cujos cortes se sobrepõem num trecho contam os dois como curtos (a
    regra simétrica; o AutoCAD não diz qual faria). A primeira distância do
    chanfro vai sobre o trecho antes do canto;
  - o trecho consumido inteiro sai da polilinha (o retângulo com o raio
    igual à metade do lado menor perde esses lados);
  - o RECTANG: o retângulo passa por `filletAll` ou `chamferAll`, e a
    recusa quando `tooShort > 0` fica no comando (T21), sem função nova;
  - testes: o L nas duas ordens dos trechos e na volta contrária (bulge
    negativo), o canto no primeiro vértice da fechada, o trecho consumido,
    a linha com o trecho em arco (o centro exato, a tangência, o bulge do
    resto do arco), o chanfro por distâncias, por ângulo e na polilinha 3D,
    as recusas, e o retângulo com raio 1, com 3 (metade do lado) e com 3,5
    (os quatro curtos), com chanfro, a escada de trecho curto e os cantos
    colineares e com arcos deixados de lado.
- [x] **T15** [P] As colocações das matrizes (design §5.6): retangular com
  níveis e polar com e sem Rotate (o ponto de referência da seleção), Δ
  para 360° e para os outros ângulos. Testes contra as posições exatas.

  Arquivos: `src/geom/array_join.cpp`, `tests/unit/geom/test_array_join.cpp`.
  Cobre: 24, 25.

  Feito em 2026-12-09:
  - `placements` (retangular e polar) em `modify.hpp`, como no design §4.2;
    `array_join.cpp` recebe a T16 depois;
  - a retangular: as colunas primeiro, depois as linhas e os níveis; a
    primeira é a identidade;
  - a polar: a volta inteira quando |ângulo| = 2π (a menos de 1e-12);
    cada ângulo é k·Δ (não somado), para não acumular erro; com um item,
    só a original; sem Rotate, a cópia só translada, pelo giro do ponto de
    referência;
  - contagens abaixo de 1 e ângulo não finito lançam
    `std::invalid_argument` (o comando pede números válidos); o limite de
    1 000 000 de entidades fica no comando (T22), que conhece a seleção;
  - testes: a retangular 3 × 2 × 2 com espaçamento negativo, também em 1e6,
    e o padrão de um nível; a polar inteira nos dois sentidos, a parcial de
    −90° com quatro itens, um item só, e sem Rotate (o ponto de referência
    gira e outro ponto anda igual); as recusas.
- [x] **T16** [P] `exploded` e `joined` (design §5.6):
  - a polilinha em linhas e arcos (a soma dos comprimentos igual);
  - a cadeia pelas pontas, os ramos pela ordem da seleção, a linha, o
    arco, o círculo, a polilinha aberta, fechada e 3D, o plano com arcos,
    `leftOut`.

  Arquivos: `src/geom/array_join.cpp`, `tests/unit/geom/test_array_join.cpp`.
  Cobre: 26, 27, 28.

  Feito em 2026-12-09:
  - `exploded`: uma linha ou um arco por trecho (também o de fechamento),
    os arcos no plano da normal da polilinha e anti-horários em torno
    dela (o trecho horário vai do fim para o começo), o centro pelo bulge;
    os trechos sem comprimento saem;
  - `joined(drawing, ids)`, com a tolerância do desenho:
    - a cadeia começa na primeira linha, arco ou polilinha aberta da
      seleção e cresce primeiro pelo fim, depois pelo começo, sempre com a
      primeira entidade livre (na ordem da seleção) que toca a ponta,
      virada se preciso, até fechar;
    - o plano: o do primeiro arco; uma entidade com arcos que chega a uma
      cadeia sem arcos entra só se o plano dela contém a cadeia;
    - a forma: linhas colineares no mesmo sentido dão uma linha; arcos do
      mesmo círculo (também com a normal oposta) no mesmo sentido dão um
      arco, ou um círculo se fecharem; o resto dá uma polilinha (a normal
      do plano dos arcos, senão a da primeira polilinha usada, senão Z);
    - `used` começa pela entidade que fica com o ID; `leftOut` traz as que
      não entram (círculo, elipse, spline, ponto, polilinha fechada, linha
      sem comprimento, ID fora do desenho) e as que sobraram;
    - `std::nullopt` quando nada se junta (menos de duas na cadeia);
  - testes: o rasgo com um trecho nulo, num plano inclinado (a soma dos
    comprimentos, o centro e as pontas do arco), o trecho horário; no JOIN,
    as linhas colineares com uma invertida, o L aberto e o quadrado fechado,
    os arcos em arco e em círculo (também com a normal oposta), a polilinha
    com arco e linha (a linha fora do plano fica de fora), a cadeia 3D sem
    arcos, o ramo pela ordem da seleção e o que fica de fora.
- [x] **T17** `gripsOf` e `stretchGrip` (design §5.7): os grips de cada
  forma e o esticar de cada um (o arco pelo ponto do meio, o raio pelo
  quadrante, os eixos da elipse com a troca acima de 1, a spline por
  ponto de passagem e de controle); as recusas mantêm a entidade.

  Arquivos: `src/geom/grips.cpp`, `tests/unit/geom/test_grips.cpp`.
  Cobre: 34.

  Feito em 2026-12-09:
  - `Grip`, `gripsOf` e `stretchGrip` em `modify.hpp` (que agora inclui
    `construction.hpp` pelo `Constructed`), como no design §4.2 e §5.7;
  - os índices: as pontas 0 (começo) e 1 (fim); os quadrantes do círculo
    nos eixos x, y, −x, −y de `planeFrame(normal)`; as pontas dos eixos da
    elipse +maior, +menor, −maior, −menor (o menor em normal × maior, como
    a `EllipseCurve`); a spline fechada sem os `degree` pontos repetidos;
  - decisões além do design:
    - o ponto novo da ponta do arco é projetado no plano dele, e o arco
      refeito por `arcThreePoints` fica com a normal original (se a
      construção virar a normal, os ângulos são trocados);
    - o quadrante e as pontas dos eixos usam a distância no plano;
    - a elipse troca os eixos também quando a ponta do maior o encolhe
      abaixo do menor, não só quando o menor cresce; na troca os
      parâmetros voltam π/2, e o arco de elipse fica com os mesmos
      parâmetros sobre os eixos esticados;
    - o ponto de controle de 0 a `degree − 1` da spline fechada move também
      a sua repetição no fim;
    - a ponta da linha ou o vértice da polilinha sobre o vizinho dão
      `Coincident`; o grip que a entidade não tem lança
      `std::invalid_argument`;
    - o ponto de passagem refaz a spline por `splineThroughPoints`, que
      achata no Z do primeiro ponto como na criação (016);
  - testes: os grips de cada forma, e o esticar de cada um: o ponto, a
    ponta e o meio da linha, o vértice com bulges, os centros, o quadrante
    (a altura não conta), a ponta do arco num plano inclinado (passa pelo
    meio antigo e pela outra ponta, a normal fica), a elipse (o maior
    girado, o menor, a troca com o arco de elipse), a spline pelo ponto de
    passagem e pelo de controle da fechada, e as recusas.

## Fase 3 — Os comandos

Cada comando entra com o nome e o atalho em `command_input.cpp`, os
pedidos, as opções e as mensagens nos enums (design §4.3), a
pré-visualização e os testes de sequência em
`tests/unit/geom/test_modify_commands.cpp`: as opções, Enter, Esc, um passo
de desfazer com os IDs restaurados, as camadas bloqueadas de fora
(`LockedSkipped`), a camada das entidades novas e a linhagem.

- [x] **T18** ROTATE, SCALE e MIRROR (design §5.1):
  - Reference e Copy; o número ou o ponto nos pedidos de ângulo, fator e
    comprimento;
  - o MIRROR com Yes no lugar (os mesmos IDs) e com No como cópias.

  Arquivos: `src/geom/modify_commands.cpp`, `commands.hpp`,
  `command_input.cpp`, `tests/unit/geom/test_modify_commands.cpp`,
  `tests/unit/geom/test_command_input.cpp`.
  Cobre: 01, 02, 03, 04, 05, 06, 07, 08, 40.

  Feito em 2026-12-09:
  - `CommandName` ganhou Rotate, Mirror e Scale (RO, MI, SC, depois dos de
    005 e 016 na ordem do Tab); os pedidos, as opções (Reference, Copy,
    Yes, No) e as mensagens (`EntitiesRotated`, `EntitiesScaled`,
    `EntitiesMirrored`) entraram nos enums;
  - os três comandos são uma máquina de estados em `modify_commands.cpp`;
    o filtro das camadas bloqueadas e a busca das entidades do MOVE viraram
    `detail::keepEditable` e `detail::entitiesOf`, usados pelos dois;
  - decisões além do design:
    - o segundo ponto da referência usa o pedido `SecondPoint` de hoje;
    - no SCALE, um ponto dá a distância 3D ao ponto base (e os dois pontos
      da referência a distância 3D entre eles), porque a escala é
      uniforme nas três direções; no ROTATE, o ângulo polar no plano XY;
    - o fator, o comprimento de referência ou o novo comprimento ≤ tol dão
      `ZeroLength` e o pedido fica; o MIRROR com a linha sem comprimento
      em XY também;
    - Enter antes do valor encerra sem mudar nada; no EraseSource, Enter é
      No;
  - `drafting_controller.cpp` ganhou os textos (`tr()`) dos pedidos, das
    opções e das mensagens novos, para o `switch` cobrir os enums; o menu
    Modify fica para a T27 da Fase 5;
  - testes: as sequências de cada comando com pedidos e tipos de entrada,
    a pré-visualização, o número e o ponto, Reference por número e por dois
    pontos, Copy (as cópias novas na camada e com a cor das originais, sem
    linhagem), Yes e No (e Enter), as recusas mantendo o pedido, Esc e
    Enter sem mudança, as camadas bloqueadas, e um passo de desfazer com os
    IDs de volta; os nomes e os atalhos em `test_command_input.cpp`.
- [x] **T19** OFFSET (design §5.3): a distância repetida (`EditDefaults`),
  Through, Erase (a primeira peça com o ID, as outras com Piece), o pick e
  o lado, a pré-visualização com o cursor como lado, as recusas mantendo o
  pedido.

  Arquivos: `src/geom/offset_commands.cpp`, `tests/unit/geom/test_modify_commands.cpp`.
  Cobre: 02, 03, 10, 13.

  Feito em 2026-12-10:
  - `CommandName::Offset` (O), os pedidos `OffsetDistance`, `OffsetObject`,
    `OffsetSide` e `ThroughPoint`, as opções Through e Erase, e as
    mensagens `OffsetCreated`, `OffsetVanishes`, `NotPlanar` e `OnTheCurve`
    (a `ZeroDistance` usa a `ZeroLength` de hoje); os textos no
    `drafting_controller.cpp`;
  - decisões além do design:
    - o pedido `ThroughPoint` (não estava na tabela do §4.3) no lugar do
      `OffsetSide` com Through, para o texto dizer "pelo ponto";
    - a distância aceita dois pontos (o segundo pelo `SecondPoint`, a
      distância 3D entre eles), e Enter usa a da última vez;
    - Erase pergunta Yes/No pelo `EraseSource` do MIRROR e volta à
      distância; a resposta vale até o fim do comando e não fica no
      `EditDefaults`;
    - a entidade de camada bloqueada ou invisível não é aceita no pick
      (`LockedSkipped` com 1) e o pedido da entidade fica;
    - Through vale até uma distância ser dada de novo;
  - testes em `test_modify_commands.cpp`: a linha com a distância digitada
    e repetida (os pedidos, os tipos de entrada, a pré-visualização com o
    cursor como lado, a camada e a cor, sem linhagem, um passo de
    desfazer, a distância no `EditDefaults`), Enter com a última
    distância, a distância por dois pontos, Through no círculo, Erase no
    círculo (o mesmo ID) e numa polilinha que se divide em duas (a segunda
    com Piece), as recusas voltando ao pedido da entidade, e a camada
    bloqueada; o nome e o atalho em `test_command_input.cpp`.
- [x] **T20** TRIM e EXTEND (design §5.4): as arestas (Enter: todas as
  visíveis, com as bloqueadas), o pick, Fence com os dois raios, Undo
  dentro do comando, os avisos, as peças com Piece; o comando inteiro como
  um passo.

  Arquivos: `src/geom/trim_commands.cpp`, `tests/unit/geom/test_modify_commands.cpp`.
  Cobre: 01, 14, 15, 17, 18.

  Feito em 2026-12-10:
  - `CommandName::Trim` (TR) e `Extend` (EX); os pedidos `TrimObject`,
    `ExtendObject`, `FenceFirst` e `FenceSecond` (as arestas são o
    `SelectObjects`), a opção Fence (o Undo é o de hoje), e as mensagens
    `EntitiesTrimmed`, `EntitiesExtended`, uma por `TrimError` (`NoCut`,
    `OneCutOnClosed`, `NotExtendable`, `NoBoundary`) e `NothingToUndo`; os
    textos no `drafting_controller.cpp`;
  - um comando para os dois em `trim_commands.cpp`: o `EdgeSet` é montado
    ao confirmar as arestas e segue cada edição (e cada Undo);
  - decisões além do design:
    - só seguem como arestas as entidades que já eram (e as peças novas
      delas): uma entidade aparada que não foi escolhida não vira aresta;
    - a cerca inteira é um passo para o Undo; numa cerca, as entidades
      usam as arestas de antes dela; se nenhuma muda, a mensagem é a da
      primeira recusa (ou `NothingSelected` se nada cruza);
    - Enter num pedido da cerca volta ao pedido da entidade;
    - uma seleção feita antes do comando vale como as arestas;
    - a entidade de camada bloqueada ou invisível clicada dá
      `LockedSkipped` com 1, e o ponto dá `NoCut` ou `NotExtendable`;
  - testes em `test_modify_commands.cpp`: o TRIM com as arestas escolhidas
    (a parte do meio com Piece, a ponta sem peça, `NoCut`, a aparada que
    não vira aresta), o Undo dentro do comando e `NothingToUndo`, o Enter
    com todas as arestas visíveis e as bloqueadas cortando sem serem
    aparadas, o círculo com dois cortes (fica a parte longe do clique) e
    com um (`OneCutOnClosed`), o EXTEND até o limite com `NoBoundary` e
    `NotExtendable`, um passo de desfazer, e a cerca no TRIM (com Undo) e
    no EXTEND; os nomes e atalhos em `test_command_input.cpp`.
- [x] **T21** FILLET, CHAMFER e o RECTANG com cantos (design §5.5): Radius,
  Distance, Angle e Polyline; os dois picks; a ponte na camada da primeira
  com Bridge; os cantos curtos contados; Fillet e Chamfer no primeiro
  canto do RECTANG.

  Arquivos: `src/geom/offset_commands.cpp`, `src/geom/draw_commands.cpp`,
  `tests/unit/geom/test_modify_commands.cpp`, `tests/unit/geom/test_draw_commands.cpp`.
  Cobre: 02, 19, 20, 21, 22, 23.

  Feito em 2026-12-10:
  - o `CornerCommand` (FILLET F, CHAMFER CHA) em `offset_commands.cpp`:
    FirstObject e SecondObject (picks), Radius (FilletRadius), Distance
    (ChamferFirst, ChamferSecond: Enter dá a primeira), Angle
    (ChamferLength, ChamferAngle em graus) e Polyline (PolylineObject); os
    valores ficam no `EditDefaults`, e Enter num valor mantém o atual;
  - acréscimos ao design (§4.3): os pedidos `PolylineObject`,
    `ChamferLength` e `ChamferAngle`, que a tabela não nomeava; as opções
    `Polyline`, `Distance`, `Fillet` e `Chamfer`; as mensagens
    `NotCoplanar`, `Parallel`, `TooLarge`, `NotSupported`, `NotAdjacent`
    (as recusas de `CornerError`), `CornersTooShort` e, para a Polyline,
    `CornersFilleted` e `CornersChamfered` com o número feito;
  - escolhas além do design: o comando termina com o canto feito (como no
    AutoCAD, sem Multiple); uma recusa volta a pedir o primeiro objeto; a
    mesma entidade nas duas escolhas, se não for polilinha, dá
    `NotAdjacent`; a polilinha nas duas vai para `filletInside` ou
    `chamferInside` pelo trecho de cada clique; valores negativos dão
    `InvalidInput`; a ponte tem a camada e a cor da primeira;
  - o RECTANG: Chamfer (C) e Fillet (F) no FirstCorner; um raio zera o
    chanfro e um chanfro zera o raio; os cantos também na
    pré-visualização (sem fantasma quando não cabem), e um ponto num pedido
    de valor dá `InvalidInput`;
  - testes: o L com raio 2 (pontas, centro, a ponte na camada da primeira,
    Bridge das duas, um passo de desfazer, o raio lembrado), o raio 0 até
    o canto, os dois trechos da polilinha, a Polyline com 4 cantos e com
    os 4 curtos, as recusas (paralelas, a mesma linha, o círculo, a
    camada travada, o raio grande), o CHAMFER por distâncias e por ângulo,
    o arco recusado e a Polyline; o RECTANG com raio 1, com metade do lado,
    recusado quando não cabe e com chanfro; os nomes em
    `test_command_input.cpp`.
- [x] **T22** ARRAYRECT e ARRAYPOLAR (design §5.6): os pedidos com os
  valores repetidos, a célula por dois pontos, os padrões, a
  pré-visualização limitada a 2 000 entidades, `TooManyCopies`, as cópias
  na camada da original e sem linhagem.

  Arquivos: `src/geom/modify_commands.cpp`, `tests/unit/geom/test_modify_commands.cpp`.
  Cobre: 02, 03, 24, 25.

  Feito em 2026-12-10:
  - o `ArrayCommand` em `modify_commands.cpp`: ARRAYRECT (AR) pede
    Columns, ColumnSpacing, Rows, RowSpacing, Levels e LevelSpacing;
    ARRAYPOLAR (AP) pede ArrayCenter, Items, FillAngle (graus; um ponto dá
    o ângulo polar a partir do centro) e RotateItems (Yes, No); Enter
    mantém o valor do `EditDefaults`, que recebe os valores da matriz
    feita;
  - a célula: um ponto no ColumnSpacing é o primeiro canto, e o outro
    (pedido `OtherCorner`, o do RECTANG) dá dx e dy; então RowSpacing não é
    pedido; uma célula sem largura ou altura dá `ZeroLength`;
  - acréscimos ao design (§4.3): os pedidos e as mensagens `ArrayCreated`
    (o número de cópias) e `TooManyCopies` que a tabela nomeava entram nos
    enums;
  - escolhas além do design: as contagens são inteiros ≥ 1 (Items ≥ 2,
    como no AutoCAD), senão `InvalidInput`; espaçamento nulo dá
    `ZeroLength` (cópias umas sobre as outras), negativo vale; um ângulo
    nulo ou de mais de 360° dá `BadAngle`; LevelSpacing só é pedido com
    mais de um nível; o limite de 1 000 000 é verificado a cada contagem
    com as já dadas, e a recusa pede a mesma contagem de novo; a
    pré-visualização mostra a matriz com os valores atuais desde o
    primeiro pedido (com o cursor na célula e no ângulo); a seleção passa
    por `keepEditable`, como nos outros comandos de edição;
  - testes: a retangular 3 × 2 × 2 com espaçamento negativo (as posições,
    a camada e a cor das cópias, sem linhagem, um passo de desfazer, os
    valores lembrados), Enter com um nível, a célula por dois pontos, o
    limite de 2 000 fantasmas, `TooManyCopies`; a polar de −90° com quatro
    itens com e sem Rotate (o centro da caixa da seleção), os padrões e o
    ângulo por um ponto, e as recusas; os nomes em `test_command_input.cpp`.
- [x] **T23** EXPLODE e JOIN (design §5.6): as polilinhas explodidas com a
  primeira peça no ID e Piece nas outras; o JOIN com o ID da primeira
  escolhida, Joined, e as mensagens das que ficaram de fora.

  Arquivos: `src/geom/modify_commands.cpp`, `tests/unit/geom/test_modify_commands.cpp`.
  Cobre: 26, 27, 28, 29, 30.

  Feito em 2026-12-10:
  - o `ExplodeJoinCommand` em `modify_commands.cpp`: EXPLODE (X) e JOIN
    (J) pedem Select objects e terminam com Enter, ou na hora com a
    seleção feita antes; a seleção passa por `keepEditable`;
  - EXPLODE: cada polilinha vira as peças de `exploded`, com a camada e a
    cor dela, a primeira com o ID e as outras com `Piece`; as outras
    entidades ficam como estão e são contadas (`NotExploded`); `Exploded`
    diz quantas polilinhas foram explodidas;
  - JOIN: o resultado de `joined` fica com o ID, a camada e a cor da
    entidade que o `joined` mantém (a primeira escolhida que entra na
    cadeia), e as outras saem com `Joined`; `Joined` diz quantas foram
    juntadas e `JoinLeftOut` quantas ficaram de fora; sem cadeia, nada
    muda (`Joined` 0 e todas de fora);
  - o aviso das atribuições diferentes (REQ-017-30) fica no `app`, onde
    estão os alvos (T25);
  - testes: a polilinha com arco (a primeira peça no ID, o arco com
    Piece, a camada e a cor, um passo de desfazer), o retângulo escolhido
    antes, nenhuma polilinha; o JOIN de linhas colineares com o ID da
    primeira escolhida e o círculo de fora, linha com arco em polilinha,
    nada que se junte e a camada travada; os nomes em
    `test_command_input.cpp`.
- [x] **T24** Os grips na sessão (design §5.7): `startGrip`, `gripActive`,
  o `GripCommand` com os cinco modos por Espaço ou Enter, os grips
  coincidentes esticados juntos, Copy, Base point, Esc sem mudar nada, um
  passo por edição.

  Arquivos: `src/geom/grip_command.cpp`, `commands.cpp`,
  `tests/unit/geom/test_grips.cpp`.
  Cobre: 33, 34, 35, 36, 37.

  Feito em 2026-12-10:
  - `CommandSession::startGrip(selection, grip)` e `gripActive()`: o
    `GripCommand` (`grip_command.cpp`) roda como um comando, sem
    `CommandName` (o `activeCommand` fica vazio e Enter depois dele não
    repete nada); sem grip de uma entidade editável no ponto, nada começa;
  - os pedidos `GripStretch`, `GripMove`, `GripRotate`, `GripScale` e
    `GripMirror`, e as opções `BasePoint` (B) e `Exit` (X), novos nos
    enums; Copy (C) e Reference (R) são os de hoje, e Reference usa os
    pedidos do ROTATE e do SCALE;
  - esticar move cada grip coincidente pelo deslocamento da base ao ponto
    (com Base point, a base muda e o grip anda o mesmo vetor); uma
    construção recusada mostra a mensagem e continua pedindo; com Copy,
    as cópias são das entidades esticadas;
  - Enter passa ao modo seguinte; depois de uma cópia, Enter termina; fora
    do modo (Base point, Reference), Enter volta ao pedido do modo; Esc
    (o `cancel` da sessão) não muda nada além das cópias já feitas;
  - testes: as duas linhas do nó esticadas juntas e a terceira não
    escolhida parada, um passo de desfazer, nenhum grip no ponto, Esc, a
    recusa, a camada travada, os cinco modos por Enter com as opções,
    mover, girar, escalar com Reference e espelhar a seleção inteira,
    Copy até Enter e Base point.

## Fase 4 — Os alvos do modelo

- [x] **T25** `setup::followEntities` (design §5.8): Piece, Joined e Bridge
  sobre itens de cada tipo, a ordem dos IDs, os avisos (`lostAssignments`,
  `endDetails`), e o `apply` e o `revert` da `DocumentEdit` que voltam o
  documento.

  Arquivos: `src/setup/include/fem/setup/follow_entities.hpp`,
  `src/setup/follow_entities.cpp`, `tests/unit/setup/test_follow_entities.cpp`.
  Cobre: 29, 30, 31, 32.

  Feito em 2026-12-10:
  - `followEntities` como no design §4.4, com as derivações na ordem dada
    (uma derivação vê o resultado das anteriores) e cada item mudado uma
    vez na `DocumentEdit`, na ordem do documento;
  - escolhas além do design: `lostAssignments` só traz absorvidas com
    itens próprios (uma sem atribuição nada perde, como diz o comentário
    do §4.4); cada ID é relatado uma vez; o `FollowReport` ganhou
    `empty()`;
  - testes: duas peças no fim das entidades da barra e da ligação, o apoio
    de outra entidade parado, `endDetails`; o JOIN com a absorvida que
    tinha a carga e a de outra barra relatadas e a sem itens não; os
    mesmos itens sem aviso; a ponte nos itens das duas; nenhum alvo dá a
    edição vazia; `apply` e `revert` voltam os alvos.

## Fase 5 — `render` e `app`

- [x] **T26** O viewport (design §4.5):
  - `MouseMode::PickEntity`, com `entityPicked(id, ray)`, e `rayAt(pixel)`;
  - `markersOf` pelos `gripsOf`, o grip quente cheio;
  - sem comando, `gripClicked(point)` a menos da abertura de um grip de
    uma entidade editável selecionada.

  Testes do `render`: o raio de um pixel nas duas projeções, o pick com o
  raio, o clique num grip e fora dele.
  Arquivos: `src/render/viewport.*`, `src/render/selection_overlay.cpp`,
  `src/render/drawing_detail.*`, `tests/unit/render/…`.
  Cobre: 14, 33.

  Feito em 2026-12-10:
  - `DrawingPicker::gripAt` (o grip de uma entidade editável da seleção a
    menos da tolerância, o mais perto do cursor e depois da câmera) e
    `render::rayAt(camera, pixel)`, funções sem Qt, testadas; o
    `Viewport` usa as duas;
  - `MouseMode::PickEntity`: o clique emite `entityPicked(id, ray)` com a
    entidade do `DrawingPicker::pick`; um clique no vazio é ignorado;
  - no modo Select, sem comando pedindo objetos, um clique (sem arrastar)
    num grip da seleção emite `gripClicked(ponto)` em vez de selecionar;
  - `markersOf` são os pontos de `gripsOf` (o ponto ganha marcador, a
    linha o meio, o círculo os quadrantes, a elipse as pontas dos eixos);
    o grip quente (`Viewport::setHotGrip`) é desenhado em vermelho, sem a
    cor de seleção; os quadrados já eram cheios, então "cheio" virou "na
    cor própria";
  - testes do `render`: o raio de um pixel passa pelo ponto desenhado ali
    nas duas projeções, o pick da parte de uma linha pelo raio, o clique
    no meio e no vértice da seleção, fora dos grips e numa entidade não
    escolhida; os marcadores pelos grips.
- [x] **T27** Os comandos no `app`:
  - o menu Modify com Rotate, Mirror, Scale, Offset, Trim, Extend, Fillet,
    Chamfer, Array (Rectangular, Polar), Explode e Join;
  - os textos dos pedidos, opções e mensagens novos por `tr()`;
  - o `DraftingController` com o pick, o raio da cerca e os grips (Espaço e
    Enter vão à sessão durante um grip).

  Testes do `app`: cada ação do menu começa o comando; os textos de todos
  os IDs novos existem.
  Arquivos: `src/app/drafting_controller.*`, `src/app/main_window.cpp`,
  `tests/unit/app/…`.
  Cobre: 33, 40.

  Feito em 2026-12-10:
  - menu Modify: Rotate, Mirror, Scale, Offset | Trim, Extend, Fillet,
    Chamfer | Array (Rectangular, Polar), Explode, Join, depois de Move,
    Copy e Erase; os textos dos menus traduzidos no `femapp_pt_BR.ts`;
  - `DraftingController`: o modo do viewport segue o `InputKind` (Pick dá
    `PickEntity`, Ray dá `PickPoint` e o clique vai como `rayAt` para a
    cerca); `entityPicked` vai para `feedPick`; `gripClicked` sem comando
    inicia o `startGrip` com a seleção, mostra o grip quente e, ao fim, a
    seleção fica (como no AutoCAD); Espaço e Enter já iam para a sessão;
  - testes do app: todo ID novo de prompt, mensagem e opção tem texto; o
    menu e cada ação iniciam o comando; um TRIM pelo clique no viewport,
    desfeito; um grip clicado estica a linha num passo do desfazer e a
    seleção fica; fora dos grips nada começa.

- [x] **T28** O passo composto e os avisos (design §4.5, §5.8):
  - `setFollowTargets` ligado ao `ModelController::followEntities`;
  - o `DrawingUndoCommand` pai com o filho do documento quando há
    linhagem;
  - o relatório na linha de comando e no console.

  Teste (`test_drafting_edit.cpp`, a AC-6): o pórtico com seção, apoio e
  carga numa barra; TRIM no meio, EXPLODE e JOIN pela sessão; as
  atribuições nas peças; desfazer e refazer três vezes voltam o desenho e o
  documento; a análise das peças igual à da barra inteira; o projeto salvo
  depois das edições continua na versão 2.
  Arquivos: `src/app/drawing_undo_command.hpp`, `src/app/drafting_controller.*`,
  `src/app/model_controller.*`, `src/app/main_window.cpp`,
  `tests/unit/app/test_drafting_edit.cpp`.
  Cobre: 29, 30, 31, 32, 37, 39.

  Feito em 2026-12-10:
  - `DraftingController::setFollowTargets` recebe as derivações e o
    `QUndoCommand` pai; o `MainWindow` liga a ele o
    `ModelController::followEntities`, que põe o `DocumentUndoCommand`
    como segundo filho quando algum alvo muda. Uma edição sem linhagem
    continua um `DrawingUndoCommand` sozinho;
  - o relatório vai para o histórico da linha de comando (o console), com
    os IDs: as entidades do JOIN que perderam atribuições e as barras
    divididas com detalhes de ponta;
  - o teste ficou em `tests/unit/app_widgets/test_drafting_edit.cpp`, não em
    `tests/unit/app`: o `DraftingController` precisa do viewport e da linha
    de comando, que só o `test_app_widgets` monta. Ele cobre o pórtico com
    seção, apoios e carga distribuída na viga (uma polilinha de dois vãos).
    O EXPLODE põe o segundo vão na seção e na carga, e a análise das peças
    é igual à da viga inteira (1e-9 relativo, nó a nó). O JOIN tira o vão
    dos alvos sem aviso. Duas linhas cortam o pilar, e o TRIM do meio dele
    põe a peça de cima na seção. Desfazer e refazer, três vezes, voltam o
    desenho (por ID: o desfazer devolve a entidade ao fim da lista) e os
    alvos a cada passo. O projeto salvo segue na versão 2 e é lido de
    volta. Outro caso: o JOIN de uma reta sem itens com uma barra avisa com
    o ID da barra;
  - a comparação da análise foi feita no EXPLODE: o TRIM do meio tira um
    trecho da barra e muda a estrutura, então ali se conferem os alvos.

## Fase 6 — Medidas, roteiro e documentação

- [x] **T29** Os benchmarks em Release, o melhor de três:
  - `bench_drafting`: o clique do TRIM e do EXTEND com todas as arestas nos
    100 mil trechos (o `EdgeSet` montado fora da medida e também dentro);
    a matriz 100 × 100 de um vão de 10 entidades, com o `apply`;
  - o snap de antes (NFR-016-01) sem piora;
  - os números registrados aqui.

  Arquivos: `tests/perf/bench_drafting.cpp`.
  Cobre: N03, N04.

  Feito em 2026-12-10, Release, MSVC, Windows 11, o melhor de três:

  | Benchmark | Medida | Agora | Limite |
  |-----------|--------|-------|--------|
  | `bench_drafting` (100 mil retas) | snap por movimento, modos padrão | 2,53 ms (016: 2,23) | 5 ms |
  | | todos os modos, com ponto anterior | 2,57 ms (016: 2,31) | 5 ms |
  | | `EdgeSet` de todas as arestas | 70,4 ms | — |
  | | clique do TRIM (`trimAt`, `EdgeSet` montado antes) | 0,008 ms | 100 ms |
  | | clique do EXTEND (`extendAt`, idem) | 7,67 ms | 100 ms |
  | | TRIM pela sessão: Enter (monta o `EdgeSet`) e o 1º clique | 110,2 ms | — |
  | | TRIM pela sessão: cada clique seguinte, aplicado | 15,6 ms | 100 ms |
  | | EXTEND pela sessão: Enter e o 1º clique | 114,4 ms | — |
  | | EXTEND pela sessão: cada clique seguinte, aplicado | 23,3 ms | 100 ms |
  | | ARRAYRECT 100 × 100 de 10 entidades (100 mil), feita e aplicada | 37,8 ms | 2 s |
  | | o desfazer e o refazer dela | 9,5 ms e 7,8 ms | — |
  | `bench_drafting --mixed` | snap por movimento, modos padrão | 3,72 ms (016: 3,45) | 5 ms |
  | | todos os modos, com ponto anterior | 4,80 ms (016: 4,42) | 5 ms |

  - Os cliques ficam bem abaixo de 100 ms. O Enter que escolhe todas as
    arestas monta o `EdgeSet` (cerca de 95 ms na sessão, com as curvas de
    100 mil entidades) uma vez por comando. Somado ao primeiro clique, dá
    110 a 120 ms. Fica registrado: o limite fala de cada clique, e o Enter
    é um passo à parte.
  - O snap não mudou desde a 016 (`point_resolver.cpp` sem commits na 017);
    a diferença de 7 a 13% para a T38a é a variação da máquina nesta
    rodada, e todos ficam abaixo de 5 ms. A folga do misto com todos os
    modos continua pequena, como a 016 registrou.
  - A primeira medida mostrou dois avisos do MSVC no Release (C4459 em
    `array_join.cpp` e C4456 em `offset.cpp`, nomes que escondem outros);
    corrigidos.
- [ ] **T30** [M] Roteiro manual (AC-8):
  - editar um pórtico com todos os comandos novos pelo mouse, pela linha
    de comando e pela entrada dinâmica;
  - TRIM e EXTEND num pórtico 3D, com a cerca;
  - os grips nos cinco modos, com Copy, e os nós ligados que seguem
    juntos;
  - as camadas bloqueadas intocadas;
  - malhar e analisar depois das edições, e os avisos das atribuições.

  Cobre: 01 a 40.

  Adiado em 2026-12-10, como os roteiros da 009 à 016: fica para a sessão
  de testes manuais, registrado no roadmap (pendências). A feature segue em
  `implementando` até ele.
- [x] **T31** A documentação:
  - `architecture.md`: §3a com a edição, os grips e a linhagem; §3c com o
    `followEntities`; §5 com o menu Modify, o pick e o passo composto;
  - o README com os comandos novos e os grips.

  Arquivos: `specs/architecture.md`, `README.md`.

  Feito em 2026-12-10: `architecture.md` ganhou o bloco da 017 na §3a
  (transformações, offset, TRIM e EXTEND com o `EdgeSet`, cantos, matrizes,
  EXPLODE, JOIN, a linhagem e os grips), na §3c (`followEntities`) e na §5
  (o menu Modify, o pick por raio, os grips no viewport e o passo composto
  do desfazer); o README ganhou os doze comandos na tabela do desenho e um
  parágrafo sobre os grips e as atribuições que seguem as peças.

## Fase 9 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  CI verde em `dd9f2da` (run 75, 2026-12-12), com a 016 à 019 juntas:
  Windows, macOS, Linux gcc e clang (com o clang-tidy 19), cobertura e
  formatação. Antes, as runs 73 e 74 pediram as correções registradas na
  T90 da 019 (o sinal `entityPicked` em `quint64`, o caminho geral das
  interseções e os achados do clang-tidy 19).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`) e
  `geom` sem OCCT nos headers (`check_no_occt_in_public_headers`). Cobre: 38.
  Feito em 2026-12-10: os 59 arquivos `.cpp`/`.hpp` mudados na 017
  passam no `clang-format --dry-run --Werror`; o `clang-tidy` rodou sem
  avisos em cada tarefa; `check_no_qt_includes` e
  `check_no_occt_in_public_headers` passam no `ctest` (1012 testes, todos
  verdes, no preset `dev` do Windows); o Release do MSVC compila sem
  avisos.
- [x] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `geom` ≥ 80% no CI. Cobre: N05.
  Conferido em 2026-12-12: os critérios automáticos pelos testes da matriz
  de rastreabilidade (todos os arquivos existem e passam no CI) e pelos
  benchmarks registrados na fase de medidas; a cobertura de linhas do CI (run 75): `geom` 92,8%. O AC-8 fica com o
  roteiro manual (T30), adiado.
- [ ] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada
  Aguarda a T30; o roadmap já a lista entre os roteiros manuais adiados.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-017-01 | T18, T20 | `test_modify_commands.cpp`; T30 |
| REQ-017-02 | T18, T19, T21, T22 | `test_modify_commands.cpp` |
| REQ-017-03 | T18, T19, T22 | `test_modify_commands.cpp` (pré-visualização); T30 |
| REQ-017-04 | T18 | `test_modify_commands.cpp` |
| REQ-017-05 | T03, T18 | `test_transform.cpp`, `test_modify_commands.cpp` |
| REQ-017-06 | T18 | `test_modify_commands.cpp` |
| REQ-017-07 | T18 | `test_modify_commands.cpp` |
| REQ-017-08 | T18 | `test_modify_commands.cpp` |
| REQ-017-09 | T03 | `test_transform.cpp` |
| REQ-017-10 | T10, T19 | `test_offset.cpp`, `test_modify_commands.cpp` |
| REQ-017-11 | T10, T11 | `test_offset.cpp` |
| REQ-017-12 | T12 | `test_offset.cpp` |
| REQ-017-13 | T10, T11, T12, T19 | `test_offset.cpp`, `test_modify_commands.cpp` |
| REQ-017-14 | T02, T06, T07, T09, T20, T26 | `test_trim_extend.cpp`, `test_modify_commands.cpp`, testes do `render` |
| REQ-017-15 | T02, T06, T08, T09, T20 | `test_trim_extend.cpp`, `test_modify_commands.cpp` |
| REQ-017-16 | T07, T08 | `test_trim_extend.cpp` |
| REQ-017-17 | T04, T05, T07, T20 | `test_nurbs_curve.cpp`, `test_entity_piece.cpp`, `test_trim_extend.cpp` |
| REQ-017-18 | T07, T08, T20 | `test_trim_extend.cpp`, `test_modify_commands.cpp` |
| REQ-017-19 | T13, T14, T21 | `test_fillet_chamfer.cpp`, `test_modify_commands.cpp` |
| REQ-017-20 | T13, T14, T21 | idem |
| REQ-017-21 | T14, T21 | idem |
| REQ-017-22 | T13, T21 | idem |
| REQ-017-23 | T14, T21 | `test_fillet_chamfer.cpp`, `test_draw_commands.cpp` |
| REQ-017-24 | T15, T22 | `test_array_join.cpp`, `test_modify_commands.cpp` |
| REQ-017-25 | T15, T22 | idem |
| REQ-017-26 | T16, T23 | idem |
| REQ-017-27 | T16, T23 | idem |
| REQ-017-28 | T16, T23 | idem |
| REQ-017-29 | T01, T05, T23, T25, T28 | `test_drawing.cpp`, `test_entity_piece.cpp`, `test_follow_entities.cpp`, `test_drafting_edit.cpp` |
| REQ-017-30 | T01, T23, T25, T28 | `test_follow_entities.cpp`, `test_drafting_edit.cpp` |
| REQ-017-31 | T01, T25, T28 | idem |
| REQ-017-32 | T25, T28 | `test_follow_entities.cpp`, `test_drafting_edit.cpp` |
| REQ-017-33 | T24, T26, T27 | `test_grips.cpp`, testes do `render` e do `app`; T30 |
| REQ-017-34 | T17, T24 | `test_grips.cpp` |
| REQ-017-35 | T24 | `test_grips.cpp` |
| REQ-017-36 | T24 | `test_grips.cpp` |
| REQ-017-37 | T24, T28 | `test_grips.cpp`, `test_drafting_edit.cpp` |
| REQ-017-38 | T91 | `check_no_qt_includes`, `check_no_occt_in_public_headers` |
| REQ-017-39 | T28 | `test_drafting_edit.cpp` |
| REQ-017-40 | T18, T27 | `test_command_input.cpp`, testes do `app` |
| NFR-017-01 | T03, T10, T11, T13 | `test_transform.cpp`, `test_offset.cpp`, `test_fillet_chamfer.cpp` |
| NFR-017-02 | T12 | `test_offset.cpp` |
| NFR-017-03 | T29 | `bench_drafting` |
| NFR-017-04 | T29 | `bench_drafting` |
| NFR-017-05 | T92 | cobertura no CI |
