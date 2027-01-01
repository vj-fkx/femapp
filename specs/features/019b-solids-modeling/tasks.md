# Tarefas — 019b solids-modeling

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0018](../../decisions/0018-solidos-como-forma-do-occt.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-019b-01`; `N01`
  significa `NFR-019b-01`.
- Em toda tarefa, as suítes da 001 a 019 continuam passando sem mudar o que
  verificam, inclusive as impressões digitais da malha e os arquivos
  `frame_v1` a `frame_v3`.
- Antes de cada commit: clang-format, o g++ 13 com `-Wall -Wextra
  -Wpedantic -Werror -O2` e o clang-tidy nos arquivos alterados; `geom`
  sem headers do Qt e sem OCCT nos headers públicos.
- As tolerâncias são as do design §8: 1e-9 relativo nas propriedades dos
  sólidos de faces planas, 1e-6 nos de faces curvas, também a 1e6 da
  origem e num UCS girado; igualdade exata no formato.
- Toda chamada ao OCCT fica num `try`/`catch (const Standard_Failure&)` na
  ponte (design §7).

## Fase 1 — O sólido em `geom`

- [x] **T01** A entidade e a forma (design §4.1, §5.1, ADR 0018):
  - `SolidEntity` no `EntityShape`, `isSolid`; `isLeftOutByCuts` no lugar
    de `isAnnotationOrRegion` (mesmo comportamento para cotas e regiões);
  - `SolidShape` em `detail/solid_shape.hpp` com o `TopoDS_Solid`, a
    conferência de validade (`BRepCheck_Analyzer`, `ShapeFix_Solid` só
    para a orientação) e o mutex dos caches;
  - `SolidSettings` no `Drawing` (fora do desfazer), com o `restore`;
  - `makeBox` com tamanhos negativos; `SolidProblem` e `SolidResult`;
  - o `==` compara a identidade da forma até a T08, que o troca pelo
    registro;
  - `TKFillet` e `TKMesh` no `CMakeLists.txt` de `geom`.

  Testes: o bloco válido nos oito sinais do tamanho, num UCS girado; os
  vértices nos cantos esperados a 1e-12; `ZeroSize`; o sólido no
  `Drawing`, com o desfazer; `SolidSettings` fora do desfazer.
  Arquivos: `include/fem/geom/drawing.hpp`, `drawing.cpp`,
  `include/fem/geom/solid.hpp`, `solid.cpp`, `detail/solid_shape.hpp`,
  `detail/occt_solid.cpp`, os usos de `isAnnotationOrRegion`,
  `CMakeLists.txt`, `tests/unit/geom/test_solid.cpp`.
  Cobre: 01, 02, 03, 27.
  Feito em 2026-12-13: o `SolidShape` fica em `detail/solid_shape.hpp`
  (imutável, caches sob mutex); `drawing.cpp`, `grips.cpp`, `transform.cpp`,
  `offset.cpp` e o `fields.cpp` do `app` ganharam o ramo do sólido (sem
  grips até a T22; o `writeShape` do `io` recusa o sólido até a T25). O
  `restore` de nove argumentos recebe o `SolidSettings`. Testes em
  `test_solid.cpp`.

- [x] **T02** As propriedades (design §4.2, §5.6): `volumeProperties`
  (volume, massa, área, caixa, centroide, inércias na origem do UCS e no
  centroide, raios de giração, principais e direções) em torno do centro
  da caixa; `solidSummary` e `solidBox` em cache.

  Testes: blocos de vários tamanhos e um conjunto de dois, contra as
  fórmulas fechadas, a 1e6 da origem e num UCS girado (1e-9); a soma de
  dois blocos igual às partes.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `test_solid.cpp`.
  Cobre: 17, 23, N01.
  Feito em 2026-12-13: as integrais são feitas numa cópia da geometria
  movida para perto da origem (`BRepBuilderAPI_Transform`): nem o ponto do
  sistema do `GProp_GProps` nem uma localização da forma bastam a 1e6 da
  origem (erro de 1e-3 no tensor). O tensor do OCCT, no centroide e nos
  eixos do WCS, é girado para o UCS; principais em ordem decrescente,
  direções destras.

- [x] **T03** As outras primitivas (design §5.2): `makeWedge`,
  `makeCylinder`, `makeCone` (com o tronco), `makeSphere` e `makeTorus`,
  com o `gp_Ax2` do plano de trabalho ou do eixo, os sinais e as recusas
  (`ZeroSize`, `TubeTooLarge`).

  Testes: volume, área, centroide e inércias de cada uma contra as
  fórmulas fechadas (cunha 1e-9; as curvas 1e-6), num UCS girado e a 1e6
  da origem; a face inclinada da cunha descendo ao longo do +X; o eixo pelo
  Axis endpoint; as recusas.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `test_solid.cpp`.
  Cobre: 01, 03, 04, 05, 06, N01.
  Feito em 2026-12-13: a cunha é feita no referencial canônico e posta
  pelo `transformed` com os eixos de sinal trocado; o produto de inércia
  xz leva o sinal do x.

- [x] **T04** As arestas (design §5.1): `solidEdges` em cache, sem as
  costuras e as degeneradas, pela ponte de curvas da 019 (ampliada: o
  arco de círculo, o arco de elipse e o resto como spline pelo
  `GeomConvert`); `nearestEdge` pelo raio e a abertura.

  Testes: 12 retas no bloco, 2 círculos no cilindro, 1 no cone, 0 na
  esfera, 0 no toro; as pontas das arestas nos vértices do OCCT a 1e-12;
  `nearestEdge` acha a aresta perto do raio e nenhuma longe dele.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_region.hpp/.cpp`,
  `detail/occt_solid.cpp`, `test_solid.cpp`.
  Cobre: 18, 19, 20.
  Feito em 2026-12-13: a ponte da 019 já tinha o arco, o arco de elipse e
  a spline pelo `GeomConvert`; `detail/occt_bridge.hpp` a expõe ao
  `occt_solid.cpp` (`edgeShapeOf`, `regionFace`).

- [x] **T05** [P] A triangulação (design §5.1): `solidMesh` em cache, pelo
  `BRepMesh_IncrementalMesh` numa cópia (deflexão relativa 1e-3, angular
  0,2 rad), com as normais da superfície viradas pela orientação da face e
  o `faceStart`.

  Testes: a área dos triângulos perto da área exata (1e-2 relativo); as
  normais unitárias e para fora (o produto com o vetor do centroide ao
  triângulo positivo numa esfera); a forma compartilhada não ganha
  triangulação.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `test_solid.cpp`.
  Cobre: 18, 19.
  Feito em 2026-12-13: `detail/solid_check.hpp` (`hasTriangulation`, sem
  tipos do OCCT) deixa o teste ver que a forma compartilhada não ganha
  triangulação.

- [x] **T06** [P] `transformed` (design §5.5): `BRepBuilderAPI_Transform`
  com a cópia da geometria; o espelho e a escala uniforme.

  Testes: mover, girar, espelhar e escalar um bloco e um cilindro: a
  validade, o volume (× s³), o centroide no lugar esperado (1e-9), as
  arestas transformadas.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `test_solid.cpp`.
  Cobre: 21, N01.
  Feito em 2026-12-13: o teste usa uma cunha e um cilindro (a cunha no lugar
  do bloco: tem a face inclinada); as arestas conferidas pelas pontas das
  retas e os centros dos círculos.

- [x] **T07** O registro, parte 1 (design §4.3, §5.8): as tabelas de
  geometria (`GeometryRecord`) para cada tipo de `Geom` e `Geom2d` da
  lista, de ida e de volta, com os referenciais, as B-splines (graus, nós
  e multiplicidades, polos, pesos, periódica), as aparadas e as de offset;
  `UnknownKind` para um tipo fora da lista.

  Testes: ida e volta de cada tipo de curva 3D, curva 2D e superfície,
  com a igualdade dos valores em pontos amostrados (exata) e do registro
  após ler e gravar.
  Arquivos: `include/fem/geom/solid_record.hpp`, `solid_record.cpp`,
  `detail/occt_solid.cpp`, `tests/unit/geom/test_solid_record.cpp`.
  Cobre: 25.
  Feito em 2026-12-13: os tipos se chamam `CurveRecordKind` (o mesmo para o
  2D, `Curve2dRecordKind`) e `SurfaceRecordKind`, porque `CurveKind` já é
  das curvas do desenho (design §5.8 revisto). Ler uma direção a normaliza
  de novo, e o último bit pode mudar: o teste por tipo confere o mesmo
  leiaute e os números a 1e-15 relativo; a igualdade exata do arquivo vem
  da T08 (o sólido lido guarda o registro). As amostras ficam no
  `solid_record.cpp`, pela `detail/solid_record_check.hpp`.

- [x] **T08** O registro, parte 2 (design §5.8): a topologia (localizações,
  vértices, arestas com as pcurves e as marcas, laços, faces, cascas) na
  ordem dos mapas indexados; `solidFromRecord` pelo `BRep_Builder`, com a
  conferência dos índices e da validade; o `==` da `SolidEntity` pelo
  registro, com o hash em cache.

  Testes: ida e volta de cada primitiva (o registro igual, o volume igual);
  registros com índice ruim, tipo desconhecido e forma inválida recusados;
  dois blocos feitos à parte comparam iguais, e um movido não.
  Arquivos: `solid_record.hpp`, `solid_record.cpp`,
  `detail/solid_shape.hpp`, `detail/occt_solid.cpp`, `drawing.hpp`,
  `test_solid_record.cpp`.
  Cobre: 25.
  Feito em 2026-12-13: sem a tabela de localizações (design §4.3 e §5.8
  revistos): a localização é aplicada à geometria ao gravar, porque o
  `gp_Trsf::SetValues` não devolve os mesmos bits. O sólido lido guarda o
  registro de que veio, então gravá-lo de novo dá o mesmo arquivo. As
  pcurves de uma costura são lidas pela face direta (uma face invertida as
  troca: achado com a esfera espelhada, que ficou no teste). Os mapas do
  `TopExp` usam os tipos do `NCollection` (os do `TopTools` estão
  obsoletos no OCCT 8).

## Fase 2 — As operações

- [x] **T09** `profileOf` e `extrude` (design §5.2): a curva fechada vira
  região pelo `buildRegions`; a face da região pela ponte da 019; o
  `BRepPrimAPI_MakePrism`; `DirectionInPlane` e `ZeroSize`.

  Testes: extrusão de um círculo, de uma polilinha com arcos e de uma
  região com dois furos, pela normal e por uma direção oblíqua (volume =
  área × altura projetada, 1e-9 e 1e-6); as recusas e os motivos do
  `profileOf`.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `tests/unit/geom/test_solid.cpp`.
  Cobre: 02, 07, 09.
  Feito em 2026-12-14. O `buildRegions` ganhou um núcleo em
  `detail/region_build.hpp` (entidades fora do desenho e a tolerância
  dada), que o `profileOf` usa com a curva só. Achado: o centroide de um
  cilindro extrudado na oblíqua saía 5e-6 fora (o Gauss adaptativo só
  controla o erro do volume); um sólido com alguma face fora dos planos,
  cilindros, cones, esferas e toros agora integra por Gauss-Kronrod
  (design §5.6 revisto). Com isso, de volume e centroide a 1e-9 em todos
  os casos.

- [x] **T10** [P] `revolve` (design §5.2): o eixo no plano
  (`AxisOutOfPlane`), o perfil de um lado só (`AxisCrossesProfile`, o eixo
  na borda aceito), a revolução fechada em 360° e a parcial com o sinal.

  Testes: retângulo revolucionado em torno de um lado (cilindro), afastado
  (tubo) e por 90° (Pappus, 1e-6); um círculo em toro; as recusas; o
  sentido do ângulo pela mão direita.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `test_solid.cpp`.
  Cobre: 02, 08, 09.
  Feito em 2026-12-14. O lado do perfil sai do mínimo e do máximo da
  distância com sinal à reta do eixo em cada curva do contorno: amostras
  em cada trecho entre os `breaks` e, onde a derivada troca de sinal, o
  extremo por bisseção (no lugar do ponto mais próximo da 015, que mede a
  distância a um ponto e não a uma reta). O ângulo nulo e a direção nula
  dão `ZeroSize`.

- [x] **T11** `solidBoolean` (design §5.3): `Fuse`, `Cut` e `Common` com
  listas, `SetFuzzyValue`, `UnifySameDomain`, um sólido por parte, o
  INTERSECT em cadeia, o vazio.

  Testes: dois blocos sobrepostos (os três volumes exatos, 1e-9), bloco
  menos cilindro e esfera com bloco (1e-6), blocos que se tocam numa face
  (o UNION dá um sólido com 6 faces), partes desconexas, INTERSECT vazio;
  a validade de cada saída.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `tests/unit/geom/test_solid_boolean.cpp`.
  Cobre: 02, 11, N02.
  Feito em 2026-12-14. O UNION junta `first` e `second`; o INTERSECT
  também, em cadeia, e para no primeiro passo vazio; o SUBTRACT sem
  `second` e a operação com um sólido só devolvem a entrada.

- [x] **T12** [P] `slice` (design §5.3): o plano que não corta
  (`nullopt`), o `BRepAlgoAPI_Splitter` com a face que cobre a caixa, os
  lados pelos centroides, os três modos de `SliceKeep`.

  Testes: bloco cortado ao meio (os dois volumes), cilindro cortado na
  diagonal, um anel cortado em duas partes do mesmo lado, plano fora e
  tangente a uma face.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `tests/unit/geom/test_solid_edit.cpp`.
  Cobre: 02, 13.
  Feito em 2026-12-14. Um anel cortado por um plano dá sempre uma parte
  de cada lado; as duas partes do mesmo lado vêm de um U (um bloco menos o
  meio, pela `solidBoolean`) cortado pelos braços. Um plano tangente a
  uma face, por uma aresta ou num vértice não corta (`nullopt`).

- [x] **T13** `filletEdges` e `tangentChain` (design §5.3): o
  `BRepFilletAPI_MakeFillet`; `TooLarge` e `Failed`; a cadeia pelas
  tangentes nos vértices de grau 2.

  Testes: uma aresta de bloco (abc − (1 − π/4)·r²·L, 1e-6), as quatro de
  cima e as 12; o raio grande demais recusado; a cadeia de uma aresta
  concordada (a reta e o arco tangentes) e a de uma aresta viva (só ela).
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `test_solid_edit.cpp`.
  Cobre: 02, 14, 16.
  Feito em 2026-12-14. A cadeia passa, em cada ponta, para a única outra
  aresta visível tangente (design §5.3 revisto: o grau 2 parava em quase
  todo vértice); testada no topo de um rasgo extrudado (duas retas e dois
  meios círculos). A `tangentChain` ficou sem a tolerância (o ângulo é
  fixo). O raio que não cabe: `TooLarge` quando não fica abaixo da
  distância da aresta a uma aresta da face vizinha que não a toca; raio
  ≤ 0 dá `ZeroSize`, índice fora da lista `Invalid`. As quatro de cima
  conferem por limites (a parte comum nos cantos não tem fórmula simples)
  e as 12 pela fórmula da caixa arredondada.

- [x] **T14** [P] `chamferEdges` (design §5.3): o
  `BRepFilletAPI_MakeChamfer` com as duas distâncias e a face de menor
  índice como a da primeira; as recusas.

  Testes: uma aresta de bloco com distâncias iguais (abc − d²·L/2) e
  diferentes (abc − d1·d2·L/2), conferindo de que lado ficou cada uma; a
  distância grande demais recusada.
  Arquivos: `solid.hpp`, `solid.cpp`, `detail/occt_solid.cpp`,
  `test_solid_edit.cpp`.
  Cobre: 02, 15, 16.
  Feito em 2026-12-14. A primeira distância vai na face de menor índice
  do mapa de faces (num bloco, a frente y = 0 antes do topo), conferida
  pelas arestas novas; distância ≤ 0 dá `ZeroSize`; o `TooLarge` usa a
  maior das duas, como na concordância.

## Fase 3 — Os comandos e o formato

- [x] **T15** BOX e WEDGE (WE) (design §5.4): os pedidos e as opções
  (Center, Cube, Length, 2Point), as alturas por número e por ponto
  projetado, os sinais, a prévia em curvas, um passo do desfazer; nomes e
  atalhos no `command_input`.

  Testes: pela sessão, cada caminho de pedidos num UCS girado (os volumes
  e os cantos); as medidas zero repetem o pedido.
  Arquivos: `solid_commands.cpp`, `commands.hpp/.cpp`,
  `detail/draft_command.hpp`, `command_input.cpp`,
  `tests/unit/geom/test_solid_commands.cpp`.
  Cobre: 03, 05, 06, 28, 29.
  Feito em 2026-12-14. O Center é o centro da base (a altura parte
  dela); o Cube e o Length por um ponto tomam a distância no plano ou o
  deslocamento em X e Y com sinal (o dobro a partir do centro); a altura
  por um ponto é o deslocamento em Z local, e o 2Point a distância. Os
  textos do `app` entram já aqui (design §5.4, nota da implementação).

- [x] **T16** CYLINDER (CYL), CONE, SPHERE e TORUS (TOR) (design §5.4):
  Diameter, 2Point, Axis endpoint, Top radius; as recusas.

  Testes: pela sessão, cada opção (raios, eixos e volumes); o tubo grande
  demais e as medidas zero repetem o pedido.
  Arquivos: `solid_commands.cpp`, `command_input.cpp`,
  `test_solid_commands.cpp`.
  Cobre: 04, 05, 06, 28, 29.
  Feito em 2026-12-14. O Top radius do CONE vale 0 até ser dado; o raio
  do tubo por um ponto é a distância dele ao círculo dos centros, e o
  diâmetro o dobro.

- [x] **T17** EXTRUDE (EXT) e REVOLVE (REV) (design §5.2, §5.4): a
  escolha, a altura e a Direction; o eixo por dois pontos, Object, X, Y e
  Z, e o ângulo; um sólido por perfil; os perfis apagados pelo
  `keepRegionSources` e o `keepEntity`; as contagens por motivo; um passo
  do desfazer.

  Testes: pela sessão, cada opção; a mistura de perfis bons e ruins com as
  contagens; os perfis apagados, mantidos pela opção e pela atribuição.
  Arquivos: `solid_commands.cpp`, `command_input.cpp`,
  `test_solid_commands.cpp`.
  Cobre: 07, 08, 09, 10, 28, 29.
  Feito em 2026-12-14. Cada perfil vai na sua normal voltada para o Z do
  plano de trabalho; a altura por um ponto é a dele sobre o primeiro
  perfil. O Object do eixo é a linha ou o trecho reto de polilinha
  clicado; X, Y e Z passam pela origem do UCS atual; o ângulo 0 é
  recusado e o Enter dá 360.

- [x] **T18** As booleanas com sólidos (design §5.3): o UNION, o SUBTRACT e
  o INTERSECT da 019 escolhem o caminho pelos tipos; a mistura é
  recusada; o resultado na camada e na cor do primeiro; o vazio.

  Testes: pela sessão, as três com sólidos, o vazio e a mistura
  recusada (o desenho igual); as booleanas de regiões da 019 sem mudança.
  Arquivos: `region_commands.cpp`, `test_solid_commands.cpp`,
  `test_region_commands.cpp`.
  Cobre: 11, 12, 28, 29.
  Feito em 2026-12-14. Os não sólidos escolhidos com sólidos (e não
  regiões com regiões) são contados à parte; a mistura de regiões e
  sólidos não muda o desenho.

- [x] **T19** [P] O SLICE (SL) (design §5.4): o plano por 3points, XY, YZ,
  ZX e Object; o lado por um ponto ou Both; os sólidos não cortados
  contados; um passo do desfazer.

  Testes: pela sessão, cada opção de plano e de lado; um sólido que o
  plano não corta fica.
  Arquivos: `solid_commands.cpp`, `test_solid_commands.cpp`.
  Cobre: 13, 28, 29.
  Feito em 2026-12-14. O Object toma o plano do `ucsFromObject` (019) e
  recusa as linhas; um ponto do lado sobre o plano é recusado; o Enter
  no ponto do plano é a origem do UCS.

- [x] **T20** FILLETEDGE e CHAMFEREDGE (design §4.4, §5.4): a escolha das
  arestas pelo `feedPick` e o `nearestEdge`, o Chain, o Radius e o
  Distance guardados no `SolidSettings`, o `pickedEdges()`, o Enter aplica
  por sólido num só passo do desfazer; as recusas.

  Testes: pela sessão, arestas de dois sólidos, o Chain, os valores
  guardados, o raio grande demais (o desenho igual), o desfazer.
  Arquivos: `solid_commands.cpp`, `commands.hpp/.cpp`,
  `test_solid_commands.cpp`.
  Cobre: 14, 15, 16, 28, 29.
  Feito em 2026-12-14. A sessão não recebe a abertura de escolha: vale a
  aresta mais próxima do sólido clicado, e entre arestas à mesma
  distância a mais perto do olho (`nearestEdge` revisto; design §4.4
  atualizado). Os valores mudados no `SolidSettings` ficam fora do
  desfazer, como o `keepRegionSources` da 019.

- [x] **T21** [P] O MASSPROP com sólidos (design §5.4, §5.6): os tipos
  escolhidos, a recusa da mistura, as linhas do texto nos eixos do UCS.

  Testes: pela sessão, um bloco e um conjunto, os números do texto; a
  mistura recusada; o MASSPROP de regiões sem mudança.
  Arquivos: `region_commands.cpp`, `measure_commands.cpp`,
  `test_solid_commands.cpp`.
  Cobre: 17, 28.
  Feito em 2026-12-14. No `region_commands.cpp` (o `measure_commands.cpp`
  não precisou mudar); o texto vem em três linhas.

- [x] **T22** A edição dos sólidos (design §5.5): MOVE, COPY, ROTATE,
  MIRROR, SCALE, ARRAY e ERASE pelo `transformed`; o grip do centroide,
  que só move.

  Testes: cada comando com um cilindro (o centroide e o volume); o grip.
  Arquivos: `transform.cpp`, `grips.cpp`, `grip_command.cpp`,
  `modify_commands.cpp`, `array_join.cpp`, `test_solid_commands.cpp`.
  Cobre: 21, 29.
  Feito em 2026-12-14. Os comandos já passavam pelo `transformed` desde a
  T06; esta tarefa trouxe o grip do centroide e os testes.

- [x] **T23** [P] Os snaps nas arestas (design §5.5): as `solidEdges` como
  as arestas das regiões no `PointResolver`.

  Testes: extremidade, meio, centro, interseção, perpendicular, tangente e
  mais próximo nas arestas de um cilindro e de um bloco.
  Arquivos: `point_resolver.cpp`, `tests/unit/geom/test_point_resolver.cpp`.
  Cobre: 20.
  Feito em 2026-12-14. As arestas entram como as das regiões, pelo id do
  sólido; não seguram cotas associadas (`associate.cpp`).

- [x] **T24** [P] Os sólidos deixados de fora (design §5.5): OFFSET, TRIM,
  EXTEND, FILLET, CHAMFER, JOIN, BREAK e EXPLODE pelo `isLeftOutByCuts`,
  com a mensagem; o `line_mesher` ignora os sólidos.

  Testes: cada comando com um sólido escolhido (a mensagem, o desenho
  igual); a malha de linhas com um sólido no desenho sem mudança.
  Arquivos: `trim_commands.cpp`, `offset_commands.cpp`,
  `modify_commands.cpp`, `array_join.cpp`, `mesher/line_mesher.cpp`,
  `test_solid_commands.cpp`.
  Cobre: 22, 24.
  Feito em 2026-12-14. O BREAK não existe no programa e ficou de fora; o
  EXPLODE dá `SolidsSkipped`. O teste da malha de linhas ficou em
  `test_line_mesher.cpp`.

- [x] **T25** O formato na versão 5 (design §5.8): o nó do sólido com as
  tabelas do registro (blocos no binário, arrays no texto), a camada e a
  cor; o `SolidSettings`; a migração 4 → 5; a versão 6 recusada; o
  registro ruim como `ProjectError`; o tipo desconhecido falha o salvar.

  Testes: um projeto com sólidos de cada tipo de face (as primitivas, uma
  revolução de spline, uma concordância, um SLICE de cone) nos dois
  formatos, idêntico após salvar, abrir e salvar, com os volumes de volta;
  um arquivo da versão 4 aberto; um da 6 recusado; um registro corrompido
  com o ponto da árvore.
  Arquivos: `include/fem/io/project.hpp`, `project_model.cpp/.hpp`,
  `binary_format.hpp`, `project_migration.cpp`,
  `tests/unit/io/test_project_v5.cpp`, `tests/data/project/frame_v4.femapp`
  e `.femapp.json` (o pórtico com regiões e UCS, gravados pelo código da
  versão 4 antes da mudança, como exemplo da migração).
  Cobre: 25, 26.
  Feito em 2026-12-14. A falha ao salvar um tipo desconhecido é a exceção
  `UnsavableSolid`, que o `saveProject` devolve como `CannotWrite` sem
  tocar no arquivo; ela não tem teste, porque nenhuma operação do
  programa faz uma geometria fora das tabelas. O estilo desconhecido é
  `WrongType`, como os outros enums. Os `frame_v4` foram gravados pelo
  teste oculto temporário antes da mudança e documentados no `README`.
  O teste de ida e volta achou uma falha da T07: o registro reconhecia
  as geometrias pelo endereço, e as cópias movidas por uma localização
  (as de uma revolução) eram liberadas logo, de modo que outra podia
  tomar o mesmo endereço e virar a mesma curva (cerca de 5% das
  revoluções de spline não voltavam). A tabela agora segura os handles;
  teste novo em `test_solid_record.cpp`.

## Fase 4 — `render`

- [x] **T26** As faces e as arestas (design §5.7): o pipeline
  `solid_face` (shaders novos com `qsb`), o buffer das `SolidMesh` por
  revisão, a luz, a cor e o realce, o `depthBias`, a ordem (antes das
  linhas; o preenchimento das regiões depois); as arestas como curvas; o
  Wireframe.

  Testes: a geometria de tela de um sólido nos dois estilos (os
  triângulos, as cores, as arestas), no `drawing_detail`.
  Arquivos: `drawing_gpu.cpp/.hpp`, `drawing_detail.cpp/.hpp`,
  `shaders/solid_face.vert/.frag`, `src/render/CMakeLists.txt`,
  `tests/unit/render/test_drawing_detail.cpp`.
  Cobre: 18.
  Feito em 2026-12-15. O `drawing_detail` ganhou o `edgesBox`, o
  `drawnSegments` (as arestas do sólido como curvas, sem mudar o
  `segmentsOf` do `geom`) e o `FaceBatch` (posição, normal e cor por
  vértice, índices); o `DrawingGpu` desenha as faces indexadas antes das
  linhas e as refaz quando o estilo muda (ele não muda a revisão). A luz
  usa |n.z| na vista, como o `mesh_face`. O teste do `SceneRenderer` com o
  backend Null passa por um sólido escolhido e pelo Wireframe. A imagem
  numa GPU de verdade fica para o roteiro [M] da T33.

- [x] **T27** [P] A escolha dos sólidos no `DrawingPicker` (design §5.7):
  a aresta, a face pelo raio (o mais próximo), a janela e o cruzamento; o
  Wireframe só pelas arestas.

  Testes: clique na face de frente e não na de trás; na aresta; janela
  inteira e parcial; cruzamento pela aresta, pelo vértice e pelo centro.
  Arquivos: `drawing_picker.cpp`, `tests/unit/render/test_drawing_picker.cpp`.
  Cobre: 19.
  Feito em 2026-12-15. A face pelo raio (Möller e Trumbore nos
  triângulos do `solidMesh`, depois da caixa); a janela e o cruzamento
  usam as arestas e os vértices dos triângulos, porque uma esfera não tem
  arestas no `solidEdges` (a costura e os polos ficam de fora): só pelas
  arestas, ela ficaria de fora da janela. No Wireframe a esfera e o toro
  não têm o que desenhar nem escolher; resolvido pelo REQ-019b-30 (T35 a
  T37).

## Fase 4b — Isolinhas (revisão de 2026-12-16)

- [x] **T35** `solidIsolines` e o `SolidSettings::isolines` (design §4.2,
  §5.7): as faces curvas, os n valores por direção (periódica ou não), o
  recorte pelo `Geom2dHatch_Hatcher`, a conversão em `EdgeShape`, o cache
  pelo último n.

  Testes: esfera, toro, cilindro e cilindro com furo para n = 0, 1 e 4
  (quantas isolinhas; os pontos sobre a superfície e dentro da face); o
  bloco sem isolinhas; o n acima de 2047 limitado.
  Arquivos: `solid.hpp`, `solid.cpp` (ou `solid_isolines.cpp`),
  `drawing.hpp`, `tests/unit/geom/test_solid.cpp`.
  Cobre: 30.
  Feito em 2026-12-16, em `detail/occt_isolines.cpp`. Numa direção
  periódica as isolinhas começam meio passo depois da costura, que é
  contorno da face e confundiria o recorte (o design dizia k = 0 na
  costura). Uma face que o recorte recusa fica só com as arestas.

- [x] **T36** O comando ISOLINES e o campo no formato (design §5.4,
  §5.8): o pedido com o valor atual, as recusas, o Enter, fora do
  desfazer; o `isolines` no `drawing.solids` da versão 5 e na migração.

  Testes: o comando pela sessão (valor, recusas, sem passo do desfazer);
  ida e volta nos dois formatos; o valor fora de 0 a 2047 recusado.
  Arquivos: `solid_commands.cpp`, `commands.cpp/.hpp`, `project_model.cpp`,
  `project_migration.cpp`, `test_solid_commands.cpp`, `test_project_v5.cpp`.
  Cobre: 25, 28, 29, 30.
  Feito em 2026-12-16. O pedido segue o dos outros valores guardados
  ("Enter to keep it"), sem o valor atual entre `< >`, que a linha de
  comando não mostra hoje; a mensagem nova `IsolinesSet` confirma o valor.
  Os textos do pedido e das mensagens entraram já no `DraftingController`
  (o `switch` exige), adiantando essa parte da T28. A migração não mudou:
  ela usa o `writeSolidSettings`, que já grava o campo.

- [x] **T37** As isolinhas na tela e na escolha (design §5.7): o
  `drawnSegments` com o `SolidSettings`, as isolinhas nos dois estilos,
  a geometria refeita quando o n muda; o `DrawingPicker` pelas isolinhas.

  Testes: a esfera nos dois estilos com e sem isolinhas; a esfera
  escolhida pelo clique, pela janela e pelo cruzamento no Wireframe.
  Arquivos: `drawing_detail.cpp/.hpp`, `drawing_gpu.cpp`,
  `drawing_picker.cpp`, `test_drawing_detail.cpp`, `test_drawing_picker.cpp`.
  Cobre: 18, 19, 30.
  Feito em 2026-12-16. O `drawnSegments` recebe o número de isolinhas
  (0: nenhuma) em vez do `SolidSettings` inteiro; o `DrawingGpu` refaz as
  linhas quando ele muda. A imagem numa GPU de verdade fica para o
  roteiro [M] da T33.

## Fase 5 — `app`

- [x] **T28** O `DraftingController` (design §5.9): os textos novos dos
  pedidos, opções e mensagens por `tr()`; o `pickedEdges()` como realce
  durante o FILLETEDGE e o CHAMFEREDGE; o `SolidSettings` para o
  `DrawingGpu`.

  Testes: os textos de cada comando novo; o realce das arestas durante o
  FILLETEDGE.
  Arquivos: `drafting_controller.cpp/.hpp`,
  `tests/unit/app_widgets/test_solids.cpp`.
  Cobre: 14, 15, 28.
  Feito em 2026-12-16. As arestas escolhidas entram como fantasmas na
  prévia, na cor dela; o `Viewport` ganhou o `drawingPreview()` para o
  teste. O `SolidSettings` já chegava ao `DrawingGpu` pelo desenho (T26,
  T37); o controlador agora avisa (`solidSettingsChanged`) quando ele muda
  fora do desfazer, e o desenho é refeito quando o estilo ou as isolinhas
  mudam. O `restore` do controlador usava o `Drawing::restore` sem o UCS,
  a opção do REGION e o `SolidSettings`: abrir um projeto perdia os três
  (o UCS desde a 019). Passou a usar o `restore` completo; o teste "a
  restored drawing keeps its solid settings and UCS" cobre.

- [x] **T29** [P] O modelo e a malha: atribuições e MESH ignoram os
  sólidos com aviso; o `keepEntity` vale para os perfis; a malha
  desatualizada por um sólido novo.

  Testes: atribuição e MESH com sólidos escolhidos; um perfil com
  atribuição mantido pelo EXTRUDE; a malha desatualizada.
  Arquivos: `model_controller.cpp`, `test_solids.cpp`.
  Cobre: 10, 24.
  Feito em 2026-12-16. O aviso novo `solidsIgnored` (`line_mesh_text`)
  vai para o histórico no MESH e para a barra de status numa atribuição,
  junto com o das regiões (`drafting_controller.cpp`, `main_window.cpp`).
  O EXTRUDE já mantinha os perfis pelo `keepEntity` (T24); o teste do app
  confirma, com a mensagem `RegionSourcesKept`.

- [x] **T30** [P] As propriedades dos sólidos: camada e cor editáveis;
  volume, área, faces e centroide só para leitura, do `solidSummary`.

  Testes: o painel com um sólido e com um sólido e uma linha.
  Arquivos: `fields.cpp/.hpp`, `property_panel.cpp`, `test_solids.cpp`.
  Cobre: 23.
  Feito em 2026-12-16. Os campos Volume, Surface area, Faces e Centroid
  (no UCS atual) saem do `solidSummary`, como dados só de leitura; nem o
  `fields.hpp` nem o `property_panel.cpp` precisaram mudar.

- [x] **T31** Os menus (design §5.9): Draw ▸ Solids, Modify ▸ Solid
  Editing, Modify ▸ Booleans (o da 019 renomeado), View ▸ Visual Style
  (exclusivo, sem passo do desfazer, o projeto marcado como mudado) e
  Isolines... (dispara o ISOLINES); os menus no `femapp_pt_BR.ts`.

  Testes: cada item dispara o comando; o estilo visual muda o
  `SolidSettings` e não o desfazer.
  Arquivos: `main_window.cpp/.hpp`, `i18n/femapp_pt_BR.ts`,
  `test_solids.cpp`.
  Cobre: 18, 28, 29, 30.
  Feito em 2026-12-16. Draw ▸ Solids, Modify ▸ Solid Editing e Modify ▸
  Booleans; View ▸ Visual Style marcado pelo desenho (também depois de
  abrir um projeto), pelo `DraftingController::setVisualStyle`. Qualquer
  mudança do `SolidSettings` (o estilo, o ISOLINES, o Radius e o Distance
  do FILLETEDGE e do CHAMFEREDGE) marca o projeto como mudado. Os testes
  da 017 e da 019 que citavam "Region &Booleans" passaram a "&Booleans".

## Fase 6 — Medidas, roteiro e documentação

- [x] **T32** `bench_solids` em Release, o melhor de três: SUBTRACT de 100
  cilindros de um bloco; FILLETEDGE das 12 arestas de um bloco; salvar e
  abrir 1 mil cilindros com furo; montar a geometria de tela deles; a
  memória por sólido. Os números ficam aqui, contra o NFR-019b-03 e 04.
  Arquivos: `tests/perf/bench_solids.cpp`, `tests/CMakeLists.txt`.
  Cobre: N03, N04.
  Medido em 2026-12-16 (Release, 12 threads lógicas), o melhor de três:
  SUBTRACT de 100 cilindros de um bloco 179 ms (limite 2 s); FILLETEDGE
  das 12 arestas 11 ms (0,5 s); 1 mil cilindros com furo (3,8 MB no
  binário, 4,3 MB no texto) salvos em 47 e 119 ms e abertos em 0,71 e
  0,78 s (2 s); a geometria de tela refeita em 46 ms (1 s), com 684 mil
  triângulos e 398 mil segmentos; 56 kB por sólido com os caches.
  A primeira montagem, que faz as malhas dos sólidos (`BRepMesh`, cerca de
  7,5 ms por sólido, qualquer que seja o parâmetro), leva 7,8 s: fora do
  NFR-019b-04. Feitas em paralelo nas 12 threads, 1,2 s. Resolvido pela
  T38: a primeira montagem em 1,02 s, dentro do limite revisto de 1,1 s.
  A medida achou e corrigiu um custo quadrático no `FaceBatch::add` (um
  `reserve` exato a cada sólido refazia o vetor inteiro): a geometria
  refeita caiu de 2,7 s para 46 ms.

- [ ] **T33** [M] Roteiro manual (AC-8): a base de um pilar (um bloco com
  quatro furos por SUBTRACT de cilindros, arestas concordadas), uma peça
  por REVOLVE de uma região e um perfil extrudado num UCS inclinado;
  cortar com SLICE; medir com o MASSPROP; trocar o estilo visual; salvar e
  reabrir; os 30 FPS com 1 mil sólidos.
  Cobre: 01 a 29, N04.

  Adiado em 2026-12-16, como os roteiros da 009 à 019: fica para a sessão
  de testes manuais, registrado no roadmap (pendências). A feature segue em
  `implementando` até ele.

- [x] **T34** A documentação: `architecture.md` (os sólidos em `geom`, a
  tela, a versão 5 do formato) e o `README.md` (os comandos novos).
  Feito em 2026-12-16; o `architecture.md` também ganhou o `app` dos
  sólidos (menus, configurações, realce, modelo e propriedades).

- [x] **T38** A primeira montagem da tela em paralelo e a malha mais
  grossa (design §5.1, §5.7; revisão de 2026-12-16, pela T32): a deflexão
  da `SolidShape::mesh` absoluta, 1e-3 da diagonal da caixa do sólido; o
  `geom::prepareSolids(solids, isolines)` faz em paralelo (oneTBB) a malha,
  as arestas e as isolinhas que faltam; o `DrawingGpu` o chama antes de
  juntar as faces.

  Testes: o `prepareSolids` de 50 sólidos dá as mesmas malhas, arestas e
  isolinhas que a chamada em série; a malha de um cilindro com a deflexão
  nova (os nós sobre a superfície, a flecha dentro do limite); o
  `bench_solids` com a primeira montagem de 1 mil sólidos ≤ 1,1 s nesta
  máquina (o limite revisto do NFR-019b-04).
  Arquivos: `solid.hpp`, `detail/occt_solid.cpp`, `drawing_gpu.cpp`,
  `test_solid.cpp`, `bench_solids.cpp`.
  Cobre: 18, N04.
  Feito em 2026-12-16: a deflexão absoluta e o
  `prepareSolids` estão no código, com os dois testes. A primeira montagem
  de 1 mil cilindros com furo caiu de 7,8 s para 1,02 s (5 execuções, de
  1,015 a 1,087 s; os caches em 0,96 s nas 12 threads, 5,7 vezes a série,
  e a junção em 0,06 s), com 504 mil triângulos; a refeita, 44 ms. A CPU
  tem 6 núcleos físicos, então a série não escala mais. Copiar só a
  topologia para a malha não mudou nada. Com 0,3 rad em vez de 0,2 (cerca
  de 21 trechos num círculo, em vez de 32), 0,82 s e 384 mil triângulos.
  O mantenedor escolheu manter 0,2 rad e rever o NFR-019b-04: 1,1 s na
  primeira vez, 1 s depois.

## Fase 7 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`) e
  `geom` sem OCCT nos headers (`check_no_occt_in_public_headers`). Cobre: 27.
  Feito em 2026-12-16: o `clang-format` 19 limpo nos 68 arquivos da 019b,
  o `clang-tidy` limpo nos 49 `.cpp` dela, e os dois testes de headers
  verdes no `ctest` (1257 de 1257).
- [ ] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `geom` ≥ 80% no CI. Cobre: N05.
  Conferido em 2026-12-16: AC-1 a AC-7 têm testes automáticos e estão
  marcados (os snaps nas arestas no `test_point_resolver`, a escolha, a
  janela e o cruzamento no `test_drawing_picker`, o grip no
  `test_solid_commands`, as versões 4 e 6 no `test_project_v5`). Faltam o
  AC-8 (o roteiro manual, T33, adiado) e o AC-9 (a cobertura e o CI, pela
  T90).
- [x] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada
  Feito em 2026-12-16: o roadmap mantém a 019b em `implementando`, com a
  pendência do roteiro manual (T33); `architecture.md` e `README.md` na
  T34. A feature passa a `concluída` depois da T33 e da T90.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-019b-01 | T01, T03 | `test_solid.cpp` |
| REQ-019b-02 | T01, T09 a T14 | `test_solid.cpp`, `test_solid_boolean.cpp`, `test_solid_edit.cpp` |
| REQ-019b-03 | T01, T15 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-04 | T03, T16 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-05 | T03, T15, T16 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-06 | T03, T15, T16 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-07 | T09, T17 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-08 | T10, T17 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-09 | T09, T10, T17 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-10 | T17, T29 | `test_solid_commands.cpp`, `test_solids.cpp` (app) |
| REQ-019b-11 | T11, T18 | `test_solid_boolean.cpp`, `test_solid_commands.cpp` |
| REQ-019b-12 | T18 | `test_solid_commands.cpp`, `test_region_commands.cpp` |
| REQ-019b-13 | T12, T19 | `test_solid_edit.cpp`, `test_solid_commands.cpp` |
| REQ-019b-14 | T13, T20, T28 | `test_solid_edit.cpp`, `test_solid_commands.cpp`, `test_solids.cpp` (app) |
| REQ-019b-15 | T14, T20, T28 | `test_solid_edit.cpp`, `test_solid_commands.cpp`, `test_solids.cpp` (app) |
| REQ-019b-16 | T13, T14, T20 | `test_solid_edit.cpp`, `test_solid_commands.cpp` |
| REQ-019b-17 | T02, T21 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-18 | T04, T05, T26, T31 | `test_solid.cpp`, `test_drawing_detail.cpp`, `test_solids.cpp` (app) |
| REQ-019b-19 | T04, T05, T27 | `test_solid.cpp`, `test_drawing_picker.cpp` |
| REQ-019b-20 | T04, T23 | `test_solid.cpp`, `test_point_resolver.cpp` |
| REQ-019b-21 | T06, T22 | `test_solid.cpp`, `test_solid_commands.cpp` |
| REQ-019b-22 | T24 | `test_solid_commands.cpp` |
| REQ-019b-23 | T02, T30 | `test_solid.cpp`, `test_solids.cpp` (app) |
| REQ-019b-24 | T24, T29 | `test_solid_commands.cpp`, `test_solids.cpp` (app) |
| REQ-019b-25 | T07, T08, T25, T36 | `test_solid_record.cpp`, `test_project_v5.cpp` |
| REQ-019b-26 | T25 | `test_project_v5.cpp` |
| REQ-019b-27 | T01, T91 | `check_no_qt_includes`, `check_no_occt_in_public_headers` |
| REQ-019b-28 | T15 a T21, T28, T31, T36 | `test_solid_commands.cpp`, `test_solids.cpp` (app) |
| REQ-019b-29 | T15 a T20, T22, T31, T36 | `test_solid_commands.cpp`, `test_solids.cpp` (app) |
| REQ-019b-30 | T35 a T37, T31 | `test_solid.cpp`, `test_solid_commands.cpp`, `test_drawing_detail.cpp`, `test_drawing_picker.cpp`, `test_project_v5.cpp` |
| NFR-019b-01 | T02, T03, T06 | `test_solid.cpp` |
| NFR-019b-02 | T11 | `test_solid_boolean.cpp` |
| NFR-019b-03 | T32 | `bench_solids.cpp` |
| NFR-019b-04 | T32, T33, T38 | `bench_solids.cpp`, `test_solid.cpp`; roteiro manual |
| NFR-019b-05 | T92 | job de cobertura no CI |
