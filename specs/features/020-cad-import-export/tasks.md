# Tarefas — 020 cad-import-export

Status: em andamento

> **Emenda de 2026-12-26 (mantenedor, [ADR 0029](../../decisions/0029-retirada-do-dxf.md)):
> o DXF saiu do aplicativo, para simplificar.** Ficam a importação de STEP e
> IGES e a exportação de STEP. As tarefas de DXF (T12 a T22, T27 e as partes de DXF das
> outras) foram feitas e desfeitas pela T31.
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0019](../../decisions/0019-troca-de-arquivos-cad.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-020-01`; `N01`
  significa `NFR-020-01`.
- Em toda tarefa, as suítes da 001 a 019b continuam passando sem mudar o
  que verificam, inclusive os arquivos de projeto `frame_v1` a `frame_v5`.
- Antes de cada commit: clang-format, o g++ 13 com `-Wall -Wextra
  -Wpedantic -Werror -O2` e o clang-tidy nos arquivos alterados; `geom` e
  `io` sem headers do Qt; o OCCT só nos `.cpp` e em `detail/` de `geom`.
- As tolerâncias são as do design §8: contagens exatas; volumes e posições
  do STEP a 1e-6 relativo; coordenadas do DXF lido a 1e-12 relativo; ida e
  volta do DXF a 1e-9 relativo; curvas aproximadas a 1e-6 da diagonal.
- Toda chamada ao OCCT fica num `try`/`catch (const Standard_Failure&)`
  (design §7): uma peça que falha vai para o relatório, o resto entra.

## Fase 1 — O resultado comum em `geom`

- [x] **T01** Os tipos e o formato (design §4, §5.1): `cad_exchange.hpp`
  com `CadFormat`, `CadLayer`, `CadEntity`, `CadSkip`, `CadSkipped`,
  `CadReport`, `CadImport`, os erros e o `CadProgress`; `cadFormatOf` pelo
  conteúdo (STEP, IGES pelas colunas 73 e o tamanho da linha, DXF com
  brancos e BOM; DWG e DXF binário reconhecidos para a mensagem).

  Testes: os cabeçalhos de cada formato, com CR LF e LF, com brancos e BOM;
  DWG, DXF binário, vazio e lixo dão o esperado.
  Arquivos: `include/fem/geom/cad_exchange.hpp`, `cad_exchange.cpp`,
  `CMakeLists.txt`, `tests/unit/geom/test_cad_exchange.cpp`.
  Cobre: 01, 05.
  Feito em 2026-12-17: o `cadFormatOf` devolve
  `tl::expected<CadFormat, CadReadError>` (decisão do mantenedor; design
  §4 corrigido): o DWG e o DXF binário dão `UnsupportedVersion` com o
  nome do formato. O header só declara o que já existe; `readStepIges`,
  `importEdit` e os outros entram nas suas tarefas. `CadReport::skip`
  junta o que ficou de fora por tipo e motivo (20 nomes no máximo).

- [x] **T02** `importEdit` e `exportedEntities` (design §4, §5.7, §5.8):
  as camadas casadas pelo nome sem caixa (`findLayer`) ou criadas com
  `nextLayerId`, sem mudar as existentes; os ids de `nextId`; a camada
  atual e ByLayer quando o arquivo não diz; as cotas no estilo com o nome
  ou no atual, com os gráficos da 018; vazio quando nada entra. A
  exportação: tudo, ou só a seleção, ignorando ids que não existem.

  Testes: camadas casadas ("WALLS" e "walls"), novas e a "0"; as
  propriedades das existentes intactas; cores ByLayer e explícitas; cotas
  com estilo conhecido e desconhecido; `CadImport` vazio dá edição vazia;
  o `DrawingEdit` aplicado e desfeito num passo; `exportedEntities` com e
  sem seleção.
  Arquivos: `cad_exchange.cpp`, `tests/unit/geom/test_cad_exchange.cpp`.
  Cobre: 02, 07, 14, 17, 19, 21, 28.
  Feito em 2026-12-17: as camadas do arquivo sem nome, ou um índice fora
  da tabela, vão para a camada atual; duas com o mesmo nome (sem caixa)
  viram uma só; as camadas do arquivo entram mesmo sem entidades nelas,
  desde que alguma entidade entre. O `exportedEntities` segue a ordem do
  desenho, uma vez cada.

- [x] **T03** O OCCT de troca (design §3, §10, ADR 0019): os toolkits
  TKDE, TKXSBase, TKDESTEP, TKDEIGES, TKXCAF, TKLCAF, TKCAF, TKCDF,
  TKVCAF, TKV3d e TKService no `CMakeLists.txt` de `geom`;
  `detail/occt_progress.hpp` (o `Message_ProgressIndicator` que chama o
  `report` e cujo `UserBreak` consulta o `stop_token`); o mutex que
  serializa as leituras e escritas STEP e IGES; um teste de fumaça que
  grava e lê um bloco em STEP e em IGES pelo XCAF.

  Testes: o fumaça (o volume do bloco de volta); o progresso cresce de 0 a
  1; o pedido de parada interrompe a leitura.
  Arquivos: `CMakeLists.txt`, `detail/occt_progress.hpp`,
  `detail/occt_exchange.cpp`, `.hpp`, `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 06, 26.
  Feito em 2026-12-17: `detail/occt_exchange` dá o `exchangeMutex`, o
  `lengthUnitOf`, o `newDocument` (um `TDocStd_Document` com o XCAF, sem a
  aplicação global), o `readDocument` (o passo 1 do §5.2) e o
  `writeStepDocument` (AP214 na unidade do documento). O `test_geom`
  passa a ver o OCCT (inclui e liga os toolkits) para montar os
  documentos dos testes. O OCCT escreve o seu relatório de transferência
  no console; fica assim por ora.

- [x] **T04** [P] Os arquivos de teste STEP e IGES (design §8, §10):
  `tests/tools/make_cad_fixtures.cpp`, que usa o OCCT diretamente e roda
  no build dos testes:
  - uma peça (cilindro com furo);
  - uma montagem com uma peça repetida em 3 posições, com nomes;
  - as faces soltas de um bloco;
  - uma superfície aberta;
  - fios soltos (reta, círculo, B-spline, Bézier, offset);
  - cores e camadas (níveis no IGES);
  - a mesma peça em mm e em polegadas; um STEP sem unidade.

  Também o STEP público do NIST CAx-IF em `tests/data/cad/`, com a origem
  e a licença em `tests/data/cad/README.md`.
  Arquivos: `tests/tools/make_cad_fixtures.cpp`, `tests/CMakeLists.txt`,
  `tests/data/cad/`.
  Cobre: (base de AC-1).
  Feito em 2026-12-17: o `make_cad_fixtures` roda no build (alvo
  `cad_fixtures`, de que o `test_geom` depende) e grava em
  `build/.../tests/cad_fixtures`; um teste confere que o OCCT lê todos.
  O IGES em polegadas pede o construtor do `IGESCAFControl_Writer` com a
  unidade (o `write.iges.unit` global é ignorado no OCCT 8). Não há STEP
  "sem unidade": o STEP e o IGES sempre declaram a sua; o aviso de
  unidade assumida fica para o DXF. O arquivo do NIST depende de baixá-lo
  (pedido ao mantenedor) e passa para a T10.

## Fase 2 — STEP e IGES em `geom`

- [x] **T05** `readStepIges`, sólidos (design §5.2 passos 1 a 4): o
  documento XCAF por leitura; o `DESTEP_Parameters` no STEP e o
  `Interface_Static` sob o mutex no IGES; a unidade do documento é a do
  desenho; o percurso das montagens com as localizações; a separação das
  folhas; `ShapeFix_Shape`, `BRepCheck_Analyzer`, volume positivo, a
  localização aplicada à geometria; os inválidos em `skipped` com o nome.

  Testes: a peça e a montagem (3 sólidos nas posições, volumes a 1e-6);
  um composto separado; um sólido danificado de propósito, reparado e
  contado; um que não tem reparo, deixado de fora com o nome.
  Arquivos: `detail/occt_exchange.cpp`, `cad_exchange.cpp`,
  `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 08, 09, 10, 11.
  Feito em 2026-12-17: o leitor do OCCT já cura as formas ao ler, então o
  `repaired` raramente passa de 0; um sólido sem reparo (`open_solid.step`,
  feito à mão em `tests/data/cad/`) chega pelo leitor como as suas faces e
  é contado como `OpenShell` ou `Invalid`, com o nome.

- [x] **T06** A costura e o que fica de fora (design §5.2 passos 5 e 7):
  `BRepBuilderAPI_Sewing` a 1e-6 e depois 1e-4 da diagonal; as cascas
  fechadas viram sólidos (`MakeSolid`, `ShapeFix_Solid`) e contam como
  costuradas; as faces que sobram contam como `OpenShell`; os vértices
  soltos como `Unsupported`.

  Testes: as faces soltas do bloco viram um sólido de volume certo,
  contado como costurado; a superfície aberta fica de fora com a contagem
  de faces; os pontos soltos contados.
  Arquivos: `detail/occt_exchange.cpp`, `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 10, 13.
  Feito em 2026-12-17.

- [x] **T07** As curvas soltas (design §5.2 passo 6, §3): o `edgeShapeOf`
  da ponte diz quando aproximou; o resto vira B-spline pelo
  `GeomConvert_ApproxCurve` a 1e-6 da diagonal da caixa da aresta,
  contado em `approximated`; os fios abertos em arestas; `occtEdgeOf`
  público em `detail` para a exportação.

  Testes: reta, círculo e B-spline exatos; a Bézier e o offset
  aproximados dentro de 1e-6 da diagonal (amostrados), contados; um fio de
  três arestas dá três curvas.
  Arquivos: `detail/occt_bridge.cpp`, `.hpp`, `detail/occt_exchange.cpp`,
  `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 12, N03.
  Feito em 2026-12-17: os escritores do OCCT gravam a curva offset já como
  B-spline, então o `offset.step` foi escrito à mão; as cônicas vêm exatas
  (círculo, elipse) e as B-splines como B-splines, sem aproximação.

- [x] **T08** Camadas, cores e nomes (design §5.2 passo 2): a cor da
  superfície, da curva ou a genérica, a mais próxima na árvore; a
  primeira camada do `XCAFDoc_LayerTool` (os níveis do IGES); os nomes
  das peças no relatório (os 20 primeiros).

  Testes: as camadas e as cores dos arquivos de teste no `CadImport` e,
  pelo `importEdit`, no desenho; sem camada nem cor, a atual e ByLayer.
  Arquivos: `detail/occt_exchange.cpp`, `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 14.
  Feito em 2026-12-17.

- [x] **T09** Unidades, progresso, cancelamento e paralelismo (design
  §5.2 passo 8): `fileUnit` e `unitAssumed` no relatório; o progresso em
  60% de leitura e 40% por folha; o cancelamento dá `Cancelled`; os
  passos 4 e 5 em `tbb::parallel_for` por folha.

  Testes: a peça em mm e em polegadas, lida num desenho em mm e em m, dá
  as mesmas medidas a 1e-6; o STEP sem unidade avisa; o cancelamento no
  meio não devolve nada; o resultado paralelo igual ao sequencial.
  Arquivos: `detail/occt_exchange.cpp`, `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 03, 06.
  Feito em 2026-12-17: a unidade do IGES vem do `UnitFlag` da seção global
  (o `UnitValue` vem vazio antes da transferência).

- [ ] **T10** [P] Os arquivos ruins e o de referência (design §7, §8): o
  inexistente (`CannotOpen`), o truncado e o corrompido (`Corrupt`, com a
  mensagem do OCCT); o STEP do NIST com as contagens do arquivo e todos os
  sólidos válidos.
  Arquivos: `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 05, 08, 09, 10, 11.
  Em 2026-12-17: os arquivos ruins (inexistente, truncado, lixo, DXF com
  extensão de STEP, IGES cortado ao meio) estão testados. Falta o arquivo
  de referência do NIST, que depende da permissão do mantenedor para o
  download.

- [x] **T11** `writeStep` (design §5.3): um documento XCAF com uma forma
  livre por entidade (o sólido; a região como face plana; a curva como
  aresta e a polilinha como fio; o ponto como vértice); as cotas contadas
  de fora; a cor resolvida e a camada pelo nome; o AP214 na unidade do
  projeto; `file.tmp` e `rename`; o `.tmp` apagado no cancelamento.

  Testes: a ida e a volta de um desenho com todas as entidades (volumes e
  áreas a 1e-6, as camadas e as cores); só a seleção; nada a exportar dá
  `Nothing` sem arquivo; a pasta sem escrita dá `CannotWrite` e o arquivo
  anterior fica.
  Arquivos: `detail/occt_exchange.cpp`, `cad_exchange.cpp`,
  `tests/unit/geom/test_cad_step.cpp`.
  Cobre: 21, 22, 25, N03.
  Feito em 2026-12-17: `occtEdgeOf` em `detail/occt_bridge.hpp`; a região
  vai como face plana, a polilinha como *wire*, o ponto como vértice; a
  cota fica de fora, contada. Suíte completa: 1290/1290.

## Fase 3 — Leitura de DXF em `io`

- [x] **T12** O léxico (design §5.4): os pares (código, valor) com a
  linha, CR LF e LF; os tipos pelo intervalo do código; `from_chars` para
  números; o texto em UTF-8 a partir do AC1021, o ANSI_1252 por tabela
  antes, U+FFFD e aviso nas outras páginas; os escapes `\U+XXXX`.

  Testes: pares válidos com brancos; código ilegível e número inválido
  dão `Corrupt` com a linha; par incompleto dá `Truncated`; acentos em
  1252 e em UTF-8; o escape.
  Arquivos: `src/io/dxf_lexer.cpp`, `.hpp`, `src/io/CMakeLists.txt`,
  `tests/unit/io/test_dxf_read.cpp`.
  Cobre: 05, 15, 17, N02.
  Feito em 2026-12-17.

- [x] **T13** [P] O OCS e as cores (design §5.5): o *arbitrary axis* e as
  transformações dos INSERT, nos dois sentidos; a tabela das 256 cores ACI
  e o *true color*.

  Testes: o OCS de extrusões +Z, −Z, inclinadas e quase-Z (o limite 1/64)
  contra os valores do DXF; ida e volta das transformações a 1e-12; as
  cores ACI conhecidas e o ACI exato de uma cor.
  Arquivos: `src/io/dxf_ocs.cpp`, `.hpp`, `src/io/dxf_colors.cpp`, `.hpp`,
  `tests/unit/io/test_dxf_read.cpp`.
  Cobre: 16, 17, 18.
  Feito em 2026-12-17.

- [x] **T14** O leitor, parte 1 (design §5.5): `dxf.hpp` com `readDxf` e
  `parseDxf`; o HEADER (`$ACADVER` AC1009 a AC1032, R12 sem ele;
  `$INSUNITS` e a escala; `$DWGCODEPAGE`); a tabela LAYER (nome, cor com o
  sinal, 420, congelada, travada); POINT, LINE, CIRCLE e ARC no OCS; a cor
  e a camada de cada entidade; o espaço do papel e os tipos de fora
  contados (REQ-020-20); o progresso e o cancelamento.

  Testes: um DXF R12 mínimo; as camadas e as cores (ACI, *true color*,
  ByLayer); círculos e arcos no XY e numa extrusão inclinada; entidades do
  papel e TEXT, MTEXT, HATCH, 3DSOLID e desconhecidas contadas por tipo;
  versão fora do intervalo recusada; o mesmo arquivo em m, mm e in, e sem
  `$INSUNITS` com o aviso.
  Arquivos: `src/io/include/fem/io/dxf.hpp`, `src/io/dxf_reader.cpp`,
  `tests/unit/io/test_dxf_read.cpp`, `tests/data/dxf/`.
  Cobre: 03, 05, 15, 16, 17, 20, 26.
  Feito em 2026-12-17: sem HEADER (R12 mínimo), `unitAssumed` e a unidade do
  projeto.

- [x] **T15** O leitor, parte 2: as polilinhas e as curvas (design §5.5):
  LWPOLYLINE (bulges, elevação, extrusão, fechada); POLYLINE 2D e 3D com
  VERTEX e SEQEND, as de malha e *polyface* de fora; ELLIPSE; SPLINE
  (grau, nós, controle, pesos, racional, fechada, periódica; por pontos
  de passagem quando não tem controle).

  Testes: cada uma no XY e inclinada, contra as coordenadas esperadas a
  1e-12; os bulges dão os arcos certos; as malhas contadas de fora.
  Arquivos: `src/io/dxf_reader.cpp`, `tests/unit/io/test_dxf_read.cpp`,
  `tests/data/dxf/`.
  Cobre: 16, 20.
  Feito em 2026-12-17.

- [x] **T16** Os blocos explodidos (design §5.5): os BLOCKS guardados; o
  INSERT com ponto, rotação, escala, extrusão e o ponto base; o MINSERT
  por colunas e linhas; os aninhados; a camada "0" e ByBlock; círculo e
  arco sob escala não uniforme viram elipse, polilinha com bulges vira
  splines por trecho; o espelho inverte os arcos; profundidade 32, bloco
  recursivo (`Corrupt` com o nome), 10⁷ entidades (`TooLarge`), escala
  zero (`Degenerate`); `exploded` no relatório.

  Testes: cada caso acima, com as posições a 1e-12 e as contagens.
  Arquivos: `src/io/dxf_reader.cpp`, `dxf_ocs.cpp`,
  `tests/unit/io/test_dxf_read.cpp`, `tests/data/dxf/`.
  Cobre: 18, N02.
  Feito em 2026-12-17. Desvio do design: a polilinha com bulges sob escala não
  uniforme vira retas e arcos de elipse (exatos), não splines.

- [x] **T17** As cotas (design §5.5): a tabela DIMSTYLE (os nomes); os
  tipos 0 a 5 por 70 & 7; o texto substituído (menos vazio e "<>"); o
  `textAt` pelo bit 128; a `normal` e o `xAxis` pela extrusão; a
  ordenada e o ARC_DIMENSION de fora; os blocos `*D` não explodidos.

  Testes: as seis cotas, com os pontos e as medidas; pelo `importEdit`, o
  estilo com o nome e o atual; o texto substituído mantido.
  Arquivos: `src/io/dxf_reader.cpp`, `tests/unit/io/test_dxf_read.cpp`,
  `tests/data/dxf/`.
  Cobre: 19, 20.
  Feito em 2026-12-17.

- [x] **T18** As versões e os arquivos ruins (design §8): os DXF de cada
  versão de R12 a 2018 com as entidades suportadas, gerados uma vez pelo
  `tests/data/dxf/make.py` (`ezdxf`) e guardados; os ruins (truncado,
  código inválido, número inválido, bloco recursivo, versão errada,
  escala zero) com o motivo e a linha.
  Arquivos: `tests/data/dxf/`, `tests/data/dxf/make.py`,
  `tests/unit/io/test_dxf_read.cpp`.
  Cobre: 05, 15, 16, N02.
  Feito em 2026-12-17. O `ezdxf` não está na máquina de desenvolvimento (a
  instalação depende da permissão do mantenedor), então o `make.py` escreve
  os DXF sem dependências, com a estrutura de cada versão; o `ezdxf`
  audita no CI o que o femapp grava (T27). `CadReport::textLossy` foi
  acrescentado para o aviso das páginas de código.

## Fase 4 — Escrita de DXF em `io`

- [x] **T19** O escritor, parte 1 (design §5.6): `dxfText` com HEADER
  (`$ACADVER` AC1027, `$HANDSEED`, `$INSUNITS`, `$MEASUREMENT`,
  `$DWGCODEPAGE`), CLASSES, as TABLES com *handles* e donos, os BLOCKS
  \*Model_Space e \*Paper_Space, o OBJECTS mínimo; a tabela LAYER (nome,
  cor, visível, travada); a cor 62 e 420, ByLayer 256; os números pelo
  `to_chars` mais curto; POINT, LINE, CIRCLE e ARC (no OCS da normal).

  Testes: a ida e a volta (`dxfText` → `parseDxf`) dessas entidades e das
  camadas a 1e-9 relativo; os *handles* únicos e os donos que existem;
  `$INSUNITS` de cada unidade.
  Arquivos: `src/io/dxf_writer.cpp`, `src/io/include/fem/io/dxf.hpp`,
  `tests/unit/io/test_dxf_write.cpp`.
  Cobre: 23, 24, N03.
  Feito em 2026-12-17.

- [x] **T20** O escritor, parte 2 (design §5.6): LWPOLYLINE quando plana
  (OCS, elevação, bulges), POLYLINE 3D quando não; ELLIPSE; SPLINE com a
  normal quando plana; as arestas das regiões e dos sólidos (sem as
  costuras) na camada e na cor deles, contadas em `asEdges`.

  Testes: a ida e a volta de cada uma, plana e inclinada; uma região com
  furo e um cilindro voltando como as suas arestas, contadas.
  Arquivos: `src/io/dxf_writer.cpp`, `tests/unit/io/test_dxf_write.cpp`.
  Cobre: 23, N03.
  Feito em 2026-12-17: a polilinha fora do plano com bulges sai como as suas
  peças uma a uma.

- [x] **T21** As cotas no DXF (design §5.6): a entrada DIMSTYLE de cada
  estilo usado (DIMTXT, DIMASZ, DIMEXO, DIMEXE, DIMGAP, DIMDEC, DIMADEC,
  DIMLFAC, DIMPOST, DIMTAD); um bloco \*D*n* por cota com as retas, as
  setas como SOLID e os traços do texto; a DIMENSION com o bloco, o
  estilo, os pontos e o texto medido.

  Testes: a ida e a volta das seis cotas (tipo, pontos, estilo pelo nome,
  texto substituído); o bloco de cada uma tem a geometria da 018.
  Arquivos: `src/io/dxf_writer.cpp`, `tests/unit/io/test_dxf_write.cpp`.
  Cobre: 19, 23.
  Feito em 2026-12-17. Limite do DXF: a cota radial com o texto movido guarda só
  a posição do texto (grupo 11), que volta também como o ponto da linha.

- [x] **T22** `writeDxf` (design §5.6, §7): `file.tmp` e `rename`; o
  progresso e o cancelamento (o `.tmp` apagado); nada a exportar dá
  `Nothing`; a pasta sem escrita dá `CannotWrite` e o anterior fica.

  Testes: cada caso acima; o arquivo gravado lido de volta igual ao
  `dxfText`.
  Arquivos: `src/io/dxf_writer.cpp`, `tests/unit/io/test_dxf_write.cpp`.
  Cobre: 21, 25.
  Feito em 2026-12-17.

## Fase 5 — `app`

- [x] **T23** `CadJob` e os textos (design §4, §6): a thread de trabalho
  com o `stop_source`; o progresso; os sinais `imported`, `exported`,
  `failed`; um job de CAD por vez, recusado com um job de projeto, uma
  importação de malha ou uma análise em curso; `lengthInMetres` no
  `setup` (se não houver equivalente); `cad_text` com os tipos, os
  motivos e os erros em `tr()`.

  Testes: o trabalho fora da thread da interface; o cancelamento; a
  recusa com outro job; os textos de cada motivo.
  Arquivos: `src/app/cad_job.cpp`, `.hpp`, `src/app/cad_text.cpp`,
  `.hpp`, `src/setup/…`, `tests/unit/app_widgets/test_cad_import.cpp`.
  Cobre: 05, 06, 27.
  Feito em 2026-12-17: o comprimento em metros vem do `setup::conversionFactor`
  (já existia). A recusa com outro job de CAD está testada; com o job de
  projeto, a importação de malha e a análise, o mesmo `refuseCad`.

- [x] **T24** A importação na janela (design §5.7, §6): File ▸ Import
  CAD... com os filtros; o IMPORT na linha de comando, entregue à janela
  como o MESH; o `QProgressDialog` com Cancel; o `importEdit` num
  `DrawingUndoCommand`; a seleção dos novos; o `CadReportDialog` e o
  resumo no console; vazio só com o relatório.

  Testes: o menu e o comando; um passo do desfazer, desfeito e refeito; a
  seleção; o relatório com as contagens; vazio sem passo; o cancelamento
  deixa o desenho como estava; um arquivo ruim dá a mensagem e o desenho
  intacto.
  Arquivos: `src/app/main_window.cpp`, `.hpp`,
  `src/app/drafting_controller.cpp`, `.hpp`,
  `src/app/cad_report_dialog.cpp`, `.hpp`,
  `tests/unit/app_widgets/test_cad_import.cpp`.
  Cobre: 01, 02, 04, 05, 06, 07.
  Feito em 2026-12-17: `ProjectPrompts` ganhou `cadImportPath`, `cadExportPath`
  e `askExportSelection` (os diálogos, trocados nos testes); soltar um
  arquivo de CAD na janela também importa.

- [x] **T25** A exportação na janela (design §5.8): File ▸ Export CAD...
  com os filtros STEP e DXF; a pergunta Selection ou tudo quando há
  seleção; o EXPORT com a opção Selection; a cópia do desenho para a
  thread; o relatório do que saiu; nada a exportar dito sem gravar.

  Testes: o menu e o comando, com e sem seleção; o arquivo gravado; o
  relatório; nada a exportar.
  Arquivos: `src/app/main_window.cpp`, `src/app/drafting_controller.cpp`,
  `tests/unit/app_widgets/test_cad_import.cpp`.
  Cobre: 21, 25.
  Feito em 2026-12-17.

- [x] **T26** O projeto e as traduções: salvar e reabrir um projeto com
  sólidos, curvas e cotas importados (versão 5, sem mudança do formato);
  malhar e atribuir ao importado; as traduções pt_BR.

  Testes: salvar e reabrir dá o mesmo desenho; a malha e uma atribuição
  numa curva importada; nenhum texto novo sem tradução no `.ts`.
  Arquivos: `src/app/i18n/femapp_pt_BR.ts`,
  `tests/unit/app_widgets/test_cad_import.cpp`.
  Cobre: 27, 28.
  Feito em 2026-12-17: os textos novos em pt_BR, com um teste que confere os
  contextos `CadText` e `CadJob` no `.ts`.

## Fase 6 — CI, medidas, roteiro e documentação

- [x] **T27** (retirada pela T31) O fuzzer e a auditoria no CI (design §8, §11):
  `tests/fuzz/fuzz_dxf.cpp` (libFuzzer + ASan sobre `parseDxf`, só com
  clang), com o corpus dos arquivos de teste, 5 min no job Linux; o
  `ezdxf` audita os DXF que os testes gravam, com zero erros.
  Arquivos: `tests/fuzz/fuzz_dxf.cpp`, `tests/CMakeLists.txt`,
  `.github/workflows/ci.yml`.
  Cobre: N02, N04.
  Feito em 2026-12-17: `FEMAPP_FUZZ` (clang) e o alvo `fuzz_dxf`; o passo do CI
  no linux-clang e a auditoria (`FEMAPP_DXF_AUDIT_DIR` nos testes de
  escrita, `tests/tools/audit_dxf.py` num venv). Verificação só no CI,
  que depende do push.

- [x] **T28** [P] `bench_cad_io` em Release, o melhor de três: ler um STEP
  de 1 mil cilindros com furo (≤ 5 s) e gravá-lo (≤ 5 s); ler um DXF de
  100 mil retas, arcos e polilinhas (≤ 2 s) e gravá-lo (≤ 1 s); os
  números anotados aqui.
  Arquivos: `tests/perf/bench_cad_io.cpp`, `tests/CMakeLists.txt`.
  Cobre: N01.
  Feito em 2026-12-17 (Release, MSVC, o melhor de três, com o clang-tidy
  rodando ao lado): STEP de 1 mil buchas (cilindro com furo) gravado em
  1,5 s e lido em 3,6 s, com os 1 mil sólidos de volta; DXF de 100 mil
  retas, arcos e polilinhas (15,6 MB) gravado em 0,16 s e lido em 0,47 s.

- [ ] **T29** [M] Roteiro manual (AC-7): importar um STEP de uma montagem
  real e um DXF de planta do AutoCAD, ler o relatório, malhar o
  importado; exportar em STEP e DXF e abrir no FreeCAD e no DWG TrueView,
  sem erros e com as camadas.
  Cobre: N04, 01 a 28.

- [x] **T30** A documentação: `architecture.md` (a troca de arquivos em
  `geom` e `io`, os toolkits do OCCT) e `README.md` (os formatos, o
  `ezdxf` e o fuzzer no CI).
  Arquivos: `specs/architecture.md`, `README.md`.
  Cobre: 26.
  Feito em 2026-12-17; o README também tem File ▸ Import CAD e Export CAD,
  e o `tests/data/cad/README.md` e o `tests/data/dxf/README.md` dizem de
  onde vem cada arquivo.

- [x] **T31** (emenda de 2026-12-26, ADR 0029) Retirar o DXF: `io`
  (`dxf_*`, `dxf.hpp`), os hooks em `geom` (`CadFormat::Dxf` e os campos do
  relatório e dos erros que só ele usava) e no `app` (filtros, textos,
  traduções, soltar o arquivo), os testes e os dados, o fuzzer, a auditoria,
  o CI e a parte de DXF do `bench_cad_io`. Os testes da janela passam a usar
  arquivos STEP; um DXF é recusado como formato desconhecido.
  Cobre: 01, 05, 21.
  Feito em 2026-12-26: suíte completa no Windows (Debug), 2069/2069 e os 3 de
  fumaça.

## Fase 7 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI),
  com o fuzzer e a auditoria do `ezdxf`
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
  O fuzzer e a auditoria do DXF saíram com o DXF (ADR 0029).
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `geom` e `io`
  sem Qt; o OCCT fora dos headers públicos
  (`check_no_occt_in_public_headers`)
  Em 2026-12-17: `clang-format` e `clang-tidy` limpos nos arquivos da
  feature; `geom` e `io` sem Qt; nenhum header do OCCT em
  `geom/include` nem `io/include`. Suíte completa no Windows (MSVC):
  1326/1326, com `check_no_occt_in_public_headers`.
- [ ] **T92** Conferir todos os critérios de aceite de `requirements.md`,
  com a cobertura de `geom` e do DXF em `io` ≥ 80% (N05)
  Em 2026-12-17: AC-1 a AC-4 e AC-6 cumpridos pelos testes; AC-5 e AC-8
  aguardam o CI (o fuzzer e a cobertura, com o passo novo do DXF em
  `io`); AC-7 é o roteiro manual adiado (T29).
- [x] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-020-01 | T01, T24 | `test_cad_exchange.cpp`, `test_cad_import.cpp` |
| REQ-020-02 | T02, T24 | `test_cad_exchange.cpp`, `test_cad_import.cpp` |
| REQ-020-03 | T09, T14 | `test_cad_step.cpp`, `test_dxf_read.cpp` |
| REQ-020-04 | T24 | `test_cad_import.cpp` |
| REQ-020-05 | T01, T10, T12, T14, T18, T23, T24 | `test_cad_exchange.cpp`, `test_cad_step.cpp`, `test_dxf_read.cpp`, `test_cad_import.cpp` |
| REQ-020-06 | T03, T09, T23, T24 | `test_cad_step.cpp`, `test_cad_import.cpp` |
| REQ-020-07 | T02, T24 | `test_cad_exchange.cpp`, `test_cad_import.cpp` |
| REQ-020-08 | T05, T10 | `test_cad_step.cpp` |
| REQ-020-09 | T05, T10 | `test_cad_step.cpp` |
| REQ-020-10 | T05, T06, T10 | `test_cad_step.cpp` |
| REQ-020-11 | T05, T10 | `test_cad_step.cpp` |
| REQ-020-12 | T07 | `test_cad_step.cpp` |
| REQ-020-13 | T06 | `test_cad_step.cpp` |
| REQ-020-14 | T02, T08 | `test_cad_exchange.cpp`, `test_cad_step.cpp` |
| REQ-020-15 | T12, T14, T18 | `test_dxf_read.cpp` |
| REQ-020-16 | T13, T14, T15, T18 | `test_dxf_read.cpp` |
| REQ-020-17 | T02, T12, T13, T14 | `test_cad_exchange.cpp`, `test_dxf_read.cpp` |
| REQ-020-18 | T13, T16 | `test_dxf_read.cpp` |
| REQ-020-19 | T02, T17, T21 | `test_cad_exchange.cpp`, `test_dxf_read.cpp`, `test_dxf_write.cpp` |
| REQ-020-20 | T14, T15, T17 | `test_dxf_read.cpp` |
| REQ-020-21 | T02, T11, T22, T25 | `test_cad_exchange.cpp`, `test_cad_step.cpp`, `test_dxf_write.cpp`, `test_cad_import.cpp` |
| REQ-020-22 | T11 | `test_cad_step.cpp` |
| REQ-020-23 | T19, T20, T21 | `test_dxf_write.cpp` |
| REQ-020-24 | T19 | `test_dxf_write.cpp` |
| REQ-020-25 | T11, T22, T25 | `test_cad_step.cpp`, `test_dxf_write.cpp`, `test_cad_import.cpp` |
| REQ-020-26 | T03, T14, T30, T91 | build (sem Qt; `check_no_occt_in_public_headers`) |
| REQ-020-27 | T23, T26 | `test_cad_import.cpp` |
| REQ-020-28 | T02, T26 | `test_cad_exchange.cpp`, `test_cad_import.cpp` |
| NFR-020-01 | T28 | `bench_cad_io.cpp` |
| NFR-020-02 | T12, T16, T18, T27 | `test_dxf_read.cpp`, `fuzz_dxf.cpp` |
| NFR-020-03 | T07, T11, T19, T20 | `test_cad_step.cpp`, `test_dxf_write.cpp` |
| NFR-020-04 | T27, T29 | auditoria do `ezdxf` no CI; roteiro manual |
| NFR-020-05 | T92 | job de cobertura no CI |
