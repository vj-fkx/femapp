# Tarefas — 014 project-files

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca tarefas que dependem de ação do mantenedor.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-014-01`; `N01`
  significa `NFR-014-01`.
- Em toda tarefa, as suítes da 001 a 013 continuam passando.
- Textos da interface em inglês, por `tr()`.
- A igualdade dos números lidos é exata (bits), de propósito: o requisito é
  não perder nada (design §2). O teste diz isso no comentário.
- Antes de cada push: o g++ 13 com `-Wall -Wextra -Wpedantic -Werror` e
  `-O2` nos arquivos alterados **e nos arquivos gerados pelo moc** das
  classes com sinais alterados, e o clang-tidy (o clang-tidy 19 do Linux é
  mais estrito com `optional` e com parâmetros por valor).

## Fase 1 — Preparação

- [x] **T01** O nlohmann/json e o grafo do `io` (ADR 0012):
  - `nlohmann-json` no `vcpkg.json`;
  - o `io` passa a depender de `geom`, `mesher`, `setup` e
    `nlohmann_json::nlohmann_json` (pública);
  - o `check_no_qt_includes` passa a cobrir o `io`;
  - um teste mínimo que monta um `nlohmann::json` no `io` compila nas
    quatro configurações do CI (o CI é conferido na T90).

  Arquivos: `vcpkg.json`, `src/io/CMakeLists.txt`, `tests/CMakeLists.txt`.
  Cobre: N03.
  *Feito:* o vcpkg trouxe o nlohmann/json 3.12.0 (o baseline); o design
  e o ADR foram corrigidos de 3.11. O `check_no_qt_includes` já cobria o
  `io` desde a 003. O teste `test_json_dependency.cpp` confere a ida e volta
  exata de um double. Suíte local: 583 testes verdes.
- [x] **T02** Os ganchos de restauração, com os testes primeiro:
  - `BeamResult::data()`;
  - `Drawing::restore`: as entidades com os ids, o próximo id depois do
    maior entre `lastId` e os ids, uma revisão nova e o histórico de
    revisões limpo;
  - `Document::restore`: o mesmo, com as unidades, o caso ativo e as
    opções da análise.

  Arquivos: `beam_result.hpp`, `drawing.hpp/.cpp`, `document.hpp/.cpp`,
  `test_drawing.cpp`, `test_document.cpp`. Cobre: 03.
  *Feito:* `restore` mantém a ordem das entidades do desenho e ordena os
  itens do documento por id; depois dele, um `revert` sem edição a desfazer
  dá uma revisão nova. Suíte local: 585 testes verdes; clang-tidy e g++ 13
  `-O2 -Werror` limpos nos arquivos alterados.
- [x] **T03** [P] A câmera:
  - `Camera::setPose(target, yaw, pitch, distance)`, que limita o pitch e a
    distância como os outros movimentos;
  - `Viewport::setCamera`, que mantém o tamanho do widget;
  - os testes primeiro (a pose volta igual, bit a bit, e os limites).

  Arquivos: `camera.hpp/.cpp`, `viewport.hpp/.cpp`, `test_camera.cpp`.
  Cobre: 12.
  *Feito:* `setPose` também reduz o yaw a [−π, π], como a órbita, e ignora
  uma pose com valor não finito; `setCamera` copia a câmera inteira, com a
  projeção. Suíte local: 587 testes verdes; clang-tidy e g++ 13 `-O2 -Werror`
  limpos nos arquivos alterados.

## Fase 2 — O arquivo de projeto (`io`)

- [x] **T04** O codec (design §5.1):
  - os blobs `f64`, `i32`, `i64`, `u64` e `u8` em base64 little-endian,
    com tamanhos 0 a 3 mod 3;
  - os números não finitos como `"inf"`, `"-inf"` e `"nan"`;
  - as enumerações por nome, por tabela;
  - as variantes como um objeto de uma chave;
  - o leitor que acumula o ponteiro JSON para os erros.

  Testes primeiro: a ida e volta em bits, os caracteres inválidos, o
  tamanho errado e o nome desconhecido. Arquivos: `json_codec.hpp/.cpp`,
  `tests/unit/io/test_json_codec.cpp`. Cobre: 04, 07.
  *Feito:* o leitor (`JsonReader`) devolve `tl::expected` com um
  `CodecError` interno (tipo, ponteiro e detalhe), que o `project.cpp`
  converte em `ProjectError` na T08; o base64 só aceita a forma canônica, e
  os inteiros são conferidos contra o tipo pedido. Suíte local: 598 testes
  verdes; clang-tidy e g++ 13 `-O2 -Werror` limpos nos arquivos novos.
- [x] **T05** O desenho e o documento, com os testes primeiro (a ida e
  volta igual, com bits nos doubles), cobrindo:
  - as entidades: ponto, linha e polilinha aberta e fechada;
  - os 11 tipos de item e as 8 ações;
  - as seções: as 8 formas, as paredes finas, o polígono com furos e a
    genérica;
  - os alvos, com entidades, grupos, elementos, nós e geração;
  - as enumerações do `core` e do `setup`;
  - as molas rígidas (∞).

  Com os ajustes 3 a 5 do design §12: `Drawing::lastId()` e
  `Document::lastId()`, o cabeçalho interno `project_model.hpp`, e a ida e
  volta conferida por gravar duas vezes o mesmo texto e por campos.

  Arquivos: `drawing.hpp`, `document.hpp`, `project_model.hpp/.cpp`,
  `test_project_model.cpp`. Cobre: 02, 03, 04.
  *Feito:* o desenho e o documento vão e voltam com o mesmo texto e os
  números em bits; os alvos (entidades, elementos e nós) vão em blobs, e a
  unidade fica na raiz do arquivo (T08). Os alvos do `core` dentro dos dados
  de cada item não são gravados, porque o documento usa `Targets`. A leitura
  recusa id 0 ou repetido, tipo desconhecido, polilinha de um vértice e caso
  ativo inexistente, com o ponteiro. As macros `FEM_IO_TRY` e
  `FEM_IO_ASSIGN` ficam no `json_codec.hpp`, para as próximas tarefas.
  Suíte local: 603 testes verdes; clang-tidy e g++ 13 `-O2 -Werror` limpos
  nos arquivos alterados.
- [x] **T06** A malha e o mapa da 009 (design §5.2):
  - nós, blocos e grupos pelos índices internos, refeitos pelo
    `MeshBuilder`;
  - o mapa por elemento e por nó;
  - as malhas deduplicadas por ponteiro.

  Testes primeiro:
  - os tipos do `.msh` de teste (Line2/3, Tri3/6, Quad4/8/9, Tet4/10,
    Hex8/20/27, Wedge6/15, Pyr5), com ids esparsos e grupos;
  - os mesmos índices internos e coordenadas em bits;
  - o mapa de uma malha do MESH com nós em T;
  - um índice fora da malha e um id repetido viram `Inconsistent`.

  Arquivos: `project_results.cpp`, `test_project_mesh.cpp`. Cobre: 02, 03,
  07.
  *Feito:* `writeMesh`/`readMesh` e a `MeshTable` ficam declarados no
  cabeçalho interno `project_results.hpp`, como o `project_model.hpp` da
  T05. Os blocos vão na ordem dos tipos (a leitura recusa outra ordem), o
  tipo pelo nome do `core` (`"Tet10"`), e o mapa por nó com deslocamentos
  num blob `u64` e o vértice (entidade 0 = sem vértice). As malhas de teste
  cobrem os 15 tipos pedidos (o Pyr5 é o `Pyramid5`). Suíte local: 608
  testes verdes; clang-tidy e g++ 13 `-O2 -Werror` limpos nos arquivos
  novos.
- [x] **T07** Os resultados (design §5.3):
  - `AnalysisResult` com as opções, os avisos e os nós apoiados;
  - `StaticResult`, `SecondOrderResult` e `BucklingResult`;
  - as vigas em colunas, com os campos variáveis por deslocamentos;
  - o estado de referência numa tabela por ponteiro.

  Testes primeiro, no pórtico 2×2 da 010 com um caso estático, uma
  combinação de segunda ordem e uma flambagem de 3 modos, numa viga curva
  `Line3` exata e numa isoparamétrica:
  - `at(x)` de cada barra em 9 pontos, nos dois lados das cargas, igual em
    bits antes e depois;
  - o estado de referência compartilhado gravado uma vez;
  - um resultado com mais nós que a sua malha vira `Inconsistent`.

  Arquivos: `project_results.cpp`, `test_project_results.cpp`. Cobre: 02,
  03, 07.
  *Feito:* as vigas vão em colunas: um registro fixo de 116 valores por
  viga, 4 marcas, os índices do estado de referência e da viga
  isoparamétrica, e colunas de tamanho variável com deslocamentos (`ends`,
  `junctions`, os pedaços, os pontos, os pedaços fixos, `isoNodes` e
  `isoValues`). A ordem dos valores está documentada no código. O estado de
  referência e o `IsoBeamData` ficam em tabelas por resultado, cada um uma
  vez por ponteiro, e os modos continuam compartilhando o mesmo estado
  depois de lidos. Dentro dos blobs, os eixos das cargas isoparamétricas vão
  como 0 ou 1. As opções da análise do documento e do resultado usam as
  mesmas funções (`writeAnalysisSettings`). Suíte local: 613 testes verdes;
  clang-tidy e g++ 13 `-O2 -Werror` limpos nos arquivos alterados.
- [ ] **T08** `writeProject` e `readProject` inteiros, e uma primeira
  medição:
  - o envelope (`format`, `formatVersion`, `writtenBy`), as malhas, a
    atual com geração e `current`, os resultados com `current` e a `view`
    opaca;
  - os testes: salvar, ler e salvar de novo dá o mesmo texto (AC-1), e um
    item de resultado que não existe no documento vira `Inconsistent`;
  - o `bench_project_file` em versão inicial (só o `io`): o pórtico do
    `bench_line_mesh` com o resultado (N02) e o desenho de 10⁵ trechos com
    10⁶ Tet4 (N01).

  **Se passar dos limites, parar e propor a mitigação do design §10 antes
  de seguir.** Arquivos: `project.hpp/.cpp`, `test_project_file.cpp`,
  `tests/perf/bench_project_file.cpp`, `tests/CMakeLists.txt`. Cobre: 02,
  03, 04, N01, N02.
- [ ] **T09** Os arquivos e as versões:
  - `loadProject`;
  - `saveProject`, que grava em `<path>.tmp`, faz flush e renomeia, e
    apaga o `.tmp` na falha;
  - `NewerFormat`;
  - `migrate`, com a cadeia vazia na versão 1;
  - `tests/data/project/frame_v1.femapp`, gerado uma vez e versionado;
  - os arquivos com defeito: JSON inválido, campo faltando, tipo errado,
    base64 inválido, tamanho incoerente, índice fora da malha e versão 99.

  Testes: o erro e o ponteiro de cada arquivo com defeito; o exemplo da
  versão 1 abre igual ao projeto montado no teste; uma gravação que falha
  no meio (pasta só de leitura e um `.tmp` impossível) deixa o arquivo
  anterior igual byte a byte. Arquivos: `project.cpp`,
  `project_migration.cpp`, `tests/data/project/*`,
  `test_project_file.cpp`. Cobre: 03, 07, 08, 09.
- [ ] **T10** [P] A exportação VTU (design §5.6):
  - a tabela Gmsh → VTK com as permutações (Tet10, Hex20, Wedge15, Hex27);
  - as ordens acima de 2 como a célula linear, com aviso;
  - `DataArray` binário com cabeçalho UInt64;
  - os campos de ponto, de célula e do campo, com as unidades;
  - o `.pvd`;
  - os `.tmp` renomeados só no fim.

  Testes, com um leitor mínimo de XML e base64 no teste:
  - os tipos e a ordem dos nós de cada célula;
  - os valores iguais aos do `core` em bits;
  - o pórtico 2×2 com dois resultados e uma flambagem de 3 modos dá 5
    `.vtu` e um `.pvd`;
  - uma falha no meio não deixa nenhum arquivo final.

  Arquivos: `vtu_export.hpp/.cpp`, `test_vtu_export.cpp`. Cobre: 15, 16,
  17.

## Fase 3 — Integração (`app`)

- [ ] **T11** A vista (design §5.5):
  - `ViewState` com a câmera, a exibição, os resultados e
    `ResultDisplaySettings`;
  - `toJson` e `viewStateFrom`, em que uma chave faltando assume o padrão;
  - `MainWindow::viewState()` e `applyViewState()`.

  Testes: a ida e volta, o JSON parcial e a câmera aplicada ao viewport
  (offscreen). Arquivos: `view_state.hpp/.cpp`, `main_window.*`,
  `test_view_state.cpp`. Cobre: 12.
- [ ] **T12** [P] `ProjectSession` (design §5.7):
  - o caminho, `isModified` (o ponto limpo do `QUndoStack` ou o marcador),
    `markChanged`, `saved`, `reset` e o título com `[*]`.

  Testes:
  - uma edição marca, salvar limpa e desfazer até o ponto limpo limpa;
  - uma malha e um resultado novos marcam;
  - mover a câmera não marca.

  Arquivos: `project_session.hpp/.cpp`, `test_project_session.cpp`. Cobre:
  05, 06.
- [ ] **T13** [P] `RecentFiles` em `QSettings`.

  Testes, num `QSettings` de arquivo temporário:
  - no máximo 10, o último primeiro;
  - sem repetidos (caminhos canônicos);
  - `remove`.

  Arquivos: `recent_files.hpp/.cpp`, `test_recent_files.cpp`. Cobre: 10.
- [ ] **T14** A restauração e o retrato:
  - `DraftingController::restore`;
  - `ModelController::restore(project, scene)` (design §5.4): a geração da
    malha, `drawingRevision` com `kNeverRevision` e o estado analisado de
    cada resultado, além de limpar a pilha e emitir os sinais uma vez;
  - `ModelController::snapshot()`, que dá o `current` da malha e dos
    resultados.

  Testes:
  - um resultado atual abre atual e um desatualizado, desatualizado;
  - as escolhas de elementos por geração continuam valendo;
  - uma malha importada volta sem desenho;
  - uma entidade e um item novos recebem ids maiores (AC-2).

  Arquivos: `drafting_controller.*`, `model_controller.*`,
  `test_project_restore.cpp`. Cobre: 02, 03.
- [ ] **T15** `ProjectJob` (design §6):
  - abrir faz a leitura e a cena da malha no worker;
  - salvar, autosalvar e exportar rodam sobre o retrato;
  - um job por vez.

  Testes:
  - abrir e salvar rodam fora da thread da interface (o id da thread);
  - a falha volta com a mensagem do `ProjectError`, escrita pelo `app`;
  - um segundo pedido é recusado enquanto o primeiro roda.

  Arquivos: `project_job.hpp/.cpp`, `project_text.cpp` (as mensagens),
  `test_project_job.cpp`. Cobre: 07, 18.
- [ ] **T16** O menu File e a janela:
  - New, Open, Save e Save As, com os atalhos padrão;
  - o título pelo `ProjectSession`;
  - a pergunta Save/Discard/Cancel em New, Open e `closeEvent`;
  - o bloqueio das edições durante abrir e salvar (design §5.9);
  - a vista aplicada ao abrir;
  - o marcador ligado pela malha, pelos resultados e pelas opções de
    exibição.

  Testes (offscreen, com o diálogo trocado por um stub):
  - Cancelar mantém tudo;
  - Descartar abre e Salvar salva antes;
  - Save As grava e muda o título;
  - abrir restaura o projeto e a vista.

  Arquivos: `main_window.hpp/.cpp`, `test_main_window_project.cpp`. Cobre:
  01, 05, 06, 12, 18.
- [ ] **T17** File ▸ Recent Files, a linha de comando e o arrastar:
  - o submenu, que avisa e tira da lista um arquivo que sumiu;
  - `CliOptions::projectFile`, a partir de `QCoreApplication::arguments()`;
  - `setOrganizationName` em `main.cpp`;
  - `dropEvent` aceita `.femapp`.

  Testes: `parseCliOptions` com `.femapp`, com `.msh` e com os dois; o
  submenu com um arquivo que sumiu. Arquivos: `main_window.*`,
  `cli_options.*`, `main.cpp`, `test_cli_options.cpp`,
  `test_main_window_project.cpp`. Cobre: 10, 11.
- [ ] **T18** A recuperação (design §5.8):
  - `Recovery`, com a cópia, o arquivo do caminho original e a
    `QLockFile` por sessão;
  - o temporizador, que só dispara com alterações e sem job rodando;
  - File ▸ Autosave (Off, 2, 5, 10, 30 min) em `QSettings`;
  - a oferta no início, cujo projeto recuperado abre com alterações e
    ligado ao original;
  - a cópia apagada ao salvar, ao descartar e ao fechar.

  Testes, com intervalo de 50 ms numa pasta temporária:
  - grava só com alterações;
  - apaga ao salvar e ao fechar;
  - uma cópia órfã com a trava livre é oferecida, e a de outra sessão
    viva não.

  Arquivos: `recovery.hpp/.cpp`, `main_window.*`, `main.cpp`,
  `test_recovery.cpp`. Cobre: 13, 14.
- [ ] **T19** [P] File ▸ Export VTU:
  - o `VtuExport`, a partir do `ResultSet`, com os nomes dos casos e
    combinações e as unidades;
  - o diálogo de nome;
  - os avisos (ordens acima de 2) e a falha na barra de status ou em
    mensagem.

  Teste (offscreen): exportar o pórtico com resultados gera os arquivos.
  Arquivos: `main_window.*`, `test_main_window_project.cpp`. Cobre: 01,
  15, 17.
- [ ] **T20** O benchmark completo:
  - o `bench_project_file` com o `ProjectJob` e o timer de 10 ms na thread
    da interface: salvar e abrir os dois projetos, o tempo, o maior
    intervalo e o pico de memória;
  - ele grava `nfr_005_02.femapp`, o desenho de 10⁵ trechos com 10⁶ Tet4,
    para o roteiro.

  Arquivos: `tests/perf/bench_project_file.cpp`. Cobre: N01, N02, 18.
- [ ] **T21** [M] Roteiro manual (AC-10):
  - os menus e os atalhos;
  - o título e o marcador;
  - arrastar um `.femapp` e um `.msh`;
  - o progresso sem travar;
  - matar o processo e recuperar;
  - abrir a exportação no ParaView (o `.pvd` e os campos);
  - os 30 FPS do NFR-005-02 com o `nfr_005_02.femapp`.

  Adiado para a sessão de testes manuais, como os da 009 à 013. Cobre:
  01, 11, 14, 18, NFR-005-02.
- [ ] **T22** [P] Documentação:
  - `architecture.md` §6 (o `ProjectFile` e o `VtuWriter` como ficaram) e
    §5 (`ProjectJob`, `ProjectSession`, `Recovery`);
  - o README, com o arquivo de projeto e a exportação;
  - o NFR-005-02 da 005 aponta para o roteiro da T21.

  Arquivos: `specs/architecture.md`, `README.md`,
  `specs/features/005-drafting-basics/*`. Cobre: —.

## Fase 4 — Fechamento

- [ ] **T90** Build e testes verdes nos presets das três plataformas (CI)
- [ ] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`)
- [ ] **T92** Conferir todos os critérios de aceite de `requirements.md`
- [ ] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-014-01 | T16, T19, T21 | `test_main_window_project.cpp`, roteiro T21 |
| REQ-014-02 | T05, T06, T07, T08, T14 | `test_project_model.cpp`, `test_project_mesh.cpp`, `test_project_results.cpp`, `test_project_file.cpp`, `test_project_restore.cpp` |
| REQ-014-03 | T02, T05, T06, T07, T08, T09, T14 | `test_drawing.cpp`, `test_document.cpp`, `test_project_*.cpp`, `test_project_restore.cpp` |
| REQ-014-04 | T04, T05, T08 | `test_json_codec.cpp`, `test_project_model.cpp`, `test_project_file.cpp` |
| REQ-014-05 | T12, T16 | `test_project_session.cpp`, `test_main_window_project.cpp` |
| REQ-014-06 | T12, T16 | `test_project_session.cpp`, `test_main_window_project.cpp` |
| REQ-014-07 | T04, T06, T07, T09, T15 | `test_json_codec.cpp`, `test_project_mesh.cpp`, `test_project_results.cpp`, `test_project_file.cpp`, `test_project_job.cpp` |
| REQ-014-08 | T09 | `test_project_file.cpp` |
| REQ-014-09 | T09 | `test_project_file.cpp` (`frame_v1.femapp`) |
| REQ-014-10 | T13, T17 | `test_recent_files.cpp`, `test_main_window_project.cpp` |
| REQ-014-11 | T17, T21 | `test_cli_options.cpp`, roteiro T21 |
| REQ-014-12 | T03, T11, T16 | `test_camera.cpp`, `test_view_state.cpp`, `test_main_window_project.cpp` |
| REQ-014-13 | T18 | `test_recovery.cpp` |
| REQ-014-14 | T18, T21 | `test_recovery.cpp`, roteiro T21 |
| REQ-014-15 | T10, T19 | `test_vtu_export.cpp`, `test_main_window_project.cpp` |
| REQ-014-16 | T10 | `test_vtu_export.cpp` |
| REQ-014-17 | T10, T19 | `test_vtu_export.cpp` |
| REQ-014-18 | T15, T16, T20, T21 | `test_project_job.cpp`, `bench_project_file.cpp`, roteiro T21 |
| NFR-014-01 | T08, T20 | `bench_project_file.cpp` |
| NFR-014-02 | T08, T20 | `bench_project_file.cpp` |
| NFR-014-03 | T01, T04 a T10 | testes do `io` sem Qt e sem GPU, `check_no_qt_includes` |
| NFR-005-02 | T20, T21 | roteiro T21 (com o arquivo da T20) |
