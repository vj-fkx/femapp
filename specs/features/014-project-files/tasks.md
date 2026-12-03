# Tarefas — 014 project-files

Status: em andamento (revisto para o formato binário, ADR 0013)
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

  (Os blobs em base64 foram revistos na T08, ADR 0013; o base64 fica para
  o VTU.)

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
- [x] **T08** Os blobs como nós binários (design §5.1.1, ADR 0013):
  - `writeBlob<T>` devolve um `binary_t` com os bytes em little-endian e o
    tipo no `subtype` (1 = `f64` … 5 = `u8`);
  - `JsonReader::blob<T>` lê esse nó, conferindo o tipo e o tamanho, ou um
    array de números (o formato de texto): inteiros dentro do tipo, ou, no
    `f64`, números e `"inf"`, `"-inf"` e `"nan"`;
  - o base64 continua no `json_codec`, para o VTU;
  - os testes da T04 a T07 que olhavam a forma `{type, count, base64}`
    passam a olhar o nó binário.

  Testes primeiro: o nó de cada tipo em bits; a leitura do nó e do array;
  o tipo errado, o tamanho errado e um elemento fora do tipo
  (`InvalidBlob`); os não finitos no array. Arquivos: `json_codec.hpp/.cpp`,
  `test_json_codec.cpp` e os testes da T05 a T07. Cobre: 04, 07, 19.
  *Feito:* numa máquina little-endian, os bytes vão e voltam por `memcpy`.
  Os erros de um blob binário apontam para o próprio blob, e os de um
  array, para o elemento (`/data/1`). Um auxiliar de teste,
  `tests/unit/io/tree_text.hpp`, troca os blobs por arrays de números e
  passa a árvore por texto, como o formato de texto fará; os testes da T05
  a T07 conferem as duas formas (o texto e a árvore com os nós binários). A
  contagem das vigas (`has`) passou a ser lida pelo próprio blob. Suíte
  local: 613 testes verdes; clang-tidy e g++ 13 `-O2 -Werror` limpos nos
  arquivos alterados.
- [x] **T09** [P] O CRC32 (design §5.1.2): o polinômio do zlib, por fatias
  de 8 bytes, com as tabelas geradas em tempo de compilação, e uma função
  que continua um CRC já começado.

  Testes primeiro: `"123456789"` → `CBF43926`; tamanhos 0 a 17 e
  alinhamentos diferentes iguais ao cálculo byte a byte; um buffer de
  1 MB em pedaços igual a ele inteiro. Arquivos: `crc32.hpp/.cpp`,
  `test_crc32.cpp`. Cobre: 04.
  *Feito:* `detail::crc32(bytes, crc = 0)`; passar o resultado anterior
  continua o cálculo. Os bytes são combinados um a um, então o valor não
  depende da ordem dos bytes da máquina nem do alinhamento. O teste compara
  com a definição bit a bit em 8 alinhamentos e tamanhos 0 a 17, e com
  1 MB cortado em pedaços desiguais. Suíte local verde; clang-tidy e g++ 13
  `-O2 -Werror` limpos.
- [x] **T10** O formato binário (design §5.1.2):
  - `encodeBinary(tree, writtenBy)`: o cabeçalho, a árvore em pré-ordem
    com as etiquetas 0 a 9, os blocos alinhados a 8 e os três CRC;
  - `decodeBinary(bytes)`: as conferências na ordem do design (assinatura,
    `headerCrc`, versão, tamanho, CRC das partes, árvore), com erros
    `Corrupted` que dizem a parte e o byte, e `NewerFormat` com a versão;
  - a profundidade até 64.

  Testes primeiro:
  - a ida e volta de uma árvore com todas as etiquetas, inclusive blobs
    vazios e de cada tipo, igual (`==` da árvore) e com os mesmos bytes ao
    gravar de novo;
  - a assinatura errada; o arquivo truncado em 40 pontos espalhados; um
    byte trocado no cabeçalho, na árvore e nos blocos; uma etiqueta
    desconhecida e uma profundidade 65 (com os CRC refeitos no teste); um
    blob fora dos blocos ou desalinhado; uma versão 2 com o CRC certo.

  Arquivos: `binary_format.hpp/.cpp`, `test_binary_format.cpp`. Cobre: 04,
  07.
  *Feito:* `encodeBinary` e `decodeBinary` ficam em `fem::io::detail`, com
  um `BinaryError` próprio (`UnknownFormat`, `Corrupted`, `NewerFormat`),
  que a T12 traduz para o `ProjectError`. Também há
  `hasBinarySignature`, para a detecção do formato.
  - **Escrita:** os blobs são copiados uma vez só, direto para o arquivo, e o
    CRC deles vai sendo continuado.
  - **Cabeçalho:** o enchimento depois do `writtenBy` faz o cabeçalho ter
    tamanho múltiplo de 8. Esse enchimento e o do fim da árvore têm de ser
    zeros, e o `treeSize` e o `blobsSize` incluem o próprio enchimento.
  - **Leitura:** recusa como `Corrupted` também a versão 0, uma chave
    repetida num objeto, bytes depois do último blob e contagens maiores que
    o resto da árvore. Essa última conferência evita alocar memória à toa.
  - **Profundidade:** a raiz tem profundidade 1, e 64 níveis são aceitos.
  - **Testes:** 8 casos e 214 verificações. Suíte local verde; clang-tidy e
    g++ 13 `-O2 -Werror` limpos.
- [x] **T11** [P] O formato de texto (design §5.1.3):
  - `writeText(tree)`, em fluxo: 2 espaços por nível, chaves ordenadas,
    blobs como arrays de 8 números por linha, todo número pelo `dump` do
    nlohmann e os não finitos dos blobs como strings;
  - `readText(text)`: o `parse` do nlohmann, com `InvalidJson` com a linha
    e a coluna.

  Testes primeiro: a ida e volta de uma árvore com blobs de cada tipo (os
  blobs voltam como arrays e são lidos pelo `JsonReader::blob` iguais, em
  bits); o texto esperado de uma árvore pequena, caractere a caractere;
  os não finitos; um JSON inválido com a linha e a coluna. Arquivos:
  `text_format.hpp/.cpp`, `test_text_format.cpp`. Cobre: 07, 19.
  *Feito:* `writeText` e `readText` ficam em `fem::io::detail`, e o
  `readText` devolve um `TextError` com a linha, a coluna (em bytes, a
  partir de 1) e a mensagem do nlohmann.
  - **Arrays e objetos comuns:** saem como no `dump(2)`, um item por linha.
  - **Blobs:** 8 números por linha; as linhas seguintes ficam um nível mais
    para dentro.
  - **Fim do arquivo:** o texto termina com uma quebra de linha.
  - **Posição do erro:** a linha e a coluna são calculadas a partir do
    `byte` da exceção do nlohmann, que só é capturada ali.
  - **Testes:** o texto de uma árvore pequena é conferido caractere a
    caractere. Na ida e volta, os blobs dos 5 tipos voltam com os mesmos
    bits, e a árvore lida é igual à do auxiliar `throughText`. Os erros de
    sintaxe são conferidos em 4 casos. Suíte local verde; clang-tidy e
    g++ 13 `-O2 -Werror` limpos.
- [x] **T12** `writeProject` e `readProject` inteiros, e a medição:
  - a árvore: `units`, `drawing`, `document`, as malhas, a atual com
    geração e `current`, os resultados com `current` e a `view` opaca; no
    texto, também `format`, `formatVersion` e `writtenBy`;
  - `ProjectFormat`, `projectFormatOf` e os tipos de erro novos
    (`UnknownFormat`, `Corrupted`);
  - `readProject` reconhece o formato pelo conteúdo;
  - o `bench_project_file` (só o `io`), no binário e, só informativo, no
    texto: o pórtico do `bench_line_mesh` com o resultado (N02) e o desenho
    de 10⁵ trechos com a malha de pelo menos 10⁶ Tet4 (`tetCube(56)`, N01).

  Testes:
  - salvar, ler e salvar de novo dá o mesmo arquivo, em cada formato
    (AC-1);
  - binário → texto → binário dá o primeiro arquivo (AC-12);
  - a detecção com qualquer extensão, com BOM e espaços antes do `{`, e
    nem um nem outro (`UnknownFormat`);
  - um item de resultado que não existe no documento, dois resultados do
    mesmo item e um índice de malha inválido são `Inconsistent`, com o
    mesmo ponteiro nos dois formatos.

  **Se o binário passar dos limites, parar e propor a tabela de valores
  únicos do design §10 antes de seguir.** Arquivos: `project.hpp/.cpp`,
  `test_project_file.cpp`, `tests/perf/bench_project_file.cpp`,
  `tests/CMakeLists.txt`. Cobre: 02, 03, 04, 19, 20, N01, N02.
  *Feito:* `writeProject` monta uma árvore só; o binário a grava com o
  `writtenBy` no cabeçalho, e o texto acrescenta `format`, `formatVersion` e
  `writtenBy` à raiz.
  - **Leitura:** o `readProject` detecta o formato e converte os erros do
    binário (`Corrupted`, `NewerFormat`) e do texto (`InvalidJson`, com
    "line L, column C") em `ProjectError`.
  - **Versão:** um `static_assert` garante uma versão só para os dois
    formatos.
  - **Testes** (`test_project_file.cpp`), nos dois formatos:
    - salvar, ler e salvar de novo dá o mesmo arquivo;
    - binário → texto → binário dá o primeiro arquivo;
    - a detecção com BOM e espaços, e 7 conteúdos que não são projeto;
    - as mesmas incoerências, com o mesmo ponteiro;
    - binário truncado e versão 2 nos dois formatos.
  - **Medição** (Release, máquina do mantenedor, melhor de 3):

    | Caso | Formato | Tamanho | Salvar | Abrir | Limite |
    |------|---------|---------|--------|-------|--------|
    | N01: 10⁵ trechos e 1 053 696 Tet4 | binário | 42,5 MB | 0,33 s | 0,45 s | 5 s |
    | N01 | texto (1 vez) | 76,8 MB | 1,72 s | 2,37 s | nenhum |
    | N02: pórtico, 186 705 elementos e o resultado | binário | 251,4 MB | 0,95 s | 1,04 s | 2 s |
    | N02 | texto (1 vez) | 412,1 MB | 8,72 s | 13,18 s | nenhum |

    O binário cumpre os limites com folga, então a tabela de valores únicos
    do design §10 não foi necessária. Suíte local verde; clang-tidy e g++ 13
    `-O2 -Werror` limpos.
- [x] **T13** Os arquivos e as versões:
  - `loadProject`, que devolve o `LoadedProject` com o formato e libera o
    buffer do arquivo depois de montar a árvore;
  - `saveProject(project, path, appVersion, format)`, que grava em
    `<path>.tmp`, faz flush e renomeia, e apaga o `.tmp` na falha;
  - `migrate`, com a cadeia vazia na versão 1, igual nos dois formatos;
  - `tests/data/project/frame_v1.femapp` e `frame_v1.femapp.json`, gerados
    uma vez e versionados;
  - os arquivos com defeito: binário truncado e com CRC errado, JSON
    inválido, e, nos dois formatos, campo faltando, tipo errado, blob
    incoerente, índice fora da malha e versão 99.

  Testes: o erro e o ponteiro (ou o byte, ou a linha) de cada arquivo com
  defeito; os dois exemplos da versão 1 abrem iguais ao projeto montado no
  teste; uma gravação que falha no meio (pasta só de leitura e um `.tmp`
  impossível) deixa o arquivo anterior igual byte a byte. Arquivos:
  `project.cpp`, `project_migration.cpp`, `tests/data/project/*`,
  `test_project_file.cpp`. Cobre: 03, 07, 08, 09, 20.
  *Feito:* `loadProject` monta a árvore, solta os bytes do arquivo e só
  então converte; `saveProject` grava o `.tmp`, faz flush e renomeia, e só
  apaga um `.tmp` que ele mesmo criou.
  - **Versões:** `migrate` (`project_migration.hpp/.cpp`) recebe a versão
    do cabeçalho do binário (agora no `BinaryContent`) ou do `formatVersion`
    do texto. A cadeia está vazia, e um `static_assert` obriga quem subir a
    versão a escrever o passo.
  - **Arquivos** (`tests/data/project/`, com README): os dois `frame_v1` e
    13 arquivos com defeito, gerados pelo teste oculto
    `[generate-project-data]`. O `.gitattributes` os guarda byte a byte.
  - **Testes:**
    - cada arquivo com defeito dá o tipo e o lugar do erro;
    - os `frame_v1`, regravados, dão o mesmo arquivo. Comparados ao projeto
      montado no teste, os inteiros e textos são iguais, e os doubles iguais
      a 1e-9, porque outro compilador pode mudar os últimos bits do
      resultado;
    - gravar e abrir nos dois formatos, e um arquivo que não existe;
    - a falha com um `.tmp` impossível (uma pasta com o nome dele) e com o
      arquivo aberto por outro programa (Windows) ou a pasta só de leitura
      (Linux e macOS, pulado como root) deixa o arquivo anterior igual
      byte a byte.
- [x] **T14** [P] A exportação VTU (design §5.6):
  - a tabela Gmsh → VTK com as permutações (Tet10, Hex20, Wedge15, Hex27);
  - as ordens acima de 2 como a célula linear, com aviso;
  - `DataArray` binário com cabeçalho UInt64 (o base64 do `json_codec`);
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
  *Feito:* `exportVtu` e `detail::vtkCellOf`; os arquivos são gravados um a
  um como `.tmp` e renomeados juntos no fim.
  - **Ajuste aprovado** (design §12, item 6): Wedge18 → 32, Pyramid13 → 27
    e Pyramid14 → 27 sem o centro da base, com aviso.
  - **Testes** (com um leitor mínimo de XML no teste):
    - a ordem dos nós dos 90 tipos, conferida pelas coordenadas de
      referência do Gmsh contra as arestas e faces de cada célula VTK;
    - o `all_types.msh` dá os tipos certos e um aviso por tipo reduzido;
    - o pórtico, com um resultado linear, um de segunda ordem e uma
      flambagem de 3 modos, dá 5 `.vtu` e o `.pvd`, com os nomes, as
      unidades e os valores do `core` em bits;
    - um `.tmp` impossível no meio não deixa nenhum arquivo.
  - Suíte local verde (643); clang-tidy e g++ 13 `-O2 -Werror` limpos.

## Fase 3 — Integração (`app`)

- [x] **T15** A vista (design §5.5):
  - `ViewState` com a câmera, a exibição, os resultados e
    `ResultDisplaySettings`;
  - `toJson` e `viewStateFrom`, em que uma chave faltando assume o padrão;
  - `MainWindow::viewState()` e `applyViewState()`.

  Testes: a ida e volta, o JSON parcial e a câmera aplicada ao viewport
  (offscreen). Arquivos: `view_state.hpp/.cpp`, `main_window.*`,
  `test_view_state.cpp`. Cobre: 12.
  *Feito:* `view_state.hpp/.cpp` com o JSON da câmera, da exibição e dos
  resultados (enumerações por nome), e `readViewport` / `applyToViewport`
  para a parte do viewport.
  - **`MainWindow`:** `viewState()` e `applyViewState()`. Esta aplica a vista
    ao viewport, acerta as marcas do menu View, as opções da barra de
    resultados, o resultado escolhido e o modo (pelo `ResultsPanel`, se o
    resultado ainda existe), as seções e a exibição do resultado.
  - **Apoio:** `ResultView::chosenItem()` e `chosenMode()`, e
    `ResultsPanel::showItem(item, mode)`, que também avisa a escolha.
  - **Testes** (`test_app_widgets`, offscreen): a ida e volta bit a bit,
    também pelo texto; o JSON vazio, parcial, com tipos e nomes errados; a
    vista aplicada a um `Viewport` e lida de volta.
  - **Não verificado aqui:** o `applyViewState` com a janela inteira, que
    não tem teste unitário. Ele é exercitado na abertura (T18 a T20) e no
    roteiro manual.
- [x] **T16** [P] `ProjectSession` (design §5.7):
  - o caminho e o formato, `isModified` (o ponto limpo do `QUndoStack` ou
    o marcador), `markChanged`, `saved(path, format)`,
    `reset(path, format, modified)` e o título com `[*]`.

  Testes:
  - uma edição marca, salvar limpa e desfazer até o ponto limpo limpa;
  - uma malha e um resultado novos marcam;
  - mover a câmera não marca;
  - o formato começa binário, se mantém num `saved` com o mesmo formato e
    muda num `saved` com o outro.

  Arquivos: `project_session.hpp/.cpp`, `test_project_session.cpp`. Cobre:
  05, 06, 20.

  *Feito (2026-12-01):*
  - **`ProjectSession`:** liga-se ao `cleanChanged` da pilha, então
    desfazer e refazer até o ponto limpo também avisam. `modifiedChanged`
    só é emitido quando o estado muda, e `pathChanged` só quando o caminho
    muda. `saved` e `reset` acertam o ponto limpo da pilha. O título é
    "Untitled[*] — femapp" ou o nome do arquivo (com `.femapp.json`
    inteiro), com `tr("Untitled")`.
  - **Testes** (`test_app`, que agora liga `fem::io`): os quatro do plano e
    o `reset` de abrir, recuperar e New.
  - **Não verificado aqui:** quem chama `markChanged` (a malha, o
    resultado, as opções de exibição) e o fato de a câmera não chamar é a
    ligação da `MainWindow`, testada na T20. Aqui o teste da câmera só
    mostra que a sessão não muda sem a pilha ou o marcador.
- [x] **T17** [P] `RecentFiles` em `QSettings`.

  Testes, num `QSettings` de arquivo temporário:
  - no máximo 10, o último primeiro;
  - sem repetidos (caminhos canônicos);
  - `remove`.

  Arquivos: `recent_files.hpp/.cpp`, `test_recent_files.cpp`. Cobre: 10.

  *Feito (2026-12-01):*
  - **`RecentFiles`:** a lista fica na chave `project/recentFiles`. Os
    caminhos são guardados canônicos quando o arquivo existe; senão,
    absolutos e limpos. No Windows e no macOS a comparação ignora
    maiúsculas. O `remove` também tira o caminho como foi dado, porque um
    arquivo que sumiu não tem mais caminho canônico.
  - **Testes** (`test_app`, num INI de pasta temporária):
    - 12 adicionados guardam os 10 últimos, o último primeiro;
    - a lista volta numa outra `QSettings` sobre o mesmo arquivo;
    - um tamanho menor;
    - grafias diferentes do mesmo arquivo (`..`, `./`, maiúsculas no
      Windows) não repetem;
    - o arquivo apagado sai da lista.
  - **Não verificado aqui:** o submenu Recent Files e o aviso do arquivo
    que sumiu, que são da T20 e do roteiro manual.
- [x] **T18** A restauração e o retrato:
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

  *Feito (2026-12-02):*
  - **`DraftingController::restore(entities, lastId, meshCurrent)`:**
    cancela o comando ativo (descartando as mensagens e edições dele) e o
    prompt do MESH, limpa a pilha e a seleção e troca o desenho. O
    `meshCurrent` foi acrescentado à interface do design (§12, item 7):
    com ele, uma edição depois de abrir avisa que a malha ficou
    desatualizada (REQ-009-15). Uma malha importada ou já desatualizada não
    avisa.
  - **`ModelController::restore(project, scene)`** segue o §5.4:
    - o documento vai por `Document::restore`;
    - a malha volta com a geração salva e com a revisão nova do desenho,
      ou `kNeverRevision` se estava desatualizada, ou nenhuma se é
      importada;
    - cada resultado volta com o estado atual ou com `kNeverRevision`;
    - a pilha é limpa e os três sinais saem uma vez.
    - `kNeverRevision` fica em `model_controller.hpp`.
  - **`ModelController::snapshot()`:**
    - a malha atual vai primeiro;
    - a malha de cada resultado entra uma vez só (comparando o ponteiro),
      sem mapa;
    - o `current` de cada item vem do `isCurrent`.
    - Os resultados são copiados por valor, porque o `io::ProjectResult`
      os guarda assim.
  - **Build:** `bench_result_view` e `bench_diagrams` compilam o
    `model_controller.cpp` e passam a ligar `fem::io`.
  - **Testes** (`test_app`, `test_project_restore.cpp`, com o projeto
    passando pelo arquivo, `writeProject` e `readProject`):
    - o retrato com um resultado atual e outro desatualizado;
    - a restauração numa janela com pilha e geração diferentes: os estados
      voltam iguais, e desfazer uma edição volta a deixar o resultado
      atual;
    - a escolha de nós continua válida até a próxima malha;
    - malha desatualizada, malha importada e nenhuma malha (o New);
    - ids novos maiores.
  - **Não verificado aqui:** o `DraftingController::restore`, que precisa
    do viewport e da linha de comando. Ele é exercitado pela T20 e pelo
    roteiro manual. Um MESH que ainda está rodando ao abrir é tratado pelo
    bloqueio da T20.
- [x] **T19** `ProjectJob` (design §6):
  - abrir faz a leitura e a cena da malha no worker, e devolve o formato;
  - salvar (no formato pedido), autosalvar (binário) e exportar rodam
    sobre o retrato;
  - um job por vez.

  Testes:
  - abrir e salvar rodam fora da thread da interface (o id da thread);
  - abrir um texto devolve `Text`, e salvar em texto grava texto;
  - a falha volta com a mensagem do `ProjectError`, escrita pelo `app`
    (inclusive `UnknownFormat` e `Corrupted`);
  - um segundo pedido é recusado enquanto o primeiro roda.

  Arquivos: `project_job.hpp/.cpp`, `project_messages.cpp` (as mensagens),
  `test_project_job.cpp`. Cobre: 07, 18, 20.

  *Feito (2026-12-02):*
  - **`ProjectJob`:**
    - Cada pedido roda numa `QThread` própria, como o `LineMeshJob`, e o
      resultado volta na thread do objeto.
    - Ao abrir, o worker lê o arquivo e monta a cena da malha atual.
    - Salvar e autosalvar usam o `saveProject`; autosalvar é o salvar em
      binário. A janela reconhece o `saved` do autosalvamento pelo caminho
      da cópia de recuperação, sem um sinal a mais.
    - A exportação segura os `keepAlive` até o fim.
    - Uma exceção no worker (falta de memória, quase sempre) vira falha com
      a mensagem, em vez de derrubar o programa. Os lambdas têm NOLINT de
      `exception-escape`, porque o `run` captura tudo.
    - `lastThread()` existe para o teste do id da thread.
  - **`projectErrorMessage`** (`project_messages.cpp`, contexto de tradução
    `ProjectMessages`): uma frase por tipo de erro, com o caminho nativo, o
    lugar entre parênteses e o detalhe do `io` sem o ponto final repetido.
    O `NewerFormat` diz a versão do arquivo e a que o programa lê.
  - **Testes** (`test_app`, que agora tem `FEMAPP_TEST_DATA_DIR`):
    - abrir os dois exemplos fora da thread da interface, com o formato e a
      cena;
    - salvar em texto grava texto, e em binário com nome `.json` grava
      binário;
    - autosalvar grava binário;
    - falhas: inexistente, truncado, sintaxe (com linha e coluna), campo
      faltando, versão 99, formato desconhecido e `.tmp` bloqueado (com o
      arquivo anterior intacto);
    - os quatro pedidos recusados enquanto um roda;
    - a exportação da malha;
    - a mensagem de cada tipo de erro.
  - **Não verificado aqui:** o indicador de progresso e o bloqueio das
    edições, que são da T20.
- [x] **T20** O menu File e a janela:
  - New, Open, Save e Save As, com os atalhos padrão;
  - Save no formato da sessão; Save As com os filtros "femapp project
    (*.femapp)" e "femapp text project (*.femapp.json)", que dão o formato
    e completam a extensão; Open com os dois filtros;
  - o título pelo `ProjectSession`;
  - a pergunta Save/Discard/Cancel em New, Open e `closeEvent`;
  - o bloqueio das edições durante abrir e salvar (design §5.9);
  - a vista aplicada ao abrir;
  - o marcador ligado pela malha, pelos resultados e pelas opções de
    exibição.

  Testes (offscreen, com os diálogos trocados por stubs):
  - Cancelar mantém tudo;
  - Descartar abre e Salvar salva antes;
  - Save As grava, muda o título e, com o filtro de texto, grava texto;
    Save depois disso continua em texto (AC-12);
  - abrir restaura o projeto e a vista.

  Arquivos: `main_window.hpp/.cpp`, `test_main_window_project.cpp`. Cobre:
  01, 05, 06, 12, 18, 20.

  *Feito (2026-12-02):*
  - **Menu File:** New (Ctrl+N), Open... (Ctrl+O), Save (Ctrl+S) e Save
    As... (o atalho padrão, ou Ctrl+Shift+S onde não há um), além de Import
    Mesh e Exit.
    - Os diálogos ficam atrás de `ProjectPrompts`. O padrão usa
      `QMessageBox` e `QFileDialog`, e o teste troca por respostas fixas.
    - `projectPathFor` completa a extensão do formato do filtro, ou troca a
      outra extensão.
  - **A pergunta Save/Discard/Cancel** (`maybeSave`) vem antes de New,
    Open e `closeEvent`.
    - Com Save, a ação continua só depois de salvar. Ela não continua se o
      Save As for cancelado ou se a gravação falhar.
    - Fechar durante um job espera o fim, com um `QProgressDialog` modal
      que não trava o laço de eventos.
    - New e Open são recusados, com uma mensagem, enquanto uma importação
      de malha ou uma análise roda, para não misturá-las.
  - **O bloqueio** (§5.9): todas as ações habilitadas, exceto Exit, mais o
    viewport e os docks são desabilitados e depois voltam. Só voltam os que
    o bloqueio desabilitou, e isso acontece antes da restauração.
  - **Abrir:**
    - o desenho (`meshCurrent` só para malha do MESH), o modelo, a cena, o
      texto da malha e a vista, nessa ordem;
    - depois o `reset` da sessão, para que nada disso conte como
      alteração.
  - **O marcador:** a malha nova (`meshChanged`) e o resultado novo (só um
    caso analisado com sucesso) marcam. As opções de exibição marcam
    quando o usuário as muda: as ações do menu View que o
    `syncViewActions` acerta, mostrar resultados e seções, e a barra de
    resultados.
    - **Decisão:** escolher outro caso no dock de resultados não marca. O
      painel reemite a escolha quando os resultados mudam, inclusive ao
      desfazer, e isso quebraria "desfazer até o ponto salvo limpa". A
      escolha é salva com a vista, como a câmera.
  - **Build:** `src/app` expõe `FEMAPP_APP_SOURCES` (todos menos o
    `main.cpp`) numa propriedade global. O `test_app_widgets` compila essa
    lista, define `FEMAPP_TEST_DATA_DIR` e passa a usar um único
    `QApplication` (`widgets_application.hpp`).
  - **Testes** (`test_main_window_project.cpp`, offscreen, backend null):
    - abrir binário e texto: caminho, formato, título, marcador e modelo;
    - Cancelar em New, Open e fechar mantém tudo;
    - Descartar abre sem salvar;
    - Salvar grava (com a grade da vista) e depois abre;
    - New dá um projeto vazio sem título;
    - fechar com Save salva e fecha;
    - um projeto sem título vai pelo Save As;
    - Save As em texto muda o título, e o Save seguinte continua em texto
      (AC-12);
    - Save As cancelado não faz nada;
    - a vista (câmera, exibição, cores, grade, eixos, resultado escolhido,
      faixas) volta numa outra janela, com o menu marcado;
    - o bloqueio durante a abertura e o desbloqueio;
    - um segundo pedido ignorado;
    - um arquivo que falta dá mensagem e o projeto fica;
    - `projectPathFor`.
  - **Não verificado aqui:** os diálogos reais, os atalhos, o diálogo
    "Saving..." e a aparência na tela. Ficam para o roteiro manual (T25).
- [x] **T21** File ▸ Recent Files, a linha de comando e o arrastar:
  - o submenu, que avisa e tira da lista um arquivo que sumiu;
  - `CliOptions::projectFile`, a partir de `QCoreApplication::arguments()`,
    para `.femapp` e `.femapp.json`;
  - `setOrganizationName` em `main.cpp`;
  - `dropEvent` aceita `.femapp` e `.femapp.json`.

  Testes: `parseCliOptions` com `.femapp`, com `.femapp.json`, com `.msh` e
  com um projeto e um `.msh`; o submenu com um arquivo que sumiu. Arquivos:
  `main_window.*`, `cli_options.*`, `main.cpp`, `test_cli_options.cpp`,
  `test_main_window_project.cpp`. Cobre: 10, 11, 20.

  Feito:
  - **Recentes:** o submenu Recent Files (`&1 nome` … `1&0 nome`, o caminho
    na dica) é refeito quando a lista muda: ao abrir e ao salvar (não no
    autosave). Fica desabilitado quando vazio. Um arquivo que sumiu é
    avisado e sai da lista antes de qualquer pergunta. A janela guarda a
    lista num `QSettings` da organização "femapp".
  - **Linha de comando:** `parseCliOptions` ganhou uma sobrecarga com
    `QStringList`, usada com `QCoreApplication::arguments()` depois que o
    `QApplication` existe; a de `argv` converte e chama a mesma, só para o
    `--version`. `projectFile` é o primeiro `.femapp` ou `.femapp.json`.
    - **Decisão:** com um projeto e um `.msh`, o projeto é aberto e o
      `.msh` fica de fora; abrir e importar juntos misturariam os dois. O
      `--smoke-test` com um projeto espera `projectOpened`.
  - **Arrastar:** aceita `.femapp` e `.femapp.json` (abre, com a pergunta
    de salvar) além do `.msh`; recusa tudo enquanto um projeto abre ou
    salva.
  - **Testes:** `test_cli_options.cpp` (binário, texto, `.msh`, os dois, e
    um caminho com acentos pelo `QStringList`); em
    `test_main_window_project.cpp`, a lista ao abrir e salvar, a escolha,
    a lista na sessão seguinte, o arquivo que sumiu e o arrastar de binário,
    de texto (com a pergunta) e de outro arquivo. Os testes de janela usam
    um `QSettings` INI numa pasta temporária, nunca o do usuário.
  - **Não verificado aqui:** o menu e o arrastar de verdade na tela, e a
    linha de comando do executável (o `--smoke-test` com um projeto
    gravaria nos recentes do usuário). Ficam para o roteiro manual (T25).
- [x] **T22** A recuperação (design §5.8):
  - `Recovery`, com a cópia binária, o arquivo do caminho original e a
    `QLockFile` por sessão;
  - o temporizador, que só dispara com alterações e sem job rodando;
  - File ▸ Autosave (Off, 2, 5, 10, 30 min) em `QSettings`;
  - a oferta no início, cujo projeto recuperado abre com alterações e
    ligado ao original (com o formato do original);
  - a cópia apagada ao salvar, ao descartar e ao fechar.

  Testes, com intervalo de 50 ms numa pasta temporária:
  - grava só com alterações, sempre em binário;
  - apaga ao salvar e ao fechar;
  - uma cópia órfã com a trava livre é oferecida, e a de outra sessão
    viva não.

  Arquivos: `recovery.hpp/.cpp`, `main_window.*`, `main.cpp`,
  `test_recovery.cpp`. Cobre: 13, 14, 20.

  Feito:
  - **`Recovery`:** a pasta só é criada, e a trava só é tomada, na
    primeira cópia (`prepare`); uma janela sem alterações não toca o disco.
    A trava não envelhece (`setStaleLockTime(0)`); a de um processo morto
    é tomada pelo `QLockFile`.
    - **Detalhe de interface:** `setInterval` recebe
      `std::chrono::milliseconds` (os minutos convertem sozinhos), para o
      teste de 50 ms. Além do §4 há `prepare`, `adopt` (prende a trava da
      órfã recuperada, que vai embora no próximo `discard`) e `remove` (a
      órfã descartada).
  - **A janela:**
    - o temporizador só grava com alterações e sem job do projeto;
    - Save ou Open pedidos durante a cópia esperam por ela e rodam em
      seguida;
    - fechar espera a cópia, que senão sobreviveria ao fechamento;
    - uma falha da cópia vai só para a barra de status;
    - a cópia é apagada ao salvar, ao abrir outro projeto, em New e ao
      fechar normalmente;
    - o menu File ▸ Autosave (Off, 2, 5, 10, 30 min) grava
      `autosave/minutes`.
  - **A oferta:** `offerRecovery()`, chamado pelo `main.cpp` depois do
    `show()` (nunca no `--smoke-test`), pergunta por cada órfã, a mais
    nova primeiro. Recover abre a cópia com alterações, ligada ao
    original, no formato que o conteúdo do original tem (pela extensão,
    se ele sumiu), sem entrar nos recentes. Discard apaga na hora. Um
    projeto da linha de comando abre depois da recuperação, com a pergunta
    de salvar.
  - **Testes:**
    - `test_recovery.cpp`: o temporizador; a trava e o arquivo ao lado; o
      `discard`; as órfãs na ordem, sem a da sessão viva nem a adotada; o
      `remove`;
    - em `test_main_window_project.cpp`, com 50 ms: nenhuma cópia sem
      alterações; a cópia binária com alterações e o arquivo do usuário
      intacto; apagada ao salvar e ao fechar descartando; a órfã
      recuperada (texto, com alterações, título, salva no original) e a
      descartada.
    - Todas as janelas de teste usam uma pasta de recuperação temporária.
  - **Não verificado aqui:** o diálogo de recuperação de verdade e um
    processo morto de fato (o teste simula a órfã sem trava). Ficam para o
    roteiro manual (T25).
- [x] **T23** [P] File ▸ Export VTU:
  - o `VtuExport`, a partir do `ResultSet`, com os nomes dos casos e
    combinações e as unidades;
  - o diálogo de nome;
  - os avisos (ordens acima de 2) e a falha na barra de status ou em
    mensagem.

  Teste (offscreen): exportar o pórtico com resultados gera os arquivos.
  Arquivos: `main_window.*`, `test_main_window_project.cpp`. Cobre: 01,
  15, 17.

  Feito:
  - **File ▸ Export VTU...** (depois de Import Mesh):
    - monta o `VtuExport` com a malha atual e todos os resultados, cada um
      com o nome do seu caso ou combinação (`setup::nameOf`), se está
      atualizado, e as unidades do documento;
    - o job guarda vivos a malha e os resultados (`share`).
  - **O nome:** o diálogo sugere o nome do projeto com `.vtu` (`Untitled.vtu`
    sem projeto) e completa a extensão.
  - **Sem malha nem resultados:** avisa e não pergunta.
  - **Durante a exportação:** a janela não é bloqueada.
    - Save e Open pedidos nesse tempo esperam e rodam em seguida, como na
      cópia de recuperação.
    - Fechar também espera.
    - Uma exportação pedida enquanto outro job do projeto roda é recusada,
      com uma mensagem.
  - **O fim:** o progresso e o resultado vão para a barra de status. Os
    avisos (ordens acima de 2) aparecem numa mensagem. A falha mostra o
    motivo e emite `projectFailed`; o `io` garante que não sobra arquivo
    com os nomes escolhidos.
  - **Teste** (`test_main_window_project.cpp`):
    - sem malha, nada é perguntado;
    - cancelar não grava nada;
    - o pórtico com resultados gera um `.vtu` por resultado e modo e o
      `.pvd` com as mesmas entradas, sem `.tmp` e sem marcar alteração;
    - uma pasta que não existe dá a falha, sem arquivos.
  - **Não verificado aqui:** a abertura no ParaView. Fica para o roteiro
    manual (T25, AC-10).
- [x] **T24** O benchmark completo:
  - o `bench_project_file` com o `ProjectJob` e o timer de 10 ms na thread
    da interface: salvar e abrir os dois projetos no binário (e, só
    informativo, no texto), o tempo, o maior intervalo e o pico de memória;
  - ele grava `nfr_005_02.femapp`, o desenho de 10⁵ trechos com 10⁶ Tet4,
    para o roteiro.

  Arquivos: `tests/perf/bench_project_file.cpp`. Cobre: N01, N02, 18.

  Feito:
  - **O benchmark:** salva e abre pelo `ProjectJob` (o caminho da janela),
    com um `QTimer` de 10 ms na thread da interface. Ele mede:
    - a maior pausa entre ticks, com a cópia do retrato incluída;
    - à parte, a cópia do retrato e a restauração do desenho e do modelo
      na thread da interface, que vêm depois do job;
    - o pico de memória do processo (`PeakWorkingSetSize` no Windows,
      `ru_maxrss` nos outros).
    Grava `nfr_005_02.femapp` (ou o caminho dado) em binário. Linka as
    fontes do app que usa, como o `bench_result_view`.
  - **Primeira medição:** o pórtico parava a interface 123 ms ao salvar
    (a cópia dos resultados no retrato, 114 ms) e 109 ms na restauração
    (outra cópia). Daí a mudança aprovada do design §12, item 8:
    resultados compartilhados em `io::ProjectResult` e assumidos sem cópia
    no `restore`. Teste novo: "the results are shared, not copied"
    (`test_project_restore.cpp`).
  - **Medição final** (Release, máquina do mantenedor, 2026-12-02):

    | Caso | Formato | Salvar | Abrir | Maior pausa | Restauração | Pico |
    |------|---------|--------|-------|-------------|-------------|------|
    | N01: 10⁵ trechos, 1 053 696 Tet4 | binário (42,5 MB) | 0,355 s | 1,388 s | 14 ms | 8 ms | 388 MB |
    | N01 | texto (76,8 MB) | 1,77 s | 4,35 s | 18 ms | 11 ms | 388 MB |
    | N02: pórtico, 186 705 elementos | binário (251 MB) | 1,283 s | 1,355 s | 17 ms | 9 ms | 2,57 GB |
    | N02 | texto (412 MB) | 8,93 s | 12,7 s | 11 ms | 14 ms | 2,67 GB |

    Os limites do NFR-014-01 (5 s) e do NFR-014-02 (2 s) e o de 100 ms
    são cumpridos. O pico do N02 inclui a análise do pórtico, feita no
    mesmo processo antes de salvar.
- [ ] **T25** [M] Roteiro manual (AC-10):
  - os menus e os atalhos;
  - o título e o marcador;
  - Save As em texto, abrir o `.femapp.json` num editor e de volta no
    femapp;
  - arrastar um `.femapp`, um `.femapp.json` e um `.msh`;
  - o progresso sem travar;
  - matar o processo e recuperar;
  - abrir a exportação no ParaView (o `.pvd` e os campos);
  - os 30 FPS do NFR-005-02 com o `nfr_005_02.femapp`.

  Adiado para a sessão de testes manuais, como os da 009 à 013. Cobre:
  01, 11, 14, 18, 20, NFR-005-02.
- [x] **T26** [P] Documentação:
  - `architecture.md` §6 (o `ProjectFile` com os dois formatos e o
    `VtuWriter` como ficaram) e §5 (`ProjectJob`, `ProjectSession`,
    `Recovery`);
  - o README, com os dois formatos do arquivo de projeto e a exportação;
  - o NFR-005-02 da 005 aponta para o roteiro da T25.

  Arquivos: `specs/architecture.md`, `README.md`,
  `specs/features/005-drafting-basics/*`. Cobre: —.

  Feito:
  - `architecture.md` §5 ganhou "Arquivos de projeto (feature 014)":
    `ProjectJob` (retrato, restauração, bloqueio), `ProjectSession`,
    `RecentFiles`, `Recovery` e o menu File. A §6 troca o `ProjectFile` e o
    `VtuWriter` planejados pelo que ficou: a árvore, os dois formatos, a
    gravação pelo `.tmp`, os erros e o `exportVtu`.
  - README: o projeto na linha de comando e no arrastar, e uma seção
    "Arquivos de projeto (menu File)", com os dois formatos, os recentes,
    o autosave, o Export VTU e o `bench_project_file`.
  - A 005 (requisitos e matriz) aponta o NFR-005-02 para o roteiro da T25,
    com o `nfr_005_02.femapp`.
  - O roadmap lista a 014 T25 entre os roteiros manuais adiados.

## Fase 4 — Fechamento

- [x] **T90** Build e testes verdes nos presets das três plataformas (CI)
  *CI verde em `e0628ff` (run 47016743598): Windows, macOS, Linux gcc e
  clang (com o clang-tidy 19), cobertura e formatação. Três correções antes:*
  - *o clang recusou a constante sem uso `kBeamDataValues`, que agora confere
    o tamanho do registro de uma viga num `static_assert`;*
  - *no Linux, o exemplo da versão 1 difere do gerado no Windows em 2e−9 nos
    resultados (o estado de referência e os modos da flambagem, que só
    convergem ao resíduo do solver); os doubles sob `/results` são comparados
    a 1e−6, a malha e o desenho seguem a 1e−9, e reescrever o arquivo ainda
    dá os mesmos bytes;*
  - *o clang-tidy 19 pediu os acessos a `optional` checados: a exportação VTU
    lê o resultado da viga uma vez, e os testes de `io` usam `checked()`
    (`tests/unit/io/checked.hpp`), porque ele não enxerga o `REQUIRE`.*
- [x] **T91** `clang-format` e `clang-tidy` sem pendências; `core`, `geom`,
  `mesher`, `setup` e `io` sem headers do Qt (`check_no_qt_includes`)
  *Conferido em 2026-12-03: `clang-format --dry-run -Werror` limpo nos 387
  arquivos de `src` e `tests`; `clang-tidy` local sem avisos nos 49 `.cpp`
  alterados pela 014, e o clang-tidy 19 do CI (linux-clang) verde;
  `check_no_qt_includes` passa, e `core`, `geom`, `mesher`, `setup` e `io`
  não incluem Qt.*
- [x] **T92** Conferir todos os critérios de aceite de `requirements.md`
  *Conferido em 2026-12-03:*
  - *AC-1: `test_project_file.cpp` ("a project is written, read and written
    again to the same file", nos dois formatos: o pórtico malhado com um
    resultado estático atual e uma flambagem desatualizada, a mesma malha
    compartilhada e o mesmo arquivo ao salvar de novo) e
    `test_project_results.cpp` (o estático, a combinação de segunda ordem e
    a flambagem voltam bit a bit, também passando pelo texto).*
  - *AC-2: `test_project_restore.cpp` ("new entities and items of a restored
    project get larger ids"; "an imported or out of date mesh is restored as
    such").*
  - *AC-3: `test_binary_format.cpp` (outra assinatura; truncado em cada
    ponto), `test_project_file.cpp` ("each damaged file says what and where":
    o CRC errado, o JSON inválido e, nos dois formatos, o campo faltando, o
    tipo errado, o bloco de tamanho incoerente, o nó fora da malha e a versão
    99; "the version 1 examples open as the project built here") e
    `test_main_window_project.cpp` (um arquivo que não abre deixa o projeto
    como estava).*
  - *AC-4: `test_project_file.cpp` ("a failed save leaves the old file as it
    was": o `.tmp` que não se cria e o arquivo que não se substitui, sem
    sobrar `.tmp`) e `test_vtu_export.cpp` ("a failed export leaves no file
    of the chosen names").*
  - *AC-5: `test_project_session.cpp` (o marcador com edição, ao salvar e ao
    desfazer até o ponto salvo) e `test_main_window_project.cpp` ("Cancel
    keeps everything as it was" em New, Open e fechar; "Discard goes on, and
    Save saves first").*
  - *AC-6: `test_recent_files.cpp` (10 no máximo, sem repetidos, o último
    primeiro, e o que sumiu sai), `test_main_window_project.cpp` (os
    recentes ao abrir e salvar, o arquivo que sumiu, o projeto arrastado) e
    `test_cli_options.cpp`. O `femapp --smoke-test` com
    `tests/data/project/frame_v1.femapp` e com o `.femapp.json` deu
    "project opened", e com o `bad_crc.femapp`, a mensagem do CRC e "project
    open failed" (rodado à mão: não há teste do ctest com um projeto).*
  - *AC-7: `test_main_window_project.cpp` ("opening restores the project and
    its view": a câmera, a projeção, a exibição, as cores, a grade, os eixos,
    o resultado, o modo e as faixas em outra janela) e `test_camera.cpp` ("a
    saved pose comes back bit for bit").*
  - *AC-8: `test_recovery.cpp` e `test_main_window_project.cpp` (com o
    intervalo de 50 ms: a cópia só com alterações, apagada ao salvar e ao
    fechar; a de uma sessão que morreu é oferecida e abre com alterações, sem
    entrar nos recentes).*
  - *AC-9: `test_vtu_export.cpp` ("the frame with two results and a buckling
    of 3 modes gives 5 files and a pvd": o XML, os tipos de célula, os
    campos, as unidades e os valores do `core`; "the mesh of every type alone
    gives one file of the VTK cells" com os Tet4, Hex8 e quadráticos).*
  - *AC-10: pendente, o roteiro manual T25 (com o NFR-005-02, 30 FPS).*
  - *AC-11: `bench_project_file` (T24, Release, binário: o caso do
    NFR-005-02 em 0,355 s ao salvar e 1,388 s ao abrir, a interface parada
    no máximo 14 ms; o pórtico em 1,283 s e 1,355 s, 17 ms); os testes de
    `io` sem Qt e sem GPU, com os exemplos dos dois formatos em
    `tests/data/project`; o CI verde nas quatro configurações (T90).*
  - *AC-12: `test_project_file.cpp` ("binary to text to binary gives the
    first file"; "the format is found by the content" e "a saved project
    loads back in its format", com o texto salvo como `.femapp`) e
    `test_project_session.cpp` / `test_main_window_project.cpp` (Save mantém
    o formato aberto, Save As o troca).*
- [ ] **T93** Atualizar `specs/roadmap.md` (status) e documentação afetada
  *Aguarda a T25. Feito por ora (2026-12-03): a 014 fica em `implementando`,
  e o roadmap lista a 014 T25 (com o AC-10 e o NFR-005-02) entre os roteiros
  manuais adiados e as traduções pt_BR da 014 nas pendências; a
  documentação (arquitetura e README) é a da T26.*

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| REQ-014-01 | T20, T23, T25 | `test_main_window_project.cpp`, roteiro T25 |
| REQ-014-02 | T05, T06, T07, T12, T18 | `test_project_model.cpp`, `test_project_mesh.cpp`, `test_project_results.cpp`, `test_project_file.cpp`, `test_project_restore.cpp` |
| REQ-014-03 | T02, T05, T06, T07, T12, T13, T18 | `test_drawing.cpp`, `test_document.cpp`, `test_project_*.cpp`, `test_project_restore.cpp` |
| REQ-014-04 | T04, T05, T08, T09, T10, T12 | `test_json_codec.cpp`, `test_crc32.cpp`, `test_binary_format.cpp`, `test_project_file.cpp` |
| REQ-014-05 | T16, T20 | `test_project_session.cpp`, `test_main_window_project.cpp` |
| REQ-014-06 | T16, T20 | `test_project_session.cpp`, `test_main_window_project.cpp` |
| REQ-014-07 | T04, T06, T07, T08, T10, T11, T13, T19 | `test_json_codec.cpp`, `test_project_mesh.cpp`, `test_project_results.cpp`, `test_binary_format.cpp`, `test_text_format.cpp`, `test_project_file.cpp`, `test_project_job.cpp` |
| REQ-014-08 | T13 | `test_project_file.cpp` |
| REQ-014-09 | T13 | `test_project_file.cpp` (`frame_v1.femapp`, `frame_v1.femapp.json`) |
| REQ-014-10 | T17, T21 | `test_recent_files.cpp`, `test_main_window_project.cpp` |
| REQ-014-11 | T21, T25 | `test_cli_options.cpp`, roteiro T25 |
| REQ-014-12 | T03, T15, T20 | `test_camera.cpp`, `test_view_state.cpp`, `test_main_window_project.cpp` |
| REQ-014-13 | T22 | `test_recovery.cpp` |
| REQ-014-14 | T22, T25 | `test_recovery.cpp`, roteiro T25 |
| REQ-014-15 | T14, T23 | `test_vtu_export.cpp`, `test_main_window_project.cpp` |
| REQ-014-16 | T14 | `test_vtu_export.cpp` |
| REQ-014-17 | T14, T23 | `test_vtu_export.cpp` |
| REQ-014-18 | T19, T20, T24, T25 | `test_project_job.cpp`, `bench_project_file.cpp`, roteiro T25 |
| REQ-014-19 | T08, T11, T12 | `test_json_codec.cpp`, `test_text_format.cpp`, `test_project_file.cpp` |
| REQ-014-20 | T12, T13, T16, T19, T20, T21, T22, T25 | `test_project_file.cpp`, `test_project_session.cpp`, `test_project_job.cpp`, `test_main_window_project.cpp`, `test_cli_options.cpp`, `test_recovery.cpp`, roteiro T25 |
| NFR-014-01 | T12, T24 | `bench_project_file.cpp` |
| NFR-014-02 | T12, T24 | `bench_project_file.cpp` |
| NFR-014-03 | T01, T04 a T14 | testes do `io` sem Qt e sem GPU, `check_no_qt_includes` |
| NFR-005-02 | T24, T25 | roteiro T25 (com o arquivo da T24) |
