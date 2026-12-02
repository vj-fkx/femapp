# Design — 014 project-files

Status: aprovado · Data: 2026-11-30
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

A gravação e a leitura ficam no `io`, sem Qt (ADR 0012).

- **O projeto.** `fem::io::Project` é um retrato do estado do programa,
  com:
  - o desenho;
  - o documento;
  - as malhas, a atual e as dos resultados, cada uma gravada uma vez;
  - os resultados;
  - a vista, um objeto JSON que o `app` preenche.
- **A árvore do projeto.** O codec das T04 a T07 converte o projeto numa
  árvore `nlohmann::json` em memória, campo a campo. Os arrays grandes são
  nós binários da árvore (`binary_t`, com o tipo do elemento no
  `subtype`), em little-endian, sem codificação.
- **Os dois formatos** (ADR 0013) são duas escritas da mesma árvore:
  - **binário** (`.femapp`, o padrão): um cabeçalho com assinatura e
    versões, a árvore em binário compacto e os arrays em blocos contíguos,
    cada parte com um CRC32 (§5.1.2);
  - **texto** (`.femapp.json`): JSON indentado, com os arrays como números
    em texto (§5.1.3).
- **A leitura** reconhece o formato pela assinatura, refaz a árvore e a
  converte de volta no projeto, com as mesmas conferências e os mesmos
  ponteiros de erro nos dois formatos. `saveProject` grava num arquivo
  temporário e só então substitui o anterior.
- **A exportação.** `exportVtu` escreve um `.vtu` por resultado (na
  flambagem, um por modo) e um `.pvd` que os reúne, em XML VTK escrito à
  mão.

No `app`:

- **`ProjectJob`** roda abrir, salvar, autosalvar e exportar numa thread
  de trabalho, como o `MeshImport`.
  - Ao salvar, o retrato é tirado na thread da interface. Ele é barato: o
    desenho e o documento são copiados, e a malha e os resultados são
    `shared_ptr<const>`.
  - Ao abrir, a leitura e a cena da malha são feitas no worker. A
    restauração dos controladores é feita na thread da interface.
- **`ProjectSession`** guarda o caminho e o estado de alterações não
  salvas. Ele usa o ponto limpo do `QUndoStack` mais um marcador para o que
  não passa pela pilha: malha, resultados e opções de exibição.
- **`RecentFiles`** guarda a lista de recentes, e **`Recovery`** cuida do
  autosalvamento e da recuperação.
- **`view_state`** converte a vista em JSON e de volta.

Os controladores ganham `restore`:

- `Drawing::restore` e `Document::restore` trocam o conteúdo mantendo os
  ids;
- `ModelController::restore` devolve a malha, a geração e os resultados,
  com o estado atual ou desatualizado de cada um;
- `Camera::setPose` devolve a câmera.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | Caminhos por `std::filesystem::path`, vindos de `QString` por `toStdU16String` (UTF-8 seguro no Windows). A linha de comando é lida de `QCoreApplication::arguments()`, não do `argv` ANSI. Os dois formatos têm ordem de bytes fixa (little-endian), convertida explicitamente numa máquina big-endian; os textos são UTF-8. |
| GPU somente via QRhi (§3) | Sim | Nada novo na GPU. A câmera ganha só um setter. |
| Camadas / `core` sem Qt (§4) | Sim | `io` sem Qt (ADR 0012), e o `check_no_qt_includes` passa a cobri-lo. Abrir e salvar não bloqueiam a interface (§4.3). |
| Correção numérica (§5) | Sim | Os doubles voltam bit a bit: no binário, são os 8 bytes; no texto, a menor representação decimal que volta ao mesmo valor (a do `dump` do nlohmann, também usada nos arrays). Os não finitos vão como strings no texto. Os testes comparam com `==` de propósito, pois o requisito é a igualdade exata (§5.3: a tolerância é zero, documentada no teste). |
| Simplicidade / dependências (§7) | Sim | Uma dependência nova, o nlohmann/json (MIT, só cabeçalhos), já prevista na arquitetura (ADR 0012). O formato binário e o CRC32 são escritos à mão, sem dependência (ADR 0013). O VTU é escrito à mão, sem VTK: são só XML e base64. |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| core | `beam_result.hpp` | alterado | `BeamResult::data()` (ADR 0012) |
| geom | `drawing.hpp/.cpp` | alterado | `Drawing::restore(entities, lastId)` |
| setup | `document.hpp/.cpp` | alterado | `Document::restore(items, lastId, units, activeCase, analysis)` |
| io | `include/fem/io/project.hpp`, `project.cpp` | novo | `Project`, `ProjectFormat`, `readProject`, `writeProject`, `loadProject`, `saveProject`, a detecção do formato (REQ-014-02 a 04, 07 a 09, 19, 20) |
| io | `json_codec.hpp/.cpp` | novo | Blobs como nós binários (lidos também como arrays de números, no texto), números não finitos, enumerações por nome, o erro com o caminho na árvore; o base64 fica só para o VTU |
| io | `binary_format.hpp/.cpp` | novo | Árvore ↔ formato binário: cabeçalho, árvore compacta, blocos, CRC32 (REQ-014-04, 07; ADR 0013) |
| io | `text_format.hpp/.cpp` | novo | Árvore → texto indentado, com os blobs como arrays de números; texto → árvore pelo `parse` do nlohmann (REQ-014-19) |
| io | `crc32.hpp/.cpp` | novo | CRC32 (o do zlib e do PNG), por fatias de 8 bytes |
| io | `project_model.cpp` | novo | O desenho, o documento e os tipos do `core` que ele usa, em JSON |
| io | `project_results.cpp` | novo | A malha, o mapa da 009 e os resultados (com `BeamResult::Data`) em JSON |
| io | `project_migration.cpp` | novo | `migrate(json, from)`: conversões entre versões (REQ-014-09) |
| io | `include/fem/io/vtu_export.hpp`, `vtu_export.cpp` | novo | `exportVtu` (REQ-014-15 a 17) |
| io | `CMakeLists.txt` | alterado | Depende de `geom`, `mesher`, `setup` e `nlohmann_json` |
| render | `camera.hpp/.cpp`, `viewport.hpp/.cpp` | alterado | `Camera::setPose`, `Viewport::setCamera` (REQ-014-12) |
| app | `project_job.hpp/.cpp` | novo | Abrir, salvar, autosalvar e exportar numa thread (REQ-014-18) |
| app | `project_session.hpp/.cpp` | novo | Caminho, formato, alterações não salvas, título (REQ-014-05, 06, 20) |
| app | `recent_files.hpp/.cpp` | novo | A lista dos 10 recentes em `QSettings` (REQ-014-10) |
| app | `recovery.hpp/.cpp` | novo | Cópia de recuperação, travas por sessão, oferta no início (REQ-014-13, 14) |
| app | `view_state.hpp/.cpp` | novo | `ViewState` ↔ JSON (REQ-014-12) |
| app | `drafting_controller.*`, `model_controller.*` | alterado | `restore`, e os sinais de alteração fora da pilha |
| app | `main_window.hpp/.cpp` | alterado | Menu File, diálogos (Save As com os dois filtros), título, arrastar, fechar (REQ-014-01, 05, 06, 10, 11, 20) |
| app | `cli_options.*`, `main.cpp` | alterado | O caminho de um `.femapp` ou `.femapp.json` na linha de comando; `setOrganizationName` para o `QSettings` (REQ-014-11) |
| tests | `tests/unit/io/test_project_*.cpp`, `test_vtu_export.cpp`, `tests/unit/app/test_project_*.cpp`, `test_recent_files.cpp`, `test_recovery.cpp`, `test_view_state.cpp` | novo | Ver §8 |
| tests | `tests/data/project/frame_v1.femapp`, `frame_v1.femapp.json` e os inválidos | novo | Os exemplos da versão 1, um de cada formato, e os arquivos com defeito (AC-3) |
| tests | `tests/perf/bench_project_file.cpp` | novo | NFR-014-01 e 02; grava o projeto do NFR-005-02 |
| build | `vcpkg.json` | alterado | `nlohmann-json` |

## 4. Interfaces públicas

```cpp
// core/beam_result.hpp
class BeamResult {
public:
    [[nodiscard]] const Data& data() const noexcept { return m_data; } // ADR 0012
};

// geom/drawing.hpp — REQ-014-03: the entities as saved, ids kept; the next
// id after max(lastId, the largest id). A fresh revision; the undo history
// of revisions is cleared.
void Drawing::restore(std::vector<Entity> entities, std::uint64_t lastId);

// setup/document.hpp — the same for the document.
void Document::restore(std::vector<Item> items, std::uint64_t lastId, UnitSystem units,
                       std::optional<ItemId> activeCase, const AnalysisSettings& analysis);

// io/project.hpp ---------------------------------------------------------
namespace fem::io {

inline constexpr int kProjectFormatVersion = 1; // one for both formats (REQ-014-09)

// REQ-014-04, 19: the default binary file and the readable text one.
enum class ProjectFormat : std::uint8_t { Binary, Text };

// One saved mesh: the current one, or one a result was analysed on.
struct ProjectMesh {
    std::shared_ptr<const core::Mesh> mesh;
    std::shared_ptr<const mesher::LineMeshMap> map; // null: imported
};

struct ProjectResult {
    std::shared_ptr<const setup::AnalysisResult> result; // shared, never null;
                                  // result->mesh is one of Project::meshes (§12, item 8)
    bool current = false;         // REQ-014-03
};

// REQ-014-02: what the program had.
struct Project {
    geom::Drawing drawing;
    setup::Document document;
    std::vector<ProjectMesh> meshes;      // each once, by pointer
    std::optional<std::size_t> mesh;      // the current one, in meshes
    std::uint64_t meshGeneration = 0;     // REQ-010-13: picks stay valid
    bool meshCurrent = false;             // MESH of the drawing as it is
    std::vector<ProjectResult> results;
    nlohmann::json view;                  // the app's (REQ-014-12)
};

struct ProjectError {
    enum class Kind : std::uint8_t {
        CannotOpen, CannotWrite,
        UnknownFormat,   // neither the binary signature nor a JSON object
        Corrupted,       // binary: truncated, CRC mismatch, malformed tree
        InvalidJson,     // text: a syntax error
        MissingField, WrongType, InvalidBlob, Inconsistent, NewerFormat
    };
    Kind kind;
    std::string where;   // a pointer in the tree: "/results/2/data/beams";
                         // "byte 1234" (binary) or "line 3, column 7" (text)
    std::string detail;  // the app words the message (REQ-014-07)
    int version = 0;     // NewerFormat: the version needed
};

// REQ-014-20: by the content, not the extension: the binary signature, or
// (after an optional UTF-8 BOM and white space) a '{'.
[[nodiscard]] std::optional<ProjectFormat> projectFormatOf(std::string_view bytes);

// Writing is total (a Project in memory is always valid) and deterministic;
// reading detects the format and checks every field, size and index
// (REQ-014-07).
[[nodiscard]] std::string writeProject(const Project& project, std::string_view appVersion,
                                       ProjectFormat format = ProjectFormat::Binary);
[[nodiscard]] tl::expected<Project, ProjectError> readProject(std::string_view bytes);

struct LoadedProject {
    Project project;
    ProjectFormat format; // Save keeps it (REQ-014-20)
};

// Files: REQ-014-08: written to "<path>.tmp" in the same folder, flushed,
// then renamed over <path>; the old file is untouched on failure.
[[nodiscard]] tl::expected<LoadedProject, ProjectError>
loadProject(const std::filesystem::path& path);
[[nodiscard]] tl::expected<void, ProjectError> saveProject(const Project& project,
                                                           const std::filesystem::path& path,
                                                           std::string_view appVersion,
                                                           ProjectFormat format);
} // namespace fem::io

// io/vtu_export.hpp --------------------------------------------------------
namespace fem::io {
struct VtuExport {
    const core::Mesh* mesh = nullptr;                 // no results: the mesh alone
    std::vector<const setup::AnalysisResult*> results; // with their own meshes
    std::vector<bool> current;
    std::vector<std::string> names;                    // the cases' and combinations'
    setup::UnitSystem units{};
};
struct VtuWarning { std::string detail; };            // orders above 2 (§5.6)
// REQ-014-15, 17: <stem>.vtu, or <stem>_<k>.vtu per result and mode and
// <stem>.pvd; every file is written as ".tmp" and renamed only when all
// are complete.
[[nodiscard]] tl::expected<std::vector<VtuWarning>, ProjectError>
exportVtu(const VtuExport& what, const std::filesystem::path& path);
} // namespace fem::io

// render/camera.hpp — REQ-014-12
void Camera::setPose(const Vec3& target, double yaw, double pitch, double distance);
void Viewport::setCamera(const Camera& pose); // keeps the size of the widget

// app ----------------------------------------------------------------------
struct ViewState {                    // REQ-014-12
    Vec3 target; double yaw, pitch, distance; render::Projection projection;
    render::DisplayMode display; render::ColorMode color;
    std::array<bool, 4> dimensions; bool nodes, grid, axes;
    bool resultsShown, sectionsShown;
    std::optional<setup::ItemId> result; int mode = 0;
    ResultDisplaySettings settings;   // 012 and 013
};
[[nodiscard]] nlohmann::json toJson(const ViewState&);
[[nodiscard]] ViewState viewStateFrom(const nlohmann::json&); // missing keys: defaults

class ProjectSession : public QObject {   // REQ-014-05, 06
public:
    ProjectSession(QUndoStack* undo, QObject* parent = nullptr);
    [[nodiscard]] const QString& path() const;        // empty: Untitled
    [[nodiscard]] io::ProjectFormat format() const;   // Binary until Save As picks Text
    [[nodiscard]] bool isModified() const;            // !undo->isClean() || m_changed
    void markChanged();                               // mesh, result, display options
    void saved(const QString& path, io::ProjectFormat format); // setClean, m_changed = false
    void reset(const QString& path, io::ProjectFormat format, bool modified); // New, Open, recovery
    [[nodiscard]] QString windowTitle() const;        // "frame.femapp[*] — femapp"
signals:
    void modifiedChanged(bool modified);
    void pathChanged(const QString& path);
};

class ProjectJob : public QObject {       // REQ-014-18
public:
    bool open(const QString& path);                          // false while one runs
    bool save(io::Project snapshot, const QString& path, io::ProjectFormat format);
    bool autosave(io::Project snapshot, const QString& path); // binary; never blocks edits
    bool exportVtu(io::VtuExport what, std::vector<std::shared_ptr<const void>> keepAlive,
                   const QString& path);
    [[nodiscard]] bool isRunning() const;
signals:
    void opened(const QString& path, io::ProjectFormat format,
                std::shared_ptr<io::Project> project,
                std::shared_ptr<const render::MeshScene> scene);
    void saved(const QString& path);
    void exported(const QString& path, QStringList warnings);
    void failed(const QString& path, const QString& message);
};

class RecentFiles {                        // REQ-014-10, without widgets
public:
    explicit RecentFiles(QSettings* settings, int size = 10);
    void add(const QString& path);         // first, without repeats (canonical paths)
    void remove(const QString& path);
    [[nodiscard]] QStringList paths() const;
};

class Recovery : public QObject {          // REQ-014-13, 14
public:
    Recovery(QString folder, QObject* parent = nullptr); // AppDataLocation/recovery
    void setInterval(std::chrono::minutes minutes);     // 0: off; QSettings "autosave/minutes"
    void setOriginal(const QString& path);              // in the side file, for 014-14
    void discard();                                     // saved, discarded, closed
    [[nodiscard]] std::vector<Orphan> orphans() const;  // copies whose lock is stale
signals:
    void due(const QString& recoveryPath);              // the window answers with a snapshot
};

// DraftingController / ModelController
void DraftingController::restore(std::vector<geom::Entity> entities, std::uint64_t lastId,
                                 bool meshCurrent);   // §12, item 7
void ModelController::restore(const io::Project& project,
                              std::shared_ptr<const render::MeshScene> scene);
// both clear the undo stack; ModelController emits documentChanged,
// meshChanged and resultsChanged once
```

## 5. Dados e algoritmos

### 5.1 O arquivo, versão 1

#### 5.1.1 A árvore

O conteúdo é o mesmo nos dois formatos: uma árvore com as chaves abaixo, a
mesma das T05 a T07. Ela é montada em memória como `nlohmann::json`.

```
{
  "units": "KilonewtonMetre",
  "drawing": { "lastId": 812, "entities": [
      { "id": 1, "line": { "start": [0, 0, 0], "end": [6, 0, 0] } }, ... ] },
  "document": { "lastId": 40, "activeCase": 31, "analysis": { ... }, "items": [ ... ] },
  "meshes": [ { "nodes": { "ids": <blob i64>, "xyz": <blob f64> },
                "blocks": [ { "type": "Line2", "ids": <blob i64>, "nodes": <blob i32> } ],
                "groups": [ ... ], "map": { ... } } ],
  "mesh": { "index": 0, "generation": 3, "current": true },
  "results": [ { "item": 31, "current": true, "mesh": 0, "static": { ... } } ],
  "view": { ... }
}
```

- **Blob:** um nó `binary_t` da árvore, com os bytes em little-endian e o
  tipo do elemento no `subtype`: 1 = `f64`, 2 = `i32`, 3 = `i64`, 4 = `u64`
  e 5 = `u8`. Um vetor de `Eigen::Vector3d` vira um blob `f64` de 3n
  valores. Ao ler, `JsonReader::blob<T>` confere o tipo e o tamanho
  (`InvalidBlob`). No texto, o blob é um array de números (§5.1.3).
- **Escalares:** fora dos blobs, os doubles são números, e `±∞` e `NaN` são
  as strings `"inf"`, `"-inf"` e `"nan"`.
- **Enumerações:** pelo nome do enumerador (`"Beam3D"`, `"Timoshenko"`), por
  uma tabela por tipo. Um nome desconhecido é `WrongType`.
- **Variantes:** um objeto com uma chave só, a do tipo: `{"line": {...}}`,
  `{"distributedLoad": {...}}`, `{"iSection": {...}}`.
- **Determinismo:** as chaves saem ordenadas (o `nlohmann::json` padrão), e
  os itens, as entidades e os resultados saem na ordem de id. Salvar duas
  vezes o mesmo projeto dá o mesmo arquivo, nos dois formatos (AC-1), e
  converter de um ao outro e de volta também (AC-12).

#### 5.1.2 O formato binário (`.femapp`)

Todos os inteiros são little-endian. O arquivo tem três partes, cada uma
começando num múltiplo de 8 bytes (o enchimento é de zeros):

```
cabeçalho
  0   assinatura     8 bytes: 89 'F' 'E' 'M' 'A' 'P' 'P' 1A
  8   formatVersion  u32          ┐ fixos em todas as versões
  12  headerSize     u32          ┘
  16  treeSize       u64
  24  blobsSize      u64
  32  treeCrc        u32
  36  blobsCrc       u32
  40  writtenBy      u16 n + n bytes UTF-8 ("femapp 0.2.0")
  ..  headerCrc      u32, os 4 últimos bytes do cabeçalho (headerSize)
árvore   (treeSize bytes)
blocos   (blobsSize bytes)
```

- **A assinatura:** o byte `89` acusa uma transferência de 7 bits, e o `1A`
  para o `type` do DOS; nenhum JSON começa assim.
- **A árvore**, em pré-ordem, cada nó com uma etiqueta de 1 byte:

  | Etiqueta | Nó | Conteúdo |
  |----------|----|----------|
  | 0 | null | — |
  | 1, 2 | false, true | — |
  | 3 | inteiro com sinal | i64 |
  | 4 | inteiro sem sinal | u64 |
  | 5 | número de ponto flutuante | f64 (os 8 bytes) |
  | 6 | texto | u32 n + n bytes UTF-8 |
  | 7 | array | u32 n + n nós |
  | 8 | objeto | u32 n + n pares (texto da chave sem etiqueta, nó) |
  | 9 | blob | u8 tipo, u64 count, u64 deslocamento nos blocos |

  Os tipos numéricos do nlohmann são mantidos, para que a árvore lida seja
  igual à gravada.
- **Os blocos:** os blobs, na ordem em que aparecem na árvore, contíguos,
  cada um alinhado a 8 bytes. Ao gravar, os bytes de cada `binary_t` vão
  direto para o arquivo; ao ler, são copiados do buffer do arquivo para o
  nó.
- **A integridade:** `headerCrc`, `treeCrc` e `blobsCrc` são CRC32 (o
  polinômio do zlib e do PNG), calculados por fatias de 8 bytes (cerca de
  2 GB/s). O tamanho do arquivo tem de ser exatamente o do cabeçalho mais as
  partes.
- **A ordem das conferências ao abrir:**
  1. a assinatura (senão, o texto; senão, `UnknownFormat`);
  2. o tamanho mínimo e o `headerCrc` (`Corrupted`);
  3. a `formatVersion` (`NewerFormat`);
  4. o tamanho total (`Corrupted`, "truncated");
  5. `treeCrc` e `blobsCrc` (`Corrupted`);
  6. a árvore: etiquetas conhecidas, tamanhos dentro da parte, profundidade
     até 64, blobs dentro dos blocos e alinhados (`Corrupted`, com o byte).

  Os 16 primeiros bytes e o `headerCrc` no fim do cabeçalho valem em todas
  as versões, para que uma versão nova seja reconhecida como tal.

#### 5.1.3 O formato de texto (`.femapp.json`)

```json
{
  "document": { ... },
  "drawing": { ... },
  "format": "femapp-project",
  "formatVersion": 1,
  "meshes": [
    {
      "nodes": {
        "ids": [1, 2, 3, 4, 5, 6, 7, 8,
          9, 10],
        "xyz": [0.0, 0.0, 0.0, 6.0, 0.0, 0.0, 0.0, 0.0,
          4.0, 6.0, 0.0, 4.0]
      }, ...
```

- **A raiz** é a árvore com mais três chaves: `"format": "femapp-project"`,
  `"formatVersion"` e `"writtenBy"`.
- **A escrita** é feita à mão, em fluxo, sem copiar a árvore:
  - UTF-8 sem BOM e 2 espaços por nível, com as chaves ordenadas;
  - os blobs como arrays de números, 8 por linha;
  - todo número, inclusive os dos blobs, formatado pelo `dump` do nlohmann
    (a menor representação que volta ao mesmo valor);
  - os não finitos dos blobs `f64` como `"inf"`, `"-inf"` e `"nan"`.
- **A leitura:** o `parse` do nlohmann monta a árvore, e `JsonReader::blob<T>`
  aceita um array de números no lugar do nó binário: inteiros dentro do
  tipo, ou números e as três strings no `f64`. Um erro de sintaxe é
  `InvalidJson` com a linha e a coluna.
- **Tamanho:** cerca de 2,5 vezes o binário. O formato de texto não tem
  limite de tempo (NFR-014-02); vale a REQ-014-18.

### 5.2 A malha e o mapa

- **Gravação.** A malha é gravada pelos blocos, na ordem dos índices
  internos:
  - os nós: ids externos e coordenadas;
  - cada bloco: tipo, ids externos e conectividade pelos índices internos
    dos nós;
  - os grupos, pelos índices internos dos elementos.
- **Leitura.** A malha é refeita pelo `MeshBuilder`, que mantém a ordem:
  blocos pela ordem do tipo, elementos pela ordem de inserção. Os índices
  internos voltam iguais, e os resultados, que são por índice, continuam
  valendo.
- **Conferências.** A leitura confere:
  - os índices de nós e elementos dentro da malha;
  - o número de nós de cada tipo;
  - os ids repetidos (o próprio `MeshBuilder`).
- **O mapa da 009** vai por elemento (entidade e trecho) e por nó
  (entidades, por deslocamentos num blob `u64` único, e o vértice).
- **Uma malha por ponteiro.** As malhas são deduplicadas por ponteiro: a
  atual e a de cada resultado (`AnalysisResult::mesh`) são gravadas uma vez
  cada. Normalmente há uma só, porque todos os resultados atuais usam a
  malha atual.

### 5.3 Os resultados

- **`AnalysisResult`:** item, opções, avisos (`BuildIssue`), nós apoiados,
  a malha (índice) e um de `static`, `secondOrder` ou `buckling`.
- **`StaticResult`:** cada vetor por nó ou por elemento é um blob, e
  `appliedForce` é um array de 3 números.
- **`SecondOrderResult`:** o `StaticResult`, `iterations` e `change`.
- **`BucklingResult`:** `note` e os modos (`factor`, blobs e `beams`).
- **`beams`:** em colunas, uma linha por elemento.
  - Um blob `u8` diz qual elemento tem `BeamResult`.
  - Os campos de tamanho fixo de `BeamResult::Data` (`length`, `axes`,
    `BeamData` sem `reference`, `displacements`, `start`, `end`, `exact`,
    `planar`, `origin`) vão em blobs com uma linha por viga.
  - Os campos de tamanho variável vão em blobs com deslocamentos:
    - `ends`, até 14 valores;
    - `junctions`;
    - `SpanLoads` (pedaços, pontos e pedaços fixos);
    - `iso` (`IsoBeamData` com `IsoLoads`), `isoNodes` e `isoValues`.
  - **O estado de referência** (`ReferenceProfile`) vai numa tabela à
    parte, com cada um gravado uma vez por ponteiro. Cada viga guarda o
    índice na tabela, ou −1.
  - **A ordem dos campos** é fixa e documentada no código. Um campo novo no
    `core` é uma versão nova do formato (ADR 0012).
- **Tamanho estimado:**
  - cerca de 1,1 KB por viga num resultado de primeira ordem e 2,5 KB com
    o estado de referência;
  - medido na T08, o pórtico do NFR-014-02 (186 705 elementos) dá cerca de
    245 MB de blocos no binário (325 MB quando era JSON com base64).

### 5.4 A restauração

Ao abrir, `ModelController::restore`, na thread da interface:

1. `Drawing::restore` e `Document::restore`. Os ids se mantêm, e as
   revisões são novas.
2. **A malha atual:**
   - a geração (`MeshContext::generation`) volta ao valor salvo, para que
     as escolhas de elementos e nós (`Targets::meshGeneration`) continuem
     valendo;
   - `drawingRevision` recebe a revisão nova do desenho se a malha estava
     em dia (`"current": true`), e `kNeverRevision`
     (`std::numeric_limits<std::uint64_t>::max()`) se não estava;
   - uma malha importada fica sem revisão (`nullopt`).
3. **O estado analisado de cada resultado** (`AnalysedState`) recebe as
   revisões novas e a geração se ele estava atual, e `kNeverRevision` se
   não estava. Assim, `ResultSet::isCurrent` responde como antes de salvar
   (REQ-014-03). Desfazer até antes de abrir não existe, porque a pilha
   começa vazia.
4. **Os contadores de id** continuam depois de `max(lastId, maior id)`.

O retrato para salvar é feito ao contrário: o `current` vem do
`isCurrent` de cada resultado, e o da malha vem de
`drawingRevision == drawing.revision()`.

### 5.5 A vista

A vista é um objeto JSON do `app`, sem estrutura no `io`:

- `"camera"`: target, yaw, pitch, distance, projection;
- `"display"`: modo, cores, dimensões, nós, grade, eixos;
- `"results"`: mostrado, seções, item, modo, e `ResultDisplaySettings`
  campo a campo.

Uma chave que falta assume o padrão. Assim, uma vista mais antiga ou
parcial ainda abre, e só o resto do arquivo é conferido com rigor. Ao
abrir, a câmera é aplicada depois da cena (sem o `fitAll` do import), e o
resultado escolhido é mostrado se ele ainda existir.

### 5.6 O VTU

- **Arquivo:** `VTKFile type="UnstructuredGrid" version="1.0"`,
  `byte_order="LittleEndian"` e `header_type="UInt64"`. Os `DataArray` vão
  em `format="binary"`: base64 de um cabeçalho UInt64 com o número de bytes
  seguido dos dados. Não há compressão.
- **Pontos:** `Float64`. As células vão pela conectividade em `Int64`, com
  `offsets` e `types`.
- **Tipos de célula** (Gmsh → VTK):

  | Gmsh | VTK |
  |------|-----|
  | Point1 | 1 |
  | Line2 | 3 |
  | Line3 | 21 |
  | Tri3 | 5 |
  | Tri6 | 22 |
  | Quad4 | 9 |
  | Quad8 | 23 |
  | Quad9 | 28 |
  | Tet4 | 10 |
  | Tet10 | 24 (os nós 8 e 9 trocados) |
  | Hex8 | 12 |
  | Hex20 | 25 (a ordem dos nós de aresta do VTK) |
  | Hex27 | 29 |
  | Wedge6 | 13 |
  | Wedge15 | 26 |
  | Pyr5 | 14 |

  A permutação de cada tipo é uma tabela testada.
- **Ordem acima de 2:** os tipos de ordem maior saem como a célula linear
  dos vértices, com um aviso (`VtuWarning`).
- **Dados de célula:**
  - `group`: o índice do primeiro grupo do elemento, ou −1;
  - `element id`: o id externo;
  - `N start [kN]`, `N end [kN]`, `Vy start [kN]`… `Mz end [kN·m]`, das
    pontas do `BeamResult`, com 0 fora das barras.
- **Dados de ponto:**
  - `displacement [m]` e `rotation [rad]`;
  - `reaction [kN]` e `reaction moment [kN·m]`;
  - `node id`.
- **Dados do campo:** `factor` (flambagem), `current` (0 ou 1) e `case`
  (o nome).
- **Unidades:** são as do documento, pelos nomes de `setup::UnitNames`.
- **O `.pvd`:** um `DataSet` por arquivo, com `timestep` = índice, `part` =
  0 e `name` = "caso" ou "caso, modo k". Um resultado desatualizado recebe
  "(out of date)" no nome.

### 5.7 Alterações não salvas

- **O critério:** `isModified()` é `!undo->isClean()`, ou o marcador
  `m_changed`.
- **O marcador** é ligado por:
  - uma malha nova (MESH ou import);
  - um resultado novo;
  - uma mudança de opção de exibição (as ações do menu View e a barra de
    resultados).
- **O que o marcador não cobre:** a câmera não marca alteração (§12,
  proposta 1). Desfazer até o ponto limpo volta a não ter alterações se o
  marcador estiver desligado.
- **O título:** `QWidget::setWindowModified`, com `"[*]"` no título.

### 5.8 Recuperação

- **Onde fica:** a pasta `QStandardPaths::AppDataLocation/recovery`. Cada
  sessão tem:
  - `<uuid>.femapp`, a cópia;
  - `<uuid>.json`, com o caminho original e a data;
  - `<uuid>.lock`, uma `QLockFile` mantida enquanto a sessão vive.
- **No início:** uma cópia cuja trava está livre (a sessão morreu) é
  oferecida, com o caminho original e a data. Recuperar abre a cópia com
  `reset(original, modified = true)` e apaga os três arquivos depois de
  salvar ou descartar. Descartar apaga na hora.
- **O temporizador:** `QTimer`, com intervalo de `QSettings
  "autosave/minutes"` (padrão 5; 0 desliga) e um submenu File ▸ Autosave
  (Off, 2, 5, 10, 30 min).
  - Ele só dispara com alterações e quando nenhum job está rodando.
  - O retrato vai para o `ProjectJob::autosave`, que não bloqueia as
    edições.

### 5.9 Bloqueio durante abrir e salvar

Enquanto um job de abrir ou salvar roda:

- `centralWidget`, os docks e as ações de edição, de análise e do File
  (exceto Exit) ficam desabilitados;
- o progresso aparece na barra de status;
- fechar a janela espera o job, com um diálogo modal "Saving…".

Exportar não bloqueia, porque trabalha sobre um retrato.

## 6. Fluxo

```
Save (UI)                         worker (ProjectJob)
 snapshot(): copy drawing, document;
   share meshes, results; toJson(view)
 lock edits ───────────────────►  writeProject(format) → <path>.tmp → rename
                                  ◄── saved(path) / failed(path, message)
 session.saved(path, format); recent.add;
 recovery.discard(); unlock

Open (UI)                         worker
 ask to save (REQ-014-05)
 lock edits ───────────────────►  loadProject(path); buildMeshScene(current mesh)
                                  ◄── opened(path, format, project, scene) / failed
 drafting.restore; model.restore(project, scene);
 viewport.setCamera; apply ViewState; resultView.show(item, mode)
 session.reset(path, format, false); recent.add; unlock

Autosave (timer)                  worker
 snapshot ──────────────────────► saveProject(recovery path, Binary)  (no lock)

Export VTU (UI)                   worker
 VtuExport from ResultSet + names ► exportVtu → .tmp files → renames
```

- **New:** perguntar (REQ-014-05), então `restore` com tudo vazio,
  `session.reset("", Binary, false)` e a vista padrão.
- **Save e Save As** (REQ-014-20): Save grava no formato da sessão. Save As
  oferece os filtros "femapp project (*.femapp)" e "femapp text project
  (*.femapp.json)"; o filtro escolhido dá o formato e completa a extensão.
  Um projeto sem caminho é salvo pelo Save As, com o binário pré-escolhido.
- **Linha de comando:** `CliOptions::projectFile` (o primeiro argumento
  terminado em `.femapp` ou `.femapp.json`, de
  `QCoreApplication::arguments()`) é aberto depois de `show()`. Um `.msh`
  continua importado (REQ-004-03).
- **Arrastar:** `dropEvent` aceita `.femapp` e `.femapp.json`, além de
  `.msh`. A extensão só escolhe entre abrir um projeto e importar uma
  malha; o formato do projeto vem do conteúdo.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Arquivo inexistente ou sem permissão | `CannotOpen` com o caminho; o projeto aberto não muda | REQ-014-07 |
| Nem a assinatura binária nem um objeto JSON | `UnknownFormat` | REQ-014-07, 20 |
| Binário truncado, CRC diferente, árvore malformada | `Corrupted` com a parte e o byte | REQ-014-04, 07 |
| JSON inválido (texto) | `InvalidJson` com a linha e a coluna do nlohmann | REQ-014-07 |
| Campo faltando ou com tipo errado, enumeração desconhecida | `MissingField` / `WrongType` com o ponteiro na árvore (`/document/items/4/data/kind`), igual nos dois formatos | REQ-014-07 |
| Blob de outro tipo ou tamanho; no texto, elemento que não é número do tipo | `InvalidBlob` com o ponteiro | REQ-014-07 |
| Índice de nó ou elemento fora da malha, id repetido, resultado com número de nós diferente da sua malha, item de resultado que não existe no documento | `Inconsistent` com o ponteiro | REQ-014-07 |
| `formatVersion` maior que o do programa | `NewerFormat` com a versão; "requires a newer femapp" | REQ-014-07 |
| `formatVersion` menor | `migrate` em memória; abre com alterações não salvas | REQ-014-09 |
| Falha ao gravar (permissão, disco cheio, falha no meio) | `CannotWrite`; o `.tmp` é apagado e o arquivo anterior fica intacto | REQ-014-08 |
| Falha na exportação | Os `.tmp` são apagados; nenhum arquivo com os nomes escolhidos é criado ou trocado | REQ-014-17 |
| Recente que sumiu | Aviso, e sai da lista | REQ-014-10 |
| Falha no autosalvamento | Mensagem só na barra de status; tenta de novo no próximo intervalo | REQ-014-13 |
| Pasta de recuperação sem escrita | Autosalvamento desligado na sessão, com aviso uma vez | REQ-014-13 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| Base64 (para o VTU): ida e volta, tamanhos 0 a 3 mod 3, caracteres inválidos | unitário (io) | REQ-014-16 | Igualdade exata |
| Blobs: nó binário de todos os tipos; leitura do nó e do array de números; tipo e tamanho errados; não finitos | unitário (io) | REQ-014-04, 07, 19 | Bits |
| CRC32: o valor de referência ("123456789" → `CBF43926`), tamanhos 0 a 17 e um buffer grande igual ao cálculo byte a byte | unitário (io) | REQ-014-04 | Igualdade exata |
| Binário: ida e volta de cada etiqueta; assinatura errada; truncado em cada um de 40 pontos; um byte trocado em cada parte; etiqueta desconhecida; profundidade 65; blob fora dos blocos | unitário (io) | REQ-014-04, 07, AC-3 | O tipo do erro e o byte |
| Texto: ida e volta da árvore com blobs; 8 por linha; não finitos; JSON inválido com linha e coluna | unitário (io) | REQ-014-19, 07 | Bits; igualdade de strings |
| Detecção: binário e texto com qualquer extensão, BOM e espaços antes do `{`, nem um nem outro | unitário (io) | REQ-014-20, AC-12 | — |
| Desenho e documento: todos os tipos de entidade, item, ação, seção (as 10 formas e a genérica), enumeração e alvo; ida e volta igual; ids e `lastId` | unitário (io) | REQ-014-02, 03 | `==` dos tipos; bits |
| Malha: os tipos do `.msh` de teste (Line2/3, Tri3/6, Quad4/8/9, Tet4/10, Hex8/20/27, Wedge6/15, Pyr5), grupos, ids esparsos; mesmos índices internos | unitário (io) | REQ-014-02, 03 | Bits |
| Resultados do pórtico 2×2 da 010: estático, segunda ordem e flambagem de 3 modos; `at(x)` de cada barra em 9 pontos igual antes e depois; estado de referência compartilhado gravado uma vez; viga curva `Line3` exata e isoparamétrica | unitário (io) | REQ-014-02, 03, AC-1 | Bits |
| Salvar, ler e salvar de novo: o mesmo arquivo, em cada formato; binário → texto → binário dá o primeiro | unitário (io) | AC-1, AC-12 | Igualdade de bytes |
| Arquivos com defeito: o tipo de erro e o ponteiro de cada um | unitário (io) | REQ-014-07, AC-3 | — |
| `tests/data/project/frame_v1.femapp` e `frame_v1.femapp.json` abrem e conferem com o projeto montado no teste | unitário (io) | REQ-014-09, AC-3 | Bits |
| Gravação que falha no meio (um `ostream` que falha; uma pasta só de leitura) deixa o arquivo anterior igual | unitário (io) | REQ-014-08, AC-4 | Bytes do arquivo |
| VTU: o XML lido de volta por um leitor mínimo de teste; tipos e permutações de célula; campos, unidades e valores do `core`; `.pvd` com 5 entradas; falha no meio sem arquivos finais | unitário (io) | REQ-014-15 a 17, AC-9 | Bits nos blobs |
| `restore` do desenho e do documento: ids, próximo id, revisão nova | unitário (geom, setup) | REQ-014-03, AC-2 | — |
| `ModelController::restore`: resultados atuais e desatualizados como salvos, geração, malha importada, alvos por escolha válidos | unitário (app) | REQ-014-03, AC-1, AC-2 | — |
| `ProjectSession`: marcador, ponto limpo, desfazer até ele, título; o formato mantido no Save e trocado no Save As | unitário (app) | REQ-014-05, 06, 20, AC-5, AC-12 | — |
| A janela (offscreen): New, Open e fechar com alterações; Salvar, Descartar e Cancelar (diálogo trocado por um stub) | unitário (app) | REQ-014-05, AC-5 | — |
| `RecentFiles` em `QSettings` de teste: 10, sem repetidos, ordem, arquivo que sumiu | unitário (app) | REQ-014-10, AC-6 | — |
| `parseCliOptions` com `.femapp` e `.femapp.json` | unitário (app) | REQ-014-11, AC-6 | — |
| `ViewState`: ida e volta; chaves faltando assumem o padrão; câmera aplicada | unitário (app, render) | REQ-014-12, AC-7 | Bits |
| `Recovery` com intervalo de 50 ms numa pasta temporária: grava só com alterações, apaga ao salvar e ao fechar, órfã com trava livre oferecida | unitário (app) | REQ-014-13, 14, AC-8 | — |
| `ProjectJob`: abrir e salvar fora da thread da interface; a falha devolve a mensagem | unitário (app) | REQ-014-18 | — |
| `bench_project_file`: (1) desenho de 10⁵ trechos e malha de 10⁶ Tet4; (2) pórtico do `bench_line_mesh` com o resultado; tempos de salvar e abrir no binário (e, só informativo, no texto) e maior intervalo do timer de 10 ms; grava o arquivo do NFR-005-02 | benchmark (Release) | NFR-014-01, 02 | ≤ 5 s e ≤ 2 s; ≤ 100 ms |
| Roteiro manual: menus e atalhos, arrastar, progresso, matar o processo e recuperar, ParaView, 30 FPS do NFR-005-02 | manual | REQ-014-01, 11, 14, 18, NFR-005-02, AC-10 | — |

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| Recalcular as barras ao abrir | Exige refatorar as análises e gravar o modelo analisado dos resultados desatualizados (ADR 0012) |
| `QSaveFile` e `QJsonDocument` no `app` | Põe o formato no `app`, com Qt, e não seria testável sem Qt; `QJsonDocument` também perde os doubles grandes e limita o tamanho do documento |
| Enumerações por número | Uma reordenação no `core` mudaria o sentido dos arquivos em silêncio |
| Uma linha JSON por viga | 10⁵ objetos com dezenas de campos: lento e grande; as colunas em blob ficam binárias |
| VTK (biblioteca) para o `.vtu` | Dependência grande (BSD) para escrever um XML simples |
| `.vtu` com compressão zlib | Precisaria do zlib; fica para depois, se o tamanho incomodar |
| A câmera também marca alteração | Orbitar e fechar perguntaria sempre (§12, proposta 1) |
| JSON único com os blobs em base64 (o design aprovado antes) | Medido na T08: 3,2 s para salvar e 3,8 s para abrir o pórtico, contra 2 s; o peso é o nlohmann lendo e copiando 300 MB de texto (ADR 0013) |
| SQLite, contêiner zip ou estilo `.glb` (JSON mais binário) | Dependência nova ou um JSON dentro do binário; o mantenedor escolheu o binário puro (ADR 0013) |
| CBOR, MessagePack ou BJData do próprio nlohmann | Formatos genéricos, sem cabeçalho com versões, sem CRC e sem blocos alinhados; números em big-endian no CBOR (ADR 0013) |
| Texto pelo `dump(2)` do nlohmann | Copiaria a árvore inteira com os blobs expandidos (milhões de nós) e poria um número por linha |

## 10. Riscos e mitigação

- **O NFR-014-02 (2 s)** → estimativa no binário a partir das medições da
  T08: montar as colunas cerca de 0,55 s, copiar os blocos e calcular o
  CRC cerca de 0,3 s em cada sentido, e converter a árvore de volta cerca
  de 0,2 s. A T08 refaz a medição.
  - Se ainda passar, os campos repetidos entre vigas (rigidezes por
    atribuição) viram uma tabela de valores únicos, antes da versão 1
    sair, sem custo de compatibilidade.
- **Memória do binário:** o buffer do arquivo, a árvore com as cópias dos
  blocos e o projeto existem juntos por um momento → `loadProject` libera o
  buffer depois de montar a árvore, e a árvore depois da conversão. Se o
  pico incomodar, os nós de blob podem apontar para o buffer em vez de
  copiar.
- **Memória e tempo do texto num projeto grande** (cerca de 600 MB de
  texto no pórtico) → não há limite, mas a escrita é em fluxo e a leitura
  roda fora da interface (REQ-014-18).
- **Memória ao abrir 10⁶ Tet4** (texto, JSON, malha e cena ao mesmo
  tempo) → o texto é liberado depois do parse, e o JSON depois da
  conversão, antes da cena. O pico é medido no benchmark.
- **O `BeamResult::Data` muda no `core`** → os testes com os
  `frame_v1` falham, e a mudança exige uma versão nova com
  `migrate` (ADR 0012).
- **A ordem do `MeshBuilder` deixa de ser a de inserção** → o teste de ida
  e volta da malha confere os índices internos.
- **A troca atômica no Windows** (`std::filesystem::rename` sobre um
  arquivo existente, aberto por outro programa) → a falha vira
  `CannotWrite`, com o `.tmp` apagado. Testado com o arquivo aberto no
  teste do Windows.
- **Recuperação com várias instâncias** → uma trava por sessão. Só as
  cópias sem trava são órfãs.

## 11. Novas dependências

- **nlohmann/json** 3.12.0 (a do baseline do vcpkg), licença MIT, só cabeçalhos, pelo vcpkg
  (`nlohmann-json`). Ela é pública no `io`, porque `Project::view` é um
  `nlohmann::json`, e o `app` a usa para a vista (ADR 0012). Ela já estava
  prevista na arquitetura (§1).
- O formato binário não traz dependência: a escrita, a leitura e o CRC32
  são do `io` (ADR 0013).

## 12. Ajustes na spec (aprovados em 2026-11-30)

1. **REQ-014-06:** "uma mudança da vista" passa a ser "uma mudança das
   opções de exibição". Mover a câmera não marca alteração, porque senão
   todo projeto só olhado pediria para salvar ao fechar. A câmera continua
   salva junto quando o projeto é salvo (REQ-014-12).
2. **REQ-014-16:** os elementos de ordem acima de 2 saem como a célula
   linear dos vértices, com um aviso. O VTK tem células de Lagrange para
   eles, mas a ordem de nós delas é outra tabela, sem uso hoje.

### Ajustes no design durante a implementação (aprovados em 2026-11-30)

3. **T05, os contadores de id:** `Drawing::lastId()` e `Document::lastId()`
   devolvem o último id reservado, que o arquivo grava em `"lastId"`. Sem
   eles, a gravação não teria como saber o contador que o `restore` recebe.
4. **T05, um cabeçalho interno `project_model.hpp`** no `io`, com as
   funções que gravam e leem o desenho e o documento, usadas pelos testes e
   pelo `project.cpp` (T08).
5. **T05, a conferência da ida e volta:** os tipos do `core` não ganham
   `operator==`. Os testes gravam, leem e gravam de novo, exigindo o mesmo
   texto, e conferem campo a campo, com os números em bits, uma amostra de
   cada tipo. O `==` fica para os tipos que já o têm (`Targets`,
   `AnalysisSettings`…).
6. **T14, os quadráticos que a tabela do §5.6 não listava** (aprovado em
   2026-12-01): Wedge18 → 32 (cunha bi-quadrática, os nós das faces
   quadradas na ordem do VTK); Pyramid13 → 27 (a ordem de arestas do VTK);
   Pyramid14 → 27, sem o centro da base e com aviso, porque o VTK não tem
   a pirâmide de 14 nós.
7. **T18, `DraftingController::restore(entities, lastId, meshCurrent)`**
   (aprovado em 2026-12-02): o terceiro parâmetro diz se a malha do
   projeto é do MESH e estava em dia com o desenho. Com ele, uma edição
   depois de abrir avisa que a malha ficou desatualizada (REQ-009-15). Uma
   malha importada ou já desatualizada não avisa.
8. **T24, os resultados compartilhados** (aprovado em 2026-12-02): o
   benchmark pelo job mostrou o pórtico do NFR-014-02 parando a interface
   123 ms ao salvar (a cópia dos resultados no retrato levava 114 ms) e
   109 ms na restauração ao abrir (outra cópia).
   - `io::ProjectResult::result` passa a ser
     `std::shared_ptr<const setup::AnalysisResult>`: o retrato compartilha
     os resultados do `ResultSet` (`share`), como já fazia com as malhas.
   - `ModelController::restore` assume, sem copiar, um resultado que só o
     projeto aberto segura (`use_count() == 1`), e só ajusta a marca de
     atualizado; um resultado compartilhado com mais alguém é copiado.
   - Para isso, o `io` e o `ResultSet::put` criam os resultados como
     objetos não constantes, e o `ResultSet` ganha um `put` de um
     `shared_ptr`.
   - O formato do arquivo não muda.

### Revisão do formato (aprovada em 2026-11-30, depois da medição da T08)

6. **REQ-014-04, 19 e 20, ADR 0013:** o JSON com base64 levou 3,2 s para
   salvar e 3,8 s para abrir o pórtico do NFR-014-02. O arquivo passa a ter
   dois formatos da mesma árvore: o binário próprio, padrão (§5.1.2), e o
   texto legível `.femapp.json` (§5.1.3). O codec das T04 a T07 continua;
   só os blobs mudam, de base64 para nós binários.
