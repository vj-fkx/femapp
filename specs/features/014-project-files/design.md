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
- **O formato.** `writeProject` e `readProject` convertem o projeto em
  JSON. Os arrays grandes vão como blobs base64 em little-endian, e cada
  tipo é gravado campo a campo. `saveProject` grava num arquivo temporário
  e só então substitui o anterior.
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
| Multiplataforma (§2) | Sim | Caminhos por `std::filesystem::path`, vindos de `QString` por `toStdU16String` (UTF-8 seguro no Windows). A linha de comando é lida de `QCoreApplication::arguments()`, não do `argv` ANSI. O arquivo é UTF-8 e os blobs são little-endian, convertidos explicitamente numa máquina big-endian. |
| GPU somente via QRhi (§3) | Sim | Nada novo na GPU. A câmera ganha só um setter. |
| Camadas / `core` sem Qt (§4) | Sim | `io` sem Qt (ADR 0012), e o `check_no_qt_includes` passa a cobri-lo. Abrir e salvar não bloqueiam a interface (§4.3). |
| Correção numérica (§5) | Sim | Os doubles voltam bit a bit: os blobs são binários, e os escalares do JSON vão com 17 dígitos (o `dump` do nlohmann). Os não finitos vão como strings. Os testes comparam com `==` de propósito, pois o requisito é a igualdade exata (§5.3: a tolerância é zero, documentada no teste). |
| Simplicidade / dependências (§7) | Sim | Uma dependência nova, o nlohmann/json (MIT, só cabeçalhos), já prevista na arquitetura (ADR 0012). O VTU é escrito à mão, sem VTK: são só XML e base64. |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| core | `beam_result.hpp` | alterado | `BeamResult::data()` (ADR 0012) |
| geom | `drawing.hpp/.cpp` | alterado | `Drawing::restore(entities, lastId)` |
| setup | `document.hpp/.cpp` | alterado | `Document::restore(items, lastId, units, activeCase, analysis)` |
| io | `include/fem/io/project.hpp`, `project.cpp` | novo | `Project`, `readProject`, `writeProject`, `loadProject`, `saveProject` (REQ-014-02 a 04, 07 a 09) |
| io | `json_codec.hpp/.cpp` | novo | Blobs base64, números não finitos, enumerações por nome, o erro com o caminho no JSON |
| io | `project_model.cpp` | novo | O desenho, o documento e os tipos do `core` que ele usa, em JSON |
| io | `project_results.cpp` | novo | A malha, o mapa da 009 e os resultados (com `BeamResult::Data`) em JSON |
| io | `project_migration.cpp` | novo | `migrate(json, from)`: conversões entre versões (REQ-014-09) |
| io | `include/fem/io/vtu_export.hpp`, `vtu_export.cpp` | novo | `exportVtu` (REQ-014-15 a 17) |
| io | `CMakeLists.txt` | alterado | Depende de `geom`, `mesher`, `setup` e `nlohmann_json` |
| render | `camera.hpp/.cpp`, `viewport.hpp/.cpp` | alterado | `Camera::setPose`, `Viewport::setCamera` (REQ-014-12) |
| app | `project_job.hpp/.cpp` | novo | Abrir, salvar, autosalvar e exportar numa thread (REQ-014-18) |
| app | `project_session.hpp/.cpp` | novo | Caminho, alterações não salvas, título (REQ-014-05, 06) |
| app | `recent_files.hpp/.cpp` | novo | A lista dos 10 recentes em `QSettings` (REQ-014-10) |
| app | `recovery.hpp/.cpp` | novo | Cópia de recuperação, travas por sessão, oferta no início (REQ-014-13, 14) |
| app | `view_state.hpp/.cpp` | novo | `ViewState` ↔ JSON (REQ-014-12) |
| app | `drafting_controller.*`, `model_controller.*` | alterado | `restore`, e os sinais de alteração fora da pilha |
| app | `main_window.hpp/.cpp` | alterado | Menu File, diálogos, título, arrastar, fechar (REQ-014-01, 05, 06, 10, 11) |
| app | `cli_options.*`, `main.cpp` | alterado | O caminho de um `.femapp` na linha de comando; `setOrganizationName` para o `QSettings` (REQ-014-11) |
| tests | `tests/unit/io/test_project_*.cpp`, `test_vtu_export.cpp`, `tests/unit/app/test_project_*.cpp`, `test_recent_files.cpp`, `test_recovery.cpp`, `test_view_state.cpp` | novo | Ver §8 |
| tests | `tests/data/project/frame_v1.femapp` e os inválidos | novo | O exemplo da versão 1 e os arquivos com defeito (AC-3) |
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

inline constexpr int kProjectFormatVersion = 1;

// One saved mesh: the current one, or one a result was analysed on.
struct ProjectMesh {
    std::shared_ptr<const core::Mesh> mesh;
    std::shared_ptr<const mesher::LineMeshMap> map; // null: imported
};

struct ProjectResult {
    setup::AnalysisResult result; // result.mesh is one of Project::meshes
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
        CannotOpen, CannotWrite, InvalidJson, MissingField, WrongType,
        InvalidBlob, Inconsistent, NewerFormat
    };
    Kind kind;
    std::string where;   // a JSON pointer: "/results/2/data/beams"
    std::string detail;  // the app words the message (REQ-014-07)
    int version = 0;     // NewerFormat: the version needed
};

// Writing is total (a Project in memory is always valid); reading checks
// every field, size and index (REQ-014-07).
[[nodiscard]] std::string writeProject(const Project& project, std::string_view appVersion);
[[nodiscard]] tl::expected<Project, ProjectError> readProject(std::string_view text);

// Files: REQ-014-08: written to "<path>.tmp" in the same folder, flushed,
// then renamed over <path>; the old file is untouched on failure.
[[nodiscard]] tl::expected<Project, ProjectError> loadProject(const std::filesystem::path& path);
[[nodiscard]] tl::expected<void, ProjectError> saveProject(const Project& project,
                                                           const std::filesystem::path& path,
                                                           std::string_view appVersion);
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
    [[nodiscard]] bool isModified() const;            // !undo->isClean() || m_changed
    void markChanged();                               // mesh, result, display options
    void saved(const QString& path);                  // undo->setClean(), m_changed = false
    void reset(const QString& path, bool modified);   // New, Open, recovery
    [[nodiscard]] QString windowTitle() const;        // "frame.femapp[*] — femapp"
signals:
    void modifiedChanged(bool modified);
    void pathChanged(const QString& path);
};

class ProjectJob : public QObject {       // REQ-014-18
public:
    bool open(const QString& path);                          // false while one runs
    bool save(io::Project snapshot, const QString& path);
    bool autosave(io::Project snapshot, const QString& path); // never blocks edits
    bool exportVtu(io::VtuExport what, std::vector<std::shared_ptr<const void>> keepAlive,
                   const QString& path);
    [[nodiscard]] bool isRunning() const;
signals:
    void opened(const QString& path, std::shared_ptr<io::Project> project,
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
void DraftingController::restore(std::vector<geom::Entity> entities, std::uint64_t lastId);
void ModelController::restore(const io::Project& project,
                              std::shared_ptr<const render::MeshScene> scene);
// both clear the undo stack; ModelController emits documentChanged,
// meshChanged and resultsChanged once
```

## 5. Dados e algoritmos

### 5.1 O arquivo, versão 1

```json
{
  "format": "femapp-project",
  "formatVersion": 1,
  "writtenBy": "femapp 0.2.0",
  "units": "kN-m",
  "drawing": { "lastId": 812, "entities": [
      { "id": 1, "line": { "start": [0, 0, 0], "end": [6, 0, 0] } },
      { "id": 7, "polyline": { "vertices": [[0,0,0],[0,0,4]], "closed": false } } ] },
  "document": { "lastId": 40, "activeCase": 31,
                "analysis": { "type": "SecondOrder", "tolerance": 1e-8, "maxIterations": 50, "modes": 1 },
                "items": [ { "id": 1, "material": { ... } }, { "id": 2, "section": { ... } } ] },
  "meshes": [ { "nodes": { "ids": <blob i64>, "xyz": <blob f64> },
                "blocks": [ { "type": "Line2", "ids": <blob i64>, "nodes": <blob i32> } ],
                "groups": [ { "name": "entity 7", "dimension": 1, "elements": <blob i32> } ],
                "map": { "elements": { "entity": <blob u64>, "segment": <blob i32> },
                         "nodes": { ... } } } ],
  "mesh": { "index": 0, "generation": 3, "current": true },
  "results": [ { "item": 31, "current": true, "mesh": 0,
                 "settings": { ... }, "warnings": [ ... ], "supported": <blob i32>,
                 "static": { "displacements": <blob f64>, ..., "beams": { ... } } } ],
  "view": { ... }
}
```

- **Blob:** `{"type": "f64" | "i32" | "i64" | "u64" | "u8", "count": n,
  "base64": "..."}`, em little-endian. Um vetor de `Eigen::Vector3d` vira um
  blob `f64` de 3n valores. Ao ler, a leitura confere o tipo, o tamanho
  decodificado (8n, 4n…) e os caracteres do base64 (REQ-014-07).
- **Escalares:** os doubles vão como número JSON, com 17 dígitos
  significativos (ida e volta exata). `±∞` e `NaN` vão como `"inf"`,
  `"-inf"` e `"nan"`.
- **Enumerações:** pelo nome do enumerador (`"Beam3D"`, `"Timoshenko"`), por
  uma tabela por tipo. Um nome desconhecido é `WrongType`.
- **Variantes:** um objeto com uma chave só, a do tipo: `{"line": {...}}`,
  `{"distributedLoad": {...}}`, `{"iSection": {...}}`.
- **Determinismo:** as chaves saem ordenadas (o `nlohmann::json` padrão), e
  os itens, as entidades e os resultados saem na ordem de id. Salvar duas
  vezes o mesmo projeto dá o mesmo texto (AC-1).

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
  - o pórtico do NFR-014-02 (10⁵ barras) dá cerca de 110 MB, ou 150 MB em
    base64.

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
 lock edits ───────────────────►  writeProject → <path>.tmp → rename
                                  ◄── saved(path) / failed(path, message)
 session.saved(path); recent.add;
 recovery.discard(); unlock

Open (UI)                         worker
 ask to save (REQ-014-05)
 lock edits ───────────────────►  loadProject(path); buildMeshScene(current mesh)
                                  ◄── opened(path, project, scene) / failed
 drafting.restore; model.restore(project, scene);
 viewport.setCamera; apply ViewState; resultView.show(item, mode)
 session.reset(path, false); recent.add; unlock

Autosave (timer)                  worker
 snapshot ──────────────────────► saveProject(recovery path)  (no lock)

Export VTU (UI)                   worker
 VtuExport from ResultSet + names ► exportVtu → .tmp files → renames
```

- **New:** perguntar (REQ-014-05), então `restore` com tudo vazio,
  `session.reset("", false)` e a vista padrão.
- **Linha de comando:** `CliOptions::projectFile` (o primeiro argumento
  terminado em `.femapp`, de `QCoreApplication::arguments()`) é aberto
  depois de `show()`. Um `.msh` continua importado (REQ-004-03).
- **Arrastar:** `dropEvent` aceita `.femapp`, além de `.msh`.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Arquivo inexistente ou sem permissão | `CannotOpen` com o caminho; o projeto aberto não muda | REQ-014-07 |
| JSON inválido | `InvalidJson` com a linha e a coluna do nlohmann | REQ-014-07 |
| Campo faltando ou com tipo errado, enumeração desconhecida | `MissingField` / `WrongType` com o ponteiro JSON (`/document/items/4/data/kind`) | REQ-014-07 |
| Base64 inválido, tamanho do blob diferente do esperado | `InvalidBlob` com o ponteiro | REQ-014-07 |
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
| Base64 e blobs: ida e volta de todos os tipos, tamanhos 0 a 3 mod 3, caracteres inválidos, tamanho errado; não finitos como strings | unitário (io) | REQ-014-04, 07 | Igualdade exata (bits) |
| Desenho e documento: todos os tipos de entidade, item, ação, seção (as 10 formas e a genérica), enumeração e alvo; ida e volta igual; ids e `lastId` | unitário (io) | REQ-014-02, 03 | `==` dos tipos; bits |
| Malha: os tipos do `.msh` de teste (Line2/3, Tri3/6, Quad4/8/9, Tet4/10, Hex8/20/27, Wedge6/15, Pyr5), grupos, ids esparsos; mesmos índices internos | unitário (io) | REQ-014-02, 03 | Bits |
| Resultados do pórtico 2×2 da 010: estático, segunda ordem e flambagem de 3 modos; `at(x)` de cada barra em 9 pontos igual antes e depois; estado de referência compartilhado gravado uma vez; viga curva `Line3` exata e isoparamétrica | unitário (io) | REQ-014-02, 03, AC-1 | Bits |
| Salvar, ler e salvar de novo: o mesmo texto | unitário (io) | AC-1 | Igualdade de strings |
| Arquivos com defeito: o tipo de erro e o ponteiro de cada um | unitário (io) | REQ-014-07, AC-3 | — |
| `tests/data/project/frame_v1.femapp` abre e confere com o projeto montado no teste | unitário (io) | REQ-014-09, AC-3 | Bits |
| Gravação que falha no meio (um `ostream` que falha; uma pasta só de leitura) deixa o arquivo anterior igual | unitário (io) | REQ-014-08, AC-4 | Bytes do arquivo |
| VTU: o XML lido de volta por um leitor mínimo de teste; tipos e permutações de célula; campos, unidades e valores do `core`; `.pvd` com 5 entradas; falha no meio sem arquivos finais | unitário (io) | REQ-014-15 a 17, AC-9 | Bits nos blobs |
| `restore` do desenho e do documento: ids, próximo id, revisão nova | unitário (geom, setup) | REQ-014-03, AC-2 | — |
| `ModelController::restore`: resultados atuais e desatualizados como salvos, geração, malha importada, alvos por escolha válidos | unitário (app) | REQ-014-03, AC-1, AC-2 | — |
| `ProjectSession`: marcador, ponto limpo, desfazer até ele, título | unitário (app) | REQ-014-05, 06, AC-5 | — |
| A janela (offscreen): New, Open e fechar com alterações; Salvar, Descartar e Cancelar (diálogo trocado por um stub) | unitário (app) | REQ-014-05, AC-5 | — |
| `RecentFiles` em `QSettings` de teste: 10, sem repetidos, ordem, arquivo que sumiu | unitário (app) | REQ-014-10, AC-6 | — |
| `parseCliOptions` com `.femapp` | unitário (app) | REQ-014-11, AC-6 | — |
| `ViewState`: ida e volta; chaves faltando assumem o padrão; câmera aplicada | unitário (app, render) | REQ-014-12, AC-7 | Bits |
| `Recovery` com intervalo de 50 ms numa pasta temporária: grava só com alterações, apaga ao salvar e ao fechar, órfã com trava livre oferecida | unitário (app) | REQ-014-13, 14, AC-8 | — |
| `ProjectJob`: abrir e salvar fora da thread da interface; a falha devolve a mensagem | unitário (app) | REQ-014-18 | — |
| `bench_project_file`: (1) desenho de 10⁵ trechos e malha de 10⁶ Tet4; (2) pórtico do `bench_line_mesh` com o resultado; tempos de salvar e abrir e maior intervalo do timer de 10 ms; grava o arquivo do NFR-005-02 | benchmark (Release) | NFR-014-01, 02 | ≤ 5 s e ≤ 2 s; ≤ 100 ms |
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

## 10. Riscos e mitigação

- **O NFR-014-02 (2 s), com cerca de 150 MB de base64 no pórtico grande** →
  medir cedo (benchmark logo depois da gravação dos resultados).
  - Se passar do limite, os blobs grandes são escritos e lidos fora do
    `nlohmann::json`: o texto é montado com marcadores e os blobs vão em
    fluxo, e a leitura usa a interface SAX.
  - Os campos repetidos entre vigas (rigidezes por atribuição) podem virar
    uma tabela de valores únicos. Isso muda o formato antes da versão 1
    sair, sem custo de compatibilidade.
- **Memória ao abrir 10⁶ Tet4** (texto, JSON, malha e cena ao mesmo
  tempo) → o texto é liberado depois do parse, e o JSON depois da
  conversão, antes da cena. O pico é medido no benchmark.
- **O `BeamResult::Data` muda no `core`** → o teste com
  `frame_v1.femapp` falha, e a mudança exige uma versão nova com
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
