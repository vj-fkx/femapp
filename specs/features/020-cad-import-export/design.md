# Design — 020 cad-import-export

Status: aprovado, emendado em 2026-12-26 · Data: 2026-12-17

> **Emenda de 2026-12-26 (mantenedor, [ADR 0029](../../decisions/0029-retirada-do-dxf.md)):
> o DXF saiu do aplicativo, para simplificar.** Ficam a importação de STEP e
> IGES e a exportação de STEP. As partes de DXF deste design não valem mais.
Requisitos: [requirements.md](requirements.md)

## 1. Resumo da abordagem

A importação e a exportação passam por um **resultado comum**, em `geom`
(`cad_exchange.hpp`): as camadas e as entidades lidas, com o relatório.
Os dois leitores o produzem, e um único `importEdit` o transforma num
`DrawingEdit`, que entra no desenho num passo do desfazer.

- **STEP e IGES** ficam em `geom` (`detail/occt_exchange.cpp`). Usam os
  leitores e o escritor do **OpenCASCADE com o XCAF**, que dá as
  montagens, os nomes, as cores e as camadas. A geometria passa pelo
  `ShapeFix`, a costura e a verificação antes de virar sólidos (019b) e
  curvas (a ponte `edgeShapeOf` da 019).
- **DXF** fica em `io` (`dxf_reader.cpp`, `dxf_writer.cpp`), num leitor e
  num escritor **próprios**, sem dependência nova. O leitor tem um léxico
  de pares (código de grupo, valor) com o número da linha, a tabela de
  camadas, os blocos explodidos com uma pilha de transformações e as
  entidades no OCS (o *arbitrary axis* que a 016 já usa). O escritor
  grava um DXF 2013 mínimo e válido, com *handles* e donos.
- **Unidades:** o `app` passa a `geom` e a `io` o tamanho da unidade do
  desenho em metros, tirado do sistema de unidades do projeto. Os
  leitores convertem para ela, e os escritores a declaram.
- **No `app`:** um `CadJob` roda a leitura ou a gravação numa thread de
  trabalho, com progresso e cancelamento, como o `ProjectJob` (014). O
  relatório aparece num diálogo e no console.

O formato do projeto não muda (REQ-020-28). A decisão do caminho de cada
formato está na ADR 0019.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | Caminhos por `std::filesystem`; o DXF lido como bytes, com CR LF e LF; o texto convertido para UTF-8 (§5.4). |
| GPU somente via QRhi (§3) | Sim | Nada de render novo: o importado é desenhado como as entidades de sempre. |
| Camadas / `core` sem Qt (§4) | Sim | STEP e IGES em `geom`, DXF em `io`, ambos sem Qt; o OCCT só nos `.cpp` de `geom` (`check_no_occt_in_public_headers`). A leitura roda fora da thread da interface (§4.3). |
| Correção numérica (§5) | Sim | Tolerâncias explícitas: ida e volta do DXF a 1e-9 relativo, volumes do STEP a 1e-6, curvas aproximadas a 1e-6 da diagonal (NFR-020-03). |
| Simplicidade / dependências (§7) | Sim | Nenhuma biblioteca nova no produto: o OCCT já está, com os módulos de troca e o XCAF que o vcpkg já compila (só se ligam mais toolkits; ADR 0019). O DXF é próprio, porque as bibliotecas C++ de DXF são GPL (§8.3). O `ezdxf` (MIT, Python) entra só como ferramenta de teste no CI (§11). |

## 3. Módulos e arquivos afetados

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/cad_exchange.hpp` | novo | O resultado comum (camadas, entidades, relatório), os erros, o progresso; `cadFormatOf`, `readStepIges`, `writeStep`, `importEdit`, `exportedEntities` |
| geom | `cad_exchange.cpp` | novo | `cadFormatOf`, `importEdit`, `exportedEntities`, as contas do relatório (sem OCCT) |
| geom | `detail/occt_exchange.cpp`, `.hpp` | novo | O XCAF: leitura, percurso das montagens, reparo, costura, sólidos e curvas; a escrita do STEP |
| geom | `detail/occt_progress.hpp` | novo | O `Message_ProgressIndicator` que chama o progresso e para no cancelamento |
| geom | `detail/occt_bridge.cpp`, `.hpp` | alterado | `edgeShapeOf` diz quando aproximou; `occtEdgeOf(EdgeShape)` público em `detail` para exportar as curvas |
| geom | `CMakeLists.txt` | alterado | Os toolkits TKDE, TKXSBase, TKDESTEP, TKDEIGES, TKXCAF, TKLCAF, TKCAF, TKCDF, TKVCAF, TKV3d, TKService |
| io | `include/fem/io/dxf.hpp` | novo | `readDxf`, `parseDxf`, `writeDxf`, `dxfText` |
| io | `dxf_lexer.cpp`, `.hpp` | novo | Os pares (código, valor), com a linha; os números e o texto (code page para UTF-8) |
| io | `dxf_reader.cpp` | novo | HEADER, TABLES (LAYER, DIMSTYLE), BLOCKS, ENTITIES; os blocos explodidos; as cotas |
| io | `dxf_ocs.cpp`, `.hpp` | novo | O OCS (*arbitrary axis*) e as transformações dos INSERT, nos dois sentidos |
| io | `dxf_colors.cpp`, `.hpp` | novo | A tabela das 256 cores ACI e o *true color* |
| io | `dxf_writer.cpp` | novo | O DXF 2013: HEADER, CLASSES, TABLES, BLOCKS, ENTITIES, OBJECTS, com *handles* e donos |
| app | `cad_job.cpp`, `.hpp` | novo | A thread de trabalho, o progresso, o cancelamento, um job por vez |
| app | `cad_report_dialog.cpp`, `.hpp` | novo | O relatório (a lista e o texto para o console) |
| app | `cad_text.cpp`, `.hpp` | novo | Os textos traduzidos dos tipos, motivos e erros |
| app | `main_window.cpp`, `.hpp` | alterado | File ▸ Import CAD... e Export CAD...; aplicar o importado, a seleção, o relatório |
| app | `drafting_controller.cpp`, `.hpp` | alterado | IMPORT e EXPORT na linha de comando, entregues à janela (como o MESH) |
| app | `i18n/femapp_pt_BR.ts` | alterado | As traduções |
| tests | `unit/geom/test_cad_step.cpp`, `unit/io/test_dxf_read.cpp`, `test_dxf_write.cpp`, `unit/app_widgets/test_cad_import.cpp`, `fuzz/fuzz_dxf.cpp`, `perf/bench_cad_io.cpp`, `tools/make_cad_fixtures.cpp`, `data/cad/`, `data/dxf/` | novo | §8 |
| ci | `.github/workflows/ci.yml` | alterado | O fuzzer do DXF (Linux, clang) e a auditoria do `ezdxf` nos DXF gravados |
| docs | `specs/architecture.md`, `README.md` | alterado | As seções de troca de arquivos |

## 4. Interfaces públicas

```cpp
// src/geom/include/fem/geom/cad_exchange.hpp  (REQ-020-01 a 14, 21, 22, 26)
namespace fem::geom {

enum class CadFormat : std::uint8_t { Step, Iges, Dxf };
// REQ-020-01, 05: from the first bytes of the file ("ISO-10303-21;", the
// IGES columns 73 "S" and the line length, or the "0\nSECTION" of a DXF,
// blanks allowed). A DWG or a binary DXF gives UnsupportedVersion with the
// name of the format in the detail; anything else WrongFormat.
[[nodiscard]] tl::expected<CadFormat, CadReadError> cadFormatOf(std::string_view head);

// A layer as the file has it; the entities point to it by index.
struct CadLayer
{
    std::string name;
    Color color{};
    bool visible = true;
    bool locked = false;
};
struct CadEntity
{
    EntityShape shape;               // a solid, a curve, a point or a dimension
    std::optional<std::size_t> layer; // into CadImport::layers; none: the current one
    std::optional<Color> color;      // none: ByLayer
    std::string dimStyle{};          // a dimension: the name of its style in the file
};

// REQ-020-04: what came in, what was changed on the way, what stayed out.
enum class CadSkip : std::uint8_t {
    Unsupported,   // a type the drawing does not have (text, hatch, surface...)
    Invalid,       // still invalid after the repair
    PaperSpace,    // DXF: outside the model space
    OpenShell,     // STEP, IGES: faces that close no solid
    Degenerate,    // no length, no area, a zero scale
};
struct CadSkipped
{
    std::string type;  // as the file names it: "MTEXT", "3DSOLID", "face"...
    CadSkip reason = CadSkip::Unsupported;
    std::size_t count = 0;
    std::vector<std::string> names{}; // the part names, when the file has them (first 20)
};
struct CadReport
{
    std::array<std::size_t, kEntityKinds> entities{}; // in or out, by EntityShape index
    std::size_t repaired = 0;     // solids changed by ShapeFix
    std::size_t sewn = 0;         // solids made of sewn faces
    std::size_t approximated = 0; // curves turned into splines within the tolerance
    std::size_t asEdges = 0;      // export to DXF: regions and solids written as edges
    std::size_t exploded = 0;     // DXF: inserts exploded
    std::vector<CadSkipped> skipped{};
    std::optional<double> fileUnit{}; // metres; none: the file gives none
    bool unitAssumed = false;         // REQ-020-03: the unit of the project was taken
};
struct CadImport
{
    std::vector<CadLayer> layers{};
    std::vector<CadEntity> entities{};
    CadReport report{};
};

enum class CadReadReason : std::uint8_t {
    CannotOpen, WrongFormat, Corrupt, Truncated, UnsupportedVersion, TooLarge, Cancelled };
struct CadReadError
{
    CadReadReason reason = CadReadReason::Corrupt;
    std::size_t line = 0;    // DXF: the line of the file; 0 if none
    std::string detail{};    // the entity, the group code, the OCCT message
};
enum class CadWriteReason : std::uint8_t { Nothing, CannotWrite, Failed, Cancelled };
struct CadWriteError
{
    CadWriteReason reason = CadWriteReason::Failed;
    std::string detail{};
};

// REQ-020-06: called on the worker thread with 0 to 1; the work stops at
// the next check once `stop` is requested.
struct CadProgress
{
    std::function<void(double)> report{};
    std::stop_token stop{};
};

// REQ-020-08 to 14: `unit` is the size of a drawing unit in metres.
[[nodiscard]] tl::expected<CadImport, CadReadError>
readStepIges(const std::filesystem::path& file, double unit, const CadProgress& progress);

// REQ-020-02, 14, 17, 19: the edit that adds `imported` to `drawing`: the
// layers matched by name (findLayer, without case) or added, the dimension
// styles by name or the current one, fresh entity ids. Empty when nothing
// came in (REQ-020-07). The dimensions get their graphics here.
[[nodiscard]] DrawingEdit importEdit(Drawing& drawing, const CadImport& imported);

// REQ-020-21: the entities to export, the whole drawing when `selection`
// is empty; ids not in the drawing are ignored.
[[nodiscard]] std::vector<const Entity*> exportedEntities(const Drawing& drawing,
                                                          std::span<const EntityId> selection);

// REQ-020-22, 25: AP214, through `file`.tmp renamed at the end.
[[nodiscard]] tl::expected<CadReport, CadWriteError>
writeStep(const Drawing& drawing, std::span<const Entity* const> entities,
          const std::filesystem::path& file, double unit, const CadProgress& progress);

} // namespace fem::geom

// src/io/include/fem/io/dxf.hpp  (REQ-020-15 to 20, 23 to 26)
namespace fem::io {

[[nodiscard]] tl::expected<geom::CadImport, geom::CadReadError>
readDxf(const std::filesystem::path& file, double unit, const geom::CadProgress& progress);
// The same, from the text in memory: the tests and the fuzzer.
[[nodiscard]] tl::expected<geom::CadImport, geom::CadReadError>
parseDxf(std::string_view text, double unit, const geom::CadProgress& progress = {});

// The DXF 2013 of `entities` (with the tables of `drawing` they use).
[[nodiscard]] std::string dxfText(const geom::Drawing& drawing,
                                  std::span<const geom::Entity* const> entities, double unit,
                                  geom::CadReport& report);
[[nodiscard]] tl::expected<geom::CadReport, geom::CadWriteError>
writeDxf(const geom::Drawing& drawing, std::span<const geom::Entity* const> entities,
         const std::filesystem::path& file, double unit, const geom::CadProgress& progress);

} // namespace fem::io

// src/app/cad_job.hpp  (REQ-020-01, 02, 04, 06, 21, 25)
namespace fem::app {
class CadJob : public QObject
{
    Q_OBJECT
public:
    // Refused (false) while another runs. `unit`: setup::lengthInMetres.
    bool import(const QString& path, double unit);
    bool exportTo(std::shared_ptr<const geom::Drawing> snapshot,
                  std::vector<geom::EntityId> selection, const QString& path, double unit);
    void cancel();
signals:
    void progress(double fraction);
    void imported(const QString& path, std::shared_ptr<const geom::CadImport> result);
    void exported(const QString& path, const geom::CadReport& report);
    void failed(const QString& path, const QString& message); // cadErrorText
};
}
```

O `setup` ganha `lengthInMetres(UnitSystem)` (m: 1, mm: 1e-3, cm: 1e-2,
in: 0,0254), se ainda não tiver um equivalente; o `conversionFactor`
existente o dá com `kLength`.

## 5. Dados e algoritmos

### 5.1 Reconhecer o formato (REQ-020-01, 05)

O `app` lê os primeiros 4 kB e chama `cadFormatOf`. O formato reconhecido
manda; a extensão só escolhe o filtro do diálogo. Um conteúdo que não
bate com nenhum é recusado (`WrongFormat`). O DXF binário (a assinatura
`AutoCAD Binary DXF`) e o DWG (`AC10xx` no início) são reconhecidos para
dar a mensagem certa: fora de escopo, `UnsupportedVersion`.

### 5.2 STEP e IGES: leitura (REQ-020-08 a 14)

1. **Leitura no XCAF.** Um documento XCAF novo por importação (sem estado
   compartilhado entre jobs). O `STEPCAFControl_Reader` ou o
   `IGESCAFControl_Reader` com cores, camadas e nomes ligados. O STEP
   recebe os parâmetros por chamada (`DESTEP_Parameters`); o leitor IGES
   do OCCT 8 não tem essa forma e usa o `Interface_Static` global,
   protegido pelo mutex do §10. A unidade de comprimento do
   documento é a do desenho (`XCAFDoc_DocumentTool::SetLengthUnit`), e o
   OCCT converte ao transferir. A unidade do arquivo vai para o relatório.
   Um arquivo que o leitor não aceita é recusado: `Corrupt`, com a
   mensagem do OCCT no `detail`.
2. **Percurso.** Pelas formas livres do `XCAFDoc_ShapeTool`, descendo nas
   montagens e compondo as `TopLoc_Location`. Cada folha leva a cor (da
   superfície, da curva ou a genérica, a mais próxima na árvore), a
   primeira camada (`XCAFDoc_LayerTool`) e o nome da peça.
3. **Separação.** Cada folha é aberta em sólidos, cascas fora de sólidos,
   faces fora de cascas, fios e arestas fora de faces, e vértices soltos
   (`TopExp_Explorer` com os tipos a evitar).
4. **Sólidos** (REQ-020-09, 10, 11): `ShapeFix_Shape`, com a precisão do
   arquivo e a tolerância máxima de 1e-3 da diagonal da peça. Se a forma
   mudou, o sólido conta como reparado. Depois, `BRepCheck_Analyzer` e o
   volume positivo, como o `checkedSolid` da 019b. A localização é
   aplicada à geometria (`BRepBuilderAPI_Transform` com cópia), porque o
   sólido do desenho não leva localização (019b, REQ-019b-21). O que
   continua inválido vai para `skipped` (`Invalid`, com o nome).
5. **Cascas e faces soltas** (REQ-020-10, 13): as faces soltas e as cascas
   abertas de uma mesma folha passam pelo `BRepBuilderAPI_Sewing`, com a
   tolerância de 1e-6 da diagonal, depois 1e-4 se não fechar. Cada casca
   fechada resultante vira um sólido (`BRepBuilderAPI_MakeSolid` e
   `ShapeFix_Solid` para a orientação) e conta como costurada. As faces
   que sobram contam como `OpenShell`.
6. **Curvas** (REQ-020-12): cada aresta solta passa pelo `edgeShapeOf`.
   Reta, círculo, arco e elipse saem exatos; uma B-spline sai como a
   spline da 016; o resto (Bézier, offset, cônica aberta, curva sobre
   superfície) vira B-spline pelo `GeomConvert_ApproxCurve`, a 1e-6 da
   diagonal da caixa da aresta, e conta como aproximado. Os fios são
   abertos em arestas: o desenho não tem um "fio" próprio (a JOIN da 017
   os une, se o usuário quiser).
7. **Vértices soltos:** ficam de fora (`Unsupported`, "vertex"). O
   requisito põe os pontos soltos fora.
8. **Paralelismo:** os passos 4 e 5 são independentes por folha. Rodam
   com `tbb::parallel_for`, como o `prepareSolids` (T38 da 019b); cada
   tarefa tem suas próprias formas. A leitura (passo 1) é sequencial: é
   do OCCT.

O progresso divide 0 a 1 em 60% de leitura (pelo `Message_ProgressRange`
do OCCT, com o nosso `Message_ProgressIndicator`, cujo `UserBreak`
consulta o `stop_token`) e 40% do resto, por folha.

### 5.3 STEP: escrita (REQ-020-22, 25)

Um documento XCAF com uma forma livre por entidade:

- um sólido como o seu `TopoDS_Solid`;
- uma região como a face plana (`regionFace`, da 019);
- uma curva como aresta (`occtEdgeOf`), e uma polilinha como um fio;
- um ponto como vértice;
- as cotas ficam de fora, contadas.

A cor de cada forma vai pelo `XCAFDoc_ColorTool` (a resolvida, `colorOf`)
e a camada pelo `XCAFDoc_LayerTool`, com o nome. O escritor é o
`STEPCAFControl_Writer`, no esquema AP214 e na unidade do projeto
(`DESTEP_Parameters`). O arquivo vai para `file.tmp` e é renomeado ao
fim (`std::filesystem::rename`), como o projeto (014).

### 5.4 DXF: o léxico (REQ-020-05, 15, NFR-020-02)

- **Pares.** O arquivo é lido inteiro (`std::string`) e percorrido em
  pares de linhas: o código de grupo (inteiro, com brancos, pelo
  `std::from_chars`) e o valor, com o número da linha. Aceita CR LF e LF.
  Um código ilegível ou um par incompleto dá `Corrupt` ou `Truncated`,
  com a linha.
- **Tipos de valor** pelo intervalo do código (a tabela do DXF): texto,
  `double`, inteiro, *handle*. Um número inválido também dá `Corrupt`,
  com a linha.
- **Texto.** Do AC1021 (2007) em diante, o texto é UTF-8. Antes, vale o
  `$DWGCODEPAGE`: o ANSI_1252, o mais comum, é convertido por tabela. Nas
  outras páginas, os bytes acima de 127 viram U+FFFD, e o relatório diz
  isso. Os escapes `\U+XXXX` são decodificados em qualquer versão.
- **Versão.** `$ACADVER` de AC1009 a AC1032. Outra é recusada
  (`UnsupportedVersion`). Sem `$ACADVER` (um DXF R12 mínimo, só com
  ENTITIES), vale R12.

### 5.5 DXF: as tabelas, os blocos e as entidades (REQ-020-15 a 20)

- **HEADER:** `$ACADVER`, `$INSUNITS` (0 sem unidade, então a do projeto,
  com `unitAssumed`; 1 polegada, 2 pé, 4 mm, 5 cm, 6 m, e as outras da
  tabela do DXF), `$DWGCODEPAGE`. A escala do arquivo para o desenho é
  `fileUnit / unit`, aplicada a toda coordenada e comprimento (não a
  ângulos nem a pesos).
- **LAYER:**
  - o nome (2) e a cor (62, com o sinal: negativo é desligada; 420, o
    *true color*, quando houver);
  - as flags (70): 1 é congelada, 4 é travada. Congelada ou desligada
    vira invisível.
  O `importEdit` acha a camada pelo nome. A "0" e as que já existem no
  desenho ficam como estão.
- **DIMSTYLE:** só o nome importa (REQ-020-19). As variáveis são lidas
  para o escritor saber o formato, mas não criam estilos.
- **BLOCKS:** cada bloco é guardado com o ponto base (10) e as entidades
  dele, sem converter. Os blocos de cota (`*D...`) e os do espaço do
  papel (`*Paper_Space...`) não são explodidos.
- **Entidades** do espaço do modelo (sem o 67 = 1). Em cada uma: a camada
  (8), a cor (62: 256 é ByLayer, 0 é ByBlock, 1 a 255 é ACI; 420 é
  *true color*) e a extrusão (210, padrão +Z). A geometria:
  - POINT: 10, no WCS.
  - LINE: 10 e 11, no WCS.
  - LWPOLYLINE: os 10 (XY no OCS), a elevação (38), os bulges (42) e o
    fechado (70 & 1). Vira `PolylineEntity`, com a `normal` sendo a
    extrusão e os vértices levados ao WCS.
  - POLYLINE com VERTEX e SEQEND: 2D (70 sem 8 nem 16 nem 64, com
    bulges, no OCS) ou 3D (70 & 8, no WCS, sem bulges). As de malha e
    *polyface* (16, 64) ficam de fora.
  - CIRCLE e ARC: o centro no OCS (10, com o Z como elevação), o raio
    (40) e os ângulos (50, 51, em graus, anti-horário em torno da
    extrusão). Vira `CircleEntity` e `ArcEntity`, com a `normal` sendo a
    extrusão. Os dados da 016 já são os do DXF.
  - ELLIPSE: o centro e o fim do eixo maior relativo (10, 11, no WCS), a
    razão (40) e os parâmetros (41, 42).
  - SPLINE: o grau (71), os nós (40), os pontos de controle (10), os
    pesos (41), as flags (70: 4 racional, 1 fechada, 2 periódica). Sem
    pontos de controle, mas com pontos de passagem (11): a spline por
    pontos da 016.
  - INSERT e MINSERT: explodidos (abaixo).
  - DIMENSION: vira cota (abaixo).
  - O resto vai para `skipped`, pelo nome do tipo (REQ-020-20).
- **Explodir** (REQ-020-18):
  - A transformação do INSERT é: o ponto de inserção (10, no OCS) ×
    rotação (50) × escala (41, 42, 43) × menos o ponto base do bloco,
    com a extrusão (210). Num MINSERT, ela é repetida pelas colunas e
    linhas (70, 71, 44, 45).
  - As entidades do bloco são lidas com a transformação composta. A
    camada "0" vira a do insert, e ByBlock vira a cor do insert. Os
    blocos aninhados empilham as transformações.
  - Um círculo ou um arco sob escala não uniforme no seu plano vira
    elipse, e uma polilinha com bulges, sob ela, vira splines por trecho
    em arco. Com escala negativa (espelho), os arcos trocam de sentido.
  - Limites (NFR-020-02):
    - A profundidade máxima é 32. Um bloco que se contém é recusado
      (`Corrupt`, com o nome).
    - O total de entidades explodidas é no máximo 10⁷, além do qual o
      arquivo é recusado (`TooLarge`).
    - Uma escala zero dá `Degenerate`.
- **Cotas** (REQ-020-19). O tipo vem de 70 & 7:
  - 0, linear girada: as origens 13 e 14, a linha no 10 e a rotação
    no 50.
  - 1, alinhada: 13 e 14, e a linha no 10.
  - 2, angular por duas retas: as retas 13–14 e 10–15, e o arco no 16.
    O vértice é a interseção das retas.
  - 5, angular por três pontos: o vértice no 15, os braços 13 e 14, e o
    arco no 10.
  - 3, diâmetro: os pontos 15 e 10. O centro é o meio.
  - 4, raio: o centro no 10 e o ponto da curva no 15.
  - 6, ordenada, fica de fora; o comprimento de arco também (é
    ARC_DIMENSION, outro tipo).

  O texto substituído (1) é mantido, menos quando vazio ou "<>". A
  posição do texto (11) vai para `textAt` quando o bit 128 de 70 diz
  que o usuário a moveu. A extrusão dá a `normal`, e a rotação do OCS
  dá o `xAxis`. As cotas entram sem âncoras, e o `importEdit` as monta
  (a `DimensionGraphics` da 018) no estilo com o nome do 3, se existir,
  senão no atual.

### 5.6 DXF: escrita (REQ-020-23 a 25, NFR-020-03, 04)

O DXF 2013 (AC1027) ASCII, com a estrutura mínima que o AutoCAD aceita:

- **HEADER:** `$ACADVER`, `$HANDSEED`, `$INSUNITS`, `$MEASUREMENT` (0
  para in, 1 para os métricos), `$DWGCODEPAGE` ANSI_1252 e o texto em
  UTF-8.
- **CLASSES:** vazia.
- **TABLES:** VPORT (\*Active), LTYPE (ByBlock, ByLayer, Continuous),
  LAYER, STYLE (Standard), VIEW, UCS, APPID (ACAD), DIMSTYLE e
  BLOCK_RECORD, cada uma com o seu dono e *handles*.
- **BLOCKS:**
  - \*Model_Space e \*Paper_Space;
  - um \*D*n* por cota, com a geometria dela: as retas, as setas como
    SOLID e o texto como as retas dos traços (o texto da 018 é feito de
    traços).
- **ENTITIES**, com o dono \*Model_Space:
  - POINT; LINE;
  - LWPOLYLINE quando a polilinha é plana, no OCS da normal dela, com a
    elevação e os bulges;
  - POLYLINE 3D, com VERTEX e SEQEND, quando não é plana;
  - CIRCLE e ARC, no OCS da normal;
  - ELLIPSE;
  - SPLINE, com os nós, os pontos de controle, os pesos e a normal
    quando plana;
  - DIMENSION, com o bloco, o estilo, os pontos e o texto medido.
  - As arestas das regiões (`edges` dos laços) e dos sólidos
    (`solidEdges`, sem as costuras), cada uma como a entidade da sua
    forma, na camada e na cor da região ou do sólido. Contam em
    `asEdges`.
- **OBJECTS:** o dicionário raiz, com ACAD_GROUP e o dicionário de
  layouts (o Model e o Layout1), o mínimo para o AutoCAD abrir sem
  "recuperar".

O resto da escrita:

- **Estilos de cota:** cada estilo usado vira uma entrada DIMSTYLE. O
  DIMTXT é `textHeight`, o DIMASZ é `arrowSize`, o DIMEXO é
  `extensionOffset`, o DIMEXE é `extensionBeyond` e o DIMGAP é
  `textGap`. Também vão o DIMDEC, o DIMADEC, o DIMLFAC (`scale`), o
  DIMPOST (prefixo e sufixo) e o DIMTAD (`textAbove`).
- **Cores:** a de cada entidade vai como 62 com o ACI exato, se houver
  um, e também como 420 (*true color*). ByLayer é 256.
- **Números:** pelo `std::to_chars` mais curto que volta ao mesmo
  `double` (NFR-020-03).
- **Arquivo:** `file.tmp`, depois `rename`.

### 5.7 Aplicar a importação (REQ-020-02, 07, 28)

O `CadJob` devolve o `CadImport` à thread da interface, e lá:

1. O `importEdit` monta o `DrawingEdit`:
   - as camadas novas (`layersAdded`), com ids de `nextLayerId`;
   - as entidades, com ids de `nextId` e a camada achada pelo nome;
   - as cotas, com o estilo e os gráficos.
2. Se ele vier vazio, o relatório aparece e nada mais acontece
   (REQ-020-07).
3. Senão, ele vira um `DrawingUndoCommand`, ou seja, um passo do
   desfazer. A seleção passa a ser os ids adicionados, o diálogo do
   relatório se abre e o console recebe o resumo.

Os sólidos chegam sem caches. O `prepareSolids` da T38 os faz em paralelo
no primeiro desenho.

### 5.8 Exportar (REQ-020-21, 25)

File ▸ Export CAD... abre o diálogo de arquivo, com os filtros STEP e
DXF. Se houver uma seleção, uma pergunta oferece exportar só ela
(Selection) ou tudo. Pela linha de comando, o EXPORT tem a opção
Selection.

O `app` passa ao `CadJob` uma cópia do desenho (`shared_ptr`; os sólidos
são compartilhados e imutáveis) e os ids. A thread de trabalho chama
`exportedEntities` e depois `writeStep` ou `writeDxf`. Se a lista vier
vazia, o resultado é `Nothing`, sem gravar.

## 6. Fluxo

```
UI thread                         worker thread (CadJob)
File ▸ Import CAD / IMPORT
  └ QFileDialog → path
  └ CadJob::import(path, unit) ──► head = 4 kB; cadFormatOf
                                   Step/Iges → geom::readStepIges
                                   Dxf      → io::readDxf
     QProgressDialog ◄── progress   (CadProgress.report)
     Cancel ──► stop_source.request_stop()  (checked between entities)
  ◄── imported(CadImport) / failed(message)
  └ importEdit → DrawingUndoCommand → selection → CadReportDialog + console
```

A exportação segue o mesmo caminho, com a cópia do desenho na ida e o
`CadReport` na volta. Um job de CAD por vez. Ele é recusado enquanto
rodar um job de projeto (014), uma importação de malha ou uma análise,
com a mensagem que esses já dão.

## 7. Tratamento de erros

| Situação | Comportamento | Requisito |
|----------|---------------|-----------|
| Arquivo inexistente ou sem permissão | `CannotOpen`; o desenho intacto | REQ-020-05 |
| Conteúdo de outro formato, DWG ou DXF binário | `WrongFormat` / `UnsupportedVersion`, com o nome do formato achado | REQ-020-01, 05 |
| DXF com código ou número inválido, par incompleto | `Corrupt` / `Truncated`, com a linha | REQ-020-05, NFR-020-02 |
| DXF de versão fora de AC1009 a AC1032 | `UnsupportedVersion`, com a versão | REQ-020-05, 15 |
| Bloco que contém a si mesmo; aninhamento > 32 | `Corrupt`, com o nome do bloco | NFR-020-02 |
| Explosão acima de 10⁷ entidades | `TooLarge` | NFR-020-02 |
| STEP ou IGES que o OCCT não lê | `Corrupt`, com a mensagem do OCCT | REQ-020-05 |
| `Standard_Failure` do OCCT numa peça | a peça vai para `skipped` (`Invalid`), o resto entra | REQ-020-11 |
| Sólido inválido depois do reparo | `skipped` (`Invalid`, com o nome) | REQ-020-11 |
| Faces que não fecham | `skipped` (`OpenShell`, com a contagem de faces) | REQ-020-13 |
| Nada importável | o relatório, sem passo do desfazer | REQ-020-07 |
| Cancelamento | `Cancelled`; o desenho intacto; na escrita, o `.tmp` apagado | REQ-020-06, 25 |
| Nada a exportar | `Nothing`, sem gravar | REQ-020-21 |
| Falha ao gravar ou renomear | `CannotWrite`, com o motivo do sistema; o arquivo anterior intacto | REQ-020-25 |
| Falta de memória na thread | o job falha com a mensagem do `ProjectJob` | REQ-020-05 |

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `cadFormatOf` com cabeçalhos de STEP, IGES, DXF (com brancos e BOM), DWG, DXF binário e lixo | unitário (`geom`) | REQ-020-01, 05 | exato |
| Leitura de STEP e IGES gerados pelo `make_cad_fixtures`: uma peça; uma montagem com uma peça repetida em 3 posições; faces soltas de um bloco (costura); uma superfície aberta; fios soltos (reta, círculo, B-spline, Bézier); cores e camadas; em mm e em polegadas | unitário (`geom`) | REQ-020-03, 08 a 14 | contagens exatas; volumes e posições a 1e-6 |
| Um STEP real de referência (NIST CAx-IF, domínio público) | unitário (`geom`) | REQ-020-08 a 11 | as contagens do arquivo; todos os sólidos válidos |
| STEP de ida e volta: os sólidos, as regiões como faces, as curvas e os pontos, com as cores e as camadas | unitário (`geom`) | REQ-020-22, NFR-020-03 | volumes e áreas a 1e-6 |
| Leitura do DXF: um arquivo por versão (R12 a 2018) com cada entidade, no XY e numa extrusão inclinada; camadas e cores (ACI, *true color*, ByLayer, ByBlock); blocos aninhados com escala não uniforme, espelho e MINSERT; as seis cotas; espaço do papel; entidades deixadas de fora | unitário (`io`) | REQ-020-15 a 20 | coordenadas a 1e-12 relativo; contagens exatas |
| DXF em code page 1252 e em UTF-8, com acentos nos nomes de camada | unitário (`io`) | REQ-020-17 | exato |
| DXF ruins: truncado, código inválido, número inválido, bloco recursivo, versão errada, escala zero | unitário (`io`) | REQ-020-05, NFR-020-02 | o motivo e a linha |
| DXF de ida e volta (`dxfText` → `parseDxf`) com todas as entidades e as camadas; as regiões e os sólidos voltando como arestas | unitário (`io`) | REQ-020-23, 24, NFR-020-03 | 1e-9 relativo |
| Unidades: o mesmo desenho em m, mm e in, lido num projeto em mm; sem `$INSUNITS` | unitário (`io`, `geom`) | REQ-020-03 | 1e-12 relativo |
| `importEdit`: camadas casadas pelo nome sem caixa, novas criadas, estilos de cota pelo nome; vazio sem passo | unitário (`geom`) | REQ-020-02, 07, 14, 17, 19 | exato |
| A gravação que falha (pasta sem escrita) deixa o arquivo anterior; o cancelamento apaga o `.tmp` | unitário (`io`, `geom`) | REQ-020-25 | exato |
| `fuzz_dxf`: libFuzzer + ASan sobre `parseDxf`, 5 min no CI, com o corpus dos arquivos de teste | fuzzing (CI Linux) | NFR-020-02 | sem quedas |
| Auditoria do `ezdxf` nos DXF que os testes gravam | CI | NFR-020-04 | zero erros |
| `CadJob` numa thread que não é a da interface; o cancelamento; o menu e os comandos; o passo do desfazer; a seleção; o relatório; salvar e reabrir o importado | unitário (`app_widgets`) | REQ-020-01, 02, 04, 06, 21, 27, 28 | exato |
| `bench_cad_io`: STEP de 1 mil cilindros com furo, DXF de 100 mil entidades, ida e volta | benchmark (Release) | NFR-020-01 | 5 s, 2 s, 5 s, 1 s |
| Roteiro manual (AC-7): uma montagem real, uma planta do AutoCAD; abrir os exportados no FreeCAD e no DWG TrueView | manual | NFR-020-04 | sem erros |

Os STEP e IGES de teste vêm de um programa de teste
(`tests/tools/make_cad_fixtures.cpp`) que usa o OCCT diretamente. Eles
são gerados no build dos testes, não vêm do nosso escritor, então a
leitura não é testada contra ela mesma. Os DXF de teste são texto
escrito à mão, mais alguns gerados uma vez com o `ezdxf`, por um script
guardado ao lado (`tests/data/dxf/make.py`), para as versões que ele
escreve.

## 9. Alternativas consideradas

| Alternativa | Por que foi descartada |
|-------------|------------------------|
| libdxfrw, dxflib | GPL: proibidas (constituição §8.3). |
| Open Design Alliance (Teigha) | Proprietária e paga; fere a simplicidade e a licença MIT do produto. |
| `STEPControl_Reader` sem XCAF | Perde as cores, as camadas e os nomes (REQ-020-14) e a estrutura da montagem. |
| O `DE_Wrapper` do OCCT (provedores genéricos) | Esconde o percurso e o reparo, de que o relatório precisa (REQ-020-04, 10, 11). |
| DXF R12 na exportação (o mais simples) | Não tem ELLIPSE, SPLINE, LWPOLYLINE nem *true color*. |
| DXF 2018 na exportação | Sem ganho para estas entidades; o 2013 abre em mais programas (decidido nos requisitos). |
| Criar os estilos de cota do DXF | Fora do aprovado (REQ-020-19): as cotas vão para o estilo com o nome, se existir, senão para o atual. |
| Importar para um projeto novo | Fora do escopo aprovado; um projeto vazio serve para isso. |
| Uma entidade "superfície" para as faces abertas | Fora do escopo; a 027 decide se precisa. |

## 10. Riscos e mitigação

- **O AutoCAD rejeitar ou "recuperar" o DXF 2013.** Ele é exigente com os
  *handles*, os donos e o OBJECTS. → A estrutura mínima que o `ezdxf`
  documenta e audita, a auditoria dele no CI e o roteiro manual no DWG
  TrueView (NFR-020-04).
- **Estado global do OCCT na troca de dados** (`Interface_Static`, que o
  leitor IGES ainda usa). → Parâmetros por chamada no STEP
  (`DESTEP_Parameters`), um documento XCAF por job e um job de CAD por
  vez. Um mutex em `geom` serializa as leituras e escritas STEP e IGES.
- **API do OCCT 8.** O vcpkg traz o 8.0.1, que já usa o `TKDESTEP` e o
  `TKDEIGES`, e não os antigos `TKSTEP` e `TKIGES`. → Os nomes da tabela
  do §3 foram conferidos na instalação. Um teste de fumaça da leitura e
  da escrita entra na primeira tarefa.
- **Toolkits a mais na distribuição.** O XCAF puxa o TKV3d e o TKService.
  → São todos dinâmicos e já estão instalados (sem o FreeType, porque as
  *default features* estão desligadas). A ADR 0019 registra isso, e a
  039 (packaging) os leva.
- **Geometria IGES de baixa qualidade** (superfícies aparadas que não
  fecham). → Costura em duas tolerâncias; o que não fechar vai para o
  relatório, nunca entra como sólido inválido.
- **Arquivos enormes** (memória, tempo). → Progresso, cancelamento e
  paralelismo no reparo; o limite de 10⁷ entidades explodidas.
- **Code pages do DXF antigo.** → O ANSI_1252 por tabela. As outras viram
  U+FFFD, com aviso; é raro em arquivos técnicos.
- **Arquivos de referência.** → Os STEP e IGES gerados pelo OCCT
  diretamente, mais um arquivo público do NIST (domínio público, a
  origem anotada em `tests/data/cad/README.md`). Os DXF são escritos à
  mão ou pelo `ezdxf` (MIT; os arquivos gerados não carregam a licença
  dele).

## 11. Novas dependências

Nenhuma biblioteca nova no produto. Do OpenCASCADE já instalado (8.0.1),
`geom` passa a ligar os toolkits de troca de dados e do XCAF (§3; ADR
0019), todos por link dinâmico.

Só no CI, como ferramentas de teste, fora do produto:

- `ezdxf` (MIT, Python), para auditar os DXF gravados pelos testes;
- o libFuzzer do clang (Apache-2.0 com exceção LLVM), para o `fuzz_dxf`.
