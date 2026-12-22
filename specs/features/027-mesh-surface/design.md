# Design — 027 mesh-surface

Status: aprovado · Data: 2026-12-21
Requisitos: [requirements.md](requirements.md) · ADR: [0026](../../decisions/0026-superficies-no-solidshape-e-faces-sem-opencascade-no-mesher.md)

> Aprovação: o mantenedor pediu em 2026-12-21 o design, as tarefas e a
> implementação sem parar ("Start the design and the implementation of all
> tasks. Go ahead and do it without stopping. Only stop if you need my
> input."); este design e o `tasks.md` valem como aprovados por essa ordem.

## 1. Resumo da abordagem

- **`geom`**: a `SurfaceEntity` usa a mesma `SolidShape` dos sólidos, que
  passa a guardar também cascas abertas (um `TopoDS_Shape` raiz: sólido ou
  casca). Malha de exibição, arestas, isolinhas, registro, caixa, escolha e
  transformações valem para os dois. Ganha a criação (EXTRUDE e REVOLVE com
  Mode, EDGESURF, PLANESURF, EXTRACTFACES, importação), o MESHSURFACE e a
  **topologia sem OpenCASCADE** (`ShellTopology`: faces com uma
  `FaceSurface` abstrata — ponto, derivadas, projeção — e laços de arestas
  com a curva 3D e a curva no espaço paramétrico) que o `mesher` usa.
- **`mesher`**: `meshSurfaces` divide as arestas de todas as superfícies e
  peles uma vez (registro global, arestas comuns e partes comuns), malha cada
  face no espaço paramétrico com a CDT da 022 e uma **métrica** (a primeira
  forma fundamental) no refinamento, junta costuras e polos, faz `Quad4` e a
  estruturada, e liga os nós às barras e aos sólidos varridos.
  `meshDrawing` chama-o depois das varreduras.
- **`setup`** deixa os elementos de superfície inativos com um aviso;
  **`io`** passa à versão 11; **`render`** e **`app`** desenham, escolhem,
  mostram as opções, os comandos, os menus e os textos.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20, OpenCASCADE (já usado). |
| GPU somente via QRhi (§3) | Sim | O pipeline das faces dos sólidos já é de dois lados (`abs(n.z)`, sem culling). |
| Camadas / sem Qt (§4) | Sim | OpenCASCADE só em `geom/detail`; `mesher` só vê `FaceSurface`, `Curve` e `ShellTopology`. |
| Correção numérica (§5) | Sim | Área → O(h²), nós sobre a face, ângulos em 3D, conformidade. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova; reaproveita CDT, `SizeField`, `Merge`, `SolidShape`. |

## 3. Módulos e arquivos

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp`, `drawing.cpp` | alterado | `SurfaceEntity`, `SurfaceMeshOptions`, `SolidMeshKind`, `isSurface`, `bodyOf` (01, 12, 13) |
| geom | `detail/solid_shape.hpp`, `detail/occt_solid.cpp` | alterado | `SolidShape` de casca aberta; `surfaceOf`; topologia em cache (01, 02) |
| geom | `include/fem/geom/surface.hpp`, `detail/occt_surface.cpp` | novo | Criação, resumo, transformação, caixa, faces e arestas das superfícies (01 a 06, 10, 11) |
| geom | `include/fem/geom/face_geometry.hpp`, `detail/occt_face_geometry.cpp` | novo | `FaceSurface`, `FaceCurve2d`, `ShellTopology`, `shellTopology` (14, 17, 31) |
| geom | `include/fem/geom/surface_contacts.hpp`, `detail/occt_surface_contacts.cpp` | novo | Cruzamentos e contatos parciais entre superfícies e sólidos (24, 25) |
| geom | `solid_record.*` | alterado | Registro de casca aberta (29) |
| geom | `detail/occt_exchange.cpp`, `cad_exchange.hpp` | alterado | Importar cascas abertas; exportar superfícies (07) |
| geom | `transform.cpp`, `grips.cpp`, `offset.cpp`, `point_resolver.cpp`, `commands.cpp`, `modify_commands.cpp`, `region_commands.cpp` | alterado | Transformações, grip, snaps, entidades ignoradas (09, 10) |
| geom | `solid_commands.cpp`, `surface_commands.cpp`, `mesh_surface_command.cpp`, `mesh_solid_command.cpp`, `mesh_options.*`, `command_input.*`, `commands.hpp` | alterado/novo | Mode, EDGESURF, PLANESURF, EXTRACTFACES, MESHSURFACE, tipo Surface (03 a 06, 12, 13) |
| mesher | `detail/cdt.*` | alterado | `RefineOptions::metric` (14, 15) |
| mesher | `detail/surface_edges.*` | novo | Registro global de arestas, partes comuns, divisão (16, 22) |
| mesher | `detail/surface_face.*` | novo | Malha de uma face: uv, costura, polo, CDT métrica, flips, Quad, estruturada, suavização (14 a 20) |
| mesher | `detail/surface_links.*` | novo | Barras sobre arestas e faces, faces e arestas de sólidos varridos (23, 24) |
| mesher | `include/fem/mesher/surface_mesher.hpp`, `surface_mesher.cpp` | novo | `meshSurfaces`, resumo, relatório (12 a 21, 26) |
| mesher | `drawing_mesher.*`, `line_mesher.hpp`, `mesh_progress.hpp` | alterado | Etapa `Surfaces`, mapa (`surfaceFaces`), grupos, avisos (21, 26, 30) |
| setup | `build.*` | alterado | Elementos de superfície inativos, `IssueKind::IgnoredSurfaces` (28) |
| io | `project*.cpp`, `project.hpp`, `binary_format.hpp`, `project_migration.cpp`, `dxf_writer.cpp` | alterado | Versão 11; DXF ignora superfícies (07, 29, 30) |
| render | `drawing_detail.*`, `drawing_gpu.cpp`, `drawing_picker.cpp`, `solid_face_pick.cpp` | alterado | Desenho e escolha por `bodyOf` (08, 09) |
| app | `main_window.cpp`, `fields.cpp`, `drafting_controller.cpp`, `line_mesh_text.*`, `check_issues.cpp`, `cad_text.cpp`, `i18n` | alterado | Menus, painel, textos, relatório (11, 12, 26, 28, 32) |

## 4. Interfaces

Os headers são a referência; o essencial:

```cpp
// geom/drawing.hpp
enum class SolidMeshKind : std::uint8_t { Sweep, Surface };
struct SolidMeshOptions { /* 026 */ SolidMeshKind kind = SolidMeshKind::Sweep; };
struct SurfaceMeshOptions {
    std::optional<double> size; RegionElement element = RegionElement::Tri;
    RegionMethod method = RegionMethod::Free;
};
struct SurfaceEntity { std::shared_ptr<const SolidShape> shape; SurfaceMeshOptions mesh{}; };
using EntityShape = std::variant<..., SolidEntity, SurfaceEntity>;   // no fim
const SolidShape* bodyOf(const EntityShape&);                         // sólido ou superfície

// geom/surface.hpp
struct SurfaceProfile { std::vector<EdgeShape> pieces; bool closed; };
tl::expected<SurfaceProfile, ProfileRefusal> surfaceProfileOf(const EntityShape&, double tol);
SolidResult<SurfaceEntity> extrudeSurface(const SurfaceProfile&, const Vec3& vector, double tol);
SolidResult<SurfaceEntity> revolveSurface(const SurfaceProfile&, const Vec3& axisPoint,
                                          const Vec3& axisDirection, double angle, double tol);
tl::expected<SurfaceEntity, EdgeSurfaceRefusal> edgeSurface(std::span<const EntityShape>, double tol);
SolidResult<SurfaceEntity> planeSurface(const RegionEntity&, double tol);
std::vector<SurfaceEntity> extractFaces(const SolidEntity&, std::span<const int> faces);
SurfaceSummary surfaceSummary(const SurfaceEntity&);                  // área, faces, centroide
SurfaceEntity transformed(const SurfaceEntity&, const Eigen::Affine3d&);
// solidMesh, solidEdges, solidIsolines, nearestEdge, nearestFace, solidBox: sobrecargas p/ SurfaceEntity

// geom/face_geometry.hpp (sem OpenCASCADE; const e seguro entre threads)
struct SurfacePoint { Vec3 point, du, dv, duu, duv, dvv; };
class FaceSurface {
public:
    virtual SurfacePoint at(const Vec2& uv) const = 0;              // com derivadas
    virtual std::optional<Vec2> project(const Vec3&, const Vec2* hint) const = 0;
    std::array<double, 4> domain; std::array<std::optional<double>, 2> period;
};
class FaceCurve2d { public: virtual Vec2 uv(double t) const = 0; }; // mesmo t da curva 3D
struct FaceEdgeUse { int edge; bool reversed; std::shared_ptr<const FaceCurve2d> pcurve; };
struct TopoFace { std::shared_ptr<const FaceSurface> surface; bool reversed;
                  std::vector<std::vector<FaceEdgeUse>> loops; };            // [0] externo
struct TopoEdge { std::shared_ptr<const Curve> curve; double first, last;
                  bool degenerate; Vec3 point; std::vector<int> faces; };
struct ShellTopology { std::vector<TopoEdge> edges; std::vector<TopoFace> faces; double tolerance; };
const ShellTopology& shellTopology(const SolidEntity&);   // faces na ordem do solidMesh
const ShellTopology& shellTopology(const SurfaceEntity&);

// geom/surface_contacts.hpp
struct SurfaceContact { EntityId first, second; enum Kind { Crossing, Overlap, PartialSolid } kind; Vec3 point; };
std::vector<SurfaceContact> surfaceContacts(const Drawing&, std::span<const EntityId> surfaces,
                                            std::span<const EntityId> sweptSolids, double tol);

// mesher/surface_mesher.hpp
struct SurfaceItem { geom::EntityId id; const geom::ShellTopology* shell; double size;
                     geom::RegionElement element; geom::RegionMethod method; };
struct SurfaceFixed {                       // o que já tem nós (barras, sólidos varridos)
    std::vector<Vec3> nodes;                // índices globais 0..n-1
    std::vector<std::vector<std::int32_t>> bars;               // cadeias de nós de barra
    std::vector<SweptFace> sweptFaces;      // face de sólido: topologia + faces de elemento
};
tl::expected<SurfaceMesh, SurfaceError> meshSurfaces(std::span<const SurfaceItem>,
        const SurfaceFixed&, const SurfaceOptions&, const MeshProgress& = {});
struct SurfaceMesh { std::vector<Vec3> nodes;            // novos, depois dos fixos
    std::vector<core::ElementType> types; std::vector<std::int32_t> connectivity, offsets;
    std::vector<std::size_t> firstElement;               // por item
    std::vector<SurfaceFaceElements> faces;              // {item, face, elementos}
    std::vector<SurfaceSummary> summaries; std::vector<SurfaceLeftOut> leftOut;
    std::vector<SurfaceWarning> warnings; };

// mesher/detail/cdt.hpp
struct RefineOptions { /* 022 */ std::function<Eigen::Matrix2d(const Vec2&)> metric; };
```

## 5. Detalhes

### 5.1 A entidade (REQ-027-01, 02, 08 a 11)

`SolidShape` passa a guardar `TopoDS_Shape m_root` (um `TopoDS_Solid` ou um
`TopoDS_Shell`/`TopoDS_Compound` de uma casca aberta) e `bool m_open`;
`solid()` continua para os sólidos. `detail::surfaceOf(TopoDS_Shape)`:
junta as faces numa casca (`BRepBuilderAPI_Sewing` se vierem soltas), exige
uma só casca conexa, aberta (`BRep_Tool::IsClosed` falso ou arestas livres),
`BRepCheck_Analyzer` válido e área > 0; senão `SolidProblem::Invalid`. Os
caches da `SolidShape` (malha de exibição, arestas, isolinhas, registro,
caixa, topologia) valem iguais; o resumo da superfície é área, faces e
centroide da área (`BRepGProp::SurfaceProperties`). As faces seguem a ordem
do `TopExp_Explorer`, como nos sólidos (ADR 0025), e são os índices de
`solidMesh::faceStart`, `ShellTopology::faces` e `surfaceFaces`.

`bodyOf` dá a `SolidShape` de um sólido ou de uma superfície, e o `render`
usa só ele: o pipeline das faces já não faz culling e ilumina por
`abs(n.z)` (dois lados). As transformações usam `BRepBuilderAPI_Transform`
como nos sólidos; o tamanho de malha escala. Grip do centroide, snaps nas
arestas e entidades ignoradas como nos sólidos (`isLeftOutByCuts`,
`skipSurfaces`, `MessageId::SurfacesSkipped`).

### 5.2 Criação (REQ-027-03 a 07)

- **EXTRUDE/REVOLVE**: nova `OptionId::Mode` (Solid/Surface) nos pedidos de
  altura e de eixo. Por entidade: com Solid, `profileOf` como antes; se ele
  recusar por `Open` (ou com Surface), `surfaceProfileOf` dá a cadeia de
  peças (uma polilinha dá uma peça por trecho; uma região, uma cadeia por
  laço, cada uma uma superfície). `extrudeSurface` é
  `BRepPrimAPI_MakePrism` do fio; `revolveSurface`, `BRepPrimAPI_MakeRevol`,
  com as recusas dos sólidos (direção no plano só se a cadeia for plana; o
  eixo pode não estar no plano de uma curva aberta, mas não pode cruzá-la).
- **EDGESURF**: quatro curvas; ordena-as num laço pelas pontas (tolerância
  do desenho; `EdgeSurfaceRefusal{Count, Gap, Degenerate, Failed}` com o
  ponto da falha); converte cada uma em B-spline (`GeomConvert`) e faz a
  Coons por `GeomFill_BSplineCurves(..., GeomFill_CoonsStyle)`; a face é
  feita com as quatro arestas originais (`BRepBuilderAPI_MakeFace` +
  `ShapeFix_Face`), de modo que as bordas são as curvas (NFR-027-04).
- **PLANESURF**: dois cantos no UCS (retângulo) ou Object: `regionFace` de
  cada região ou de `profileOf` de cada curva plana fechada; origens pela
  regra de manter.
- **EXTRACTFACES**: o modo de escolha de faces da 026 (`setFacePickMode`)
  sobre sólidos; as faces escolhidas de cada sólido são copiadas
  (`BRepBuilderAPI_Copy`) e agrupadas pelas arestas comuns; uma superfície
  por grupo conexo.
- **Importação**: em `addSewn`, as cascas abertas que o `BRepBuilderAPI_Sewing`
  deixa e as faces livres viram superfícies (`surfaceOf`, uma por casca
  conexa); `CadReport::entities` conta-as no índice novo; `OpenShell` fica
  só para o que falhar. **Exportação STEP** escreve a raiz da casca; o DXF
  conta-as como deixadas de fora.

### 5.3 Topologia para o mesher (REQ-027-14, 17, 31)

`shellTopology` (em cache na `SolidShape`) percorre as arestas pelo mapa
indexado e as faces pelo explorador. `TopoEdge::curve` é uma `Curve` sobre o
`BRepAdaptor_Curve` (mesmo parâmetro do OpenCASCADE; `degenerate` para as
arestas de polo, com o `point`). Cada `TopoFace` tem a `FaceSurface`
(`Geom_Surface::D2` — seguro entre threads, sem cache mutável), o `domain`
(`BRepTools::UVBounds`), os `period` e os laços na ordem do fio externo
primeiro (`BRepTools::OuterWire`), cada uso com a `FaceCurve2d` da aresta
naquela face (`BRep_Tool::CurveOnSurface`), de modo que uma costura aparece
duas vezes no mesmo laço com curvas 2D diferentes. `project` usa
`GeomAPI_ProjectPointOnSurf` com a dica, e confere a distância.

### 5.4 Arestas (REQ-027-16, 22, 24)

`detail::EdgeRegistry` reúne as arestas de todas as superfícies e peles e as
arestas fixas (cadeias de barras e arestas de faces de sólidos varridos):

1. **Partes comuns**: pares candidatos pelo `BoxTree` das caixas; uma aresta
   cuja ponta está sobre o interior de outra (distância < tolerância) corta
   essa outra no parâmetro mais próximo; depois os trechos se casam inteiros
   (pontas e meio dentro da tolerância, nos dois sentidos). Union-find dá um
   trecho canônico por classe.
2. **Divisão**: um trecho com nós fixos sobre ele (barra, sólido) usa esses
   nós; senão é dividido uma vez por ∫ds/h(s), com h o menor tamanho das
   faces que o tocam, limitado pela curvatura da curva e das faces vizinhas
   (R·π/8) e pela proximidade (5.6). Uma aresta degenerada é um nó só.
   Com `Quad`, o número de divisões é par.

### 5.5 Malha de uma face (REQ-027-14 a 20)

1. **Borda em uv**: cada uso de aresta dá os nós do trecho canônico,
   levados a uv pela `FaceCurve2d` no parâmetro da aresta. Numa costura os
   dois usos dão as duas cópias em uv do mesmo nó global; num polo os nós uv
   da aresta degenerada (as pontas do segmento uv) são todos o nó do polo.
2. **Escala**: u e v são escalados por √E e √G médios na face (num cilindro
   ou num cone, a escala deixa o uv quase isométrico), e a CDT da 022
   (`orient2d`/`incircle` exatos) trabalha no uv escalado.
3. **Refinamento com métrica**: `RefineOptions::metric(p)` dá a primeira
   forma fundamental no ponto (no uv escalado). O raio circunscrito, as
   arestas mais curtas, o invasor do diâmetro e o tamanho são medidos na
   métrica do centroide do triângulo (ou do meio do segmento); o ponto novo é
   o circuncentro na métrica. O tamanho h vem do `SizeField` em 3D no ponto
   da face. Sem métrica, a CDT é a mesma da 022 (os testes dela continuam).
4. **Flips em 3D**: depois do refinamento, Lawson com o critério do ângulo
   em 3D (troca a diagonal se a soma dos ângulos opostos medida nos pontos 3D
   passa de π), só se os dois triângulos novos ficam positivos em uv.
5. **Polo**: os triângulos com duas pontas no polo somem; os demais em volta
   formam o leque do polo (REQ-027-17).
6. **Quad**: como na 022, com a qualidade do quadrilátero e o meio das
   arestas medidos em 3D (o meio é `at(uv médio)` corrigido pelo `project`);
   a suavização move em uv, com a qualidade em 3D, e só aceita o que não
   piora.
7. **Estruturada**: com três ou quatro lados (cantos ≥ 30° em 3D),
   `regionGrid` sobre a borda em uv escalado e os nós levados a 3D; se der
   inversão ou houver furos, cai para a livre com o motivo.
8. **Conferência**: cada elemento tem a normal ((b−a)×(c−a) em 3D) do lado
   da normal da face (`du×dv`, trocada se a face é invertida); senão a face
   (e o item) sai com `Inverted`. O menor ângulo vai para o resumo.

### 5.6 Tamanho (REQ-027-12, 16)

Por face, `SizeField` (022) com o tamanho do item e amostras: numa grade
uv de 16×16 mais os nós das arestas, h = min(h_item, R_min·π/8) com
R_min = 1/max(|κ₁|,|κ₂|) das curvaturas principais (das derivadas
segundas); proximidade pela metade da distância entre amostras de arestas
que não se tocam; crescimento 0,3 (razão 1,3). Item sem tamanho: o do MESH;
sem nenhum, 1/20 da diagonal da caixa.

### 5.7 Ligações (REQ-027-23 a 25)

- **Barras**: `meshDrawing` malha as barras antes (como hoje). Os nós de
  barra que estão sobre uma aresta de superfície entram como nós fixos do
  trecho; uma barra cujos nós todos se projetam na face (distância <
  tolerância, dentro do domínio recortado) entra como cadeia de restrições
  congeladas em uv; a barra que só cruza vira aviso.
- **Sólidos varridos**: depois do `meshSweeps`, cada face de sólido varrido
  vira `SweptFace` (a `TopoFace` do sólido + as faces de elemento com os nós
  globais). Uma face de superfície igual a uma face de sólido (as amostras
  da borda de cada uma sobre a borda da outra e as do interior sobre a outra
  face, nos dois sentidos, como o `sameFace` da 026) usa as faces de
  elemento dela (`Tri3`/`Quad4` sobre os mesmos nós). Os nós dos elementos
  de sólido sobre as arestas das faces varridas são fixos para os trechos
  das superfícies que coincidem com elas.
- **Avisos**: `surfaceContacts` (OpenCASCADE `BRepAlgoAPI_Section` nos pares
  com caixas que se tocam) dá cruzamentos fora das arestas, sobreposições e
  contatos parciais com sólidos; viram `SurfaceWarning` no relatório, sem
  recusar a malha.

### 5.8 Desenho inteiro (REQ-027-13, 21, 26, 30)

`meshDrawing`: planas e barras → varreduras → superfícies (itens das
`SurfaceEntity` e dos sólidos com `kind == Surface`, que saem das
varreduras) → junção: os nós fixos já são globais; os novos vão depois.
Etapa nova `MeshStage::Surfaces` (0,9..0,97). Faces em paralelo (TBB, por
face, juntadas em ordem: determinístico). O mapa ganha
`surfaceFaces{entity, face, elements}`; grupo `entity <id>` de dimensão 2
por item. Relatório: `SurfaceReport{meshed, leftOut, fellBack, warnings}`.
Um sólido de tipo Surface entra em `solidsLeftOut` com o motivo
`SurfaceOnly` (REQ-026-24 e REQ-027-28).

### 5.9 Análise e atribuições (REQ-027-28)

`setup::build`: elementos cujo item é uma superfície ou um sólido de tipo
Surface vão para `model.inactive` antes da regra da 025, com
`IssueKind::IgnoredSurfaces` (Warning, uma vez). O `app` recusa superfícies
nas escolhas de atribuição (`surfacesIgnored`, como `solidsIgnored`).

### 5.10 Viewport e app (REQ-027-08, 09, 11, 12, 32)

`FaceBatch::add`, `edgesBox`, `drawnSegments`, `prepareSolids`, o picker e o
`pickSolidFace` passam a `bodyOf`. Menus: Draw ▸ Surfaces (Planar Surface,
Edge Surface, Extract Faces); Tools ▸ Surface Mesh Options (MESHSURFACE),
junto do Solid Mesh Options da 026 (não há menu Mesh; o REQ-027-32 é
atendido no Tools). Painel: tipo "Surface", área, faces, centroide e as
opções; o painel do sólido ganha "Mesh type" (Sweep/Surface). Textos em
`tr()` e no `.ts`.

### 5.11 Projeto (REQ-027-29, 30)

Versão 11 (`kProjectFormatVersion`, `kBinaryFormatVersion`); a entidade
`"surface"` com o registro (a tabela `shells` aceita `closed = 0` e uma raiz
de casca) e `"mesh"` só com as chaves fora do padrão; `kind` no `mesh` do
sólido. `fromVersion10` vazio. O `.vtu` leva os grupos `entity <id>` das
superfícies sem mudança.

## 6. Decisões e trade-offs

- **Uma `SolidShape` para os dois** (ADR 0026): reaproveita a exibição, o
  registro e a escolha; o custo é `solid()` só valer para sólidos.
- **CDT em uv escalado com métrica no refinamento**, não uma CDT na métrica:
  mantém os predicados exatos (validade em uv garante que não dobra em 3D
  numa parametrização regular) e os testes da 022; a anisotropia que sobra é
  tratada pelos flips em 3D e pela métrica do refinamento.
- **Sólidos e barras primeiro, superfícies depois**: os nós deles vencem nas
  arestas e faces comuns; não há propagação de volta para a varredura.
- **Avisos pelo OpenCASCADE** (`surfaceContacts`) antes da malha, não por
  interseção de elementos: barato e exato.

## 7. Riscos

- Parametrizações muito esticadas (B-splines ruins) → métrica no
  refinamento, flips em 3D, limite de pontos; a face sai com o motivo.
- Polos e costuras em faces recortadas → testes de esfera, cone, toro e
  furo encostado na costura.
- Avaliação do OpenCASCADE em paralelo → `Geom_Surface::D2` e
  `Geom2d_Curve::D0` sem estado; um teste de várias threads iguais a uma.
- Desempenho (NFR-027-01) → avaliação só onde precisa, métrica no centroide,
  `bench_surface`.

## 8. Estratégia de testes

| Teste | Tipo | Requisito | Referência/tolerância |
|-------|------|-----------|-----------------------|
| `test_surface.cpp` (geom) | unitário | 01 a 07, 10, 11 | áreas exatas; bordas do EDGESURF < tolerância |
| `test_face_geometry.cpp` (geom) | unitário | 14, 17 | pontos, derivadas, costuras, polos contra as fórmulas |
| `test_surface_commands.cpp` (geom) | unitário | 03 a 06, 12 | comandos, opções, desfazer |
| `test_cdt.cpp` (mesher, novos casos) | unitário | 14, 15 | métrica constante = mapa afim |
| `test_surface_face.cpp`, `test_surface_edges.cpp`, `test_surface_mesher.cpp` | unitário | 14 a 25 | ângulos ≥ 20°, Quad 10–170°, área O(h²), conformidade |
| `test_drawing_mesher_surface.cpp` | integração | 13, 21 a 26, 30 | tanque, barras, bloco varrido |
| `test_build` (setup), `test_project_v11.cpp` (io), `test_drawing_picker`/`detail` (render), `test_surface_ui.cpp`, `test_solid_i18n.cpp` (app) | unitário | 08, 09, 11, 28, 29, 32 | — |
| `bench_surface` | desempenho | NFR-027-01 | Release, o melhor de três |
| Roteiro manual | manual | NFR-027-05, AC-9 | 30 FPS |
