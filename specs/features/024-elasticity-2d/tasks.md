# Tarefas — 024 elasticity-2d

Status: em andamento
Design: [design.md](design.md) · Requisitos: [requirements.md](requirements.md) · ADR: [0023](../../decisions/0023-cargas-de-borda-nos-dados-do-elemento.md)

Regras:
- Uma tarefa = uma mudança pequena, compilável e testável.
- Testes vêm antes ou junto da implementação que verificam.
- `[P]` marca tarefas que podem ser feitas em paralelo com a anterior.
- `[M]` marca roteiros manuais na interface.
- Marque `[x]` somente com build e testes passando.
- Os IDs abaixo omitem o prefixo: `01` significa `REQ-024-01`; `N01`
  significa `NFR-024-01`.

Aprovado pelo mantenedor em 2026-12-18, junto com o design ("Everything
approved… get it done today"), em paralelo onde der.

## Fase 1 — Interfaces

- [x] **T01** Os headers públicos do design §4: `core/plane.hpp`,
  `core/plane_element.hpp`, `core/plane_fields.hpp`, as adições a
  `model.hpp` e `static_analysis.hpp`; `setup/document.hpp` (alvo de borda,
  itens e ações); `Derivation::Kind::Reversed`; `render/plane_scene.hpp`,
  `region_edge_pick.hpp`; o registro no CMake; os `switch`/`visit` que
  precisam dos casos novos compilando. Cobre: 01, 06, 10 a 14.
  Nota: em vez de trocar `MeshContext::map` para `DrawingMeshMap` (design
  §3), as `borders` passaram para o `LineMeshMap`: o tipo do mapa não muda
  na 010, na 011 e no io. As grandezas 2D entram no `ResultQuantity` (Sxx a
  Ezz, NaN nas barras) em vez de um `PlaneQuantity` à parte, para o dock
  listar todas juntas.

## Fase 2 — `core`

- [x] **T02** O tensor plano: D, principais, von Mises, Tresca.
  Testes: valores à mão. Arquivos: `src/core/plane.cpp`,
  `tests/unit/core/test_plane_tensor.cpp`. Cobre: 01, 05.
- [x] **T03** O `PlaneElement`: `Tri3`, `Quad4` padrão e QM6 com a correção
  pelo volume, três estados, ΔT, deformação inicial, peso, lados com tração
  e mola; `planeResult` (tensões nos cantos e no centroide). Testes:
  simetria, modos rígidos, patch test distorcido (3 estados × 3 elementos),
  cargas de lado, barra aquecida impedida. Arquivos:
  `src/core/plane_element.cpp`, `tests/unit/core/test_plane_element.cpp`,
  `tests/unit/core/test_plane_patch.cpp`. Cobre: 01 a 05, 11, 14.
  Nota: o patch test do QM6 axissimétrico passa com erro de 1e-15 (risco do
  design afastado). Os pontos de canto do `Tri3` axissimétrico vêm da
  extrapolação linear dos 3 pontos de Gauss; `strain.zz` no plano de tensão
  é −ν/E(σx+σy) + αΔT. O campo do patch axissimétrico é u = a·r, v = d·z (um
  τrz constante não está em equilíbrio no axissimétrico).
- [x] **T04** A análise: `resolve` com a dimensão, `Model::inactive`, a
  validação 2D, o conjunto 2D no `prepare`, o eixo do axissimétrico, as
  molas nos nós, a recuperação (`planes`, `springForces`) em paralelo; a
  recusa na segunda ordem e na flambagem. Testes: validação, molas, eixo,
  chapa com enrijecedor `Beam2D`, threads iguais. Arquivos:
  `src/core/model.cpp`, `model_validation.cpp`, `static_analysis.cpp`,
  `detail/*`, `second_order.cpp`, `buckling.cpp`,
  `tests/unit/core/test_plane_analysis.cpp`. Cobre: 08, 09, 13 a 16, N03.
  Nota: uma mesma borda não pode ter molas em eixos globais e em
  normal/tangente ao mesmo tempo (o `PlaneSide` guarda um só par de eixos):
  questão da verificação. As reações não incluem as molas (elas estão em K).
- [x] **T05** [P] Os campos: `planeField` (média por grupo e por
  elemento), extremos, `planeValueAt`. Testes. Arquivos:
  `src/core/plane_fields.cpp`, `tests/unit/core/test_plane_fields.cpp`.
  Cobre: 17 a 19.
- [x] **T06** Os benchmarks de verificação: flexão pura, Cook, Kirsch,
  Lamé (plano de deformação e axissimétrico), NAFEMS LE1. Arquivo:
  `tests/unit/core/test_elasticity_2d_benchmarks.cpp`. Cobre: N02.
  Nota: flexão pura exata com QM6; Q4 padrão 10×2 dá 0,892 da flecha exata;
  Kirsch 2,9956 (3%); NAFEMS LE1 93,08 MPa (3%); Lamé dentro de 2% nos dois
  estados. **Cook:** com E = 1, ν = 1/3, t = 1, carga total 1 e os cantos do
  enunciado, todos os elementos convergem para ≈ 25,1 (QM6 32×32: 25,02), não
  para 23,96. Um código CST independente em numpy dá o mesmo (22,18; 24,11;
  24,79; 25,03 em 16, 32, 64, 128). Como o CST só subestima o deslocamento
  sob força, 23,96 não é a resposta desses dados; o teste confere 25,1 a 1%
  e registra a razão 1,044. NFR-024-02 alterado para 25,1 com a aprovação
  do mantenedor (2026-12-18).

## Fase 3 — `geom`, `mesher`, `setup`

- [x] **T07** [P] `Derivation::Reversed` no espelhamento de região; `loop`
  e `edge` nos nós da borda da malha estruturada. Testes. Arquivos:
  `src/geom/transform.cpp` (e o comando MIRROR), `src/mesher/drawing_mesher.cpp`,
  testes em `tests/unit/geom` e `tests/unit/mesher`. Cobre: 10.
  Nota: `geom::noteReversed` emite o `Reversed` no MIRROR, no ROTATE/SCALE
  por reflexão e na alça de espelhamento, só no lugar (as cópias não).
- [x] **T08** O `setup`: `MeshContext::map` como `DrawingMeshMap`; o
  `buildModel` das atribuições 2D, das bordas (lados e valores lineares),
  das molas, das ações novas e das linhas inativas; `followEntities` com
  `Reversed`; `editing`, `convert`, `document.cpp`. Testes: região, grupo,
  elementos; borda livre e estruturada; nova malha; MOVE e MIRROR; linhas
  inativas; molas; unidades. Arquivos: `src/setup/*`,
  `tests/unit/setup/test_build_plane.cpp`. Cobre: 06, 08 a 14.
  Nota: o `MeshContext::map` continua `LineMeshMap` (com as `borders`).
  Uma `SpringItem` é de borda quando tem `regionEdges` (`setup::onEdges`).
  `followEntities` recebe o desenho para o remapeamento. `duplicateItem`
  recusa as atribuições 2D e as molas, como as de barra e os apoios.

## Fase 4 — `io`

- [x] **T09** [P] Projeto versão 8: itens, ações, alvos de borda, bordas do
  mapa, resultados 2D; migração; o `.vtu` com as tensões. Testes: ida e
  volta, v7 abre, campos do `.vtu`. Arquivos: `src/io/*`,
  `tests/unit/io/test_project_plane.cpp`. Cobre: 21, 22.
  Nota: os campos novos do resultado só são gravados quando têm algo
  (`planes` com cantos, `planeGroup` ≥ 0, molas não nulas), para não mudar
  os arquivos dos projetos só de barras; lidos, ficam vazios. No `.vtu`, a
  média nos nós é a de todos os elementos 2D do nó (com um valor por nó,
  igual à por atribuição quando há uma só).

## Fase 5 — `render`

- [x] **T10** [P] `PlaneScene`, `PlaneLayer` e shaders, desenho no modo
  resultado, `pickPlane`, `pickRegionEdge`, o destaque dos lados
  escolhidos. Testes. Arquivos: `src/render/plane_*`,
  `src/render/region_edge_pick.*`, `src/render/shaders/plane*`,
  `result_picker.*`, `viewport.*`, `scene_renderer.cpp`,
  `tests/unit/render/test_plane_scene.cpp`. Cobre: 10, 17, 19, 20.
  Nota: sem shader de aresta próprio: os contornos e o destaque usam
  `result_line.*` com valor NaN (cor lisa). `pickPlane` fica em
  `plane_scene.cpp`.

## Fase 6 — `app`

- [x] **T11** Os textos (`plane_text.*`), os diálogos e os campos da
  atribuição 2D, das molas e da carga de borda; a árvore, os símbolos, o
  painel de propriedades; os menus; a escolha de lados de região; o
  `selectedTargets` aceitando regiões. Testes. Cobre: 06, 07, 10 a 14, 23.
  Nota: a escolha de bordas é um modo do viewport (sinal
  `regionEdgeClicked`); os diálogos usam o `chooseDetail` com os campos do
  item. Falta um símbolo de mola no viewport (as cargas de borda têm setas).
- [x] **T12** Os resultados: as grandezas 2D no dock (nomes pelo estado),
  média/por elemento, a cena e os valores, a consulta, os extremos, as
  forças nas molas, a tabela "Plane stresses". Testes. Cobre: 17 a 20, 23.
  Nota: a consulta de um elemento 2D usa um filtro de eventos na janela
  (posição do último clique) e `Viewport::pickPlaneAt`, porque o viewport não
  tem um sinal de clique em face.
- [x] **T13** As traduções pt_BR. Teste. Cobre: 23.

## Fase 7 — Fechamento

- [x] **T14** `bench_elasticity_2d` em Release (N01) com o número aqui.
  Nota: 316×316 `Quad4` QM6 (99 856 elementos, ~200 mil GDL), todas as
  threads: `runLinearStatic` (validação, montagem, fatoração, solução,
  tensões) 5,31 s (limite 10 s); `planeField` von Mises média 0,016–0,018 s,
  por elemento 0,004 s (limite 0,5 s).
- [x] **T15** Documentação: `architecture.md`, `README.md`, roadmap.
- [ ] **T16** [M] Roteiro manual (AC-9).
- [x] **T90** CI nas três plataformas.
  Em 2026-12-31, os seis jobs do CI passaram (commit 94d2acc, execução 53044170007).
- [x] **T91** clang-tidy e clang-format nos arquivos novos e alterados;
  sem Qt em `core`, `geom`, `mesher`, `setup`.
  Nota: 64 arquivos, limpos. Suíte completa: 1549 de 1551; os 2 smoke tests
  (`femapp_smoke`, `femapp_smoke_mesh`) estouram os 10 s quando o `ctest
  -j 8` começa, mas passam sozinhos e com 90 testes em paralelo.

## Matriz de rastreabilidade

| Requisito | Tarefas | Testes |
|-----------|---------|--------|
| 01 | T01, T02, T03 | test_plane_tensor, test_plane_element |
| 02, 03 | T03 | test_plane_element, test_plane_patch |
| 04, 05 | T02, T03 | test_plane_element, test_plane_tensor |
| 06, 07 | T01, T08, T11 | test_build_plane, test_plane_ui |
| 08, 09 | T04, T08 | test_plane_analysis, test_build_plane |
| 10 | T01, T07, T08, T10, T11 | test_build_plane, test_region_edge_pick, geom/mesher |
| 11, 12 | T03, T08, T11 | test_plane_element, test_build_plane |
| 13, 14 | T03, T04, T08, T11 | test_plane_analysis, test_build_plane |
| 15, 16 | T04 | test_plane_analysis |
| 17 a 20 | T05, T10, T12 | test_plane_fields, test_plane_scene, test_plane_ui |
| 21, 22 | T09 | test_project_plane |
| 23 | T11 a T13 | test_plane_ui |
| N01 | T14 | bench_elasticity_2d |
| N02 | T06 | test_elasticity_2d_benchmarks |
| N03 | T04 | test_plane_analysis |
| N04 | T90 | CI |
