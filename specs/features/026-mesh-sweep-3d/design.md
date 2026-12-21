# Design — 026 mesh-sweep-3d

Status: aprovado · Data: 2026-12-21
Requisitos: [requirements.md](requirements.md) · ADR: [0025](../../decisions/0025-varredura-reconhecida-no-geom-e-faces-por-indice.md)

## 1. Resumo da abordagem

- **`geom`** reconhece as varreduras de um sólido (`solidSweeps`) e a de uma
  região (`regionSweep`) como `SweepShape`: seção plana + movimento + face de
  cada parede. Guarda as opções de malha no sólido e a varredura na região;
  ganha os comandos MESHSOLID e MESHSWEEP, a face sob o cursor e o casamento
  de faces entre duas formas.
- **`mesher`** planeja os itens juntos (contatos, modo de cada um, divisões
  propagadas), malha as seções com os geradores 2D, leva-as em camadas, une
  os nós das faces comuns e confere sobreposição e contato parcial.
  `meshDrawing` junta isso às barras e regiões de sempre.
- **`setup`** ganha o alvo **face de sólido**, que segue transformações e
  edições, e resolve sólidos e faces pelo mapa da malha.
- **`io`** passa o projeto à versão 10 e escreve os grupos de superfície no
  `.vtu`. **`render`** e **`app`** ganham a escolha e o destaque das faces,
  as opções no painel, os menus, o relatório e as mensagens.

## 2. Verificação da constituição

| Princípio | Atende? | Observação |
|-----------|---------|------------|
| Multiplataforma (§2) | Sim | C++20, OpenCASCADE (já usado), Qt. |
| GPU somente via QRhi (§3) | Sim | O destaque reaproveita `setFaceHighlight`. |
| Camadas / sem Qt (§4) | Sim | OpenCASCADE só em `geom/detail`; `mesher` só vê `SweepShape`. |
| Correção numérica (§5) | Sim | Volume, conformidade, jacobiano, Lamé e viga em balanço. |
| Simplicidade / dependências (§7) | Sim | Nenhuma dependência nova (ADR 0025). |

## 3. Módulos e arquivos

| Módulo | Arquivo | Novo/Alterado | Responsabilidade |
|--------|---------|---------------|------------------|
| geom | `include/fem/geom/drawing.hpp` | alterado | `LayerOptions`, `RegionSweep`, `SolidMeshOptions`, `Derivation::Kind::Faces` (05, 08, 17, 23) |
| geom | `include/fem/geom/sweep.hpp`, `sweep.cpp`, `detail/occt_sweep.cpp` | novo | `SweepShape`, `solidSweeps`, `regionSweep`, `sweepPoint`, `nearestFace`, `matchFaces` (01 a 03, 05, 21, 23) |
| geom | `transform.cpp`, `solid_commands.cpp`, `modify_commands.cpp` | alterado | Opções que acompanham; derivações das faces (17, 23) |
| geom | `mesh_solid_command.cpp`, `mesh_sweep_command.cpp`, `mesh_options.cpp` | novo | MESHSOLID, MESHSWEEP e as edições que o painel usa (17, 18) |
| mesher | `detail/sweep_volume.hpp/.cpp` | novo | O item como volume: dentro, sobre, fora; pontos (13, 15) |
| mesher | `detail/sweep_plan.hpp/.cpp` | novo | Contatos, modos, cortes, classes de divisão, origem de cada seção (03, 08, 13 a 15) |
| mesher | `include/fem/mesher/sweep_mesher.hpp`, `sweep_mesher.cpp` | novo | Seções, camadas, elementos, eixo, união de nós, jacobiano (06 a 12) |
| mesher | `detail/sweep_check.hpp/.cpp` | novo | Sobreposição e contato parcial pela malha; barras e regiões que tocam (15, 16) |
| mesher | `drawing_mesher.*`, `line_mesher.hpp`, `mesh_progress.hpp` | alterado | Junta as duas malhas; `solidFaces`, `solidsLeftOut`, relatório, etapa `Solids` (04, 16, 19, 22, 24, 27) |
| setup | `document.hpp`, `build.*`, `follow_entities.*`, `editing.cpp`, `convert.cpp`, `surface_groups.*` | alterado/novo | Alvo de face de sólido, resolução, avisos, seguir edições e cópias, grupos (20 a 25, 27) |
| io | `project_model.cpp`, `project_results.cpp`, `project.*`, `vtu_export.*` | alterado | Versão 10; grupos de superfície (26, 27) |
| render | `viewport.*`, `solid_face_pick.*` | alterado/novo | Escolha da face de um sólido do desenho (21) |
| app | `main_window.*`, `model_controller.*`, `drafting_controller.cpp`, `fields.*`, `line_mesh_text.*`, `check_issues.cpp`, `mesh_runner.*`, `i18n` | alterado | Menus, escolha, painel, relatório, mensagens (12, 17 a 25, 28) |

## 4. Interfaces

Os headers são a referência; o essencial:

```cpp
// geom/sweep.hpp
struct SweepWall { struct Part { int face; double from, to; }; std::vector<Part> parts; };
struct SweepShape {
    SweepKind kind; RegionEntity section;           // na partida
    Vec3 vector;                                    // extrusão
    Vec3 axisPoint, axisDirection; double angle;    // revolução, (0, 2π]
    int startFace, endFace;                         // −1 na volta completa
    std::vector<std::vector<SweepWall>> walls;      // por laço, por aresta; vazia no eixo
};
tl::expected<std::vector<SweepShape>, SweepRefusal> solidSweeps(const SolidEntity&);
tl::expected<SweepShape, SweepRefusal> regionSweep(const RegionEntity&, double tolerance);
std::optional<FaceHit> nearestFace(const SolidEntity&, const Ray&);
std::vector<std::pair<int,int>> matchFaces(const SolidEntity& before, const SolidEntity& after, double tolerance);

// mesher/sweep_mesher.hpp
struct SweepItem { EntityId id; std::vector<SweepShape> modes; double size; LayerOptions layers; };
tl::expected<SweepMesh, SweepError> meshSweeps(std::span<const SweepItem>, const SweepOptions&, const MeshProgress&);
```

## 5. Detalhes

### 5.1 Reconhecimento (REQ-026-01 a 03)

Extrusão: cada par de faces planas de normais opostas é candidato a partida e
chegada. As arestas que ligam as duas têm de ser retas, paralelas e de mesmo
comprimento: dão o vetor (sem elas, furo ou cilindro, vale a geratriz da
parede). Toda outra face tem de ser gerada por uma aresta da partida: a face
contém a aresta transladada em qualquer fração. Uma parede dividida na altura
dá várias `Part`.

Revolução: os eixos candidatos vêm das superfícies (cilindro, cone, esfera,
toro, revolução; o plano só confirma). Todas as faces têm de ser de revolução
em torno do eixo, menos as duas pontas planas que contêm o eixo na volta
parcial. A seção é a face de partida ou, na volta completa, o corte do sólido
pelo meio-plano do eixo que passa pela costura.

Aceita-se um modo só se o volume (Pappus na revolução, área × altura na
extrusão) e a caixa conferirem em 1e-6 relativo. Onde a caixa do OpenCASCADE
é maior que o sólido (uma zona de esfera), o lado de dentro da caixa é
conferido pelos triângulos do sólido, a 1e-2 da diagonal; o lado de fora segue
em 1e-6 (REQ-026-02, aprovado em 2026-12-21). Os modos saem em ordem: as
extrusões por altura crescente e depois as revoluções. O resultado fica no
cache do `SolidShape`. Uma região usa as mesmas recusas do EXTRUDE e do
REVOLVE.

### 5.2 Itens e opções (REQ-026-05, 08, 17)

O tamanho de um item é o seu, senão o do MESH, senão 1/20 da diagonal da
caixa. Camadas: as do usuário, senão ⌈altura/h⌉ na extrusão e
max(⌈θ·r_max/h⌉, ⌈θ/30°⌉) na revolução, com 3 no mínimo na volta completa. A
razão da graduação é entre a maior e a menor camada, em progressão
geométrica, fina na partida, na chegada ou nas duas. A volta completa não
aceita graduação.

### 5.3 Contatos e modos (REQ-026-03, 13, 15)

Cada item tem faces: a partida, a chegada e uma parede por aresta. Duas faces
de itens diferentes são **a mesma** quando a borda e amostras do meio de cada
uma estão sobre a outra dentro da tolerância; as candidatas saem de uma
`BoxTree`. Um item com vários modos fica com o de menor custo: primeiro o
número de contatos impossíveis (paredes cujas malhas não se correspondem),
depois a ordem de §5.1. A escolha é por descida coordenada na ordem do
desenho até não mudar.

### 5.4 Divisões (REQ-026-14)

As variáveis são as arestas das seções e as camadas dos itens.
1. **Cortes:** um vértice de uma face comum sobre o meio de uma aresta da
   outra corta essa aresta (ou as camadas), até não haver corte novo.
2. **Classes:** os trechos que coincidem no espaço (as duas pontas e o meio)
   são uma classe, com o sentido de cada membro.
3. **Número:** o dado pelo usuário vence; dois diferentes são um conflito;
   sem nenhum, o maior dos que os tamanhos pedem (com a curvatura da 022). Um
   trecho na borda de uma seção `Quad` livre é par.
4. **Distribuição:** igual no comprimento de arco, ou a graduação do membro
   que a tiver.

### 5.5 Seções (REQ-026-06, 14)

As pontas que coincidem formam uma classe de seções com uma malha só, levada
de um item a outro pelo movimento. A malha dela vem, nesta ordem, da parede
de um vizinho em que alguma ponta encosta (a grade da parede, sempre de
quadriláteros), da malha estruturada (021), se pedida, ou da livre (022).
Prismas pedidos por um membro valem para a classe. O relatório diz o que foi
propagado.

### 5.6 Camadas e eixo (REQ-026-07 a 11)

O nó da camada é a imagem exata do nó da seção pelo movimento. `Quad4` →
`Hex8`, `Tri3` → `Wedge6`. Numa revolução os nós do eixo não se repetem: dois
nós de um quadrilátero no eixo dão `Wedge6`; um triângulo dá `Pyramid5` (um
nó no eixo) ou `Tet4` (dois). Um quadrilátero com um só nó no eixo é antes
dividido em dois triângulos. A numeração de cada elemento é a de jacobiano
positivo; um que não o tenha deixa o item de fora (`Inverted`).

### 5.7 União e conferência (REQ-026-13, 15, 16)

Só os nós das faces em contato entram na união (`mergeClose`), na ordem dos
itens; cada face comum tem de ficar com todos os nós aos pares. Depois, para
cada face de elemento na borda que ficou sozinha, o ponto exato do meio dela
não pode estar dentro de outro item (interseção) nem sobre a superfície dele
(contato parcial); o interior de cada item também é testado contra os
vizinhos (sólidos repetidos). Itens que só se tocam numa linha ou num ponto
ficam ligados onde os nós coincidem. As barras e regiões que tocam um item
vão ao relatório.

### 5.8 Desenho inteiro (REQ-026-12, 16, 19, 27)

`meshDrawing` malha as barras e as regiões sem varredura como antes, depois
os itens varridos, e junta as duas malhas com os nós separados. Sem itens, o
resultado é o de antes, bit a bit. Cada item é um grupo `entity <id>` de
dimensão 3. O trabalho é por item em paralelo, com as posições calculadas de
antemão: o resultado não depende das threads. O cancelamento é visto entre
itens e entre camadas.

### 5.9 Atribuições (REQ-026-20 a 25)

- `SolidFaceTarget{solid, face}` em `Targets::solidFaces`; `face = −1` é uma
  face perdida.
- Atribuir a um sólido é ter o id dele em `Targets::entities`, como uma
  região; vale para os elementos 3D que vieram dele.
- `followEntities` recebe também as **cópias** da edição: a cópia de um
  sólido ou de uma região varrida entra nos itens que nomeiam o original,
  com as faces. As de barras não mudam (ADR 0015).
- `Derivation::Kind::Faces` troca as faces antigas pelas novas; todas as de
  uma edição são lidas do estado de antes.
- Verificação: `SolidNotMeshed` (o sólido e o motivo, do mapa),
  `UnknownSolidFace` (perdida ou inexistente) e `IgnoredBySweep` (aviso das
  atribuições 2D).

### 5.10 Viewport e app (REQ-026-18, 19, 21)

No modo de escolha da 025, com a malha do desenho à vista, um clique numa face
de elemento escolhe a **face do sólido** de onde ela veio, pelo mapa; só nas
malhas importadas valem as faces de elemento e o ângulo. Com o desenho à
vista, o clique vai aos triângulos dos sólidos. O destaque é o da 025. As
opções aparecem no painel de propriedades de um sólido ou de uma região.

### 5.11 Projeto (REQ-026-26, 27)

Versão 10: `mesh` no sólido, `sweep` nas opções da região, `solidFaces` nos
alvos, `solidFaces` e `solidsLeftOut` no mapa. Os projetos de 1 a 9 abrem com
os valores padrão. No `.vtu`, cada face com atribuição sai como células 2D a
mais com o grupo dela, e os campos de elemento valem zero nelas.

## 6. Decisões e trade-offs

| Decisão | Alternativas | Motivo |
|---------|--------------|--------|
| União dos nós pela posição, com as contagens já iguais | Numeração combinatória das faces | Muito mais simples; a conferência das faces comuns pega qualquer falha |
| Conferência de contato pela malha, com o item como volume analítico | Booleanas do OpenCASCADE entre todos os pares | Rápida com 1000 sólidos e sem OCCT no `mesher` |
| Distribuição uniforme nas arestas | A graduada da 022 | Igual nos dois lados de qualquer contato |
| Grade da parede como seção | TFI própria | Idêntica à parede por construção, também em setores e coroas |

## 7. Riscos

| Risco | Mitigação |
|-------|-----------|
| STEP com faces divididas | `Part` por parede; testes com STEP de ida e volta |
| Costuras de círculos em ângulos diferentes | Cortes de §5.4 |
| Seção livre com borda muito desigual | O campo de tamanhos recebe os espaços da borda |
| 1 milhão de `Hex8` com vetores por elemento | Conectividade plana; união só nas faces em contato |

## 8. Estratégia de testes

| Requisito | Teste |
|-----------|-------|
| 01 a 05 | `tests/unit/geom/test_sweep.cpp` |
| 17, 18, 23 | `test_mesh_solid_command.cpp`, `test_mesh_sweep_command.cpp`, `test_solid_faces_follow.cpp` |
| 03, 08, 13 a 15 | `tests/unit/mesher/test_sweep_volume.cpp`, `test_sweep_plan.cpp`, `test_sweep_check.cpp` |
| 06 a 12, N02, N03 | `test_sweep_mesher.cpp` |
| 04, 16, 19, 27 | `test_drawing_mesher_sweep.cpp` |
| 20 a 25 | `tests/unit/setup/test_solid_faces.cpp` |
| 26, 27 | `tests/unit/io/test_project_v10.cpp`, `test_vtu_export.cpp` |
| 12, 18 a 25, 28 | testes do `app` e do `render` |
| N01 | `tests/perf/bench_sweep.cpp` |
| N04 | `tests/unit/setup/test_sweep_benchmarks.cpp` |
