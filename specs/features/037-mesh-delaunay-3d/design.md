# Design — 037 mesh-delaunay-3d

Status: aprovado · Data: 2026-12-29
Requisitos: [requirements.md](requirements.md) · ADR: [0035](../../decisions/0035-tetraedros-com-a-borda-preservada.md)

## 1. Resumo

`meshDrawing` pede ao `meshSurfaces` (027) a pele dos sólidos de tetraedros junto
com as superfícies, e entrega cada pele fechada ao `meshTetrahedra`, que a enche.

## 2. Constituição

Sem dependência nova; `mesher` sem Qt nem OpenCASCADE; nenhum código de terceiros
além dos predicados de Shewchuk, de domínio público (022).

## 3. Interfaces

- `geom/drawing.hpp`: `SolidMeshKind::Tetrahedra`.
- `mesher/detail/predicates.hpp`: `orient3d`, `insphere`.
- `mesher/detail/tetra_complex.*`: a estrutura (tetraedros, vizinhos, faces
  presas) e as operações: inserção, trocas, retirada de aresta.
- `mesher/detail/tetra_recovery.*`: arestas, faces, retirada dos pontos de Steiner.
- `mesher/detail/tetra_refine.*`: refinamento, pirâmides, melhora.
- `mesher/tetra_mesher.hpp`: `TetraInput {nodes, triangles, quads, size}`,
  `TetraMesh`, `TetraFailure`, `meshTetrahedra`.
- `SurfaceItem::volume`: a pele de um sólido de tetraedros; as faces iguais
  entre itens são malhadas uma vez.
- `SweepLeftOut`: `SkinFailed` = 10, `SkinCrosses` = 11, `TetrahedraFailed` = 12.

## 4. Decisões

### 4.1 Tamanho (REQ-037-07)

Num nó da borda, a média das arestas da pele. Num nó novo, o menor entre o tamanho
do sólido e h_v + 0,3·|x − v| nos vértices do tetraedro que o recebe.

### 4.2 Recuperação (REQ-037-03)

Uma aresta que falta é percorrida do vértice à outra ponta: trocas nas faces que
cruza e, se não bastarem, um ponto onde ela cruza a face ou a aresta. Uma face é
completada a partir das suas arestas, com um ponto em cada aresta que a fura. Se a
aresta ou a face que cruza for da própria pele, a pele se cruza (`SkinCrosses`).

### 4.3 Interior

O interior é o lado de dentro das faces orientadas da pele; vazios internos ficam
de fora por si.

### 4.4 Refinamento e melhora (NFR-037-02)

Pontos nos circuncentros dos tetraedros grandes para o tamanho local, longe o
bastante dos nós existentes. A melhora leva o pior elemento em volta de cada
operação a um valor maior: retirada de arestas (até 7 tetraedros), trocas 2-3 e
movimento dos nós internos.

### 4.5 Ligações

Uma face igual à de um sólido varrido usa os elementos dela (como a 027); entre dois
sólidos de tetraedros ou um deles e uma superfície, a do primeiro item de volume. A
pele de um sólido de tetraedros é sempre em triângulos.

### 4.6 Projeto

Versão 18: `kind: "tetrahedra"`.

## 5. Testes

| Teste | Requisitos |
|---|---|
| `test_predicates.cpp` | 08 |
| `test_tetra_mesher.cpp` | 03, 05, 07 a 09, NFR-01 a 03, 05 |
| `test_drawing_mesher_tetra.cpp` | 02, 04, 05, 06, 09, 11 |
| `test_build_tetra.cpp` | 10, NFR-06 |
| `test_project_v18.cpp` | 12 |
| `test_surface_commands.cpp`, `test_fields.cpp`, `test_line_mesh_text.cpp`, `test_check_issues.cpp` | 01, 13 |
| `bench_tetra` | NFR-04 |

## 6. Riscos

- Recuperação em ponto flutuante: os pontos de Steiner são arredondados. Cada
  operação é aceita só com todos os volumes exatos positivos; senão, outra ordem
  ou falha com motivo.
- Tetraedros achatados junto à borda: a retirada de arestas e o movimento dos nós.
