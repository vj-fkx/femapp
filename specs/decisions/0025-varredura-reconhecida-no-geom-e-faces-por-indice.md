# ADR 0025 — Varredura reconhecida no geom, opções no sólido e faces por índice

Status: aceita · Data: 2026-12-21

## Contexto

A 026 malha por varredura os sólidos recebidos de qualquer origem (019b, 020)
e as regiões com varredura própria, liga os sólidos que se tocam e prende
atribuições às faces deles. Três perguntas estruturais:

1. onde fica o OpenCASCADE, que o `mesher` não conhece;
2. onde ficam as opções de malha do sólido, cuja forma é imutável e partilhada;
3. o que identifica uma face de um sólido, que uma booleana ou uma
   concordância refaz, quando a malha também muda a cada MESH.

## Decisão

1. **O `geom` reconhece e o `mesher` varre.** `solidSweeps` devolve cada modo
   de varrer um sólido como um `SweepShape`: uma **seção** (`RegionEntity`
   plana), o movimento (vetor, ou eixo e ângulo) e a face do sólido que cada
   ponta e cada aresta da seção geram. Uma região com varredura vira o mesmo
   `SweepShape`. O `mesher` só vê seções, curvas e movimentos rígidos, com os
   geradores 2D que já tem.
2. **As opções ficam no `SolidEntity`**, ao lado da forma partilhada, como as
   da região na ADR 0020 (`SolidMeshOptions`); a varredura da região fica em
   `RegionMeshOptions::sweep`. Copiam-se e transformam-se com a entidade.
3. **A face é o índice dela na forma atual** (a ordem de `solidMesh`, a mesma
   que o projeto grava). Uma transformação mantém os índices. Um comando que
   refaz a forma (booleana, SLICE, concordância, chanfro) compara as faces de
   antes e de depois pela superfície e pela posição (`matchFaces`) e registra
   o casamento na edição (`Derivation::Kind::Faces`), que o `setup` segue como
   segue as peças de uma barra (ADR 0015). Uma face perdida fica no alvo como
   −1, e a verificação recusa a análise nomeando o item. As faces virtuais de
   uma região varrida: 0 a partida, 1 a chegada, 2 + k a parede da aresta k
   (as arestas de todos os laços em ordem).
4. **A malha guarda as faces geométricas no mapa**
   (`LineMeshMap::solidFaces`), não como elementos 2D: a malha de análise não
   ganha elementos sem rigidez. Os grupos de superfície com atribuição saem
   dali, na verificação e no `.vtu`.

## Consequências

- O `mesher` continua sem OpenCASCADE, e as regiões varridas não criam
  sólidos.
- Um sólido cuja face de ponta está dividida em várias não é reconhecido; o
  usuário corta com o SLICE.
- O casamento de faces é geométrico: uma face recortada em duas leva a
  atribuição às duas; duas faces fundidas numa levam as duas atribuições.
- Abrir um projeto depende da ordem das faces no registro do sólido, coberta
  por teste.

## Alternativas consideradas

- Guardar no sólido o comando que o fez — não serve a STEP nem a booleanas,
  e diverge da forma depois de uma edição.
- Identificar a face por um ponto e uma normal — ambíguo depois de uma
  edição, e caro de resolver a cada análise.
- Nomes topológicos persistentes (histórico do OpenCASCADE em cada operação)
  — complexos, e o casamento geométrico resolve os casos pedidos.
- Elementos `Quad4`/`Tri3` de superfície na malha — entram nas contagens, na
  validação e na seleção sem função mecânica.
