# ADR 0018 — Sólidos como forma do OpenCASCADE, gravados em formato próprio

Status: aceita · Data: 2026-12-13

## Contexto

A 019b traz a entidade sólido (REQ-019b-01): volumes com faces planas,
cilíndricas, cônicas, esféricas, toroidais e de forma livre. O ADR 0017 fez
das regiões um dado próprio, porque quase tudo nelas (achar os laços, a
área, a tela, a seleção, os snaps) era próprio e só as booleanas passavam
pelo OpenCASCADE (OCCT), e deixou para a 019b decidir como guardar os
sólidos.

Nos sólidos é o contrário: **toda operação é do OCCT**. As primitivas
(`BRepPrimAPI`), a extrusão e a revolução, as booleanas (`BRepAlgoAPI`), o
SLICE (`BRepAlgoAPI_Splitter`), a concordância e o chanfro
(`BRepFilletAPI`), a verificação de validade (`BRepCheck`), as propriedades
de massa (`BRepGProp`) e a triangulação da tela (`BRepMesh`). Uma topologia
própria teria de ser convertida para o OCCT e de volta em cada uma delas,
refazendo as curvas das faces (pcurves), as tolerâncias e os laços de cada
face — o trabalho do `BRep_Builder`, em todas as operações.

O REQ-019b-25 (aprovado) pede ainda que o projeto descreva os sólidos sem
depender do formato de arquivo de uma versão do OCCT.

## Decisão

- **Em memória, o sólido é um `TopoDS_Shape` do OCCT atrás de um pimpl.**
  `SolidEntity` (header público, sem OCCT) guarda um
  `std::shared_ptr<const SolidShape>`; `SolidShape` só é definido em
  `geom/detail`. A forma é imutável: cada operação cria uma nova, e o
  desfazer e as cópias compartilham o ponteiro.
- **O que o resto do desenho precisa sai da forma, uma vez, por cache
  dentro do `SolidShape`**: as arestas como curvas próprias (as formas de
  `EdgeShape` da 019, para os snaps, a seleção e a tela), a triangulação
  com as normais, a caixa e o resumo das propriedades (volume, área,
  número de faces e centroide). A ponte de curvas da 019
  (`occt_region.cpp`) é ampliada e reaproveitada.
- **No projeto, um formato próprio** (`SolidRecord`): as tabelas de
  geometria (curvas 3D, curvas 2D e superfícies, com os mesmos tipos
  concretos que o `Geom` e o `Geom2d` do OCCT têm: retas, cônicas, Bézier,
  B-splines, aparadas e de offset; planos, cilindros, cones, esferas, toros,
  extrusões, revoluções, Bézier, B-splines, aparadas e de offset), as
  localizações, e a topologia (vértices, arestas com as pcurves, laços,
  faces, cascas, sólido) com as orientações, as tolerâncias e as marcas
  `SameParameter`, `SameRange` e `Degenerated`. O `io` grava o registro na
  árvore do projeto, como faz com as regiões; o `geom` traduz a forma para
  o registro (a ordem pelos mapas indexados do OCCT, determinística) e de
  volta, com o `BRep_Builder`, conferindo a validade.
- O OCCT continua fora dos headers públicos de `geom` (ADR 0001).

## Consequências

- Cada operação de sólido é uma chamada do OCCT sem conversão; a forma do
  OCCT é a fonte da verdade, e o comportamento é o de um modelador maduro.
- O formato do projeto não muda com as versões do OCCT, e salvar, abrir e
  salvar de novo dá o mesmo arquivo (os mesmos números, na mesma ordem).
- A tabela de tipos de geometria é fechada: um tipo novo do OCCT (raro)
  pediria uma versão nova do formato; até lá, um tipo desconhecido recusa
  a gravação com uma mensagem, e o teste de ida e volta cobre cada tipo que
  as operações desta feature produzem.
- O `geom` passa a ligar `TKFillet` e `TKMesh`, do mesmo pacote do OCCT,
  dinâmicos.
- Duas representações das arestas coexistem (a do OCCT e as curvas
  próprias derivadas), como nas regiões; a derivada é só leitura.

## Alternativas consideradas

- **Topologia própria (como as regiões)** — todas as operações seriam do
  OCCT, com a conversão de ida e volta em cada uma, refazendo pcurves e
  tolerâncias; seria reescrever o `BRep_Builder` para nada.
- **O formato `BRep` do OCCT (texto ou binário) dentro do projeto** —
  recusado pelo REQ-019b-25: muda entre versões do OCCT, e o projeto
  ficaria preso a elas.
- **STEP dentro do projeto** — lento, não determinístico (cabeçalhos com
  data, ids renumerados) e com perda nas tolerâncias.
- **Só as triangulações** — perde a geometria exata, que a 020 (STEP) e a
  malha (027, 037) precisam.
