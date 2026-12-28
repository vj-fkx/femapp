# Design — 036 mixed-models

Status: aprovado · Data: 2026-12-28
Requisitos: [requirements.md](requirements.md) · ADR: [0034](../../decisions/0034-ligacao-de-barras-e-cascas-com-solidos.md)

## 1. Resumo

O `DofMap` passa a conhecer GDL **ligados**, sem equação própria, cada um com a
sua combinação de GDL do sólido. O `assembler` expande os elementos que os usam.
Tudo o que vem depois (solvers, modal, transiente, reações) fica como está.

## 2. Constituição

Sem dependência nova. `core`, `setup` e `io` sem Qt. Cada fórmula verificada
contra solução conhecida.

## 3. Interfaces

- `core/model.hpp`: `SolidConnection {nodes, all, kind, reach}`,
  `ConnectionKind {Rigid, Hinge}`, `Model::solidConnections`;
  `RigidOffset::alongNormal`.
- `core/dof_map.hpp`: `DofTerm {dof, factor}`, `DofMap::tie`, `isTied`,
  `termsOf`.
- `core/detail/solid_locator.*`: o ponto mais próximo num elemento 3D.
- `core/detail/solid_ties.*`: `solidTies(model, tables)`, as combinações por GDL.
- `setup/document.hpp`: `SolidConnectionItem`.

## 4. Decisões

### 4.1 Nós ligados (REQ-036-02, 04)

Um nó do alvo é ligado se pertence a uma barra ou casca ativa e dista de um
elemento 3D ativo no máximo o alcance: 1e-3 do tamanho do elemento, ou o valor
dado. Num nó dividido com o sólido, só os giros são ligados.

### 4.2 Pegada (REQ-036-03)

Viga: retângulo no plano da seção, com lados 2√3 vezes os raios de giração.
Treliça: quadrado de lado √A. Casca: a espessura na normal do nó, vezes metade de
cada elemento vizinho, no plano. Os pontos fora do sólido por mais de um décimo
do elemento são descartados; os outros vão para o ponto mais próximo. O número de
pontos cresce com a razão entre a pegada e o elemento, de 2 a 6 por direção. Com
vários membros no nó, as pegadas somam-se.

### 4.3 Ajuste

As direções em que os pontos não se espalham saem da base. Com três direções, o
giro é ½ rot u; com duas, os giros no plano vêm da derivada de u na normal ao
plano, e o giro em torno dela é ½ rot.
Com menos de duas (a pegada quase toda fora do sólido), os pontos passam a ser os
que cercam o nó, a um quarto do tamanho do elemento.

### 4.4 Montagem

Kₑ′ = Tₑᵀ Kₑ Tₑ, e o mesmo com a massa e o vetor. As molas e massas nodais num
GDL ligado entram como k c cᵀ. Um apoio num GDL ligado desfaz a ligação dele.

### 4.5 Solver

O mantenedor decidiu em 2026-12-28: a convergência vale mais que o tempo. `Auto`
usa sempre o direto nos modelos com vigas ou cascas. Medido na `bench_mixed`, o
iterativo é mais rápido acima de 30 mil GDL, mas não converge com cascas finas. Nos
modelos só de sólidos, `Auto` segue com o iterativo acima de 5000 GDL e, na
estática linear, passa ao direto se ele não convergir.

### 4.6 Afastamento (REQ-036-07)

Afastamento de cada ponta = global + `alongNormal` · n, com n a média das normais
das cascas no nó, já invertidas pela atribuição.

### 4.7 Projeto (REQ-036-09)

Versão 17. O que é novo só é gravado quando existe.

## 5. Testes

| Teste | Requisitos |
|---|---|
| `test_solid_ties.cpp` | 02 a 06, NFR-01, 04 |
| `test_mixed_models.cpp` | 01, 07, 08, NFR-02, 03 |
| `test_build_mixed.cpp` | 02, 04, 07 |
| `test_project_v17.cpp` | 09 |
| `test_mixed_ui.cpp` | 10 |
| `bench_mixed` | NFR-05 |

## 6. Riscos

- Pegada menor que o elemento 3D: o giro vem de um só elemento, e a ligação é tão
  boa quanto a malha do sólido ali.
- Pegada em parte fora do sólido: o ajuste usa só o que está dentro.
