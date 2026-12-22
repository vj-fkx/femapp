# ADR 0027 — Resultados por nó do elemento em tabelas planas

Status: proposta · Data: 2026-12-22

## Contexto

As tensões e deformações dos elementos 2D (024) e 3D (025) ficam em
`StaticResult::planes` e `StaticResult::solids`, um `PlaneResult` ou
`SolidResult` por elemento do modelo, com arrays fixos de 4 e 8 cantos
(768 B por elemento no 3D, também nas barras, que não têm tensões). A
feature 028 traz elementos de até 27 nós (`Hex27`) e pede valores em todos
os nós do elemento (REQ-028-18): arrays fixos de 27 dariam 2,6 kB por
elemento, 2,6 GB num modelo de um milhão de elementos.

## Decisão

Os resultados por elemento passam a `ElementTensors<Tensor>`: `offsets` por
elemento (o primeiro nó do elemento numa tabela plana; intervalo vazio para
os elementos sem tensões), `stress` e `strain` por nó do elemento (ordem
local, todos os nós) e `centroidStress` por elemento. `PlaneCorners` e
`SolidCorners` mantêm a forma (offsets por elemento) e listam todos os nós
do elemento; as cenas do render, os campos, a média nos nós, o clique, as
tabelas, o projeto e o `.vtu` leem os intervalos. O projeto vai à versão 12
e migra os resultados da 11 (nos lineares, cantos = nós).

## Consequências

- A memória fica proporcional aos nós dos elementos com tensões; um modelo
  de barras não paga nada.
- O preenchimento em paralelo pede os offsets antes (uma contagem de nós
  por elemento); a escrita de cada elemento vai ao seu intervalo.
- Todo código que lia `result.planes[e].stress[c]` muda para
  `result.planes.stressOf(e)[c]`: uma tarefa própria, sem comportamento
  novo, com os testes da 024 e da 025 como rede.
- As cascas (035) e a térmica (030) usam o mesmo modelo de tabela.

## Alternativas consideradas

- Arrays fixos de 27 — a memória acima.
- `std::vector` dentro de cada `PlaneResult`/`SolidResult` — uma alocação
  por elemento e pior localidade na leitura dos campos.
- Guardar só os pontos de integração e extrapolar sob demanda — cada campo,
  extremo e clique refaria a extrapolação; o projeto ficaria dependente da
  regra.
