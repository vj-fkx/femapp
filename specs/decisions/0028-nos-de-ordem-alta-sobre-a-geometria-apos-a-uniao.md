# ADR 0028 — Nós de ordem alta sobre a geometria depois da união

Status: proposta · Data: 2026-12-22

## Contexto

A 028 eleva a malha linear depois da união dos nós (`elevateToQuadratic`),
com os nós de meio no meio da corda. A 029 pede esses nós (e os de centro
da família Lagrange) sobre a geometria verdadeira: bordas das regiões,
superfícies e peles, sólidos e regiões varridos (REQ-029-01 a 03), com uma
só posição para um nó partilhado (REQ-029-04) e a malha sempre válida
(REQ-029-06). Cada mesher conhece a sua geometria, mas a malha unida não
diz mais de qual varredura de um item veio cada elemento.

## Decisão

- A colocação é um passo próprio do `meshDrawing`, `curveToGeometry`,
  depois da elevação, sobre a malha unida: um nó por aresta, logo uma
  posição só. Um alvo por nó, escolhido por prioridade fixa (curva de
  borda de região, aresta de casca, carta da varredura, interior de face
  de casca).
- A geometria vem do `geom` por interfaces que não expõem o OpenCASCADE
  (ADR 0026): `regionCurves`, `shellTopology` e `SweepShape` com a nova
  `sweepChart` (a inversa de `sweepPoint`).
- `ElementOrigin::segment` de um elemento de item varrido passa a ser o
  índice da sua `SweepShape` em `sweepShapes(item)` (antes 0).
- A validade é garantida no próprio passo: suavização dos nós internos,
  correção local e, por fim, volta à corda, que reproduz o elemento linear.

## Consequências

- Os meshers da 021 a 027 não mudam (além do `segment` das varreduras); a
  colocação é testável isolada, com malhas e mapas pequenos.
- O passo depende de o mapa estar completo; malhas importadas não o têm e
  ficam como vieram (REQ-029-08).
- Projetos antigos têm `segment` 0 nas varreduras; o valor só é usado no
  `MESH`, que refaz o mapa.

## Alternativas consideradas

- Colocar em cada mesher, antes da união — o mesmo nó seria calculado por
  dois itens, com risco de dois pontos diferentes.
- Guardar no mapa, por nó, a sua origem paramétrica — mais memória em toda
  malha, linear ou não, para um uso só do `MESH` quadrático.
