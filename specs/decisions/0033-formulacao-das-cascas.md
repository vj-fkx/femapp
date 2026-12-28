# ADR 0033 — Cascas: MITC com a normal de cada elemento e giro com rigidez própria

Status: aceita · Data: 2026-12-28

## Contexto

As malhas da 027 têm `Tri3` e `Quad4`, com dobras, junções de várias faces e
quadriláteros empenados. É preciso uma casca com 6 GDL por nó, sem travamento,
que se ligue às vigas sem casos especiais.

## Decisão

- Os nós têm deslocamento e um vetor de rotação globais; o diretor de cada nó é a
  normal **do elemento** naquele nó, e não uma média entre elementos.
- `Quad4`: MITC4 (Dvorkin-Bathe) sobre a superfície bilinear, exata para
  quadriláteros empenados. A membrana leva os modos incompatíveis do QM6,
  corrigidos para passar no teste da malha. O giro em torno da normal é ligado à
  rotação média da membrana por uma penalidade (γ = 0,1). A membrana leva também o
  termo de curvatura dos lados do triângulo de Felippa (α_b = 3/2): sem ele, uma
  malha mista de `Tri3` e `Quad4` não passa no teste da membrana, porque só o
  triângulo poria momentos em torno da normal nos nós.
- `Tri3`: flexão e cortante do MITC3+ (Lee, Lee e Bathe, 2014), com a bolha
  condensada; membrana ótima de Felippa (ANDES/OPT), que usa o giro.
- Uma força de borda para fora, no plano, leva por isso um par de momentos ±qL²/8
  em torno da normal, que se anula entre lados iguais vizinhos.
- O `core` guarda esforços por comprimento; as tensões nas faces saem deles e da
  espessura.

## Consequências

- Uma dobra ou uma junção em T não precisa de tratamento: cada elemento usa a sua
  normal.
- Uma casca curva é aproximada por facetas: converge com o refinamento. Malhas
  grossas de `Tri3` em cascas de dupla curvatura são rígidas demais (hemisfério com
  8 divisões: 0,49 da referência; com 32: 0,99).
- O nó tem sempre os 6 GDL, e uma viga ligada à placa pode torcer em torno da
  normal dela.

## Alternativas

- Diretor médio por nó: melhor em malhas grossas de cascas lisas, mas pede
  detectar dobras e 5 ou 6 GDL conforme o nó.
- MITC4+ e a membrana CST no triângulo: a CST é rígida demais em malhas usuais.
- MITC6 e MITC9: ficam para quando houver necessidade de cascas quadráticas.
