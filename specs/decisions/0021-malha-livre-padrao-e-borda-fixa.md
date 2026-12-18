# ADR 0021 — A malha livre é o padrão, e as bordas partilhadas são divididas uma vez

Status: aceita · Data: 2026-12-18

## Contexto

A 021 malha as regiões só de forma estruturada, e as que não servem ficam
de fora. A 022 traz a malha livre (Delaunay), e o mantenedor decidiu que
ela é o padrão de toda região, com a estruturada como escolha
(REQ-022-01). Duas consequências pedem decisão:

1. Os projetos da versão 6 (021) têm regiões malhadas como estruturadas
   sem que ninguém tenha escolhido isso; com o padrão novo, a malha deles
   mudaria ao reabrir.
2. Regiões livres vizinhas, estruturadas e barras precisam dos mesmos nós
   nas bordas comuns, mas o refinamento de Delaunay põe pontos novos na
   borda quando um circuncentro a invade. Feito em cada região à parte, os
   pontos de uma não aparecem na vizinha.

## Decisão

- `RegionMeshOptions` ganha `method` (padrão `Free`) e `size`. A migração
  6 → 7 marca `Structured` as regiões de um arquivo da 021; a 5 → 6 marca
  `Free` as dos arquivos anteriores, que não tinham malha de região.
- O `meshDrawing` divide as bordas das regiões livres em **trechos** antes
  de malhar, uma vez por trecho, para todas as donas. Um trecho partilhado
  (com outra região, com uma estruturada ou com uma barra ao longo dele) é
  **congelado**: o refinamento não põe ponto nele. Os outros podem ser
  divididos. Assim as regiões são malhadas em paralelo, sem conversa entre
  elas.
- O preço é que os triângulos junto de um trecho congelado não têm o
  ângulo mínimo garantido; a borda é dividida pelo mesmo campo de tamanho
  graduado, o que os deixa bons na prática, e o relatório dá o menor
  ângulo. O REQ-022-05 recebe essa exceção (emenda no design §5.6).

## Consequências

- Os testes da 021 que esperam a grade passam a pedir `Structured`.
- Uma região livre `Quad` exige número par de segmentos nos trechos e nos
  lados estruturados que partilha (o meio de cada segmento é fixo).
- A malha de faces de sólidos (027) pode usar o mesmo `freeRegionMesh` no
  espaço paramétrico, com a mesma regra de bordas partilhadas.
