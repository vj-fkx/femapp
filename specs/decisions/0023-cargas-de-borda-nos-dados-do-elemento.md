# ADR 0023 — Cargas e molas de borda nos dados do elemento 2D e alvo por borda de região

Status: aceita · Data: 2026-12-18

## Contexto

A 024 põe pressão, tração e molas distribuídas nas bordas das regiões. A
malha 2D não tem elementos de linha nas bordas, e a montagem paralela da 006
colore os elementos pelos nós: um caminho de montagem à parte para as bordas
pediria outra coloração. O usuário também quer pôr a carga na borda antes de
malhar e que ela continue valendo depois de cada nova malha.

## Decisão

1. Uma carga ou mola de borda chega ao `core` como uma lista de **lados de
   elemento** (`ElementSide{elemento, lado}`) com os valores nos dois
   vértices. O `PlaneElement` recebe, nos dados por elemento, o que vale nos
   seus lados e soma na sua matriz e no seu vetor. Nada muda no `assemble`.
2. O documento guarda o alvo pela **borda da região** (`{região, laço,
   lado}`), nunca pela malha. A cada análise, o `buildModel` acha os lados
   de elemento pelo mapa da malha do desenho (`DrawingMeshMap::borders`),
   que passa a marcar `loop` e `edge` também na malha estruturada.
3. O espelhamento, que inverte os laços, emite `Derivation::Reversed`, e os
   alvos trocam o lado i por n−1−i.
4. As linhas sem atribuição de barra sobre bordas de região ficam
   **inativas** no modelo (`Model::inactive`): servem de alvo, sem rigidez
   nem erro.

## Consequências

- A montagem paralela e o seu teste de igualdade entre threads cobrem as
  bordas sem trabalho a mais.
- O `MeshContext` e o projeto passam a carregar o `DrawingMeshMap` (com as
  bordas): projeto versão 8.
- Um lado de elemento na borda pertence a um só elemento; uma carga numa
  linha interna entre duas regiões não é coberta (fora do escopo).
- Booleanas e EXPLODE perdem os alvos de borda (ids novos), como perdem as
  opções de malha da 021.

## Alternativas consideradas

- Elementos `Line2` de borda na malha — mudariam a malha e pediriam outra
  coloração.
- Alvo achado por geometria (projeção dos nós na curva) — lento e frágil
  com tolerâncias; fica só como reserva no mesher.
- Dados de borda guardados na região (`geom`) — misturariam análise e
  desenho.
