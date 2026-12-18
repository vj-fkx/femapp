# ADR 0020 — As opções de malha moram na região

Status: aceita · Data: 2026-12-17

## Contexto

A 021 dá a cada região opções de malha: os cantos escolhidos, as divisões
de cada direção e o tipo de elemento (REQ-021-03, 07, 14). Elas precisam:

- seguir a região nas edições que a mantêm (MOVE, ROTATE, MIRROR, SCALE,
  COPY, ARRAY, grips) e sumir quando ela é recriada (REQ-021-23);
- entrar no desfazer (REQ-021-20, 21);
- ser salvas no projeto (REQ-021-25).

Até aqui o que se liga às entidades do desenho sem ser geometria (as
atribuições da 010) mora no documento do modelo (`setup`), pelo id da
entidade. Lá, cada transformação de uma região exigiria transformar à parte
os cantos guardados no documento, e as cópias exigiriam copiar as opções
para os ids novos.

## Decisão

- As opções de malha são um campo da `RegionEntity` (`geom`):
  `RegionMeshOptions mesh` com os cantos (pontos 3D), as divisões e o tipo.
  São dados da região, não do gerador: `geom` continua sem depender de
  `mesher`.
- As transformações de `geom` aplicam a mesma transformação aos cantos; as
  cópias levam as opções; as booleanas e o REGION fazem regiões novas com
  as opções padrão; o EXPLODE as descarta com a região.
- A mudança passa por um `DrawingEdit` (entidade alterada), com o desfazer
  que já existe, e vai ao projeto com a região (versão 6).
- As exportações de CAD (020) ignoram o campo.

## Consequências

- Seguir as edições e desfazer não custam código novo além de transformar
  os cantos.
- `geom` passa a guardar um dado que só o `mesher` usa. Ele é pequeno e
  descrito em termos de geometria (pontos e inteiros), sem tipos do
  `mesher`.
- As atribuições de espessura e material às regiões (024) continuam no
  `setup`: são do modelo, não da malha.

## Alternativas consideradas

- Um mapa no `setup::Document` por id da região — exigiria acompanhar as
  transformações e as cópias à parte, e um desfazer próprio.
- Opções só na sessão (como o tamanho do MESH) — o mantenedor decidiu
  salvá-las (REQ-021-25).
