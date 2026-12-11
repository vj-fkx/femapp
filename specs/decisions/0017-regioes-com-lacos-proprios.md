# ADR 0017 — Regiões com laços próprios, booleanas pelo OpenCASCADE

Status: aceita · Data: 2026-12-11

## Contexto

A 019 traz a entidade região: uma face plana com um contorno externo e
furos, feita de retas, arcos, elipses e splines (REQ-019-12). O
ADR 0001 e o ADR 0014 dizem que o OpenCASCADE (OCCT) fica com o B-rep:
regiões, sólidos e booleanas. Mas o resto do desenho já é próprio (ADR
0014): as curvas, os snaps, as transformações, a seleção, o formato do
projeto e as medições da 018, todos sobre os tipos de `drawing.hpp`.

Guardar a região como uma `TopoDS_Face` do OCCT (atrás de um pimpl) faria
de cada operação comum (mover, desenhar, escolher, salvar, medir) uma
conversão para o OCCT e de volta, e o formato do projeto dependeria do
formato de texto do OCCT (`BRepTools`), que muda entre versões.

## Decisão

- **A região é dado próprio**: a `RegionEntity` guarda a normal e os laços,
  cada laço uma sequência de arestas, e cada aresta uma forma de curva do
  desenho (`LineEntity`, `ArcEntity`, `CircleEntity`, `EllipseEntity`,
  `SplineEntity`) com um sentido. O contorno externo vem primeiro, no
  sentido anti-horário em torno da normal; os furos, no horário.
- **Tudo que não é booleana é próprio**, sobre as curvas da 015: achar os
  laços no REGION, os furos, as transformações, a triangulação para a tela,
  a seleção, os snaps, a área e as propriedades geométricas (teorema de
  Green), o EXPLODE e o formato do projeto.
- **Só as booleanas (UNION, SUBTRACT, INTERSECT) passam pelo OCCT**:
  `geom` monta as faces do OCCT a partir das arestas (retas, círculos,
  elipses e B-splines exatos), roda o `BRepAlgoAPI`, unifica as arestas
  com o `ShapeUpgrade_UnifySameDomain` e lê as faces do resultado de volta
  como `RegionEntity`. As curvas que o OCCT devolver em outro tipo viram
  splines pelo `GeomConvert`.
- O OCCT continua fora dos headers públicos de `geom` (ADR 0001). A 019b
  (sólidos) decide à parte como guardar os sólidos.

## Consequências

- A região se comporta como as outras entidades sem custo de conversão; o
  formato do projeto não depende do OCCT.
- As booleanas são exatas nas curvas (REQ-019-18) e robustas, pelo OCCT.
- Duas representações das curvas existem lado a lado só na ponte das
  booleanas, que precisa de testes de ida e volta (cada tipo de aresta, a
  orientação dos laços).
- O `geom` passa a ligar mais bibliotecas do OCCT (`TKGeomAlgo`, `TKBO`,
  `TKBool`, `TKShHealing`), todas do mesmo pacote já usado, dinâmicas.

## Alternativas consideradas

- **Região como `TopoDS_Face` atrás de um pimpl** — conversões em cada
  operação comum e o formato do projeto preso ao do OCCT.
- **Booleanas próprias** (recorte de polígonos curvos, no estilo
  Greiner-Hormann com arcos e splines) — exatidão e robustez nos casos de
  bordas que se tocam e de tangências seriam um projeto à parte; o OCCT já
  resolve.
- **Booleanas sobre polígonos aproximados** — perde as curvas exatas
  (REQ-019-18).
