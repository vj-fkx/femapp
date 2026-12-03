# ADR 0014 — Curvas próprias no desenho; OpenCASCADE para sólidos e CAD

Status: proposta · Data: 2026-12-03

Altera em parte o [ADR 0001](0001-opencascade-como-nucleo-geometrico.md).

## Contexto

O ADR 0001 escolheu o OpenCASCADE (OCCT) como núcleo geométrico do `geom`:
curvas e superfícies exatas, sólidos, booleanas e STEP/IGES. A camada de
desenho (entidades, comandos, snaps) é implementação própria "sobre o
núcleo". O roadmap previa migrar as entidades para o OCCT na feature 015.

Até a 014, o desenho cresceu sem o OCCT, com dados próprios em `double`:

- os snaps (005) e a malha de linhas (009, com BVH própria) usam a
  tolerância relativa do desenho, `1e-9 × diagonal`;
- os snaps cumprem o NFR-005-01, de 5 ms com 100 mil trechos;
- a malha cumpre o NFR-009-01, de 2 s com 100 mil trechos;
- o arquivo de projeto (014) guarda as entidades como coordenadas.

As 016 a 018 trazem círculos, arcos, elipses e splines, e trim, extend,
offset, fillet e cotas sobre eles. Essas operações são de geometria de curvas
2D e 3D, não de B-rep. Passá-las pelo OCCT traria:

- a tolerância própria do OCCT, diferente da do desenho;
- a criação de formas para cada entidade, que pesa nos 100 mil trechos;
- uma API extensa e difícil de depurar, para um problema bem delimitado.

## Decisão

- As **curvas do desenho** (reta, polilinha, arco, círculo, elipse, spline
  NURBS) e as suas operações são uma **biblioteca própria** em `geom`, em
  C++ puro e com a tolerância do desenho:
  - avaliação, comprimento, ponto mais próximo, interseção;
  - divisão, aproximação, pedaços, índice espacial;
  - a partir da 017: offset, trim, extend, fillet e chanfro.
- O **OpenCASCADE** fica restrito ao que exige um núcleo B-rep:
  - regiões e sólidos, extrusão, revolução e booleanas (019);
  - leitura e escrita de STEP e IGES, com o reparo da geometria importada (020);
  - as superfícies das faces que o `SurfaceMesher` vai malhar.
- A ponte entre os dois lados converte as nossas curvas em arestas do OCCT,
  e as arestas importadas em curvas nossas quando forem do mesmo tipo. Ela
  entra com a 019 e a 020.
- Continuam valendo do ADR 0001: o OCCT encapsulado em `geom` e ligado de
  forma dinâmica, o DXF por parser próprio e o gerador de malha próprio.

## Consequências

- Snaps, malha, tela e seleção ficam com uma única tolerância e com o
  desempenho sob controle. As retas mantêm o código de hoje.
- Os algoritmos de curvas viram responsabilidade nossa: a robustez em
  tangências e sobreposições, e o offset e a interseção de splines e
  elipses, que exigem aproximação. Cada tipo novo exige verificação contra
  valores exatos (constituição §5).
- A importação de STEP e IGES (020) precisa converter as arestas do OCCT em
  curvas nossas. Arestas de tipos que não temos viram splines aproximadas
  dentro da tolerância, com aviso.
- A constituição §7.3 continua válida ("OpenCASCADE como núcleo geométrico"),
  agora no papel de núcleo B-rep. A arquitetura (§3, `geom`) é atualizada na
  feature 015.

## Alternativas consideradas

- **Tudo pelo OCCT, como no ADR 0001.** Tem os problemas de tolerância,
  peso e depuração descritos no contexto.
- **Núcleo geométrico inteiramente próprio, sem o OCCT.** Exigiria refazer
  um B-rep com STEP, IGES e booleanas robustas, o que é inviável no prazo
  da 1.0, como já dizia o ADR 0001.
