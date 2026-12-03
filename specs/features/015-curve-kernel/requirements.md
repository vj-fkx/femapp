# Requisitos — 015 curve-kernel

Status: aprovado · Data: 2026-12-03

## 1. Contexto e objetivo

Hoje o desenho só tem pontos, linhas e polilinhas retas. Os snaps (005), a
malha de linhas (009), o desenho na tela e a seleção leem os trechos retos
diretamente. A v0.3 traz círculos, arcos, elipses e splines (016), e a edição
e a medição sobre eles (017, 018).

O roadmap previa migrar o desenho para o OpenCASCADE nesta feature. Em
2026-12-03, o mantenedor decidiu outro caminho, que o design registra num
ADR que altera em parte o ADR 0001:

- as **curvas do desenho** passam a ser geometria **própria**, em C++ puro, no
  módulo `geom`, com a tolerância do desenho;
- o **OpenCASCADE** fica com o que exige um núcleo B-rep: regiões e sólidos
  (019), booleanas, e STEP e IGES (020).

Esta feature cria a base dessa biblioteca, sem curva nova para o usuário:

- uma interface de curva paramétrica;
- os algoritmos genéricos sobre ela (ponto mais próximo, interseção,
  comprimento, divisão e aproximação para a tela);
- um índice espacial;
- as entidades atuais lidas por essa interface.

Snaps, malha, tela e seleção passam a ler o desenho por essa interface, com
os mesmos resultados e o mesmo desempenho de hoje. Assim, a 016 só acrescenta
os tipos novos de curva.

## 2. Histórias de usuário

- **US-1** Como desenvolvedor da 016 a 018, quero uma interface de curva com os
  algoritmos genéricos já prontos e testados, para acrescentar círculos,
  arcos, elipses e splines sem reescrever snaps, malha, tela e seleção.
- **US-2** Como engenheiro, quero que o meu desenho, os snaps, a malha e os
  arquivos de projeto continuem exatamente como estão depois da troca da base.
- **US-3** Como mantenedor, quero a geometria das curvas em código próprio,
  testável sem dependências pesadas, com uma tolerância única e o desempenho
  sob controle.

## 3. Requisitos funcionais (EARS)

### A curva

| ID | Requisito | História |
|----|-----------|----------|
| REQ-015-01 | O sistema DEVE oferecer em `geom` uma curva paramétrica 3D com um intervalo de parâmetro [t0, t1]. A curva DEVE dar o ponto e a primeira e a segunda derivadas em qualquer t do intervalo, dizer se é fechada e dar uma caixa que a contém. | US-1 |
| REQ-015-02 | O sistema DEVE dar o comprimento de uma curva e de um pedaço [ta, tb], e o parâmetro a um comprimento dado a partir de t0. Nas retas, o resultado é exato. Nas curvas gerais, o erro relativo é de no máximo 1e-10. | US-1 |
| REQ-015-03 | O sistema DEVE dar o ponto mais próximo de uma curva a um ponto dado: o parâmetro, o ponto e a distância. Quando houver mais de um ponto à mesma distância (dentro da tolerância do desenho), DEVE dar o de menor parâmetro. | US-1 |
| REQ-015-04 | O sistema DEVE dar a interseção de duas curvas em 3D, com a tolerância do desenho: os pontos isolados (com o parâmetro em cada curva) e os pedaços sobrepostos (com os intervalos de parâmetro em cada curva). Pontos a menos que a tolerância um do outro DEVEM ser um só. A interseção de uma curva consigo mesma DEVE dar os seus pontos de autointerseção. | US-1 |
| REQ-015-05 | O sistema DEVE dar os parâmetros que dividem uma curva ou um pedaço dela em n partes de mesmo comprimento, ou em partes com uma graduação geométrica (a razão entre a última e a primeira parte, para uma ponta ou simétrica), como a 009 faz com os trechos. | US-1, US-2 |
| REQ-015-06 | O sistema DEVE dar uma aproximação poligonal de uma curva para a tela e para a seleção: pontos sobre a curva cuja corda se afasta dela no máximo uma flecha dada. Uma reta DEVE dar só as duas pontas. | US-1 |
| REQ-015-07 | O sistema DEVE dar o pedaço de uma curva entre dois parâmetros como uma curva nova, com a mesma geometria. | US-1 |

### As entidades atuais

| ID | Requisito | História |
|----|-----------|----------|
| REQ-015-08 | Cada linha DEVE ser lida como uma curva reta. Cada polilinha DEVE ser lida como uma curva composta, com um pedaço por trecho e o parâmetro contínuo entre eles (o vértice k em t = k). A polilinha fechada é uma curva fechada. O ponto continua um ponto, sem curva. | US-1, US-2 |
| REQ-015-09 | A curva composta DEVE dar os seus vértices (os pontos onde a tangente pode mudar) e o pedaço e o parâmetro local de cada parâmetro global. | US-1 |
| REQ-015-10 | O arquivo de projeto NÃO DEVE mudar: as entidades continuam guardadas como hoje. Os exemplos da versão 1 em `tests/data/project` DEVEM abrir e, salvos de novo, dar os mesmos bytes. | US-2 |

### O índice espacial

| ID | Requisito | História |
|----|-----------|----------|
| REQ-015-11 | O sistema DEVE oferecer em `geom` um índice espacial das curvas e dos pontos de um desenho, que responda: as curvas cujas caixas cruzam uma caixa dada; as curvas e os pontos perto de um ponto dado; e os pares de curvas cujas caixas se cruzam, em paralelo e numa ordem determinística. | US-1 |

### Os usuários da curva

| ID | Requisito | História |
|----|-----------|----------|
| REQ-015-12 | Os snaps de extremidade, meio e interseção (REQ-005-19) DEVEM ler o desenho pelas curvas: as extremidades são as pontas e os vértices; o meio é o ponto no meio do comprimento de cada pedaço; e a interseção é a do REQ-015-04. Os pontos oferecidos DEVEM ser os de hoje, dentro da tolerância do desenho (as extremidades e os meios das retas, bit a bit). | US-1, US-2 |
| REQ-015-13 | A malha de linhas (009) DEVE ler o desenho pelas curvas e pelo índice: os nós em T, os cruzamentos e as sobreposições vêm do REQ-015-04, e as divisões vêm do REQ-015-05. A malha DEVE ser a de hoje: os mesmos nós (dentro da tolerância do desenho), elementos, IDs, grupos e relatório. | US-1, US-2 |
| REQ-015-14 | O desenho na tela e a seleção de entidades DEVEM usar a aproximação do REQ-015-06, com os mesmos pontos de hoje nas retas. | US-1, US-2 |
| REQ-015-15 | O mesmo resultado (pontos, interseções, malha) DEVE sair com o desenho transladado para longe da origem (coordenadas da ordem de 1e6) e escalado, com a tolerância relativa do desenho (`Drawing::tolerance()`). | US-2, US-3 |
| REQ-015-16 | Os headers públicos de `geom` NÃO DEVEM incluir Qt nem OpenCASCADE, e as curvas e os algoritmos desta feature NÃO DEVEM usar o OpenCASCADE. | US-3 |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-015-01 | A busca de snap DEVE seguir abaixo de 5 ms por movimento do mouse com 100 mil trechos (NFR-005-01). | O benchmark dos snaps, em Release, na máquina do mantenedor |
| NFR-015-02 | A malha dos 100 mil trechos DEVE seguir em no máximo 2 s (NFR-009-01), e no máximo 10% mais lenta que antes desta feature. | `bench_line_mesh`, antes e depois, nas mesmas condições |
| NFR-015-03 | Os algoritmos genéricos DEVEM ser verificados com curvas analíticas de teste (círculo, hélice, parábola e uma curva com autointerseção), não só com retas: comprimento, ponto mais próximo, interseção, divisão e aproximação contra os valores exatos, com as tolerâncias escritas nos testes. | Testes automatizados |
| NFR-015-04 | A cobertura de linhas de `geom` DEVE ser de pelo menos 80%, como a de `core` e a de `mesher`. | Job de cobertura no CI |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-015-01, 02, 03, 07, NFR-015-03) Com um círculo, uma
  hélice e uma parábola de teste:
  - o ponto e as derivadas batem com as fórmulas;
  - o comprimento total e o de um pedaço batem com o exato em 1e-10;
  - o parâmetro a um comprimento volta ao comprimento;
  - o ponto mais próximo de pontos dentro, fora e no centro do círculo é o
    esperado (no centro, o de menor parâmetro);
  - o pedaço entre dois parâmetros tem os mesmos pontos.
- [ ] **AC-2** (REQ-015-04, 15) Interseções de reta com reta (cruzamento,
  em T, paralelas, colineares com sobreposição, reversas em 3D), de reta com
  círculo (dois pontos, tangente, nenhum) e de círculo com círculo
  (coincidentes: sobreposição), e a autointerseção da curva de teste. Pontos
  e intervalos dentro da tolerância, também com o desenho transladado para
  1e6 e escalado.
- [ ] **AC-3** (REQ-015-05, 06) A divisão em n partes iguais e com
  graduação (para uma ponta e simétrica) dá as razões pedidas, em reta e em
  círculo. A aproximação do círculo respeita a flecha pedida, e a de uma reta
  dá só as duas pontas.
- [ ] **AC-4** (REQ-015-08, 09) Uma polilinha aberta e uma fechada lidas
  como curvas: o parâmetro em cada vértice, o comprimento, a busca do pedaço
  de um parâmetro, a fechada é fechada e o ponto mais próximo num vértice.
- [ ] **AC-5** (REQ-015-11) O índice responde às buscas por caixa e por
  ponto igual a uma busca por força bruta em desenhos aleatórios. Os pares
  saem na mesma ordem com 1 e com várias threads.
- [ ] **AC-6** (REQ-015-12, 13, 14) Os testes atuais de snaps, de malha de
  linhas, de desenho na tela e de seleção passam sem mudar o que verificam.
  Além disso, a malha dos desenhos de teste da 009 é a mesma de antes desta
  feature.
- [ ] **AC-7** (REQ-015-10) Os exemplos da versão 1 abrem e, salvos de novo,
  dão os mesmos bytes.
- [ ] **AC-8** (REQ-015-16, NFR-015-01, 02, 04) Os benchmarks de snap e de
  malha dentro dos limites, com os números registrados em `tasks.md`.
  Também: os headers de `geom` sem Qt e sem OpenCASCADE, a cobertura de
  `geom` ≥ 80% e o CI verde.

## 6. Fora de escopo

- Novos tipos de entidade para o usuário (círculo, arco, elipse, spline):
  feature 016. As curvas analíticas desta feature só existem nos testes.
- NURBS: a avaliação de B-splines e NURBS entra com a spline, na 016.
- Edição sobre curvas (trim, extend, offset, fillet, chanfro): feature 017.
- Medição e cotas: feature 018.
- A ponte entre as curvas e as arestas do OpenCASCADE: entra com as regiões e
  os sólidos (019) e com a exportação STEP (020).
- Mudanças no arquivo de projeto, nos comandos de desenho e na interface.
- Snaps novos (centro, perpendicular, tangente, mais próximo): feature 016.

## 7. Requisitos globais relacionados

REQ-G-07 (desenho 2D e 3D no estilo CAD, base para as curvas), REQ-G-08
(a malha respeita a geometria), constituição §4.1 (`geom` sem Qt e sem GPU),
§5.3 (tolerâncias explícitas nos testes) e §7.3 (o OpenCASCADE como núcleo
geométrico, agora restrito aos sólidos e à troca de CAD, e a camada de
desenho como implementação própria).

## 8. Questões em aberto

- [x] Biblioteca própria de curvas e OpenCASCADE só para sólidos e STEP/IGES
  (decidido em 2026-12-03; o ADR sai com o design).
- [x] O nome da feature passa de `occt-kernel` para `curve-kernel`, e o
  roadmap muda a linha da 015 (aprovado em 2026-12-03).
- [x] Os algoritmos genéricos (REQ-015-02 a 07) entram já nesta feature,
  verificados com curvas de teste, e não na 016 com as curvas novas
  (aprovado em 2026-12-03).

## 9. Histórico

- 2026-12-03: criado. O caminho híbrido (curvas próprias, OpenCASCADE para
  sólidos e STEP/IGES) foi aprovado pelo mantenedor antes da escrita.
- 2026-12-03: requisitos aprovados pelo mantenedor.
- 2026-12-03, no design: o REQ-015-12 aceita os pontos de interseção do snap
  dentro da tolerância do desenho, por causa do `closestPoints` relativo da 009
  (design §12). Aprovado pelo mantenedor.
