# Requisitos — 029 quadratic-meshing

Status: aprovado · Data: 2026-12-22

## 1. Contexto e objetivo

A 028 deu ao femapp os elementos quadráticos e a elevação da malha linear,
mas com os nós de meio de aresta no meio da corda: um furo circular malhado
em `Quad8` continua um polígono, e a vantagem do elemento quadrático (a
borda curva) se perde justamente onde as tensões se concentram. Esta feature
coloca os nós de meio de aresta (e, na nova família Lagrange, os nós de face
e de centro) sobre a geometria verdadeira — arcos, círculos, elipses,
splines, cilindros, faces de revolução e superfícies paramétricas —, corrige
ou desfaz o que isso inverter, oferece a família Lagrange (`Quad9`, `Hex27`,
`Wedge18` e a nova `Pyramid14`) na elevação e desenha as faces curvas com
uma subdivisão que se adapta à curvatura.

## 2. Histórias de usuário

- **US-1** Como engenheiro, quero que a malha quadrática do `MESH` siga as
  bordas e faces curvas do desenho, para ter a geometria exata (e as
  tensões certas) com poucos elementos.
- **US-2** Como engenheiro, quero que o `MESH` nunca entregue elementos
  invertidos por causa da curvatura e me diga onde teve de manter a aresta
  reta, para confiar na malha sem inspecioná-la elemento por elemento.
- **US-3** Como engenheiro, quero escolher a família Lagrange (`Quad9`,
  `Hex27`, `Wedge18`, `Pyramid14`) na elevação, para usar os elementos
  completos quando a distorção pedir.
- **US-4** Como engenheiro, quero ver a malha curva no viewport com detalhe
  onde ela curva e leveza onde é plana, para conferir a geometria sem perder
  fluidez.
- **US-5** Como mantenedor, quero testes de convergência geométrica e
  benchmarks com bordas curvas, para provar o ganho sobre a malha de corda.

## 3. Requisitos funcionais (EARS)

### Nós sobre a geometria (mesher)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-029-01 | ENQUANTO a ordem for Quadrática, o `MESH` DEVE colocar o nó de meio de cada aresta que está sobre uma borda de região (linha, arco, círculo, elipse, spline, polilinha com arcos) sobre a curva dessa borda, no ponto a meio caminho entre os cantos em comprimento de arco (a tolerância no design). | US-1 |
| REQ-029-02 | ENQUANTO a ordem for Quadrática, o `MESH` DEVE colocar os nós de meio das arestas de uma superfície ou da pele de um sólido (027) sobre a superfície: os das arestas internas da face no ponto da superfície correspondente ao meio, no espaço paramétrico, entre os cantos; os das arestas sobre uma aresta da face, sobre a curva dessa aresta como em REQ-029-01. | US-1 |
| REQ-029-03 | ENQUANTO a ordem for Quadrática, o `MESH` DEVE colocar sobre a face do sólido os nós de meio das arestas das faces externas de um sólido varrido (026) que está sobre uma face curva (cilindro, cone, toro, esfera, face de revolução ou spline), e sobre o arco da revolução os nós de meio das arestas que uma revolução varre (também no interior do sólido). Numa extrusão, as arestas ao longo da extrusão seguem retas. | US-1 |
| REQ-029-04 | Um nó de meio de aresta partilhado (REQ-028-15) DEVE ter uma só posição: duas regiões com uma borda curva comum, uma superfície ligada a um sólido varrido ou dois sólidos que se tocam numa face curva DEVEM dar o mesmo nó no mesmo ponto da geometria. | US-1 |
| REQ-029-05 | Os nós de meio das arestas internas (que não estão sobre a geometria) vizinhas de uma borda ou face curva DEVEM ser deslocados de forma suave, a partir dos deslocamentos dos nós da fronteira, para acompanhar a curvatura sem inverter os elementos internos (o método no design). | US-2 |
| REQ-029-06 | SE, depois de REQ-029-05, um elemento tiver jacobiano não positivo num nó ou num ponto de integração, ou um jacobiano escalado abaixo de um limite (definido no design), ENTÃO o `MESH` DEVE primeiro tentar corrigi-lo movendo os nós de meio internos dele e dos vizinhos; SE ainda assim não passar, ENTÃO DEVE devolver à corda as arestas curvas desse elemento (com os vizinhos que as partilham), até que todos os elementos passem. | US-2 |
| REQ-029-07 | O relatório do `MESH` DEVE dizer quantos nós de meio ficaram sobre a geometria e quantas arestas curvas ficaram retas por REQ-029-06, nomeando os itens do desenho que tiveram arestas retas; o `MESH` segue com a malha válida. | US-2 |
| REQ-029-08 | Uma borda reta, uma face plana e uma malha importada (`.msh`) NÃO DEVEM mudar em relação à 028: a malha importada mantém os nós que trouxe. | US-1 |
| REQ-029-09 | A colocação sobre a geometria DEVE dar a mesma malha com uma thread e com várias, e DEVE obedecer à parada do `MESH` (023) sem deixar a malha meio alterada. | US-2 |

### Família Lagrange (geom, mesher, core)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-029-10 | O ajuste da ordem dos elementos (REQ-028-13) DEVE ganhar a família da elevação: **Serendipity** (o padrão; `Tri6`, `Quad8`, `Tet10`, `Hex20`, `Wedge15`, `Pyramid13`) ou **Lagrange** (`Tri6`, `Quad9`, `Tet10`, `Hex27`, `Wedge18`, `Pyramid14`), pelo comando `MESHORDER` e pelo menu Tools, salva no projeto e desfeita pelo desfazer. | US-3 |
| REQ-029-11 | ENQUANTO a família for Lagrange, o `MESH` DEVE criar também um nó no centro de cada face quadrilateral (partilhado pelos elementos que têm a face) e um no centro de cada quadrilátero 2D e de cada hexaedro, e esses nós DEVEM seguir a geometria como os de meio de aresta: sobre a face ou superfície quando a face é externa e curva, e suavemente deslocados no interior. | US-3 |
| REQ-029-12 | O `core` DEVE ter o elemento de elasticidade 3D sobre a `Pyramid14` (a `Pyramid13` com um nó no centro da base quadrada, funções de forma racionais compatíveis nas faces com o `Tet10`, o `Hex27` e o `Wedge18`), com integração, recuperação das tensões em todos os nós, verificação do jacobiano, cargas de corpo, de temperatura e de faces como os da 028. | US-3 |
| REQ-029-13 | A importação de malhas (`.msh`), a verificação, os resultados por nó, o desenho no viewport, o corte e a exportação `.vtu` DEVEM aceitar a `Pyramid14` como aceitam os tipos da 028 (no `.vtu`, com o tipo de célula definido no design). | US-3 |

### Desenho das faces curvas (render)

| ID | Requisito | História |
|----|-----------|----------|
| REQ-029-14 | O viewport DEVE subdividir cada face e borda quadrática conforme a curvatura dela (o afastamento dos nós de meio e de face em relação à face plana dos cantos, medido em relação ao tamanho da face): faces planas sem nós afastados com o mínimo de subdivisões, faces muito curvas com mais, até um máximo. O mesmo DEVE valer na deformada, com a curvatura da forma deformada. | US-4 |
| REQ-029-15 | A subdivisão adaptativa DEVE ter um orçamento total de triângulos que mantenha os 30 FPS de REQ-G-20 em malhas de até 1 milhão de nós: SE o orçamento acabar, ENTÃO as faces menos curvas DEVEM perder subdivisões primeiro. | US-4 |
| REQ-029-16 | As bordas dos elementos desenhadas sobre a malha curva e o picking (clique num elemento, nó ou face) DEVEM seguir a mesma subdivisão das faces, sem frestas entre faces vizinhas de níveis diferentes. | US-4 |

### Projeto e textos

| ID | Requisito | História |
|----|-----------|----------|
| REQ-029-17 | O projeto DEVE salvar a família da elevação e os resultados da `Pyramid14` (nova versão do formato, com migração da anterior: um projeto da 028 abre com a família Serendipity). | US-3 |
| REQ-029-18 | Os textos novos DEVEM estar em inglês no código e traduzidos para pt_BR. | — |

## 4. Requisitos não funcionais

| ID | Requisito | Como medir |
|----|-----------|------------|
| NFR-029-01 | Convergência geométrica: a área de um disco malhado em `Tri6` e em `Quad8` sobre a geometria DEVE ter erro caindo com taxa ≥ 3,5 ao refinar (a corda dá ~2); o volume de um cilindro e de uma esfera varridos ou de superfície (pele) em `Tet10`/`Hex20`, idem com taxa ≥ 3,5. | Testes de `mesher` com 4 refinamentos |
| NFR-029-02 | Benchmarks: a placa com furo circular sob tração (Kirsch, concentração 3,0) com `Quad8` sobre a geometria, numa malha com 8 elementos no quarto do furo, DEVE dar a concentração dentro de 2% (com a corda, registrar o erro para comparação); o cilindro de Lamé 3D com `Hex20` sobre a geometria e 4 elementos no quarto de volta DEVE dar as tensões nos nós (as que o programa mostra) dentro de 1% (decidido em 2026-12-24). | Testes de `setup` |
| NFR-029-03 | A colocação sobre a geometria, com a correção de REQ-029-05 e 06, DEVE somar ao `MESH` linear da mesma geometria no máximo 40% ou 2,5 s por milhão de elementos, o que for maior (emendado em 2026-12-24: era 0,6 s; as varreduras lineares levam só 0,3 a 0,5 s por milhão). | `bench_sweep` e `bench_surface` em Release |
| NFR-029-04 | A construção da cena com a subdivisão adaptativa DEVE levar no máximo 1,5 vez a da subdivisão fixa da 028 na mesma malha. | `bench_quadratic_scene` em Release |
| NFR-029-05 | Build e testes verdes nas três plataformas; a cobertura de linhas de `core` e `mesher` segue em pelo menos 80%. | CI |

## 5. Critérios de aceite

- [ ] **AC-1** (REQ-029-01 a 04, 08, NFR-029-01) Testes de `mesher`: nós de
  meio sobre arcos, círculos, elipses, splines e polilinhas com arcos; sobre
  superfícies e peles; sobre faces curvas e arcos de revolução dos sólidos
  varridos; nós partilhados no mesmo ponto; bordas retas e malhas
  importadas inalteradas; as taxas de área e volume.
- [ ] **AC-2** (REQ-029-05 a 07, 09) Testes de `mesher`: um furo pequeno
  numa malha grossa sem elementos invertidos; um caso que só passa com a
  correção; um caso que precisa devolver arestas à corda, com o relatório;
  a mesma malha com uma e várias threads; a parada.
- [ ] **AC-3** (REQ-029-10, 11) Testes de `geom` e `mesher`: o ajuste da
  família com desfazer; os nós de face e de centro, partilhados e sobre a
  geometria; malhas mistas com `Hex27`, `Wedge18` e `Pyramid14` conformes.
- [ ] **AC-4** (REQ-029-12, 13) Testes de `core`, `setup`, `io` e `render`
  da `Pyramid14`: partição da unidade, delta de Kronecker, derivadas,
  compatibilidade nas faces, patch test, importação, `.vtu`.
- [ ] **AC-5** (REQ-029-14 a 16) Testes de `render`: níveis por face
  conforme a curvatura, o orçamento, bordas e picking sem frestas.
- [ ] **AC-6** (NFR-029-02) Os benchmarks de Kirsch e de Lamé com os
  números.
- [ ] **AC-7** (REQ-029-17, 18) Testes de `io` (ida e volta, migração) e das
  traduções.
- [ ] **AC-8** (NFR-029-03, 04) Os benchmarks com os números em `tasks.md`.
- [ ] **AC-9** (REQ-029-14, 15) Roteiro manual: uma peça de revolução com
  furos e filetes malhada em Quadrática Serendipity e Lagrange, vista curva
  no viewport, analisada, com deformada e corte; os 30 FPS.

## 6. Fora de escopo

- Malha gerada diretamente curva (sem a malha linear antes) e otimização
  global de qualidade da malha curva além de REQ-029-05 e 06.
- Elevação de malhas importadas lineares para a geometria (não há geometria
  ligada a elas).
- Elementos de ordem 3 ou maior; elementos de barra quadráticos (`Line3`).
- Subdivisão adaptativa pelo campo de resultados (só pela curvatura).
- Cascas quadráticas (035) e elementos quadráticos térmicos (030).

## 7. Requisitos globais relacionados

REQ-G-08, REQ-G-11, REQ-G-13, REQ-G-15, REQ-G-16, REQ-G-17, REQ-G-18,
REQ-G-20, REQ-G-22, REQ-G-23, REQ-G-24.

## 8. Questões em aberto

- [x] Fonte das geometrias curvas: todas (regiões, superfícies e peles,
  sólidos varridos). Decidido em 2026-12-22.
- [x] Elemento inválido pela curvatura: corrigir, depois devolver à corda,
  com relatório. Decidido em 2026-12-22.
- [x] Família Lagrange na elevação, como opção. Decidido em 2026-12-22.
- [x] Pirâmides na família Lagrange: a 029 cria a `Pyramid14`. Decidido em
  2026-12-22.
- [x] Render: subdivisão adaptativa pela curvatura. Decidido em 2026-12-22.
